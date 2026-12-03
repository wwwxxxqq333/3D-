// Copyright 2026 manda
//
// 通用近距离航段模块 —— 纯函数层，无 ROS 依赖，可独立单测
// ============================================================
// 这个模块只做三件事，且都必须是【确定性的纯计算】：
//   ① decideNearBranch()       —— 本段该走哪条链
//   ② routeNearLeg()           —— 本段是否交给近距离执行链
//   ③ departureAlignMayRun()   —— 本段结束后能不能做旧的离站对齐
//
// 为什么需要它（2026-10-28 现场事故）：
//   position_3 → position_4 距离 0.706 m、朝向差 177.8°。
//   旧代码在 position_3 那一轮的【循环末尾】用阿克曼规划器逐个检查 12 个
//   离站朝向候选，全部失败 → return false → 整条任务退出。
//   而下一轮循环开头的近距离入口根本没机会执行，
//   尽管同一段在近距离分支下几何完全可行（旋转扫掠 + 平移扫掠 + 方向锥均通过）。
//
//   ⇒ 缺陷不在"蟹行算不出来"，而在【调用顺序】：
//      本段是否由近距离模块接管，必须在任何阿克曼检查【之前】判定完毕；
//      下一段若由近距离接管，本轮末尾的离站对齐就必须让位。
//
// 设计约束（对应现场要求）：
//   · 不写死任何航点编号、坐标、或 180° 转角；
//   · 阈值全部可配置；
//   · 朝向差必须归一化（+179° 与 -179° 只能算 2°，不能算 358°）；
//   · 位置已到位时只处理朝向；
//   · 距离 > 阈值时返回 FAR_ORIGINAL，一步都不多做。

#ifndef WAYPOINT_ACTION_PUBLISHER__NEAR_BRANCH_HPP_
#define WAYPOINT_ACTION_PUBLISHER__NEAR_BRANCH_HPP_

#include <cstdint>
#include <cmath>
#include <cstdio>
#include <string>

namespace waypoint_nav
{

/// 本段采用哪条执行链
enum class NearBranch
{
  /// 功能未启用：完全按原有导航流程走
  DISABLED,
  /// 超出近距离阈值：完全按原有导航流程走（含过门/离站对齐/阿克曼）
  FAR_ORIGINAL,
  /// 位置已进入位置容差，只剩朝向需要调整 ⇒ 只做原地旋转
  POSE_ONLY,
  /// 近距离 + 任务朝向与当前朝向基本相同：保持当前参考朝向直接蟹行
  CRAB_KEEP_YAW,
  /// 近距离 + 任务朝向不同：先在起点转到 task_yaw、停稳，再保持该朝向蟹行
  CRAB_ROTATE_FIRST,
};

inline const char * nearBranchName(NearBranch b)
{
  switch (b) {
    case NearBranch::DISABLED: return "DISABLED";
    case NearBranch::FAR_ORIGINAL: return "FAR_ORIGINAL";
    case NearBranch::POSE_ONLY: return "POSE_ONLY";
    case NearBranch::CRAB_KEEP_YAW: return "CRAB_KEEP_YAW";
    case NearBranch::CRAB_ROTATE_FIRST: return "CRAB_ROTATE_FIRST";
  }
  return "?";
}

/// 本段是否由近距离执行链接管（= 原导航流程不得介入）
inline bool nearBranchTakesOver(NearBranch b)
{
  return b == NearBranch::POSE_ONLY ||
         b == NearBranch::CRAB_KEEP_YAW ||
         b == NearBranch::CRAB_ROTATE_FIRST;
}

/// 是否属于"需要蟹行"的分支（POSE_ONLY 只是旋转）
inline bool isCrabBranch(NearBranch b)
{
  return b == NearBranch::CRAB_KEEP_YAW || b == NearBranch::CRAB_ROTATE_FIRST;
}

struct NearBranchConfig
{
  /// 近距离分支总开关
  bool enabled{true};
  /// 距离阈值（米）。超过即走原流程。
  double max_dist_m{1.0};
  /// "朝向基本相同"的角度容差（度）。超过即需要先转到位。
  double yaw_tol_deg{3.0};
  /// 位置容差（米）。进入即认为位置已到位，只处理朝向。
  /// ★ 2026-12-02：与最终验收统一为 3cm（旧 5cm 不再生效）。
  double pos_tol_m{0.03};
};

struct NearBranchDecision
{
  NearBranch branch{NearBranch::FAR_ORIGINAL};
  double dist_m{0.0};
  double yaw_diff_deg{0.0};
  /// 人类可读原因（必须打进日志，现场才能看出为什么走了哪条链）
  std::string reason;

  bool takes_over() const {return nearBranchTakesOver(branch);}
};

/// 两个**角度值（度）**之间的最小夹角绝对值，结果落在 [0, 180]
/// 例：179° 与 -179° ⇒ 2°；10° 与 350° ⇒ 20°
inline double absAngleDiffDeg(double a_deg, double b_deg)
{
  double d = std::fmod(a_deg - b_deg + 180.0, 360.0);
  if (d < 0.0) {
    d += 360.0;
  }
  d -= 180.0;
  return std::abs(d);
}

/// 核心判定。所有输入都是**本次任务现算的实时值**，不含任何航点常量。
///   dist_m        : 当前真实位姿到本航点目标位置的距离
///   yaw_diff_deg  : |归一化(任务 yaw - 当前 yaw)|，单位度
///   pose_valid    : 是否成功读到当前位姿
inline NearBranchDecision decideNearBranch(
  const NearBranchConfig & cfg,
  double dist_m,
  double yaw_diff_deg,
  bool pose_valid)
{
  NearBranchDecision out;
  out.dist_m = dist_m;
  out.yaw_diff_deg = yaw_diff_deg;

  char buf[320];

  if (!cfg.enabled) {
    out.branch = NearBranch::DISABLED;
    out.reason = "近距离分支未启用（near_crab_enable=false）";
    return out;
  }

  // 读不到位姿就不能判定距离/朝向 ⇒ 不能凭猜进入近距离分支
  if (!pose_valid) {
    out.branch = NearBranch::FAR_ORIGINAL;
    out.reason = "无法读取当前真实位姿（TF 不可用）⇒ 不进入近距离分支，走原导航流程";
    return out;
  }

  if (!std::isfinite(dist_m) || !std::isfinite(yaw_diff_deg)) {
    out.branch = NearBranch::FAR_ORIGINAL;
    out.reason = "距离/朝向差非有限值 ⇒ 不进入近距离分支，走原导航流程";
    return out;
  }

  if (cfg.max_dist_m <= 0.0) {
    out.branch = NearBranch::FAR_ORIGINAL;
    std::snprintf(buf, sizeof(buf),
      "距离阈值 %.3f m <= 0（近距离分支已关闭）⇒ 走原导航流程", cfg.max_dist_m);
    out.reason = buf;
    return out;
  }

  if (dist_m > cfg.max_dist_m) {
    out.branch = NearBranch::FAR_ORIGINAL;
    std::snprintf(buf, sizeof(buf),
      "距离 %.3f m > 阈值 %.3f m ⇒ 走原导航流程"
      "（保留过门匹配 / 离站对齐 / 阿克曼 / 原地旋转）",
      dist_m, cfg.max_dist_m);
    out.reason = buf;
    return out;
  }

  // 位置已到位：只处理必要的朝向调整
  if (dist_m <= cfg.pos_tol_m) {
    out.branch = NearBranch::POSE_ONLY;
    std::snprintf(buf, sizeof(buf),
      "位置已在容差内（%.3f m <= %.3f m），|Δyaw|=%.2f° %s %.2f° ⇒ %s",
      dist_m, cfg.pos_tol_m, yaw_diff_deg,
      (yaw_diff_deg <= cfg.yaw_tol_deg) ? "<=" : ">", cfg.yaw_tol_deg,
      (yaw_diff_deg <= cfg.yaw_tol_deg)
        ? "只做收尾核查，不产生位移与多余旋转"
        : "只做必要旋转（转角由实际朝向差现算，不固定 180°）");
    out.reason = buf;
    return out;
  }

  if (yaw_diff_deg <= cfg.yaw_tol_deg) {
    out.branch = NearBranch::CRAB_KEEP_YAW;
    std::snprintf(buf, sizeof(buf),
      "距离 %.3f m <= %.3f m，|Δyaw|=%.2f° <= %.2f° ⇒ "
      "保持当前朝向直接蟹行到目标",
      dist_m, cfg.max_dist_m, yaw_diff_deg, cfg.yaw_tol_deg);
    out.reason = buf;
    return out;
  }

  out.branch = NearBranch::CRAB_ROTATE_FIRST;
  std::snprintf(buf, sizeof(buf),
    "距离 %.3f m <= %.3f m，|Δyaw|=%.2f° > %.2f° ⇒ "
    "先在起点转到任务朝向并停稳，再保持该朝向蟹行到目标"
    "（转角 %.2f° 由实时朝向差现算）",
    dist_m, cfg.max_dist_m, yaw_diff_deg, cfg.yaw_tol_deg, yaw_diff_deg);
  out.reason = buf;
  return out;
}

// ============================================================
// 统一调用顺序（任务层）
// ============================================================
// 缺陷背景：旧的离站对齐写在【上一轮循环末尾】，它用阿克曼规划器检查
// 下一段是否走得通。若下一段本该由近距离模块接管（阿克曼几何上必然失败），
// 离站对齐会先失败并终止整条任务，下一轮的近距离入口永远执行不到。
//
// 因此顺序必须是：
//   每一段【开头】:
//     ① decideNearBranch()      —— 判定本段归属（纯计算，不碰规划器）
//     ② 若 takes_over()          —— 交给近距离执行链，原流程一步都不做
//     ③ 否则                    —— ensureStartPlannable / 过门 / 阿克曼
//   每一段【末尾】:
//     ④ departureAlignMayRun(下一段的决定)
//        false ⇒ 跳过离站对齐，把决定权留给下一轮的 ①
//        true  ⇒ 照旧执行原有离站对齐
//
// 注意 ④ 用的是**下一段**的判定，与本段无关；这正是"不得提前用阿克曼
// 检查下一目标"的实现方式。

/// 本段是否由近距离执行链接管（= 原导航流程不得介入）
inline bool routeNearLeg(const NearBranchDecision & d)
{
  return d.takes_over();
}

/// 本段结束后，是否允许执行旧的离站对齐（针对下一段）
/// next_leg 必须是【下一段】的 decideNearBranch() 结果。
/// 返回 false ⇒ 必须让位给下一轮的近距离入口，禁止用阿克曼检查下一目标。
inline bool departureAlignMayRun(const NearBranchDecision & next_leg)
{
  return !nearBranchTakesOver(next_leg.branch);
}

// ============================================================
// 执行结果分类（复用协调器 ExecuteLeg 的返回码）
// ============================================================
// 与 manda_motion_interfaces/action/ExecuteLeg.action 的常量一一对应。
// 这里刻意用裸 uint8_t + 注释，避免纯逻辑层依赖生成的头文件。
enum class NearLegOutcome
{
  /// 距离/朝向不满足近距离条件 ⇒ 交给原导航流程（不是失败）
  NOT_APPLICABLE,
  /// 满足条件但空间/能力不满足 ⇒ 明确拒绝，由任务层决定回退
  REJECTED,
  /// 位置 + 最终朝向 + 停稳全部通过验收
  SUCCESS,
  /// 执行失败（可回退原流程）
  FAILED,
  /// 取消 / 急停 / 人工接管 —— **不得**触发重新导航
  CANCELED,
};

inline const char * nearLegOutcomeName(NearLegOutcome o)
{
  switch (o) {
    case NearLegOutcome::NOT_APPLICABLE: return "不适用";
    case NearLegOutcome::REJECTED: return "未执行而拒绝";
    case NearLegOutcome::SUCCESS: return "成功";
    case NearLegOutcome::FAILED: return "执行失败";
    case NearLegOutcome::CANCELED: return "取消/急停/接管";
  }
  return "?";
}

/// 是否允许回退到原导航流程。
/// CANCELED 绝不能回退：取消/急停/人工接管期间再发导航目标，
/// 会与操作者意图冲突，也可能在夹取/投喂动作中途突然动车。
/// SUCCESS 当然不再回退。
inline bool mayFallBackToOriginal(NearLegOutcome o)
{
  return o == NearLegOutcome::NOT_APPLICABLE ||
         o == NearLegOutcome::REJECTED;
}

/// 是否为需要立刻终止整条任务的结果
inline bool outcomeIsTerminal(NearLegOutcome o)
{
  return o == NearLegOutcome::CANCELED || o == NearLegOutcome::FAILED;
}

/// ExecuteLeg.result_code → NearLegOutcome
///   0  SUCCESS                 : 成功
///   7  ERR_CANCELED            : 取消
///   8  ERR_ESTOP               : 急停/人工接管
///   其余（1..6、9、10）        : 执行失败
inline NearLegOutcome classifyExecuteLegCode(uint8_t code)
{
  switch (code) {
    case 0: return NearLegOutcome::SUCCESS;
    case 7: return NearLegOutcome::CANCELED;
    case 8: return NearLegOutcome::CANCELED;
    default: return NearLegOutcome::FAILED;
  }
}

}  // namespace waypoint_nav

#endif  // WAYPOINT_ACTION_PUBLISHER__NEAR_BRANCH_HPP_
