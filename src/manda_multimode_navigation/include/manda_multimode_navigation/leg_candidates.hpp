// ============================================================
// leg_candidates.hpp — 点间多模式动作候选的生成与评分（纯函数，可离线单测）
// ------------------------------------------------------------
// 设计要点（对应实施方案第 11 节）：
//   · 保留 JSON 中的 x/y/yaw，yaw 是【任务最终朝向】；
//   · 至少比较：Ack 直达 / 保持朝向平移后转 / 先转再平移 /
//     中途 yaw 的 旋转-平移-旋转 / 已可行的 旋转-Ack-旋转；
//   · 先淘汰硬约束不满足者，再用【统一标量评分】确定性排序
//     （旧实现用"两路径差 0.5m 内比转角、否则比长度"的两两比较，
//       不满足严格弱序，std::sort 行为未定义）；
//   · 不写死任何特定航点对，不因"距离近"或"地图 Y 变化"强制某模式。
// ============================================================
#ifndef MANDA_MULTIMODE_NAVIGATION__LEG_CANDIDATES_HPP_
#define MANDA_MULTIMODE_NAVIGATION__LEG_CANDIDATES_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "manda_motion_interfaces/crab_capability.hpp"

namespace manda_multimode
{

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

inline double normalizeAngle(double a)
{
  if (!std::isfinite(a)) {
    return 0.0;
  }
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a < 0.0) {
    a += 2.0 * M_PI;
  }
  return a - M_PI;
}

inline double angleDiff(double a, double b) {return normalizeAngle(a - b);}
inline double angleDiffDeg(double a, double b)
{
  return angleDiff(a, b) * 180.0 / M_PI;
}

enum class ActionKind
{
  ROTATE,      ///< 原地旋转到绝对 yaw（0x04）
  TRANSLATE,   ///< 保持 yaw 平移到目标位置（0x02）
  ACKERMANN,   ///< 阿克曼导航到目标位置（0x01，Nav2 NavigateToPose）
};

inline const char * actionKindName(ActionKind k)
{
  switch (k) {
    case ActionKind::ROTATE: return "ROTATE";
    case ActionKind::TRANSLATE: return "CRAB";
    case ActionKind::ACKERMANN: return "ACK";
  }
  return "?";
}

struct Action
{
  ActionKind kind{ActionKind::ROTATE};
  /// ROTATE: 目标绝对 yaw；TRANSLATE/ACKERMANN: 目标位置 + 到位朝向
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  /// 预期耗时（秒），由评估器填写
  double est_time{0.0};
};

struct Candidate
{
  int id{0};
  std::string name;              // "A" / "B" / ...
  std::vector<Action> actions;
  bool feasible{false};
  std::string reject_reason;     // 不可行原因（dry-run 必须逐条打印）
  double est_time{0.0};
  double min_margin{0.0};        // 最小安全余量（m，越大越好）
  double curvature_margin{0.0};  // Ackermann 曲率余量 R/R_min-1（越大越好）
  int switch_count{0};           // 模式切换次数
  double score{0.0};             // 越小越好
  /// 到位时相对 task_yaw 的偏差（度）。横移保持朝向的候选会 >0，
  /// 必须写进日志，不能当“已满足任务朝向”。
  double yaw_deviation_deg{0.0};  /// 按完整动作序列递推出的末位姿（协调器校验时填入）
  Pose2D end_pose{};
  /// 本方案是否用到 0x02 横移（决定执行前要不要核对底盘能力）
  bool uses_crab{false};
  /// ★ 蟹行阶段的“参考朝向”（弧度）—— 近点策略的通用判据 ★
  ///   含义：进入蟹行阶段时车身保持的那个朝向，所有 TRANSLATE 段共用。
  ///   它是**由动作序列推导出来的**，不写死 start.yaw，也不写死 task_yaw：
  ///     · 直接横移       B  = [crab@start.yaw]              ⇒ = start.yaw
  ///     · 先转后蟹       C  = [rot=task_yaw][crab@task_yaw] ⇒ = task_yaw
  ///     · 多段同向横移   G2 = [crab@start.yaw][crab@start.yaw] ⇒ = start.yaw
  ///     · 中途转向       D* = [rot=mid][crab@mid][rot=task] ⇒ = mid
  ///   只有 single_crab_heading=true 时该值有意义。
  double crab_heading{0.0};
  /// 所有 TRANSLATE 段是否共用同一个 yaw。
  /// false 表示“横移→旋转→横移”这类多参考朝向方案（Z*），
  /// 不属于近点“单一蟹行方向”范畴，两支策略都不会优先它。
  bool single_crab_heading{false};
  /// “移动时保持车身朝向”类方案：单一蟹行朝向，且正好等于**出发**朝向。
  /// 这是 crab_heading 的一个特例，仅为日志/旧测试保留。
  bool keeps_yaw_while_moving{false};
  /// “先转到任务朝向、再保持该朝向平移”类方案（近点第二类）。
  /// 同为 crab_heading 的特例：单一蟹行朝向且等于 task_yaw。
  /// 与 keeps_yaw_while_moving 的区别只在“用的是出发朝向还是任务朝向”，
  /// 二者在 start.yaw≈task_yaw 时会同时为真。
  bool keeps_task_yaw_while_moving{false};
  /// 选择策略优先级（0 = 最高）。由 applyCrabPreference() 设置，
  /// 排序时先看它再看 score。
  int policy_rank{0};
  std::string sequence_text;
};

// ------------------------------------------------------------
// 蟹形方向锥（0x02：四轮同向，VCU 按 Vx/Vy 解算轮角）
// ------------------------------------------------------------
// ★ 2026-10-27 新增：此前完全没有建模，是个危险缺口 ★
//   桥里 `shapeCrabCommand()` 在 `allow_reverse_vx=false` 时会把 Vx<0
//   **静默改成 0**（只置 blocked_reverse 标志）。也就是说：
//     · 协调器认为"横移可行"，候选表显示 B 可行；
//     · 真发下去 Vx 被清成 0，车只按 Vy 侧向漂，永远到不了目标；
//     · 闭环保不住，可能一直漂到撞东西。
//   所以必须在**生成/校验阶段**就把方向锥算进来。
//
// 物理约束（由 `max_steer_angle` 与 `crab_allow_reverse_vx` 决定）：
//   运动方向 φ = atan2(Vy, Vx)（车体系）
//   前进：轮角 α = φ          ⇒ |φ| <= max_dir_deg
//   后退：轮角 α = φ ± 180    ⇒ |φ| >= 180 - max_dir_deg
//   注意 φ 与车头夹角超过 max_dir_deg 时，需要 VCU 把轮子摆到超过
//   该角度 —— 这是**未标定**的能力，只能用参数表达，不能假设。
struct CrabCone
{
  /// 是否允许 Vx<0（必须与底盘桥 `crab_allow_reverse_vx` 保持一致）
  bool allow_reverse{false};
  /// 协议声明的轮角上限（V1.24: 0x02 为 ±90°）
  double protocol_dir_deg{manda_motion::kCrabProtocolDirDeg};
  /// 实车实测确认过的上限（0 = 未标定）
  double verified_dir_deg{0.0};
  /// 未标定时是否仍按协议值放行（对应桥的 crab_allow_unverified_start）
  bool allow_unverified{false};
  /// 方向吸附容差（度）。与桥的 crab_dir_snap_tol_deg 同义：
  /// 越界量 <= 本值时把方向旋到能力边界（仍在锥内）而不是判定不可行。
  double snap_tol_deg{1.5};

  static double normDeg(double d) {return manda_motion::normDeg180(d);}

  /// 三处必须一致使用的有效上限；0 表示不放开横移
  double effectiveDirDeg() const
  {
    manda_motion::CrabCapability cap;
    cap.protocol_deg = protocol_dir_deg;
    cap.verified_deg = verified_dir_deg;
    cap.allow_unverified = allow_unverified;
    return manda_motion::effectiveCrabDirDeg(cap);
  }

  /// 车体方向 phi（弧度）是否可达
  bool contains(double phi) const
  {
    return manda_motion::crabDirAllowed(
      phi * 180.0 / M_PI, effectiveDirDeg(), allow_reverse);
  }

  /// 车体方向 phi 是否可执行：在锥内，或越界量 <= snap_tol_deg。
  /// snapped_deg 返回实际执行的方向（度，车体系）；未吸附时等于 phi。
  bool containsOrSnap(double phi, double * snapped_deg = nullptr) const
  {
    double vx = std::cos(phi);
    double vy = std::sin(phi);
    const bool snapped = manda_motion::crabSnapDirToCone(
      vx, vy, effectiveDirDeg(), allow_reverse, snap_tol_deg);
    if (snapped_deg) {
      *snapped_deg = std::atan2(vy, vx) * 180.0 / M_PI;
    }
    return snapped || contains(phi);
  }

  /// 该方向需要的轮角（度，等效到 ±90，带符号）
  double wheelAngleDeg(double phi) const
  {
    return manda_motion::crabWheelAngleDeg(phi * 180.0 / M_PI);
  }

  /// 是否真的需要倒着走（Vx<0）
  bool needsReverse(double phi) const
  {
    return manda_motion::crabNeedsReverse(phi * 180.0 / M_PI);
  }

  /// 枚举可达方向（度），在能力上限内缩 build_margin_deg
  std::vector<double> dirs(double step_deg, double build_margin_deg) const
  {
    std::vector<double> out;
    const double eff = effectiveDirDeg();
    if (eff <= 0.0) {
      return out;
    }
    const double lim = std::max(1.0, eff - build_margin_deg);
    const double step = std::max(1.0, step_deg);
    for (double d = -lim; d <= lim + 1e-9; d += step) {
      out.push_back(d);
    }
    if (allow_reverse) {
      for (double d = 180.0 - lim; d <= 180.0 + 1e-9; d += step) {
        out.push_back(d);
      }
      for (double d = -180.0; d <= -180.0 + lim + 1e-9; d += step) {
        out.push_back(d);
      }
    }
    return out;
  }

  /// 人类可读描述（写进候选淘汰原因）
  std::string describe() const
  {
    const double eff = effectiveDirDeg();
    char buf[256];
    if (eff <= 0.0) {
      std::snprintf(buf, sizeof(buf),
        "蟹形未开放（协议 %.0f°，未实车标定且 crab_allow_unverified_start=false）",
        protocol_dir_deg);
      return std::string(buf);
    }
    const char * src = (verified_dir_deg > 0.0) ? "实测" : "协议";
    if (allow_reverse) {
      std::snprintf(buf, sizeof(buf),
        "%s轮角 %.0f°：前进 |φ|<=%.0f° 或后退 |φ|>=%.0f°（Vx 可负）",
        src, eff, eff, 180.0 - eff);
    } else {
      std::snprintf(buf, sizeof(buf),
        "%s轮角 %.0f°：只允许前进 |φ|<=%.0f°（crab_allow_reverse_vx=false ⇒ Vx>=0）",
        src, eff, eff);
    }
    return std::string(buf);
  }
};

// ------------------------------------------------------------
// 方案所需的“最大轮角”（度，取各横移段 |轮角| 的最大值）
// ------------------------------------------------------------
// 用途：执行前核对“已验证能力是否覆盖本方案实际需要的轮角”。
// 注意它和 effectiveDirDeg 不是一回事：
//   · effectiveDirDeg 是**能力上限**（方向锥半角）；
//   · 本函数是**本方案实际用到多少**。
// 例如 WP3→WP4 的 C 段：方向锥 90°，但实际只需 80.55°，
// 所以若实测只标定到 85°，C 仍可执行；若只标到 75° 就必须拒绝。
// 不含横移动作（如纯阿克曼）时返回 0。

/// 由 (车体前向 bx, 左向 by) 直接算所需轮角（度，取 |值|）
inline double requiredWheelAngleFromBody(double bx, double by)
{
  const double phi_deg = std::atan2(by, bx) * 180.0 / M_PI;
  return std::abs(manda_motion::crabWheelAngleDeg(phi_deg));
}

/// 一段蟹形横移（方向为车体系角度，长度单位 m）
struct CrabLeg
{
  double dir_deg{0.0};
  double length{0.0};
};

// ------------------------------------------------------------
// 蟹形折线求解：把"车体系位移"拆成不超过 max_legs 段，
// 每段方向都落在方向锥内。车身朝向全程不变。
// ------------------------------------------------------------
// 为什么需要：单段只能覆盖 |φ|<=max_dir_deg 的一个锥；实测 WP3→WP4
// 需要 φ=-111.7°（轮角 68.3° > 45°），单段无解。而**两段**在给定
// "允许后退"时总能覆盖整平面（前锥与前锥的反向锥互补）。
// 返回 false 表示两段也做不到（通常就是没开 allow_reverse）。
inline bool solveCrabPolyline(double bx, double by, const CrabCone & cone,
  double build_margin_deg, std::vector<CrabLeg> & out)
{
  out.clear();
  const double L = std::hypot(bx, by);
  if (L < 1e-6) {
    return true;    // 无需移动
  }
  const double phi = std::atan2(by, bx);
  if (cone.contains(phi)) {
    out.push_back({phi * 180.0 / M_PI, L});
    return true;
  }
  if (!cone.allow_reverse) {
    // 只允许前进时，任意组合的 Vx 都 >= 0，永远做不出 bx<0。
    return false;
  }
  // 两段：枚举可行方向对，取总长最短
  const auto dirs = cone.dirs(2.0, std::max(0.0, build_margin_deg));
  double best_total = std::numeric_limits<double>::infinity();
  double bd1 = 0.0, bd2 = 0.0, bl1 = 0.0, bl2 = 0.0;
  for (double d1 : dirs) {
    const double c1 = std::cos(d1 * M_PI / 180.0);
    const double s1 = std::sin(d1 * M_PI / 180.0);
    for (double d2 : dirs) {
      const double c2 = std::cos(d2 * M_PI / 180.0);
      const double s2 = std::sin(d2 * M_PI / 180.0);
      const double det = c1 * s2 - s1 * c2;
      if (std::abs(det) < 1e-6) {
        continue;   // 平行：无法解
      }
      const double l1 = (bx * s2 - by * c2) / det;
      const double l2 = (c1 * by - s1 * bx) / det;
      if (l1 < 0.01 || l2 < 0.01) {
        continue;   // 需要负长度 ⇒ 该组合不可用
      }
      const double tot = l1 + l2;
      if (tot < best_total) {
        best_total = tot;
        bd1 = d1; bd2 = d2; bl1 = l1; bl2 = l2;
      }
    }
  }
  if (!std::isfinite(best_total)) {
    return false;
  }
  // 先走"更接近目标方向"的那一段，减少中途侧偏
  if (std::abs(CrabCone::normDeg(bd1 - phi * 180.0 / M_PI)) <=
    std::abs(CrabCone::normDeg(bd2 - phi * 180.0 / M_PI)))
  {
    out.push_back({bd1, bl1});
    out.push_back({bd2, bl2});
  } else {
    out.push_back({bd2, bl2});
    out.push_back({bd1, bl1});
  }
  return true;
}

struct PlannerConfig
{
  // ---- 目标容差 ----
  double pos_tol{0.03};          // 位置验收目标 (m)，与航点最终验收统一
  double yaw_tol_deg{3.0};       // 最终朝向验收（3°）
  double yaw_skip_deg{3.0};      // 小于此角度不再做多余旋转
  // ---- 速度（仅用于估时） ----
  double ack_speed{0.15};
  double crab_speed{0.05};
  double rotate_speed{0.20};     // rad/s (0x04)
  // ---- 模式切换固定开销 ----
  double switch_time{1.0};       // 一次 0x401 完整切换（停车确认+静默+确认）
  double switch_penalty{2.0};    // 每次切换的评分折算系数
  // ---- 安全 ----
  bool allow_crab{true};
  double min_margin{0.02};       // 低于此余量视为空间不足（m）
  // ---- 候选中间 yaw ----
  double mid_yaw_step_deg{45.0};
  // ---- 蟹形方向锥 ----
  CrabCone crab{};
  /// 构造折线时在门限内缩的角度（给标定误差留余量）
  double crab_build_margin_deg{5.0};
  /// 到位后不再转向 task_yaw 的代价（秒）。设大 ⇒ 只有"转不过去"
  /// 时才会选它；设 0 ⇒ 完全按时间择优。
  double yaw_deviation_penalty{6.0};
  // ---- 受限近距离分支（2026-10-28 新增）----
  // true 时只生成两个限定分支，不生成阿克曼 / 多段横移 / 中途朝向 / 旋转区：
  //   |Δyaw| <= yaw_skip_deg ⇒ B：保持出发朝向直接平移到目标
  //   |Δyaw| >  yaw_skip_deg ⇒ C：先转到 task_yaw，再保持该朝向平移
  // 位置已到、只需转向时仍生成 R。
  // 由航点节点的「近距离分流」显式打开；默认 false = 保持改造前全部候选。
  bool near_branch_only{false};
};

// ------------------------------------------------------------
// 动作序列 → 可读文本（日志/反馈用）
// ------------------------------------------------------------
inline std::string sequenceText(const std::vector<Action> & acts)
{
  std::string s;
  char buf[128];
  for (const auto & a : acts) {
    switch (a.kind) {
      case ActionKind::ROTATE:
        std::snprintf(buf, sizeof(buf), "[rot=%+.1f°]", a.yaw * 180.0 / M_PI);
        break;
      case ActionKind::TRANSLATE:
        std::snprintf(buf, sizeof(buf), "[crab=%.2f,%.2f@%.0f°]",
          a.x, a.y, a.yaw * 180.0 / M_PI);
        break;
      case ActionKind::ACKERMANN:
        std::snprintf(buf, sizeof(buf), "[ack=%.2f,%.2f@%.0f°]",
          a.x, a.y, a.yaw * 180.0 / M_PI);
        break;
    }
    s += buf;
  }
  return s;
}

/// 沿动作序列递推位姿（只关心位置与朝向，用于评估与日志）
inline Pose2D advance(const Pose2D & p, const Action & a)
{
  Pose2D q = p;
  switch (a.kind) {
    case ActionKind::ROTATE:
      q.yaw = a.yaw;
      break;
    case ActionKind::TRANSLATE:
    case ActionKind::ACKERMANN:
      q.x = a.x;
      q.y = a.y;
      q.yaw = a.yaw;
      break;
  }
  return q;
}

/// 沿动作序列递推，算出本方案所有横移段所需轮角的最大值（度）。
/// 与 requiredWheelAngleFromBody 配合使用；不含横移时返回 0。
inline double requiredWheelAngleDeg(const Candidate & c, const Pose2D & start)
{
  double worst = 0.0;
  Pose2D p = start;
  for (const auto & a : c.actions) {
    if (a.kind == ActionKind::TRANSLATE) {
      const double dx = a.x - p.x;
      const double dy = a.y - p.y;
      if (std::hypot(dx, dy) > 1e-6) {
        const double cc = std::cos(p.yaw);
        const double ss = std::sin(p.yaw);
        const double bx = dx * cc + dy * ss;      // 车体前向
        const double by = -dx * ss + dy * cc;     // 车体左向
        worst = std::max(worst, requiredWheelAngleFromBody(bx, by));
      }
    }
    p = advance(p, a);
  }
  return worst;
}

/// 动作的"参考耗时"（不含模式切换开销）
inline double referenceTime(const Action & a, const Pose2D & from, const PlannerConfig & cfg)
{
  switch (a.kind) {
    case ActionKind::ROTATE: {
        const double d = std::abs(angleDiff(a.yaw, from.yaw));
        return d / std::max(0.01, cfg.rotate_speed);
      }
    case ActionKind::TRANSLATE: {
        const double d = std::hypot(a.x - from.x, a.y - from.y);
        return d / std::max(0.005, cfg.crab_speed);
      }
    case ActionKind::ACKERMANN: {
        // 用直线距离做下界估时；真实路径长度由评估器覆盖
        const double d = std::hypot(a.x - from.x, a.y - from.y);
        return d / std::max(0.01, cfg.ack_speed);
      }
  }
  return 0.0;
}

/// 每种模式进入/退出都需要一次模式切换；顺序扫描统计切换次数。
inline int countModeSwitches(const std::vector<Action> & acts, uint8_t start_mode)
{
  int n = 0;
  uint8_t cur = start_mode;
  for (const auto & a : acts) {
    uint8_t want = 1;
    if (a.kind == ActionKind::ROTATE) {
      want = 4;
    } else if (a.kind == ActionKind::TRANSLATE) {
      want = 2;
    }
    if (want != cur) {
      ++n;
      cur = want;
    }
  }
  if (cur != 1) {
    ++n;   // 收尾必须回到 0x01 阿克曼
  }
  return n;
}

// ------------------------------------------------------------
// 候选生成
// ------------------------------------------------------------
/// 生成候选。注意：这里【只生成】，不判断可行性。
/// 可行性由调用方逐动作校验（代价图扫掠 / 规划器 / 模式是否可用）。
inline std::vector<Candidate> generateCandidates(
  const Pose2D & start, const Pose2D & goal, double task_yaw,
  const PlannerConfig & cfg)
{
  std::vector<Candidate> out;
  int next_id = 0;
  const double dist = std::hypot(goal.x - start.x, goal.y - start.y);
  const double yaw_need_deg = std::abs(angleDiffDeg(task_yaw, start.yaw));
  const bool pos_done = dist <= cfg.pos_tol;
  const bool yaw_done = std::abs(angleDiffDeg(task_yaw, start.yaw)) <= cfg.yaw_skip_deg;

  // 位置与朝向都已达标：只做必要的收尾（必要时仅旋转）
  if (pos_done && yaw_done) {
    Candidate c;
    c.id = next_id++;
    c.name = "NONE";
    c.actions.clear();
    c.feasible = true;
    c.sequence_text = "(已在容差内)";
    c.est_time = 0.0;
    out.push_back(c);
    return out;
  }

  auto add = [&](const std::string & name, std::vector<Action> acts) {
      Candidate c;
      c.id = next_id++;
      c.name = name;
      c.actions = std::move(acts);
      c.sequence_text = sequenceText(c.actions);
      c.switch_count = countModeSwitches(c.actions, 1);
      // 只要含横移动作，执行前就必须核对底盘 0x02 能力（复核第 2 条）
      for (const auto & a : c.actions) {
        if (a.kind == ActionKind::TRANSLATE) {
          c.uses_crab = true;
          break;
        }
      }
      // ★ 蟹行阶段参考朝向（通用判据）★
      //   从动作序列推导，不写死 start.yaw / task_yaw。
      //   只有“所有 TRANSLATE 共用同一个 yaw”才算单一参考朝向；
      //   横移→旋转→横移（Z*）会得到 false，两支近点策略都不会优先它。
      {
        bool any = false;
        bool all_same = true;
        double h = 0.0;
        for (const auto & a : c.actions) {
          if (a.kind != ActionKind::TRANSLATE) {
            continue;
          }
          if (!any) {
            h = a.yaw;
            any = true;
          } else if (std::abs(angleDiff(a.yaw, h)) > 1e-6) {
            all_same = false;
          }
        }
        c.single_crab_heading = any && all_same;
        c.crab_heading = h;
        // 两个特例标记由 crab_heading 派生，保持旧语义
        c.keeps_yaw_while_moving =
          c.single_crab_heading && std::abs(angleDiff(h, start.yaw)) <= 1e-6;
        c.keeps_task_yaw_while_moving =
          c.single_crab_heading && std::abs(angleDiff(h, task_yaw)) <= 1e-6;
      }
      double t = 0.0;
      Pose2D p = start;
      for (auto & a : c.actions) {
        a.est_time = referenceTime(a, p, cfg);
        t += a.est_time;
        p = advance(p, a);
      }
      c.est_time = t + static_cast<double>(c.switch_count) * cfg.switch_time;
      c.yaw_deviation_deg = std::abs(angleDiffDeg(p.yaw, task_yaw));
      out.push_back(std::move(c));
    };

  const bool need_rotate_final =
    std::abs(angleDiffDeg(task_yaw, start.yaw)) > cfg.yaw_skip_deg;

  // ---- R. 位置已到，只需旋转到任务朝向 ----
  if (pos_done && !yaw_done) {
    std::vector<Action> acts;
    Action r;
    r.kind = ActionKind::ROTATE;
    r.yaw = task_yaw;
    acts.push_back(r);
    add("R", acts);
  }

  // ============================================================
  // 受限近距离分支（2026-10-28）
  // ------------------------------------------------------------
  // 只生成下面两类，由 |Δyaw| 与 yaw_skip_deg 决定，不绑定任何航点：
  //   |Δyaw| <= yaw_skip_deg ⇒ B（保持参考朝向平移，到位即满足任务朝向）
  //   |Δyaw| >  yaw_skip_deg ⇒ C（先原地转到 task_yaw → 停稳 → 保持新朝向平移）
  // 不发阿克曼、不作多段横移、不作旋转区搜索、不调换"转与移"的先后。
  // 目的：近距离段是否可行只取决于「旋转扫掠 + 平移扫掠 + 底盘能力」，
  //       与阿克曼规划器是否可用完全解耦。
  //
  // ★ 为什么不提供“先移后转”★
  //   任务层规则明确：距离≤1m 且 |Δyaw|>3° 时**先转到目标朝向，停稳后
  //   保持新朝向横移/斜移**。2026-10-28 曾在 position_3→4 上试过反向顺序
  //   （先横移 0.736 m 再把车头转 179.7°），结果卡在最后一段原地掉头，
  //   等于把“一次换向”拆成“中途换位 + 终点换向”，既违背规则，
  //   也让失败点从起点悬浮到目标点，反而更难处理。已删除。
  // ============================================================
  if (cfg.near_branch_only) {
    if (!pos_done) {
      if (!need_rotate_final) {
        Action t;
        t.kind = ActionKind::TRANSLATE;
        t.x = goal.x;
        t.y = goal.y;
        t.yaw = start.yaw;
        add("B", {t});
      } else {
        Action r;
        r.kind = ActionKind::ROTATE;
        r.yaw = task_yaw;
        Action t;
        t.kind = ActionKind::TRANSLATE;
        t.x = goal.x;
        t.y = goal.y;
        t.yaw = task_yaw;
        add("C", {r, t});
      }
    }
    return out;
  }

  // ---- A. 阿克曼直达（终点朝向 = 任务朝向）----
  {
    Action a;
    a.kind = ActionKind::ACKERMANN;
    a.x = goal.x;
    a.y = goal.y;
    a.yaw = task_yaw;
    add("A", {a});
  }

  // ---- B. 保持当前 yaw 平移到位，再旋转到任务朝向 ----
  if (!pos_done) {
    std::vector<Action> acts;
    Action t;
    t.kind = ActionKind::TRANSLATE;
    t.x = goal.x;
    t.y = goal.y;
    t.yaw = start.yaw;
    acts.push_back(t);
    if (need_rotate_final) {
      Action r;
      r.kind = ActionKind::ROTATE;
      r.yaw = task_yaw;
      acts.push_back(r);
    }
    add("B", acts);
  }

  // ---- G. 蟹形折线：车身朝向不变，用 1~2 段横移把位置挪过去 ----
  // ★ 2026-10-27 新增 ★
  //   旧实现只有 B（单段横移）与 C/D*（先转再移）。实测 WP3→WP4：
  //     · 需要车体方向 -111.7°，单段要求轮角 68.3° > max_steer_angle(45°)
  //       ⇒ 单段无解；
  //     · 原地旋转需要 0.453 m 净空，实测两侧障碍在 0.36 m ⇒ 旋转无解；
  //     · 阿克曼：起点 84.7° → 目标 -92.2°，Δ=176.9° 需弧长 >= 1.54 m，
  //       而两点只相距 0.892 m ⇒ 几何上不可能。
  //   结果是"整个候选表全灭"。而两段横移（-140°×0.86 → -40°×0.43）
  //   在真实代价图上全程 free，且每段轮角 40° 在限内 ⇒ 本来可以走。
  //
  //   所以这里补上"车身朝向固定、靠多段横移组合位移"的候选：
  //     G*  = 各段横移 + 末端转到 task_yaw
  //     G*- = 各段横移（到位即止，朝向保持出发时朝向）
  //   G*- 专门服务"车身保持朝向移动"的设计；是否可接受向偏差由
  //   cfg.yaw_deviation_penalty 参与评分，且结果消息会写明偏差。
  if (!pos_done && cfg.allow_crab) {
    const double c = std::cos(start.yaw), s = std::sin(start.yaw);
    const double bx = (goal.x - start.x) * c + (goal.y - start.y) * s;
    const double by = -(goal.x - start.x) * s + (goal.y - start.y) * c;

    std::vector<CrabLeg> legs;
    if (solveCrabPolyline(bx, by, cfg.crab, cfg.crab_build_margin_deg, legs) &&
      !legs.empty())
    {
      // 由车体系段序列累加出世界坐标途经点
      std::vector<std::pair<double, double>> wps;
      double wx = start.x, wy = start.y;
      for (const auto & lg : legs) {
        const double a = start.yaw + lg.dir_deg * M_PI / 180.0;
        wx += lg.length * std::cos(a);
        wy += lg.length * std::sin(a);
        wps.push_back({wx, wy});
      }
      // 数值上末点应等于目标；误差过大说明求解有问题，不生成候选
      if (std::hypot(wx - goal.x, wy - goal.y) < 0.02) {
        auto build_acts = [&](bool add_final_rotate) {
            std::vector<Action> acts;
            double px = start.x, py = start.y;
            for (const auto & w : wps) {
              Action t;
              t.kind = ActionKind::TRANSLATE;
              t.x = w.first;
              t.y = w.second;
              t.yaw = start.yaw;     // ★ 车身朝向全程不变
              acts.push_back(t);
              px = w.first;
              py = w.second;
            }
            if (add_final_rotate && need_rotate_final) {
              Action r;
              r.kind = ActionKind::ROTATE;
              r.yaw = task_yaw;
              acts.push_back(r);
            }
            return acts;
          };

        const std::string tag = (legs.size() == 1) ? "G1" : "G2";
        // ★ 只生成"横移 + 末端转到 task_yaw"的版本 ★
        //   2026-10-27 复核第 3 条：
        //     "平移到第四点"不能算"第四点完成"。
        //   实测 WP3→WP4 保持原朝向平移后剩余朝向误差 176.9°，
        //   这种候选只能完成位置转移，不能完成投喂任务。
        //   旧代码额外生成一个 "G2-（到位即止、不转）"，会被选中后
        //   直接返回整段成功 —— 那是**假成功**，已删除。
        //   若目标点旋转不开，正确做法是"横移到可旋转的调整区 →
        //   转到位 → 再横移到目标"，由协调器的旋转区搜索生成（Z* 候选）。
        //
        // 单段时 G1 与 B（保持朝向平移→旋转）动作完全相同，只保留 B，
        // 避免候选表里出现两条一模一样的方案。
        if (legs.size() > 1) {
          add(tag, build_acts(true));
        }
      }
    }
  }

  // ---- C. 先在原地转到任务朝向，再保持该朝向平移到目标 ----
  if (!pos_done && need_rotate_final) {    std::vector<Action> acts;
    Action r;
    r.kind = ActionKind::ROTATE;
    r.yaw = task_yaw;
    acts.push_back(r);
    Action t;
    t.kind = ActionKind::TRANSLATE;
    t.x = goal.x;
    t.y = goal.y;
    t.yaw = task_yaw;
    acts.push_back(t);
    add("C", acts);
  }

  // ---- D. 中途朝向：旋转 → 平移 → 旋转到任务朝向 ----
  if (!pos_done) {
    std::vector<double> mids;
    const double line_yaw = std::atan2(goal.y - start.y, goal.x - start.x);
    mids.push_back(line_yaw);
    // 两点连线的侧向朝向（纯横移方向）
    mids.push_back(normalizeAngle(line_yaw + M_PI / 2.0));
    mids.push_back(normalizeAngle(line_yaw - M_PI / 2.0));
    // 以 step 为间隔的离散候选（只是近似搜索，不宣称全局最优）
    const double step = std::max(5.0, cfg.mid_yaw_step_deg) * M_PI / 180.0;
    for (int k = 1; k * step < M_PI; ++k) {
      mids.push_back(normalizeAngle(start.yaw + k * step));
      mids.push_back(normalizeAngle(start.yaw - k * step));
      if (mids.size() > 24) {
        break;
      }
    }
    int sub = 0;
    for (double mid : mids) {
      std::vector<Action> acts;
      if (std::abs(angleDiffDeg(mid, start.yaw)) > cfg.yaw_skip_deg) {
        Action r;
        r.kind = ActionKind::ROTATE;
        r.yaw = mid;
        acts.push_back(r);
      }
      Action t;
      t.kind = ActionKind::TRANSLATE;
      t.x = goal.x;
      t.y = goal.y;
      t.yaw = mid;
      acts.push_back(t);
      if (std::abs(angleDiffDeg(task_yaw, mid)) > cfg.yaw_skip_deg) {
        Action r;
        r.kind = ActionKind::ROTATE;
        r.yaw = task_yaw;
        acts.push_back(r);
      }
      add("D" + std::to_string(++sub), acts);
    }
  }

  // ---- E. 先旋转到候选出发朝向，再阿克曼到点，最后转到任务朝向 ----
  {
    const double line_yaw = std::atan2(goal.y - start.y, goal.x - start.x);
    std::vector<double> deps;
    deps.push_back(line_yaw);
    deps.push_back(normalizeAngle(line_yaw + M_PI / 4.0));
    deps.push_back(normalizeAngle(line_yaw - M_PI / 4.0));
    int sub = 0;
    for (double dep : deps) {
      std::vector<Action> acts;
      if (std::abs(angleDiffDeg(dep, start.yaw)) > cfg.yaw_skip_deg) {
        Action r;
        r.kind = ActionKind::ROTATE;
        r.yaw = dep;
        acts.push_back(r);
      }
      Action a;
      a.kind = ActionKind::ACKERMANN;
      a.x = goal.x;
      a.y = goal.y;
      a.yaw = task_yaw;
      acts.push_back(a);
      add("E" + std::to_string(++sub), acts);
    }
  }

  return out;
}

// ------------------------------------------------------------
// 评分（严格弱序：score 相同时用 id 决定先后）
// ------------------------------------------------------------
/// score 越小越好。
///   score = 预计时间
///         + switch_penalty * 切换次数
///         + 安全余量惩罚 / 曲率余量惩罚
inline double scoreCandidate(const Candidate & c, const PlannerConfig & cfg)
{
  double s = c.est_time + cfg.switch_penalty * static_cast<double>(c.switch_count);
  // 到位朝向偏差：保朝向的横移候选会带上这个代价，
  // 只有“转不过去”时它才会胜出（而不是无代价地放弃任务朝向）
  if (c.yaw_deviation_deg > cfg.yaw_tol_deg) {
    s += cfg.yaw_deviation_penalty;
  }
  // 安全余量：低于 min_margin 直接判不可行（由调用方处理），
  // 高于时按"余量越小惩罚越大"，上限 3s，避免完全压过时间项
  const double m = std::max(0.0, c.min_margin - cfg.min_margin);
  s += 1.5 * std::exp(-m / 0.10);
  // 曲率余量：Ackermann 候选越贴近极限越不可靠
  if (c.curvature_margin > 0.0) {
    s += 2.0 * std::exp(-c.curvature_margin / 0.5);
  }
  return s;
}

inline void scoreAll(std::vector<Candidate> & cands, const PlannerConfig & cfg)
{
  for (auto & c : cands) {
    c.score = c.feasible ? scoreCandidate(c, cfg) : std::numeric_limits<double>::infinity();
  }
  // 确定性排序：先可行，再按策略优先级，再按 score，最后按 id
  std::sort(cands.begin(), cands.end(), [](const Candidate & a, const Candidate & b) {
      if (a.feasible != b.feasible) {
        return a.feasible;
      }
      if (!a.feasible) {
        return a.id < b.id;
      }
      if (a.policy_rank != b.policy_rank) {
        return a.policy_rank < b.policy_rank;
      }
      if (std::abs(a.score - b.score) > 1e-9) {
        return a.score < b.score;
      }
      return a.id < b.id;
    });
}

// ------------------------------------------------------------
// 选择策略：近距离转移优先蟹行（两类分支）
// ------------------------------------------------------------
// ★ 2026-10-27 复核第 1 条 ★
//   原文："上一轮……目前是'生成多种候选，再按分数选'，还不能保证近点之间
//        会按你的目标行动。……不要只给蟹行稍微降低评分，否则评分结果仍可能
//        选阿克曼。应明确执行'满足条件的近距离转移优先蟹行'的策略。"
//
// 这条批评成立。评分只是"同优先级里比较贵不贵"，它不会表达
// "近距离就该用横移"这个**策略意图**：只要阿克曼的 est_time 略小，
// 横移候选就永远赢不了。
//
// ★ 2026-10-27 复核第 5 条（本条）：只增加"1 m 内近点蟹行优先"的两类分支 ★
//   原文："条件优先执行
//          ① 两点距离 <=1.0 m，任务朝向基本相同 ⇒ 直接横移/斜移到目标，
//             移动期间保持车身朝向；
//          ② 两点距离 <=1.0 m，任务朝向不同，起点旋转空间和平移空间都足够
//             ⇒ 先原地转到目标任务朝向，停稳后保持新朝向横移/斜移到目标；
//          距离 >1.0 m，或上述旋转/平移条件不满足，或蟹行能力不可用
//             ⇒ 沿用现有运动策略。
//          '朝向基本相同'按已有角度容差判断；需要旋转多少角度，根据当前朝向
//          与目标朝向计算，不固定转 180°，不绑定某两个航点。
//          满足近点分支条件时，直接优先采用对应蟹行方案，不用先尝试阿克曼，
//          等失败后再切换。原有碰撞检查、停稳确认和最终位置/朝向验收继续保留。"
//
// 于是策略分两支，用 |Δyaw| 与 yaw_same_deg 分界（yaw_same_deg 传
// cfg.yaw_skip_deg，即"小于此角度不再值得单独旋转"的既有容差）：
//
//   支1 keep_start（|Δyaw| <= yaw_same_deg）
//     要求 c.keeps_yaw_while_moving && c.uses_crab
//     ⇒ 平移期间车头保持**出发**朝向，到位即满足任务朝向（无需再转）。
//     典型：B（单段横移）/ G2（多段横移，方向锥不足时）
//
//   支2 rotate_first（|Δyaw| > yaw_same_deg）
//     要求 c.keeps_task_yaw_while_moving && c.uses_crab
//     ⇒ 先原地转到 task_yaw（转多少由 angleDiff 决定），停稳后保持该朝向平移。
//     典型：C = [rot=task_yaw][crab@task_yaw]
//
//   ⚠ 为什么必须分成两支：旧实现只认 keeps_yaw_while_moving，
//     而它的判据是"所有 TRANSLATE 的 yaw == start.yaw"，**绑死在出发朝向**上。
//     于是 C（先转到 task_yaw 再平移）永远拿不到 policy_rank=0，
//     近点策略对它结构性失明——即使它能过方向锥、也比阿克曼更符合设计意图。
//     实测 WP3→WP4：C 的轮角 +80.55°（在 ±90° 锥内、不需要倒车），
//     而先蟹行后旋转的 B 需要 -99.21°（超锥 9.21°、必须 Vx<0）⇒ 只有 C 可用，
//     但旧策略看不见它。
//
// 触发前置条件（四条同时满足，缺一不可）：
//   ① 距离 <= max_dist（默认 1.0 m）
//   ② 蟹形能力本次可用（allow_crab 且有效轮角 > 0）
//   ③ 对应分支至少有一个**可行**候选（扫掠通过、方向在锥内）
//   ④ 本段确实需要产生位移（dist > 0，纯旋转由 R 候选负责）
// 命中后这些候选 policy_rank=0、其余=1 ⇒ 排序上必然胜出，不是"稍微便宜"。
// 未命中：全部 rank=0，退回纯评分（与旧行为完全一致）。
struct CrabPreferenceResult
{
  bool triggered{false};
  int preferred_count{0};
  double dist{0.0};
  double threshold{0.0};
  /// 命中哪一支："keep_start" / "rotate_first" / ""（未命中）
  const char * branch{""};
  std::string reason;
};

/// 策略主实现。
///   yaw_diff_deg  = |angleDiffDeg(task_yaw, start.yaw)|，决定走哪一支
///   yaw_same_deg  = “朝向基本相同”的容差（传 cfg.yaw_skip_deg）
inline CrabPreferenceResult applyCrabPreference(
  std::vector<Candidate> & cands, double dist, double yaw_diff_deg,
  double max_dist, double yaw_same_deg,
  double crab_effective_dir_deg, bool allow_crab)
{
  CrabPreferenceResult out;
  out.dist = dist;
  out.threshold = max_dist;
  for (auto & c : cands) {
    c.policy_rank = 0;
  }
  if (max_dist <= 0.0) {
    out.reason = "未启用（crab_preferred_max_dist_m<=0）";
    return out;
  }
  if (!allow_crab) {
    out.reason = "未启用（本次任务 allow_crab=false）";
    return out;
  }
  if (crab_effective_dir_deg <= 0.0) {
    out.reason = "未启用（蟹形有效轮角=0，能力未开放/未标定）";
    return out;
  }
  if (dist > max_dist) {
    char buf[176];
    std::snprintf(buf, sizeof(buf),
      "未触发（距离 %.3f m > 阈值 %.3f m）", dist, max_dist);
    out.reason = buf;
    return out;
  }

  const bool yaw_same = std::abs(yaw_diff_deg) <= yaw_same_deg;
  const char * want = yaw_same ? "keep_start" : "rotate_first";
  const char * what = yaw_same
    ? "\"单一蟹行朝向 = 出发朝向\"（到位即满足任务朝向）"
    : "\"先转到任务朝向再蟹行\"（停稳后保持新朝向平移）";

  // ★ 判据用蟹行阶段的**参考朝向**（crab_heading），不是"平移朝向必须等于
  //   start.yaw"。C = [rot=task_yaw][crab@task_yaw] 的 crab_heading 就是
  //   task_yaw，因此天然满足支2，不会再被 start.yaw 挡掉。
  int n = 0;
  for (auto & c : cands) {
    const bool ok = yaw_same
      ? (c.feasible && c.uses_crab && c.single_crab_heading &&
        c.keeps_yaw_while_moving)
      : (c.feasible && c.uses_crab && c.single_crab_heading &&
        c.keeps_task_yaw_while_moving);
    c.policy_rank = ok ? 0 : 1;
    if (ok) {
      ++n;
    }
  }
  out.triggered = (n > 0);
  out.preferred_count = n;
  out.branch = n > 0 ? want : "";
  if (n > 0) {
    char buf[320];
    std::snprintf(buf, sizeof(buf),
      "已触发[%s]：距离 %.3f m <= %.3f m，|Δyaw|=%.1f° %s %.1f° ⇒ 分支 %s，"
      "%d 个可行的%s候选获得优先权（排序先看该策略，再看预计耗时）",
      want, dist, max_dist, std::abs(yaw_diff_deg),
      yaw_same ? "<=" : ">", yaw_same_deg, want, n, what);
    out.reason = buf;
  } else {
    char buf[352];
    std::snprintf(buf, sizeof(buf),
      "距离 %.3f m <= %.3f m，|Δyaw|=%.1f° %s %.1f° ⇒ 需要%s候选，"
      "但没有可行的该类候选（被障碍/方向能力淘汰，原因见候选表）"
      "⇒ 回退按评分选择",
      dist, max_dist, std::abs(yaw_diff_deg), yaw_same ? "<=" : ">",
      yaw_same_deg, what);
    out.reason = buf;
  }
  return out;
}

/// 向后兼容重载：不区分朝向差异，一律按"保持出发朝向"判定。
/// 旧调用方与旧测试用它；新代码应传 yaw_diff_deg 以启用两支逻辑。
/// yaw_same_deg 取 180 ⇒ |Δyaw| 恒 <= 180 ⇒ 永远走"支1"，与旧行为等价。
inline CrabPreferenceResult applyCrabPreference(
  std::vector<Candidate> & cands, double dist,
  double max_dist, double crab_effective_dir_deg, bool allow_crab)
{
  return applyCrabPreference(
    cands, dist, 0.0, max_dist, 180.0, crab_effective_dir_deg, allow_crab);
}

}  // namespace manda_multimode

#endif  // MANDA_MULTIMODE_NAVIGATION__LEG_CANDIDATES_HPP_
