// Copyright 2026 manda
//
// 蟹行【执行许可】闸门 —— 纯逻辑，无 ROS 依赖，可独立单测
// ------------------------------------------------------------
// 2026-10-27 复核第 7 条要求：
//   "非 dry-run、方案包含蟹行时，必须确认：
//      ① 三处配置的已验证能力一致，并覆盖动作所需轮角；
//      ② 底盘已开放蟹行，反馈新鲜；
//      ③ 未验证能力不能因为 allow_unverified=true 就获得执行许可。
//    不满足时，**整条 C 都拒绝，不能先旋转完才发现蟹行不能执行**。
//    重决策后的执行入口也要经过这项检查。
//    至少验证三个场景：未验证时实跑被拒、未验证时可做纯 dry-run、
//    已验证且条件满足时正常通过。"
//
// 为什么必须单独做一层：
//   旧实现 checkCrabExecutionReadiness() 只比"有效转角"（effective dir）。
//   而 effective_dir = min(协议, 实测) 或 协议（未标定且允许未验证）。
//   于是当 node 与 bridge 都设 crab_allow_unverified_start=true 时：
//       node_eff = 90, bridge_eff = 90 → 无冲突 → 判为 OK → 真的执行。
//   也就是说"未实测标定"这件事被 allow_unverified 完全掩盖掉了。
//   本闸门补上的正是"能力是否经过实测"这一维，且与"是否 dry-run"绑定。
//
// 状态优先级（先报"没开放"，再报"冲突"，最后才报"没标定"）：
//   这样现场看到 NOT_OPEN 就知道该去开 enable_crab_mode，
//   看到 UNVERIFIED 就知道该去空旷区标定，不会被误导去改别的参数。

#ifndef MANDA_MULTIMODE_NAVIGATION__CRAB_EXEC_GATE_HPP_
#define MANDA_MULTIMODE_NAVIGATION__CRAB_EXEC_GATE_HPP_

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

namespace manda_multimode
{

enum class CrabGateState
{
  NOT_NEEDED,          ///< 方案不含横移（纯阿克曼/纯旋转）
  OK,                  ///< 全部满足，可执行
  NOT_OPEN,            ///< 底盘未开放 0x02（enable_crab_mode=false 或有效转角=0）
  CONFLICT,            ///< 三处参数互相矛盾
  UNVERIFIED,          ///< 能力未经实测标定（dry-run 可评估，实跑必须拒绝）
  DIR_EXCEEDS,         ///< 实测能力不足以覆盖本方案所需轮角
  UNKNOWN,             ///< 读不到参数 / 底盘反馈不新鲜
};

inline const char * crabGateStateName(CrabGateState s)
{
  switch (s) {
    case CrabGateState::NOT_NEEDED: return "NOT_NEEDED";
    case CrabGateState::OK: return "OK";
    case CrabGateState::NOT_OPEN: return "NOT_OPEN";
    case CrabGateState::CONFLICT: return "CONFLICT";
    case CrabGateState::UNVERIFIED: return "UNVERIFIED";
    case CrabGateState::DIR_EXCEEDS: return "DIR_EXCEEDS";
    case CrabGateState::UNKNOWN: return "UNKNOWN";
  }
  return "?";
}

/// 闸门输入。所有角度单位都是度。
/// “三处”= 协调器本节点 / 底盘桥 / crab_to_pose。
struct CrabGateInput
{
  bool dry_run{false};
  bool uses_crab{false};
  /// 本方案所有横移段所需轮角的最大值（|值|），由
  /// requiredWheelAngleDeg(candidate, start) 算出
  double required_wheel_deg{0.0};

  // ---- 本节点（协调器自己）----
  double node_effective_deg{0.0};
  double node_verified_deg{0.0};
  bool node_allow_reverse{false};

  // ---- 底盘桥 ----
  bool bridge_params_ok{false};       ///< 五个 crab_* 参数是否都读到了
  double bridge_effective_deg{0.0};
  double bridge_verified_deg{0.0};
  bool bridge_allow_unverified{false};
  bool bridge_allow_reverse{false};
  bool bridge_enabled{false};         ///< enable_crab_mode

  // ---- crab_to_pose（可不在跑）----
  bool ctp_ok{false};                 ///< 四个参数是否都读到了
  double ctp_effective_deg{0.0};
  double ctp_verified_deg{0.0};
  bool ctp_allow_reverse{false};

  // ---- 底盘反馈 ----
  bool fb_fresh{false};
};

struct CrabGateResult
{
  CrabGateState state{CrabGateState::UNKNOWN};
  std::string detail;
  /// 是否允许**真机执行**。
  /// NOT_NEEDED 也算允许：方案不含横移，根本没有蟹形能力需要核对。
  /// dry-run 不读这个字段（dry-run 根本不执行）。
  bool can_execute() const
  {
    return state == CrabGateState::OK || state == CrabGateState::NOT_NEEDED;
  }
};

/// 角度比较容差（度）。实测值与配置值允许 0.5° 的量化差。
constexpr double kCrabGateDegEps = 0.5;

/// 核心判定。纯函数，可直接单测。
inline CrabGateResult evaluateCrabGate(const CrabGateInput & in)
{
  CrabGateResult r;

  // 0) 方案不含横移：无需任何蟹形能力
  if (!in.uses_crab) {
    r.state = CrabGateState::NOT_NEEDED;
    r.detail = "方案不含横移，无需核对蟹形能力";
    return r;
  }

  // 1) 桥参数读不全 ⇒ 无法核对，不能凭期望执行
  if (!in.bridge_params_ok) {
    r.state = CrabGateState::UNKNOWN;
    r.detail = "底盘桥未就绪或缺少 crab_* 参数"
      "（crab_max_dir_deg / crab_dir_verified_deg / "
      "crab_allow_unverified_start / crab_allow_reverse_vx / enable_crab_mode），"
      "无法核对运行能力 ⇒ 不能保证指令会被接受";
    return r;
  }

  // 2) 底盘没开放（先于"冲突"判定，避免误导人去改参数而不是去开放）
  if (!in.bridge_enabled || in.bridge_effective_deg <= 0.0) {
    std::string why;
    if (!in.bridge_enabled) {
      why += "enable_crab_mode=false; ";
    }
    if (in.bridge_effective_deg <= 0.0) {
      why += "桥有效转角=0（crab_dir_verified_deg=0 且 "
        "crab_allow_unverified_start=false）; ";
    }
    if (in.node_allow_reverse && !in.bridge_allow_reverse) {
      why += "且桥 crab_allow_reverse_vx=false，反向横移也不可用; ";
    }
    r.state = CrabGateState::NOT_OPEN;
    r.detail = "底盘尚未开放执行（" + why + "）";
    return r;
  }

  // 3) 三处“有效转角”与“反向许可”必须自洽
  {
    std::string conflict;
    if (in.node_effective_deg - kCrabGateDegEps > in.bridge_effective_deg) {
      conflict += "本节点有效转角 " + std::to_string(in.node_effective_deg) +
        "° > 桥 " + std::to_string(in.bridge_effective_deg) + "°; ";
    }
    if (in.ctp_ok && (in.ctp_effective_deg - kCrabGateDegEps > in.bridge_effective_deg)) {
      conflict += "crab_to_pose 有效转角 " + std::to_string(in.ctp_effective_deg) +
        "° > 桥 " + std::to_string(in.bridge_effective_deg) + "°; ";
    }
    if (in.node_allow_reverse && !in.bridge_allow_reverse) {
      conflict += "本节点允许反向横移，桥 crab_allow_reverse_vx=false; ";
    }
    if (in.ctp_ok && in.ctp_allow_reverse && !in.bridge_allow_reverse) {
      conflict += "crab_to_pose 允许反向，桥 crab_allow_reverse_vx=false; ";
    }
    if (!conflict.empty()) {
      r.state = CrabGateState::CONFLICT;
      r.detail = "参数冲突（" + conflict + "）⇒ 拒绝执行横移。"
        "请把协调器 / crab_to_pose / 底盘桥三处的 crab_* 参数改成同一组值。";
      return r;
    }
  }

  // ---- 以下为 2026-10-27 第 7 条新增：能力是否经过实测 ----
  //
  // 4) 未经实测标定 ⇒ 只有 dry-run 允许继续评估，实跑必须拒绝。
  //    这是本条要求的核心：allow_unverified=true 只能让**候选被算出来**，
  //    不能构成**执行许可**。
  const bool node_unverified = in.node_verified_deg <= 0.0;
  const bool bridge_unverified = in.bridge_verified_deg <= 0.0;
  const bool ctp_unverified = in.ctp_ok && (in.ctp_verified_deg <= 0.0);
  if (node_unverified || bridge_unverified || ctp_unverified) {
    std::string which;
    if (node_unverified) {which += "协调器; ";}
    if (bridge_unverified) {which += "底盘桥; ";}
    if (ctp_unverified) {which += "crab_to_pose; ";}
    r.state = CrabGateState::UNVERIFIED;
    r.detail = "能力未经实车标定（crab_dir_verified_deg<=0：" + which +
      "）⇒ allow_unverified=true 只允许生成候选，"
      "不构成执行许可。" +
      std::string(in.dry_run
        ? "dry-run 仍可继续评估（不会运动）；实跑将被拒绝。"
        : "实跑被拒绝，一个速度帧都不会发。"
          "请先在空旷区实测 0x02 四轮转角，把三处 crab_dir_verified_deg "
          "填成同一实测值。");
    return r;
  }

  // 5) 三处“实测值”必须一致（差异 > 容差即视为配置不一致）
  {
    std::vector<std::pair<const char *, double>> vs = {
      {"协调器", in.node_verified_deg},
      {"底盘桥", in.bridge_verified_deg},
    };
    if (in.ctp_ok) {
      vs.push_back({"crab_to_pose", in.ctp_verified_deg});
    }
    double lo = vs[0].second, hi = vs[0].second;
    for (const auto & v : vs) {
      lo = std::min(lo, v.second);
      hi = std::max(hi, v.second);
    }
    if (hi - lo > kCrabGateDegEps) {
      std::string s;
      for (const auto & v : vs) {
        s += std::string(v.first) + "=" + std::to_string(v.second) + "°; ";
      }
      r.state = CrabGateState::CONFLICT;
      r.detail = "三处 crab_dir_verified_deg 不一致（" + s +
        "）⇒ 实测能力必须填同一个值，否则会出现"
        "\"上游认为能走、下游静默拒绝\"。";
      return r;
    }
  }

  // 6) 实测能力必须覆盖本方案实际需要的轮角
  {
    double verified_limit = std::min(in.node_verified_deg, in.bridge_verified_deg);
    if (in.ctp_ok) {
      verified_limit = std::min(verified_limit, in.ctp_verified_deg);
    }
    if (in.required_wheel_deg - kCrabGateDegEps > verified_limit) {
      r.state = CrabGateState::DIR_EXCEEDS;
      r.detail = "本方案所需轮角 " + std::to_string(in.required_wheel_deg) +
        "° > 实测已验证 " + std::to_string(verified_limit) + "° ⇒ 拒绝执行。"
        "要么先标定到更大角度，要么换方案（例如多段横移把单段轮角压下来）。";
      return r;
    }
  }

  // 7) 反馈新鲜度：不能凭期望执行
  if (!in.fb_fresh) {
    r.state = CrabGateState::UNKNOWN;
    r.detail = "底盘反馈不新鲜，无法确认 0x02 状态"
      "（不能凭期望执行，也不能据旧状态判定已切模式）";
    return r;
  }

  // 8) 全部通过
  {
    char buf[320];
    std::snprintf(buf, sizeof(buf),
      "三处能力一致且均已实测开放 ✅（有效转角 %.1f°，实测 %.1f°，"
      "本方案所需 %.1f°）",
      in.bridge_effective_deg,
      std::min(std::min(in.node_verified_deg, in.bridge_verified_deg),
      in.ctp_ok ? in.ctp_verified_deg : in.bridge_verified_deg),
      in.required_wheel_deg);
    r.state = CrabGateState::OK;
    r.detail = buf;
  }
  return r;
}

}  // namespace manda_multimode

#endif  // MANDA_MULTIMODE_NAVIGATION__CRAB_EXEC_GATE_HPP_
