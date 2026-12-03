// Copyright 2026 manda
//
// terminal_precision — 航点末端“位置 / 朝向两阶段”纯逻辑
// ============================================================
// 现场策略（2026-12-02 制定，2026-12-03 改为 yaw 优先）：
//   ① 远距离仍由阿克曼（Nav2）负责把 XY 收敛到 ≤ 3 cm；到达后立即停车，
//      **此后不再允许对该航点发送任何 NavigateToPose 目标**。
//   ② 进入末端接管后，若 |yaw| > 3°，先用已有安全原地旋转模块修朝向。
//   ③ 旋转结束停稳后重新测量 XY；XY > 3 cm ⇒ 只做有限次安全蟹行微调。
//   ④ 两项同时达标且底盘停稳、执行权已交还，才允许进入下一航点。
//   ⑤ 无安全可行方案（扫掠不通过 / 次数用尽 / 交接失败）⇒ 停车终止，
//      **绝不允许自动降级为阿克曼绕行**。
//
// 验收口径（2026-12-03 用户指定，单一真源）：
//   · 蟹行内部位置精修目标：1.5 cm（控制目标，不代表航点验收）
//   · 航点最终位置容差：3 cm
//   · 航点最终角度容差：3°
//   · 停车收尾超差：停稳后统一复测，达标则完成该航点
//     （内部 1.5 cm 未达 ≠ 航点失败；碰撞/急停/锁存/定位跳变仍必须终止）
//
// 本文件不含任何 ROS 依赖，只回答“下一步该做什么”，
// 便于用单测锁住阈值、阶段顺序和“取消/故障不得切换模式”的约束。

#ifndef WAYPOINT_ACTION_PUBLISHER__TERMINAL_PRECISION_HPP_
#define WAYPOINT_ACTION_PUBLISHER__TERMINAL_PRECISION_HPP_

#include <cmath>
#include <cstdio>
#include <string>

namespace waypoint_nav
{

/// 最终位置验收阈值：3 cm（本轮由 5 cm 收紧）
inline constexpr double kTerminalXyToleranceM = 0.03;
/// 最终朝向验收阈值：3°
inline constexpr double kTerminalYawToleranceDeg = 3.0;
/// 3° 对应的弧度值（写死常量，避免依赖非标准的 M_PI 常量表达式）
inline constexpr double kTerminalYawToleranceRad = 0.05235987755982988;

/// 蟹行内部位置精修目标：1.5 cm（内部控制目标，不是航点验收口径）。
/// 必须严格小于 kTerminalXyToleranceM：内层先于外层停住，
/// 才不会出现“内层停在踩线位置、外层判失败”。
inline constexpr double kCrabInternalPositionToleranceM = 0.015;
static_assert(kCrabInternalPositionToleranceM < kTerminalXyToleranceM,
  "蟹行内部位置精修目标必须严于航点最终位置容差");

/// 末端接管的来源。只有 NORMAL_ARRIVAL 才允许切换运动模式。
enum class TerminalCause
{
  NORMAL_ARRIVAL,   ///< 正常到点：Nav2 完成，或本节点按 XY≤3cm 主动取消
  TASK_CANCEL,      ///< 外部取消 / 任务取消
  FAULT_STOP,       ///< 急停、人工接管、底盘故障、运动保护锁存
};

inline const char * terminalCauseName(TerminalCause c)
{
  switch (c) {
    case TerminalCause::NORMAL_ARRIVAL: return "NORMAL_ARRIVAL";
    case TerminalCause::TASK_CANCEL: return "TASK_CANCEL";
    case TerminalCause::FAULT_STOP: return "FAULT_STOP";
  }
  return "?";
}

enum class TerminalAction
{
  HOLD_ACKERMANN,     ///< 阿克曼仍在行驶，XY 尚未进入 3 cm：保持
  CANCEL_ACKERMANN,   ///< XY 已 ≤3 cm：取消 Nav2 目标，准备停稳/交接
  WAIT_HANDOFF,       ///< 已停车，但尚未确认停稳/0x01/执行权交还
  CRAB_POSITION,      ///< 位置超差：有限次安全蟹行微调
  ROTATE_YAW,         ///< 位置达标、仅朝向超差：安全原地旋转
  ACCEPT,             ///< XY≤3cm、|yaw|≤3°、停稳且交接完成
  ABORT,              ///< 取消/故障/次数用尽：停车终止，绝不切换模式
};

inline const char * terminalActionName(TerminalAction a)
{
  switch (a) {
    case TerminalAction::HOLD_ACKERMANN: return "HOLD_ACKERMANN";
    case TerminalAction::CANCEL_ACKERMANN: return "CANCEL_ACKERMANN";
    case TerminalAction::WAIT_HANDOFF: return "WAIT_HANDOFF";
    case TerminalAction::CRAB_POSITION: return "CRAB_POSITION";
    case TerminalAction::ROTATE_YAW: return "ROTATE_YAW";
    case TerminalAction::ACCEPT: return "ACCEPT";
    case TerminalAction::ABORT: return "ABORT";
  }
  return "?";
}

struct TerminalPolicy
{
  double xy_tol_m{kTerminalXyToleranceM};
  double yaw_tol_deg{kTerminalYawToleranceDeg};
  /// 允许的蟹行位置微调次数（旋转前/旋转后共用，有限次数）
  int max_position_adjustments{2};
  /// 允许的最终朝向旋转次数（避免小角度反复修正振荡）
  int max_yaw_adjustments{1};
};

struct TerminalState
{
  int position_adjustments{0};
  int yaw_adjustments{0};
  bool ackermann_canceled{false};
};

struct TerminalObservation
{
  double xy_err_m{0.0};
  double yaw_err_deg{0.0};
  /// Nav2 NavigateToPose 目标是否仍在执行
  bool ackermann_active{false};
  /// 是否已用实测轮速确认停稳
  bool stop_confirmed{false};
  /// 是否已确认 0x01/ACTIVE_01 且 owner==NONE、owner_token==0
  bool handoff_ready{false};
  TerminalCause cause{TerminalCause::NORMAL_ARRIVAL};
};

struct TerminalDecision
{
  TerminalAction action{TerminalAction::ABORT};
  std::string reason;
};

/// 最终验收：两项必须同时达标（边界值含等于）。
inline bool terminalPoseAccepted(
  double xy_err_m, double yaw_err_deg, const TerminalPolicy & policy)
{
  return std::isfinite(xy_err_m) && std::isfinite(yaw_err_deg) &&
         xy_err_m <= policy.xy_tol_m &&
         std::abs(yaw_err_deg) <= policy.yaw_tol_deg;
}

/// 停车收尾统一复测（2026-12-03 用户口径）。
/// 任何末端动作（蟹行/旋转）停车后，都统一用最终 3 cm / 3° 复测：
///   · 内部 1.5 cm 控制目标未达 ≠ 航点失败；
///   · 只要已停稳、执行权已交还，且复测满足最终容差 ⇒ 完成该航点；
///   · 复测仍超差 ⇒ 回到 decideTerminalAction 继续有限修正/终止。
inline bool terminalStopFinalAccepted(
  double xy_err_m, double yaw_err_deg, bool stop_confirmed,
  bool handoff_ready, const TerminalPolicy & policy)
{
  return stop_confirmed && handoff_ready &&
         terminalPoseAccepted(xy_err_m, yaw_err_deg, policy);
}

// ============================================================
// 导航过程中的近距接管判定（纯函数）
// ------------------------------------------------------------
// 背景（2026-12-02 14:29 现场）：
//   Nav2 已把车带到目标 3~5 cm 内，只剩约 4° 朝向；
//   MPPI 只能发 vx≈0.005 / wz≈0.009 的小圆弧补 yaw，
//   而底盘桥 min_moving_speed=0.005 把整帧归零（[ACKERMANN-STOP]）。
//   车连续 8 s 位移 0.007 m ⇒ Failed to make progress。
//   只在 XY≤3cm 时才接管永远等不到 —— 位置已达、朝向未达。
//
// 本函数只回答“现在要不要打断阿克曼”：
//   XY_REACHED     : XY ≤ 3cm，原有的末端接管（与 yaw 无关）
//   YAW_ONLY       : 1m 包络内，XY 已 ≤ yaw_ready_xy 且 |yaw|>3°，
//                    且指令已低于底盘下限 ⇒ 阿克曼再开只会把位置带偏；
//                    （若 MPPI 仍在发可执行的速度，说明它还在正常收尾，不抢）
//   DEADBAND_STALL : 1m 包络内，指令非零但低于底盘下限，且实测已停
//                    ≥ stall_sec ⇒ 桥已归零，真卡住
// 其余一律 NONE（远距/中距阿克曼跟踪保持不变）。
// ============================================================
enum class NearTakeoverTrigger
{
  NONE,
  XY_REACHED,
  YAW_ONLY,
  DEADBAND_STALL,
};

inline const char * nearTakeoverTriggerName(NearTakeoverTrigger t)
{
  switch (t) {
    case NearTakeoverTrigger::NONE: return "NONE";
    case NearTakeoverTrigger::XY_REACHED: return "XY_REACHED";
    case NearTakeoverTrigger::YAW_ONLY: return "YAW_ONLY";
    case NearTakeoverTrigger::DEADBAND_STALL: return "DEADBAND_STALL";
  }
  return "?";
}

struct NearTakeoverInput
{
  double dist_m{0.0};
  double yaw_err_rad{0.0};
  double cmd_vx_mps{0.0};          ///< /cmd_vel 上的指令（非实测）
  double odom_vx_mps{0.0};         ///< 实测轮速
  double odom_wz_radps{0.0};
  double low_cmd_elapsed_sec{-1.0};///< 亚下限指令已持续多久；<0 表示未开始
  bool envelope_enabled{true};     ///< near + multimode 同时启用
  double envelope_m{1.0};          ///< near_crab_max_dist_m
  double xy_tol_m{kTerminalXyToleranceM};
  double yaw_tol_rad{kTerminalYawToleranceRad};
  /// 位置已基本到位、只剩朝向的门槛（必须 ≥ xy_tol_m 且 ≤ envelope_m）
  double yaw_ready_xy_m{0.10};
  double min_speed_mps{0.006};     ///< 略高于底盘 min_moving_speed(0.005)
  double stall_sec{1.0};
};

inline NearTakeoverTrigger decideNearTakeover(const NearTakeoverInput & in)
{
  if (!std::isfinite(in.dist_m) || !std::isfinite(in.yaw_err_rad)) {
    return NearTakeoverTrigger::NONE;
  }
  // ① 最终位置已到：无论近距是否启用，都应停止阿克曼
  if (in.dist_m <= in.xy_tol_m) {
    return NearTakeoverTrigger::XY_REACHED;
  }
  if (!in.envelope_enabled || !std::isfinite(in.envelope_m) ||
    in.dist_m > in.envelope_m)
  {
    return NearTakeoverTrigger::NONE;
  }
  // 亚下限指令（非零）：说明上游在要一个底盘执行不了的速度。
  const bool below_min =
    std::isfinite(in.cmd_vx_mps) && in.cmd_vx_mps > 1e-4 &&
    in.cmd_vx_mps < in.min_speed_mps;

  // ② 位置基本到位、只剩朝向，且阿克曼已只能发亚下限圆弧：
  //    它无法原地转，继续开只会把位置带偏 ⇒ 提前接管。
  //    若 MPPI 还能发可执行速度，说明仍在正常收尾，不抢接管。
  if (std::abs(in.yaw_err_rad) > in.yaw_tol_rad && below_min &&
    std::isfinite(in.yaw_ready_xy_m) && in.dist_m <= in.yaw_ready_xy_m)
  {
    return NearTakeoverTrigger::YAW_ONLY;
  }
  // ③ 桥已把亚下限指令归零，且车确实停住：真卡死
  const bool stopped =
    std::isfinite(in.odom_vx_mps) && std::isfinite(in.odom_wz_radps) &&
    std::abs(in.odom_vx_mps) < 0.01 && std::abs(in.odom_wz_radps) < 0.02;
  if (below_min && stopped && std::isfinite(in.low_cmd_elapsed_sec) &&
    in.low_cmd_elapsed_sec >= 0.0 && in.low_cmd_elapsed_sec >= in.stall_sec)
  {
    return NearTakeoverTrigger::DEADBAND_STALL;
  }
  return NearTakeoverTrigger::NONE;
}

/// 末端阶段决策（纯函数）。
///
/// 关键顺序：
///   取消/故障 ⇒ 直接 ABORT（不得切换运动模式）
///   阿克曼仍在动 ⇒ XY≤3cm 才取消；否则保持
///   阿克曼已停但停稳/交接未确认 ⇒ WAIT_HANDOFF
///   **yaw 超差 ⇒ 先安全原地旋转**（yaw 优先，2026-12-03）
///   位置超差 ⇒ 有限次蟹行
///   两项都达标且停稳/交接完成 ⇒ ACCEPT
///
/// ★ 2026-12-03：改为 **yaw 优先**（现场 15:18 航点 1/4 事故）
/// ------------------------------------------------------------
/// 事故经过：Nav2 在本节点按 XY≤3cm 主动取消时 XY=0.029 m，但车还有
/// 0.077 m/s，滑行后停稳复测变成 0.049 m。旧状态机是「位置优先」，
/// 于是先蟹行；更糟的是上层还有一条“位置精修”分支会重新发
/// NavigateToPose —— 剩余 4.9 cm 用 Dubins(R_min=0.5) 根本规划不出来，
/// 触发 behavior_server 恢复动作，把车开出 3 m 并画了一个 R=0.56 m 的
/// 圆弧（现场看到的“到点后阿克曼绕圈”）。
///
/// 现在的顺序（任务书要求）：
///   · |yaw| > 3° ⇒ 先原地旋转（有完整扫掠预检），转完停稳再测 XY；
///   · 旋转后 XY > 3cm ⇒ 蟹行补偿；
///   · yaw 已达标 ⇒ 直接蟹行修位置；
///   · XY 已达标 ⇒ 只需旋转；
///   · 两者都达标 ⇒ 直接完成航点。
/// 理由：蟹行保持 yaw 不变，而旋转会带来几厘米位置漂移；先修 yaw 再修
/// 位置，两个动作不会互相破坏，也避免了“修好位置又被旋转带偏”。
inline TerminalDecision decideTerminalAction(
  const TerminalPolicy & policy,
  const TerminalState & state,
  const TerminalObservation & obs)
{
  TerminalDecision out;

  if (obs.cause != TerminalCause::NORMAL_ARRIVAL) {
    out.action = TerminalAction::ABORT;
    out.reason = std::string("末端来源为 ") + terminalCauseName(obs.cause) +
      " ⇒ 只停车，不切换运动模式";
    return out;
  }

  if (!std::isfinite(obs.xy_err_m) || !std::isfinite(obs.yaw_err_deg)) {
    out.action = TerminalAction::ABORT;
    out.reason = "XY/yaw 误差非有限值 ⇒ 无法核验，终止";
    return out;
  }

  if (obs.ackermann_active) {
    if (obs.xy_err_m <= policy.xy_tol_m) {
      out.action = TerminalAction::CANCEL_ACKERMANN;
      char buf[192];
      std::snprintf(buf, sizeof(buf),
        "阿克曼已把 XY 收敛到 %.3f m ≤ %.3f m ⇒ 取消 Nav2 目标，"
        "停车并等待执行权交接（剩余 yaw %.2f° 交给旋转阶段）",
        obs.xy_err_m, policy.xy_tol_m, obs.yaw_err_deg);
      out.reason = buf;
      return out;
    }
    out.action = TerminalAction::HOLD_ACKERMANN;
    char buf[160];
    std::snprintf(buf, sizeof(buf),
      "阿克曼仍在行驶：XY %.3f m > %.3f m ⇒ 继续收敛位置",
      obs.xy_err_m, policy.xy_tol_m);
    out.reason = buf;
    return out;
  }

  // 阿克曼已结束：必须先确认停稳和执行权交还，才允许任何模式切换
  if (!obs.stop_confirmed || !obs.handoff_ready) {
    out.action = TerminalAction::WAIT_HANDOFF;
    char buf[224];
    std::snprintf(buf, sizeof(buf),
      "尚未满足切换运动模式的前置条件（stop=%d handoff=%d）；"
      "必须先完成 Nav2 取消、底盘停稳、0x01/owner=NONE 交接",
      static_cast<int>(obs.stop_confirmed), static_cast<int>(obs.handoff_ready));
    out.reason = buf;
    return out;
  }

  // ============================================================
  // ★ yaw 优先：位置超差也先转朝向。
  //   旋转模块自带完整扫掠 + 代价图新鲜度门控，不通过就失败停车，
  //   绝不会“转不了还硬转”，也不会降级成阿克曼绕行。
  // ============================================================
  if (std::abs(obs.yaw_err_deg) > policy.yaw_tol_deg) {
    if (state.yaw_adjustments < policy.max_yaw_adjustments) {
      out.action = TerminalAction::ROTATE_YAW;
      char buf[256];
      std::snprintf(buf, sizeof(buf),
        "朝向超差 %.2f° > %.2f° ⇒ 先安全原地旋转（第 %d/%d 次；"
        "当前 XY %.3f m 待旋转后复测，不用阿克曼）",
        std::abs(obs.yaw_err_deg), policy.yaw_tol_deg,
        state.yaw_adjustments + 1, policy.max_yaw_adjustments,
        obs.xy_err_m);
      out.reason = buf;
      return out;
    }
    out.action = TerminalAction::ABORT;
    char buf[224];
    std::snprintf(buf, sizeof(buf),
      "朝向仍超差 %.2f° > %.2f°，且旋转次数已用尽（%d/%d）⇒ 终止"
      "（不改用阿克曼绕行）",
      std::abs(obs.yaw_err_deg), policy.yaw_tol_deg,
      state.yaw_adjustments, policy.max_yaw_adjustments);
    out.reason = buf;
    return out;
  }

  if (obs.xy_err_m > policy.xy_tol_m) {
    if (state.position_adjustments < policy.max_position_adjustments) {
      out.action = TerminalAction::CRAB_POSITION;
      char buf[224];
      std::snprintf(buf, sizeof(buf),
        "朝向已达标 %.2f° ≤ %.2f°，位置超差 %.3f m > %.3f m ⇒ "
        "安全蟹行微调（第 %d/%d 次；蟹行保持 yaw 不变）",
        std::abs(obs.yaw_err_deg), policy.yaw_tol_deg,
        obs.xy_err_m, policy.xy_tol_m,
        state.position_adjustments + 1, policy.max_position_adjustments);
      out.reason = buf;
      return out;
    }
    out.action = TerminalAction::ABORT;
    char buf[224];
    std::snprintf(buf, sizeof(buf),
      "位置仍超差 %.3f m > %.3f m，且蟹行微调次数已用尽（%d/%d）⇒ 终止",
      obs.xy_err_m, policy.xy_tol_m,
      state.position_adjustments, policy.max_position_adjustments);
    out.reason = buf;
    return out;
  }

  out.action = TerminalAction::ACCEPT;
  char buf[224];
  std::snprintf(buf, sizeof(buf),
    "最终验收通过：XY %.3f m ≤ %.3f m，|yaw| %.2f° ≤ %.2f°，"
    "且已确认停稳/执行权交还",
    obs.xy_err_m, policy.xy_tol_m,
    std::abs(obs.yaw_err_deg), policy.yaw_tol_deg);
  out.reason = buf;
  return out;
}

// ============================================================
// ★ 2026-12-03：末端阶段禁止再发 NavigateToPose（任务书硬约束）
// ------------------------------------------------------------
// 一旦进入末端接管（按 XY≤3cm 主动取消 / 1m 包络接管 / ABORT 后接管），
// 本航点的位置与姿态只允许由「安全原地旋转 + 安全蟹行」完成。
// 原因是几何不可行：剩余误差只有几厘米，而 SmacPlannerHybrid 是 DUBIN、
// minimum_turning_radius=0.50 —— 规划器算不出这样的路径，只会失败并
// 触发 behavior_server 恢复（后退/转向/等待），把车开离目标并画圆弧。
//
// 纯逻辑函数，供单测锁住“到点后不得回退阿克曼”。
// ============================================================
inline bool terminalPhaseAllowsNavGoal(bool terminal_phase_entered)
{
  return !terminal_phase_entered;
}


}  // namespace waypoint_nav

#endif  // WAYPOINT_ACTION_PUBLISHER__TERMINAL_PRECISION_HPP_
