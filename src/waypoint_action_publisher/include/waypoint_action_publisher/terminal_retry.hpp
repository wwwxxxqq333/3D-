// Copyright 2026 manda
//
// terminal_retry — 末端蟹行微调失败后的“可恢复/必须终止”判定
// ============================================================
// 现场事故（2026-12-03 13:53，航点 2/4）
// ------------------------------------------------------------
//   13:53:19  末端朝向旋转完成：yaw 91.2°，过冲 +2.6°（达标），位置漂移 0.047 m
//   13:53:27  复检 XY 0.037 > 0.030 ⇒ 安全蟹行微调（第 1/2 次）
//   13:53:28→32 残差 0.036 → 0.026 → 0.019 → 0.016 → 0.018（只差 1~3 mm）
//   13:53:32  crab_to_pose 报 ERR_NO_TF：
//               odom_combined->base_footprint 已 1012 ms 未更新（上限 1000 ms）
//   13:53:33  任务立即终止，航点 3/4 从未开始
//
// 原始日志核对结果：
//   · 底盘桥全程正常（[CRAB-CMD]/[DRIVE] 连续），**不是 CAN 断流**；
//   · motion_guard 独立采样同一 TF：帧数 4555 连续 1 s 零增长后恢复
//     ⇒ **EKF 发布端停发**；
//   · 同一秒 AMCL 报 `Message Filter dropping message ... queue is full`
//     ⇒ 整个 ROS 进程组被调度饿死（6 核 / load 7.66）。
//
// 关键事实：**停车时的残差 0.016~0.018 m 已经在 3 cm 最终验收内**。
// 也就是说“内部 1.5 cm 控制目标没达到”并不等于“航点不合格”。
//
// 本文件只做纯判定，便于离线单测：
//   ① classifyTerminalFailure()  —— 这次失败属于哪一类
//   ② isRetryableTransient()     —— 能否等恢复后在同一航点内重试
//   ③ decideCrabRetry()          —— 现在重试 / 先等 TF / 预算用尽 / 不可重试
//
// 安全边界（不得放宽）：
//   · 运动保护锁存、急停、人工接管、真实定位异常（map->odom 修正过大）
//     ⇒ 一律终止，绝不重试、绝不用“位姿看似达标”放行；
//   · 临时 TF 断流仅允许同一航点内有界重试；TF 错误本身不能作为容差放行。

#ifndef WAYPOINT_ACTION_PUBLISHER__TERMINAL_RETRY_HPP_
#define WAYPOINT_ACTION_PUBLISHER__TERMINAL_RETRY_HPP_

#include <cstdint>
#include <string>

namespace waypoint_nav
{

// CrabToPose.action 的结果码（在此重复声明，便于纯逻辑层不依赖生成头）。
// 与 manda_motion_interfaces/action/CrabToPose.action 严格一致；
// 任何改动都会在 json_nav_action_publisher.cpp 里的 static_assert 处报错。
inline constexpr uint8_t kCrabSuccess = 0;
inline constexpr uint8_t kCrabErrCollision = 4;
inline constexpr uint8_t kCrabErrNoProgress = 11;
inline constexpr uint8_t kCrabErrNoTf = 2;
inline constexpr uint8_t kCrabErrCanceled = 13;
inline constexpr uint8_t kCrabErrEstop = 14;
inline constexpr uint8_t kCrabErrMotionLatched = 15;

/// 末端动作失败的归类
enum class TerminalFailureClass
{
  kSuccess,
  /// 定位链临时断流（TF 停止更新）：可等恢复后重试
  kTransientTfStale,
  /// 真实定位异常（map->odom 修正过大 / 位姿跳变）：不得重试
  kLocalizationJump,
  /// 运动保护锁存或未就绪
  kGuardDenied,
  /// 急停 / 人工接管 / 底盘故障
  kExternalStop,
  /// 调用方取消
  kCanceled,
  /// 几何/执行类失败（碰撞、轮角、超时、无进展、模式拒绝）
  kExecution,
  /// 停车收尾内部 1.5cm 目标未达，但停稳后的最终 3cm/3° 统一复测通过
  kFinalTolerance,
  /// 无结果载荷
  kNoResult,
};

inline const char * terminalFailureName(TerminalFailureClass c)
{
  switch (c) {
    case TerminalFailureClass::kSuccess: return "SUCCESS";
    case TerminalFailureClass::kTransientTfStale: return "TRANSIENT_TF_STALE";
    case TerminalFailureClass::kLocalizationJump: return "LOCALIZATION_JUMP";
    case TerminalFailureClass::kGuardDenied: return "GUARD_DENIED";
    case TerminalFailureClass::kExternalStop: return "EXTERNAL_STOP";
    case TerminalFailureClass::kCanceled: return "CANCELED";
    case TerminalFailureClass::kExecution: return "EXECUTION";
    case TerminalFailureClass::kFinalTolerance: return "FINAL_TOLERANCE";
    case TerminalFailureClass::kNoResult: return "NO_RESULT";
  }
  return "?";
}

struct TerminalFailureInput
{
  bool succeeded{false};
  bool has_result{true};
  uint8_t result_code{255};
  std::string message;
  /// 运动保护已锁存，或 require_motion_guard_ready 时未就绪
  bool guard_denied{false};
  /// 急停 / 人工接管 / 底盘故障位
  bool external_stop{false};
};

/// 消息里是否含有“真实定位异常”的特征。
/// 与 crab_to_pose 的 LocalizationContinuityGuard 文案保持一致：
///   "map->odom 定位修正过大: 平移=... m, 转角=... rad"
inline bool messageSaysLocalizationJump(const std::string & text)
{
  return text.find("定位修正过大") != std::string::npos ||
         text.find("定位跳变") != std::string::npos;
}

/// 分类。判定顺序刻意固定为：
///   成功 → 急停/接管 → 保护锁存 → 取消 → 真实定位异常 → 临时 TF → 其它
/// 这样“保护锁存 + 消息里恰好写了 TF”也不会被误判成可重试。
inline TerminalFailureClass classifyTerminalFailure(
  const TerminalFailureInput & in)
{
  if (in.succeeded) {
    return TerminalFailureClass::kSuccess;
  }
  if (in.external_stop) {
    return TerminalFailureClass::kExternalStop;
  }
  if (in.guard_denied) {
    return TerminalFailureClass::kGuardDenied;
  }
  if (in.result_code == kCrabErrMotionLatched) {
    return TerminalFailureClass::kGuardDenied;
  }
  if (in.result_code == kCrabErrEstop) {
    return TerminalFailureClass::kExternalStop;
  }
  if (in.result_code == kCrabErrCanceled) {
    return TerminalFailureClass::kCanceled;
  }
  if (messageSaysLocalizationJump(in.message)) {
    return TerminalFailureClass::kLocalizationJump;
  }
  if (!in.has_result) {
    return TerminalFailureClass::kNoResult;
  }
  if (in.result_code == kCrabErrNoTf) {
    return TerminalFailureClass::kTransientTfStale;
  }
  return TerminalFailureClass::kExecution;
}

/// 是否属于“可等待恢复后重试”的临时故障。
inline bool isRetryableTransient(TerminalFailureClass c)
{
  return c == TerminalFailureClass::kTransientTfStale;
}

/// 是否属于必须终止（绝不放行、绝不重试）的类别。
inline bool isTerminalFailure(TerminalFailureClass c)
{
  return c == TerminalFailureClass::kLocalizationJump ||
         c == TerminalFailureClass::kGuardDenied ||
         c == TerminalFailureClass::kExternalStop ||
         c == TerminalFailureClass::kCanceled;
}

/// 只把“无进展且实际停稳 XY 已满足最终位置容差”识别为内部控制容差异常；
/// yaw 仍由公共末端状态机按 yaw 优先策略决定是否需要旋转。
/// 碰撞、TF断流、超时等其它执行失败即使位姿看似达标也不能放行。
inline bool isCrabFinalToleranceException(
  const TerminalFailureInput & in, bool final_xy_accepted)
{
  return !in.succeeded && in.has_result && !in.guard_denied &&
         !in.external_stop && in.result_code == kCrabErrNoProgress &&
         !messageSaysLocalizationJump(in.message) && final_xy_accepted;
}

// ============================================================
// 重试决策
// ============================================================
struct CrabRetryPolicy
{
  /// 同一航点内允许的临时-TF 重试次数（不含首次尝试）
  int max_retries{1};
  /// 等 TF 恢复的总预算（秒）
  double tf_recover_sec{6.0};
  /// TF stamp 龄期不超过此值才算“已恢复”（秒）
  double tf_fresh_sec{0.5};
};

struct CrabRetryState
{
  int used{0};
};

enum class CrabRetryAction
{
  kRetryNow,      ///< TF 已新鲜，立即重发同一目标
  kWaitForTf,     ///< 先等 TF 恢复再重发
  kExhausted,     ///< 重试预算用尽
  kNotRetryable,  ///< 该类别不允许重试（必须终止）
};

inline const char * crabRetryActionName(CrabRetryAction a)
{
  switch (a) {
    case CrabRetryAction::kRetryNow: return "RETRY_NOW";
    case CrabRetryAction::kWaitForTf: return "WAIT_FOR_TF";
    case CrabRetryAction::kExhausted: return "EXHAUSTED";
    case CrabRetryAction::kNotRetryable: return "NOT_RETRYABLE";
  }
  return "?";
}

inline CrabRetryAction decideCrabRetry(
  TerminalFailureClass cls, const CrabRetryState & state,
  const CrabRetryPolicy & policy, bool tf_fresh)
{
  if (!isRetryableTransient(cls)) {
    return CrabRetryAction::kNotRetryable;
  }
  const int budget = policy.max_retries < 0 ? 0 : policy.max_retries;
  if (state.used >= budget) {
    return CrabRetryAction::kExhausted;
  }
  return tf_fresh ? CrabRetryAction::kRetryNow : CrabRetryAction::kWaitForTf;
}

// ============================================================
// ★ 2026-12-04：途中（NavigateToPose）ABORTED 的有限重试判定
// ------------------------------------------------------------
// 动机：2026-12-04 只读取证确认，13:57 那次 ABORTED 由点云链路的
//   **临时**投递断档引起（秒级自行恢复），航点器当时按"原因不明"直接
//   终止了整个航点任务，且没有任何同航点重试机会。
//
// 边界（不得放宽）：
//   · 只对 ABORTED 重试；取消 / 急停 / 保护锁存 / 动作不确定 一律终止；
//   · 已在末端接管（terminal_stop / near_takeover）后绝不重发导航目标
//     —— 那是"用 DUBIN(R_min) 绕圈"的老坑；
//   · 有界：预算由参数控制，用尽即终止；**不跳过航点**。
// ============================================================
inline constexpr int8_t kActionResultUnknown = 0;      // STATUS_UNKNOWN
inline constexpr int8_t kActionResultSucceeded = 4;    // STATUS_SUCCEEDED
inline constexpr int8_t kActionResultCanceled = 5;     // STATUS_CANCELED
inline constexpr int8_t kActionResultAborted = 6;      // STATUS_ABORTED

struct NavAbortInput
{
  int8_t result_code{kActionResultUnknown};
  bool external_cancel{false};
  bool action_uncertain{false};
  bool fault_stop{false};
  bool terminal_stop{false};
  bool near_takeover{false};
};

/// 这次结束是否可以「同航点重试」。
inline bool isRetryableNavAbort(const NavAbortInput & in)
{
  return in.result_code == kActionResultAborted &&
         !in.external_cancel && !in.action_uncertain &&
         !in.fault_stop && !in.terminal_stop && !in.near_takeover;
}

/// 重试预算是否还有余量（budget<=0 表示关闭）。
inline bool navAbortRetryBudgetLeft(int used, int budget)
{
  const int b = budget < 0 ? 0 : budget;
  return used >= 0 && used < b;
}

}  // namespace waypoint_nav

#endif  // WAYPOINT_ACTION_PUBLISHER__TERMINAL_RETRY_HPP_
