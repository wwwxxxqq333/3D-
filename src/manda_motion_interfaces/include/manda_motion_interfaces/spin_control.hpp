// 0x04 自旋的进入/保持/退出判定（纯逻辑，无 ROS 依赖）
// ============================================================
// 现场缺陷（2026-10-29 17:46，航点 3/5，PID 143963）
// ------------------------------------------------------------
//   bridge 日志（一次导航目标里 5 次抖动）：
//     7166.79 [ACKERMANN-STOP] 低速命令归零: vx=0.0046 wz=-0.1129 (R=0.041m)
//     7166.94 [MODE-REQUEST] reason=SPIN_INTENT 0x01 -> 0x04
//     7167.84 ACTIVE_04
//     7168.44 [SPIN] 旋转结束 (vx=0.0000) -> 准备切回 0x01     ← 只 0.6 s
//     7169.34 ACTIVE_01
//     7169.44 SPIN_INTENT 又来 …
//   共 5 次 0x04 进出；controller_server 同期报
//     Failed to make progress  →  ABORTED
//
// 根因（两条，都是本文件要解决的）
// ------------------------------------------------------------
// ① **短暂零速被当成"整次旋转结束"**
//    旧判据：连续 spin_exit_confirm_frames(=2) 帧无旋转意图 ⇒ 退出 0x04。
//    20 Hz 下 2 帧只有 100 ms。而"一次模式切换"要 0.6~1.2 s
//    （停稳 400 ms + 静默 250 ms + 确认），于是
//        切进去 → 指令抖一下 → 立刻切出来 → 又要切进去
//    净转角几乎为零，5 s 内位移 < 0.10 m ⇒ SimpleProgressChecker 判死。
//
// ② **确认模式后重放了过期指令**
//    切 0x04 期间 caching 的 pending_spin_wz_ 是 1 秒前的意图；
//    确认后原样重放 ⇒ 可能朝已经不需要的方向转。
//
// 正确语义（本文件的判据）
// ------------------------------------------------------------
//   · 零速 ⇒ **立即停车**（target_vz=0），但**不退出 0x04**；
//   · 退出 0x04 要等 zero_hold_sec（默认 1.5 s）确认"真的不再转了"；
//   · 收到明显前进命令 ⇒ 立即退出（这是 Nav2 RotationShim→MPPI 的正常切换）；
//   · 取消 / 急停 / TF 失效 ⇒ 立即停车并退出，原因明确；
//   · 单次旋转有硬超时 max_spin_sec（防止一直原地摆）;
//   · 确认 0x04 后只执行"仍然新鲜"的指令，过期的一律作废保持零速。
//
// 每次退出都必须带明确原因（YAW_REACHED / CANCEL / CMD_STALE / TF_STALE /
// SAFETY_TIMEOUT / FORWARD_CMD / ESTOP），并带上会话号，
// 这样才能判断"后面的切换是同一次控制抖动，还是导航失败后的恢复行为"。
#ifndef MANDA_MOTION_INTERFACES__SPIN_CONTROL_HPP_
#define MANDA_MOTION_INTERFACES__SPIN_CONTROL_HPP_

#include <cmath>
#include <string>

namespace manda_motion
{

// ------------------------------------------------------------
// 退出原因
// ------------------------------------------------------------
enum class SpinExitReason
{
  None = 0,
  /// 上层显式声明"角度已到位"（由协调器按新鲜位姿确认后调用 ReleaseMotionOwner
  /// 或发零速 + return_to_mode_01）。**桥自己绝不根据位姿判断到位。**
  YawReached,
  /// 上层取消（动作 cancel / 人工撤销）
  Cancel,
  /// 旋转指令长时间不再出现（> zero_hold_sec）⇒ 认为这次旋转结束
  CmdStale,
  /// 定位链失效：继续转就是盲转，必须停
  TfStale,
  /// 单次旋转超过 max_spin_sec 硬超时
  SafetyTimeout,
  /// 收到明显前进命令（Nav2 RotationShim → MPPI 的正常切换）
  ForwardCmd,
  /// 急停 / 人工接管
  Estop,
  /// 底盘自行回到 0x01（固件超时等）
  VcuLeftSpin,
};

inline const char * spinExitReasonName(SpinExitReason r)
{
  switch (r) {
    case SpinExitReason::YawReached: return "YAW_REACHED";
    case SpinExitReason::Cancel: return "CANCEL";
    case SpinExitReason::CmdStale: return "CMD_STALE";
    case SpinExitReason::TfStale: return "TF_STALE";
    case SpinExitReason::SafetyTimeout: return "SAFETY_TIMEOUT";
    case SpinExitReason::ForwardCmd: return "FORWARD_CMD";
    case SpinExitReason::Estop: return "ESTOP";
    case SpinExitReason::VcuLeftSpin: return "VCU_LEFT_SPIN";
    case SpinExitReason::None: break;
  }
  return "NONE";
}

// ------------------------------------------------------------
// 参数
// ------------------------------------------------------------
struct SpinHoldConfig
{
  /// 旋转指令新鲜期（秒）。切换 0x04 期间缓存的 wz 若比它旧，
  /// 确认后**不得重放**（宁可不转，也不能朝过期方向转）。
  double cmd_fresh_sec{0.35};
  /// 零速保持多久才认定"这次旋转结束"（秒）。
  /// 必须显著大于一次模式切换的耗时（约 0.65~1.2 s），
  /// 否则会退化成"切进去→抖一下→切出来"的死循环。
  double zero_hold_sec{1.5};
  /// 单次旋转硬超时（秒）。防"一直原地摆"被当成有进展。
  double max_spin_sec{30.0};
};

// ------------------------------------------------------------
// 每拍的输入
// ------------------------------------------------------------
struct SpinHoldInput
{
  bool have_spin_intent{false};    ///< 本拍 |wz|>=enter 且 |vx|<=eps
  bool forward_intent{false};      ///< 本拍有明显前进（|vx| > eps）
  bool cancel{false};              ///< 上层显式取消
  bool estop{false};               ///< 急停 / 人工接管
  bool tf_stale{false};            ///< 定位链失效
  bool vcu_left_spin{false};       ///< 底盘自己回到 0x01
  /// 距**上次有效旋转意图**的秒数（从未收到则给一个很大的值）
  double since_last_spin_intent_sec{1e9};
  /// 已处于 ACTIVE_04 的秒数
  double since_active_sec{0.0};
};

struct SpinHoldOutput
{
  /// 本拍是否允许下发旋转角速度
  bool allow_spin{false};
  /// 是否请求退出 0x04（true 时调用方必须走 return-to-01 完整时序）
  bool request_exit{false};
  SpinExitReason reason{SpinExitReason::None};
  /// 人可读说明（写日志用；不含 float，避免格式化歧义）
  std::string why;
};

/// 决定"本拍能不能继续转 / 要不要退出 0x04"。
///
/// ★ 关键语义：**零速不等于结束** ★
///   have_spin_intent=false 时 allow_spin=false（立刻停车），但
///   request_exit 只有在 since_last_spin_intent_sec > zero_hold_sec 时才为真。
///   这就是"停车与退出分开处理"。
inline SpinHoldOutput decideSpinHold(
  const SpinHoldInput & in, const SpinHoldConfig & cfg)
{
  SpinHoldOutput out;

  // ---- 1) 立即退出类：安全优先，先判 ----
  if (in.estop) {
    out.request_exit = true;
    out.reason = SpinExitReason::Estop;
    out.why = "急停/人工接管";
    return out;
  }
  if (in.cancel) {
    out.request_exit = true;
    out.reason = SpinExitReason::Cancel;
    out.why = "上层取消旋转";
    return out;
  }
  if (in.tf_stale) {
    out.request_exit = true;
    out.reason = SpinExitReason::TfStale;
    out.why = "定位链失效，继续旋转等于盲转";
    return out;
  }
  if (in.vcu_left_spin) {
    out.request_exit = true;
    out.reason = SpinExitReason::VcuLeftSpin;
    out.why = "底盘自行离开 0x04";
    return out;
  }

  // ---- 2) 正常切换：收到前进命令 ⇒ 旋转阶段结束 ----
  //   Nav2 RotationShim 转完后会把控制权交回 MPPI，第一帧就会带 vx，
  //   这是**唯一**能自动识别"这一段转完了"的信号。
  if (in.forward_intent) {
    out.request_exit = true;
    out.reason = SpinExitReason::ForwardCmd;
    out.why = "收到前进命令，旋转阶段结束";
    return out;
  }

  // ---- 3) 本拍有旋转意图：继续转 ----
  if (in.have_spin_intent) {
    out.allow_spin = true;
    out.reason = SpinExitReason::None;
    return out;
  }

  // ---- 4) 本拍没有旋转意图：立即停车，但不急着退出 ----
  out.allow_spin = false;
  const double hold = (cfg.zero_hold_sec > 0.0) ? cfg.zero_hold_sec : 0.0;
  if (in.since_last_spin_intent_sec > hold) {
    out.request_exit = true;
    out.reason = SpinExitReason::CmdStale;
    out.why = "旋转指令已停超过保持窗口，认定本次旋转结束";
    return out;
  }
  out.why = "零速保持中（不退出 0x04，等后续指令）";
  return out;
}

/// 硬超时单独判，便于调用方在"有意图但转不动"时也能退出。
inline bool spinExceededMaxDuration(
  const SpinHoldInput & in, const SpinHoldConfig & cfg)
{
  return cfg.max_spin_sec > 0.0 && in.since_active_sec > cfg.max_spin_sec;
}

// ------------------------------------------------------------
// 指令新鲜度
// ------------------------------------------------------------
/// 切换 0x04 期间缓存的旋转指令，确认后是否仍可执行。
/// since_cmd_sec < 0 表示"从未收到过" ⇒ 不可执行（必须等新指令）。
inline bool spinCommandStillValid(
  double since_cmd_sec, const SpinHoldConfig & cfg)
{
  if (!(since_cmd_sec >= 0.0)) {
    return false;                       // 从未收到
  }
  return since_cmd_sec <= std::max(0.0, cfg.cmd_fresh_sec);
}

// ------------------------------------------------------------
// 进入去抖（同一次旋转只进一次准备状态）
// ------------------------------------------------------------
struct SpinEnterConfig
{
  int confirm_frames{3};                ///< 连续 N 帧旋转意图才申请切 0x04
};

struct SpinEnterState
{
  int streak{0};
  bool armed{true};                     ///< false = 本次会话已申请过，不再重复申请
};

struct SpinEnterOutput
{
  bool request_enter{false};            ///< 是否发起 0x01→0x04
  int streak{0};
};

/// 连续 confirm_frames 帧旋转意图 ⇒ 只发起**一次**进入请求。
/// 回到 ACTIVE_01 后需调用 rearmSpinEnter() 才能再次进入。
inline SpinEnterOutput updateSpinEnter(
  SpinEnterState & st, bool have_spin_intent, const SpinEnterConfig & cfg)
{
  SpinEnterOutput out;
  if (!st.armed) {
    out.streak = st.streak;
    return out;                         // 本次会话已申请过，忽略后续意图
  }
  if (!have_spin_intent) {
    st.streak = 0;
    out.streak = 0;
    return out;
  }
  ++st.streak;
  out.streak = st.streak;
  const int need = (cfg.confirm_frames > 0) ? cfg.confirm_frames : 1;
  if (st.streak >= need) {
    st.streak = 0;
    st.armed = false;                   // 已发起，等回到 ACTIVE_01 再复位
    out.request_enter = true;
    out.streak = 0;
  }
  return out;
}

inline void rearmSpinEnter(SpinEnterState & st)
{
  st.streak = 0;
  st.armed = true;
}

}  // namespace manda_motion

#endif  // MANDA_MOTION_INTERFACES__SPIN_CONTROL_HPP_
