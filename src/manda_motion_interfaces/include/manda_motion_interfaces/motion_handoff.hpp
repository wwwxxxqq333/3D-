// Copyright 2026 manda
//
// 运动交接的纯逻辑判定 —— 跨包唯一真源，无 ROS 依赖，可离线单测
// ============================================================
// 这里放两组判定，都是"写错了只有上真车才发现"的那类：
//
//   ① spinChannelEntry()   —— 自研 Spin 的【独立速度入口】准入
//   ② evaluateHandoff()    —— 交接完成的判定（绝不"超时也算成功"）
//
// 为什么必须抽成纯函数（2026-10-29 复核意见）：
//   · 旧实现让桥"凭数值判断"某个 (vx≈0, wz≠0) 是自研 Spin 还是 Nav2，
//     这是错的：Nav2 RotationShim 也会发同样的数值，来源无法区分；
//     而且自研 Spin 自己的零速停车帧会被 velocity_smoother 的平滑零速
//     混在一起，无法区分"我要求停"和"别人发了个零"。
//   · 旧实现允许"拿不到执行权就降级为纯意图通路继续转"，
//     但拿不到执行权恰恰说明当前没有控制权，不应再发非零速度。
//   · 旧实现把"等超时"当成"交接完成"，只保留上一次的结果码，
//     于是桥没回到 0x01 也会回报成功，上层随即发出的模式切换被丢弃。
//
// 现在的语义（两条都是硬规则）：
//   · 独立入口 + 执行权独占：/cmd_vel_spin 只有 SPIN 持有者能写，
//     独占期间 /cmd_vel（Nav2 / 平滑器）一律丢弃；持有者自己的零速
//     立即生效（不清空、不等待、不被别人的零速顶掉）。
//   · 交接完成 = 新鲜反馈 + 期望 stage + owner 已交还；其余一律失败。
// ============================================================

#ifndef MANDA_MOTION_INTERFACES__MOTION_HANDOFF_HPP_
#define MANDA_MOTION_INTERFACES__MOTION_HANDOFF_HPP_

#include <cmath>
#include <cstdio>
#include <string>

namespace manda_motion
{

// ------------------------------------------------------------
// 与 MotionState.msg / 桥的 MotionState 枚举**同值**的常量
// ------------------------------------------------------------
// 为什么在这里重复定义而不是 include msg 头：
//   本头要能在纯离线单测里使用（不依赖 rosidl 生成代码）。
//   数值必须与以下两处完全一致：
//     manda_motion_interfaces/msg/MotionState.msg  (STAGE_ACTIVE_01 / OWNER_NONE / OWNER_SPIN)
//     turn_on_wheeltec_robot_01 的 MotionState 枚举
//   单测 test_motion_handoff 会把它们与实际 msg 常量做静态断言。
constexpr unsigned kStageActive01 = 3;   ///< STAGE_ACTIVE_01
constexpr unsigned kStageActive04 = 6;   ///< STAGE_ACTIVE_04
constexpr unsigned kOwnerNone = 0;       ///< OWNER_NONE
constexpr unsigned kOwnerNav2 = 1;       ///< OWNER_NAV2
constexpr unsigned kOwnerCrab = 2;       ///< OWNER_CRAB
constexpr unsigned kOwnerSpin = 4;       ///< OWNER_SPIN（2026-10-29 新增）

/// A mode request must stay bound to the owner kind that acquired it.
/// A zero token is the legacy, owner-free Ackermann request only.
inline bool ownerMatchesRequestedMode(
  unsigned owner, unsigned token, unsigned requested_mode)
{
  if (token == 0) {
    return owner == kOwnerNone && requested_mode == 0x01;
  }
  const unsigned required =
    requested_mode == 0x02 ? kOwnerCrab :
    requested_mode == 0x04 ? kOwnerSpin : kOwnerNav2;
  return owner == required;
}

// ============================================================
// ① 申请运动执行权的准入（模式请求之前的第一道门）
// ------------------------------------------------------------
// 调用方：桥的 handleAcquireOwner。
// 语义：返回 allow=false ⇒ 服务直接拒绝，**不进入任何 PREPARE_* 状态**，
//       因此不会发 0x401、不会切模式、也不会产生任何非零速度。
// ============================================================
struct OwnerGate
{
  bool allow{false};
  std::string reason;
};

/// 申请 0x04（自研 Spin）执行权的准入
///   spin_enabled    : 桥的 enable_spin_mode（不允许请求 0x04 时为 false）
///   control_ok      : 控制权在 CAN 且非遥控接管
///   remote_override : 人工接管中
///   estop           : 硬件急停 / 故障
inline OwnerGate spinOwnerGate(
  bool spin_enabled, bool control_ok, bool remote_override, bool estop)
{
  OwnerGate g;
  if (estop) {
    g.reason = "底盘急停/故障中，拒绝授予 0x04 执行权";
    return g;
  }
  if (remote_override) {
    g.reason = "人工接管中，拒绝授予 0x04 执行权";
    return g;
  }
  if (!control_ok) {
    g.reason = "控制权未确认或不在 CAN，拒绝授予 0x04 执行权";
    return g;
  }
  if (!spin_enabled) {
    g.reason = "enable_spin_mode=false，0x04 原地旋转未启用";
    return g;
  }
  g.allow = true;
  g.reason = "ok";
  return g;
}

// ============================================================
// ② 自研 Spin 的独立速度入口准入
// ------------------------------------------------------------
// 入口话题独立（默认 /cmd_vel_spin），由执行权独占：
//   · 只有 SPIN 持有者能写（owner_ok=false ⇒ 一条都不接受，含零速）；
//   · 该入口只接受"纯旋转"：|vx|,|vy| 必须在噪声级内，
//     否则拒绝 —— 不能借这个入口在 0x04 里做平移；
//   · |wz| < wz_min 视为停车请求，**立即生效**（不经防抖计数）；
//   · 非零旋转要求 |wz| >= wz_min（桥的 spin 意图门槛）且 enable_spin_mode。
//
// 注意：零速请求在"执行权仍在我手上"时一律接受 —— 这正是
// "当前执行者自己的停车命令必须能够立即生效"。若执行权已被收回，
// 桥的状态机会自己发零速，不需要这个入口。
// ============================================================
enum class SpinEntryState
{
  Reject,      ///< 丢弃（不改变任何目标速度）
  AcceptSpin,  ///< 接受为旋转意图（非零）
  AcceptStop,  ///< 接受为停车（立即清零，不做防抖）
};

inline const char * spinEntryStateName(SpinEntryState s)
{
  switch (s) {
    case SpinEntryState::Reject: return "reject";
    case SpinEntryState::AcceptSpin: return "accept-spin";
    case SpinEntryState::AcceptStop: return "accept-stop";
  }
  return "?";
}

struct SpinEntryInput
{
  bool spin_enabled{false};    ///< 桥 enable_spin_mode
  bool owner_ok{false};        ///< 执行权确实在本次 Spin 的持有者手上（含租约）
  bool remote_override{false};
  bool estop{false};
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
  double vx_eps{0.002};        ///< 视为"无平移分量"的阈值
  double wz_min{0.05};         ///< 桥的 spin_wz_enter：低于此视为停车
};

struct SpinEntry
{
  SpinEntryState state{SpinEntryState::Reject};
  double wz{0.0};              ///< 归一化后的角速度（停车时恒为 0）
  std::string reason;
};

inline SpinEntry spinChannelEntry(const SpinEntryInput & in)
{
  SpinEntry out;
  char buf[288];

  // 急停/接管：入口一律不接受，桥的状态机会自行发零速
  if (in.estop) {
    out.reason = "底盘急停/故障：Spin 入口不接受任何指令";
    return out;
  }
  if (in.remote_override) {
    out.reason = "人工接管中：Spin 入口不接受任何指令";
    return out;
  }
  if (!in.owner_ok) {
    // 关键：无执行权时**连零速也不接受**，避免"别的来源用零速顶掉持有者"
    out.reason = "执行权不在本次 Spin 持有者：Spin 入口丢弃（含零速）";
    return out;
  }
  if (!std::isfinite(in.vx) || !std::isfinite(in.vy) || !std::isfinite(in.wz)) {
    out.reason = "非法数值(NaN/Inf)：按停车处理";
    out.state = SpinEntryState::AcceptStop;
    out.wz = 0.0;
    return out;
  }

  const bool no_translation =
    std::abs(in.vx) <= std::abs(in.vx_eps) && std::abs(in.vy) <= std::abs(in.vx_eps);
  const double wz_min = std::max(1e-6, std::abs(in.wz_min));
  const bool wants_stop = std::abs(in.wz) < wz_min;

  if (wants_stop && no_translation) {
    // 停车请求：立即生效，不受 enable_spin_mode / 防抖帧数影响
    out.state = SpinEntryState::AcceptStop;
    out.wz = 0.0;
    out.reason = "停车请求（持有者自己的零速，立即生效）";
    return out;
  }

  if (!no_translation) {
    std::snprintf(buf, sizeof(buf),
      "Spin 入口只接受纯旋转，收到平移分量 (vx=%.3f, vy=%.3f) ⇒ 拒绝",
      in.vx, in.vy);
    out.reason = buf;
    return out;
  }

  if (!in.spin_enabled) {
    out.reason = "enable_spin_mode=false ⇒ 非零旋转意图被拒绝";
    return out;
  }

  out.state = SpinEntryState::AcceptSpin;
  out.wz = in.wz;                 // ★ 必须带出角速度：漏了就会静默变成 0
  std::snprintf(buf, sizeof(buf), "接受旋转意图 wz=%.3f（>= %.3f）", in.wz, wz_min);
  out.reason = buf;
  return out;
}

// ============================================================
// ③ 交接完成判定（模式恢复 / 执行权交还）
// ------------------------------------------------------------
// 硬规则：
//   · 反馈必须**新鲜**。旧实现从缓存里读 stage/owner，
//     桥掉线后缓存还留着 ACTIVE_01 ⇒ 假成功。
//   · 必须同时满足 stage==want_stage 且 owner==want_owner。
//   · 超时一律 Failed，**绝不**返回 Done，也不保留上一次的结果码。
// ============================================================
enum class HandoffState
{
  Done,     ///< 交接已完成
  Waiting,  ///< 仍在预算内，继续等
  Failed,   ///< 超时或反馈不可用 —— 调用方必须报失败
};

inline const char * handoffStateName(HandoffState s)
{
  switch (s) {
    case HandoffState::Done: return "done";
    case HandoffState::Waiting: return "waiting";
    case HandoffState::Failed: return "failed";
  }
  return "?";
}

struct HandoffInput
{
  bool state_seen{false};
  double state_age_sec{-1.0};      ///< <0 表示从未收到
  double max_state_age_sec{1.0};
  double elapsed_sec{0.0};
  double budget_sec{8.0};
  unsigned stage{0};
  unsigned owner{0};
  unsigned actual_mode{0};
  bool mode_ready{false};
};

struct HandoffResult
{
  HandoffState state{HandoffState::Waiting};
  std::string detail;

  bool done() const {return state == HandoffState::Done;}
  bool failed() const {return state == HandoffState::Failed;}
};

inline HandoffResult evaluateHandoff(
  const HandoffInput & in, unsigned want_stage, unsigned want_owner)
{
  HandoffResult r;
  char buf[320];

  const bool fresh = in.state_seen &&
    (in.state_age_sec >= 0.0) && (in.state_age_sec <= in.max_state_age_sec);

  // 新鲜反馈 + 期望状态 ⇒ 完成（这是唯一的 Done 分支）
  if (fresh && in.stage == want_stage && in.owner == want_owner) {
    r.state = HandoffState::Done;
    std::snprintf(buf, sizeof(buf),
      "交接完成：stage=%u owner=%u mode=%u（反馈 %.0f ms）",
      in.stage, in.owner, in.actual_mode, in.state_age_sec * 1000.0);
    r.detail = buf;
    return r;
  }

  if (in.elapsed_sec > in.budget_sec) {
    r.state = HandoffState::Failed;
    std::snprintf(buf, sizeof(buf),
      "交接失败：%.1fs 内未满足 stage=%u owner=%u"
      "（实际 stage=%u owner=%u mode=%u mode_ready=%d，反馈%s）",
      in.elapsed_sec, want_stage, want_owner,
      in.stage, in.owner, in.actual_mode,
      static_cast<int>(in.mode_ready),
      fresh ? "新鲜" : (in.state_seen ? "过期" : "未收到"));
    r.detail = buf;
    return r;
  }

  r.state = HandoffState::Waiting;
  std::snprintf(buf, sizeof(buf),
    "等待交接：stage=%u owner=%u（期望 %u/%u，已等 %.1fs / %.1fs）",
    in.stage, in.owner, want_stage, want_owner,
    in.elapsed_sec, in.budget_sec);
  r.detail = buf;
  return r;
}

// ============================================================
// ④ 释放执行权请求的幂等判定（桥侧，2026-10-29）
// ------------------------------------------------------------
// 现场缺陷（2026-10-29 15:18，PID 79757）：
//   执行器的 RELEASE 阶段每 100 ms 重发一次 ReleaseMotionOwner，
//   桥每收到一次就 enterState(PREPARE_RETURN_01)，而 enterState() 会
//     · stop_check_.reset()      → 400 ms 停稳确认窗口永远凑不满
//     · zero_frame_sent_=false   → 每拍重发零速帧
//   结果：8.1 s 里收到 81 次"释放请求已受理"，桥一直停在 stage=7，
//   执行器 8 s 预算耗尽 → code=8，把真实的"无进展"原因盖掉了。
//
// 规则（本函数就是唯一真源）：
//   · 同一个令牌的重复请求 ⇒ accept + duplicate，**绝不重新进入
//     PREPARE_RETURN_01、绝不重置停稳计时/静默窗口**；
//   · 令牌不匹配 ⇒ 拒绝，不影响当前持有者；
//   · 无人持有 ⇒ accept 但什么也不做（幂等，不产生状态迁移）；
//   · 已在 ACTIVE_01 ⇒ 直接释放执行权，不必再走切换时序。
// ============================================================
struct ReleaseDecision
{
  bool accept{false};                  ///< 服务是否返回 success
  bool start_return_sequence{false};   ///< 需要 enterState(PREPARE_RETURN_01)
  bool clear_owner_now{false};         ///< 无需切模式，直接释放执行权
  bool duplicate{false};               ///< 同一令牌的重复请求
  std::string message;
};

inline ReleaseDecision decideReleaseRequest(
  uint32_t req_token, uint32_t held_token, bool owner_none,
  bool already_releasing, bool already_active_01, bool request_return_01)
{
  ReleaseDecision d;

  // 1) 当前无人持有执行权
  // ------------------------------------------------------------
  // ★ 2026-10-29 现场缺陷（由真实服务日志抓出，不是单测能发现的）★
  //   旧写法：owner_none ⇒ accept=true，其余字段全是默认值
  //   （start_return_sequence=false、clear_owner_now=false、duplicate=false）。
  //   桥只有在 accept=false / duplicate=true / clear_owner_now=true 时才提前
  //   返回，三个条件都不满足 ⇒ 掉进"需要完整回切时序"分支 ⇒
  //   每次重复释放都重新 enterState(PREPARE_RETURN_01) 并再发一次 0x401#01。
  //   实测日志（owner 已是 NONE、stage 已是 ACTIVE_01）：
  //     270.021 释放请求已受理 (token=1)
  //     270.032 释放请求已受理 (token=1)
  //     270.042 释放请求已受理 (token=12346)     ← 陈旧令牌也照样回切
  //     270.417 [MODE] state=7  →  270.777 又回到 ACTIVE_01
  //   每次多花 ~0.7 s 并多一次 CAN 模式切换。crab_to_pose 正是会连续发
  //   释放请求的那一方（历史上有过 81 次），后果会被放大。
  //
  //   正确语义：
  //     · 无人持有 且 已在 ACTIVE_01 ⇒ 纯幂等，accept + 什么都不做；
  //     · 无人持有 但 还没回 0x01   ⇒ 仍然要回切（安全兜底：
  //       绝不能让底盘停在 0x02/0x04 且无人持有）。
  if (owner_none) {
    d.accept = true;
    if (already_active_01) {
      d.duplicate = true;      // 复用 duplicate 表示"已受理但无需动作"
      d.message = "执行权当前无人持有且已在 ACTIVE_01（幂等接受，无需动作）";
      return d;
    }
    d.start_return_sequence = true;
    d.message = "执行权无人持有但当前不在 0x01，仍执行回切";
    return d;
  }

  // 2) 令牌校验
  if (req_token == 0) {
    d.message = "缺少 token，拒绝释放请求";
    return d;
  }
  if (req_token != held_token) {
    d.message = "token 不匹配（执行权已转交或已回收），本请求不影响当前持有者";
    return d;
  }

  // 3) 同一令牌已经在释放：只回报"正在释放"，绝不重入
  if (already_releasing) {
    d.accept = true;
    d.duplicate = true;
    d.message =
      "正在释放（重复请求已忽略：不重新切换模式、不重置停稳计时），"
      "请轮询 /chassis/motion_state 的 owner==0 && stage==3";
    return d;
  }

  // 4) 已经处于 ACTIVE_01：不必走切换时序
  if (already_active_01) {
    d.accept = true;
    d.clear_owner_now = true;
    d.message = "已在 ACTIVE_01，直接释放执行权";
    return d;
  }

  // 5) 需要完整回切时序（停稳确认 → 静默 → 0x401#01 → 确认）
  d.accept = true;
  if (!request_return_01) {
    // 调用方明确要求"不回切"：直接释放，但当前模式可能不是 0x01，
    // 由调用方自行承担后果（CrabToPose 一贯传 true）。
    d.clear_owner_now = true;
    d.message = "已受理释放请求（return_to_mode_01=false，不做模式回切）";
    return d;
  }
  d.start_return_sequence = true;
  d.message =
    "已开始主动停车并切回 0x01；执行权将在 ACTIVE_01 确认后释放，"
    "请轮询 /chassis/motion_state 的 owner==0 && stage==3";
  return d;
}

}  // namespace manda_motion

#endif  // MANDA_MOTION_INTERFACES__MOTION_HANDOFF_HPP_
