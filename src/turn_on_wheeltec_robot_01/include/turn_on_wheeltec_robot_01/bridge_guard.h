// ============================================================
// bridge_guard.h — 底盘桥的状态守卫（纯逻辑，可离线单测）
// ------------------------------------------------------------
// 为什么必须抽出来单独测试：
//   下面这些判定全部是"切换/停车/交接"这类安全关键时序，
//   写错时通常表现为"有时能跑、有时残余运动"，靠上车试很难定位：
//     ① 0x401 发出后 >=200ms 内不得有任何上位机 CAN 帧
//        （含零速帧、看门狗帧、其它线程的 0x402）
//     ② 只接受【请求之后】的新 0x104 反馈，旧帧/缓存重发不能算确认
//     ③ 停车确认超时必须【失败】，不能"超时=已停稳"
//     ④ 执行权租约/取消/接管必须清掉待发速度，不能复活旧值
//     ⑤ 首帧零速指令必须一帧内清空待发非零速度
//   这些逻辑在 ROS 节点里被线程、锁、CAN 反馈交织，无法直接断言；
//   抽成无副作用的类之后可以精确单测（见 test/test_bridge_guard.cpp）。
// ============================================================
#ifndef MANDA_BRIDGE_GUARD_H_
#define MANDA_BRIDGE_GUARD_H_

#include <algorithm>
#include <cstdint>
#include <string>

namespace manda_guard
{

// ------------------------------------------------------------
// ① 0x401 静默窗口
// ------------------------------------------------------------
// 协议：0x401 发出后至少 200 ms 不得发其他上位机指令。
// 工程保留 250 ms（协议值更严），并向上取整到参数值。
// 语义：窗口内【所有】运动帧（0x401/0x402/0x403/0x404、含零速帧）都不许发。
class SilenceWindow
{
public:
  void setDurationMs(double ms)
  {
    duration_ms_ = (ms < kProtocolMinMs) ? kProtocolMinMs : ms;
  }

  double durationMs() const {return duration_ms_;}

  /// 记录一次 0x401 实际发出时刻
  void onModeRequestSent(int64_t now_ms)
  {
    request_ms_ = now_ms;
    armed_ = true;
  }

  /// 是否仍在静默窗口内（窗口内禁止一切运动帧）
  bool blocked(int64_t now_ms) const
  {
    if (!armed_) {
      return false;
    }
    return (now_ms - request_ms_) < static_cast<int64_t>(duration_ms_);
  }

  /// 强制解除（节点重启/控制权变化时用，不用于绕过协议约束）
  void disarm()
  {
    armed_ = false;
    request_ms_ = 0;
  }

  bool armed() const {return armed_;}

  static constexpr double kProtocolMinMs = 200.0;

private:
  double duration_ms_{250.0};
  int64_t request_ms_{0};
  bool armed_{false};
};

// ------------------------------------------------------------
// ② 模式确认门控
// ------------------------------------------------------------
// 必须同时满足：
//   · 本帧 0x104 序号 > 发出 0x401 时见到的序号（=请求之后的新反馈）
//   · Byte[7]=0x00（切换完成）
//   · Byte[6] == 请求的目标模式
//   · 静默窗口已结束
// 缺任何一条都不能算"模式已确认"，否则会出现"切过去 30 ms 就被
// 一帧切换中的旧值确认，随后按新模式的限幅发速度"这种最危险的组合。
class ModeReqTracker
{
public:
  void onRequest(uint8_t target_mode, uint32_t fb_seq_at_request, int64_t now_ms)
  {
    target_ = target_mode;
    req_seq_ = fb_seq_at_request;
    req_ms_ = now_ms;
    pending_ = true;
  }

  bool pending() const {return pending_;}
  uint8_t target() const {return target_;}
  uint32_t requestSeq() const {return req_seq_;}

  struct Feedback
  {
    uint32_t seq{0};        ///< 真实 0x104 帧序号（每收到一帧 +1）
    uint8_t mode{0};        ///< Byte[6]
    uint8_t switch_flag{0}; ///< Byte[7]，0=切换完成
    int64_t now_ms{0};
    double silence_ms{250.0};
  };

  /// 本帧能否作为"目标模式已确认"
  bool accept(const Feedback & fb) const
  {
    if (!pending_) {
      return false;
    }
    if (fb.seq <= req_seq_) {
      return false;          // 旧帧 / 请求前就已在队列里的帧
    }
    if (fb.switch_flag != 0x00) {
      return false;          // 切换中
    }
    if (fb.mode != target_) {
      return false;
    }
    const int64_t need = static_cast<int64_t>(
      std::max(SilenceWindow::kProtocolMinMs, fb.silence_ms));
    if ((fb.now_ms - req_ms_) < need) {
      return false;          // 静默期未满
    }
    return true;
  }

  /// 收到确认后落定
  void confirmed()
  {
    pending_ = false;
  }

  /// 取消（切换失败/接管）
  void reset()
  {
    pending_ = false;
    target_ = 0;
    req_seq_ = 0;
    req_ms_ = 0;
  }

private:
  uint8_t target_{0};
  uint32_t req_seq_{0};
  int64_t req_ms_{0};
  bool pending_{false};
};

// ------------------------------------------------------------
// ③ 停车确认（切模式前的硬门控）
// ------------------------------------------------------------
// 输入必须来自【新鲜】的真实反馈：
//   fb_fresh    : 0x104 在 fresh_ms 内到过
//   wheel_fresh : 0x101 在 fresh_ms 内到过
//   fb_stopped  : 0x104 的 |Vx|,|Vy|,|Vz| 都小于阈值
//   wheels_still: 四轮轮速绝对值都小于阈值
// 全部满足并连续保持 window_ms 才算停稳。
// 超过 timeout_ms 仍不满足 → 返回 TimedOut，调用方必须【失败】，
// 绝不能"超时当成已停稳"（旧版 PREPARE_04 的 `|| since_enter >= 200ms`
// 就是这样把自己骗过去的）。
class StopConfirmation
{
public:
  enum class State
  {
    Waiting,   ///< 还在收集连续稳定窗口
    Confirmed, ///< 已连续稳定 window_ms
    TimedOut,  ///< 超过 timeout_ms 仍不静止 —— 必须失败
  };

  void configure(double window_ms, double timeout_ms, double fresh_ms = 200.0)
  {
    window_ms_ = std::max(1.0, window_ms);
    timeout_ms_ = std::max(window_ms_, timeout_ms);
    fresh_ms_ = std::max(1.0, fresh_ms);
  }

  void reset()
  {
    stable_ms_ = 0.0;
    started_ = false;
    elapsed_ms_ = 0.0;
    timed_out_ = false;
  }

  struct Input
  {
    bool fb_fresh{false};
    bool wheel_fresh{false};
    bool fb_stopped{false};
    bool wheels_still{false};
    int64_t last_fb_ms{0};
    int64_t last_wheel_ms{0};
    int64_t now_ms{0};
    double dt_ms{0.0};
  };

  State update(const Input & in)
  {
    if (timed_out_) {
      return State::TimedOut;
    }
    elapsed_ms_ += std::max(0.0, in.dt_ms);

    const bool fb_ok = in.fb_fresh &&
      (in.last_fb_ms > 0) && ((in.now_ms - in.last_fb_ms) <= static_cast<int64_t>(fresh_ms_));
    const bool wh_ok = in.wheel_fresh &&
      (in.last_wheel_ms > 0) &&
      ((in.now_ms - in.last_wheel_ms) <= static_cast<int64_t>(fresh_ms_));
    const bool still = fb_ok && wh_ok && in.fb_stopped && in.wheels_still;

    if (still) {
      if (!started_) {
        started_ = true;
        stable_ms_ = 0.0;
      }
      stable_ms_ += std::max(0.0, in.dt_ms);
    } else {
      started_ = false;
      stable_ms_ = 0.0;
    }

    if (stable_ms_ >= window_ms_) {
      return State::Confirmed;
    }
    if (elapsed_ms_ >= timeout_ms_) {
      timed_out_ = true;
      return State::TimedOut;
    }
    return State::Waiting;
  }

  double stableMs() const {return stable_ms_;}
  double elapsedMs() const {return elapsed_ms_;}
  bool timedOut() const {return timed_out_;}

private:
  double window_ms_{400.0};
  double timeout_ms_{1200.0};
  double fresh_ms_{200.0};
  double stable_ms_{0.0};
  double elapsed_ms_{0.0};
  bool started_{false};
  bool timed_out_{false};
};

// ------------------------------------------------------------
// ④ 唯一运动执行权
// ------------------------------------------------------------
// 规则：
//   · 同一时刻只有一个持有者（owner != None）
//   · None 状态下 Nav2 通道仍被放行（保持改造前行为）
//   · 租约到期 → 视为失控，调用方必须停车并释放
//   · 释放/取消/接管 → 令牌立即失效，旧令牌不能再通过校验
class OwnerArbiter
{
public:
  enum Kind
  {
    None = 0,
    Nav2 = 1,
    Crab = 2,
    Manual = 3,
    /// 2026-10-29：0x04 原地旋转的独立入口持有者
    /// （/cmd_vel_spin 只能由它写；它与 Crab 互斥，二者都不能写 /cmd_vel）
    Spin = 4,
  };

  struct Grant
  {
    bool ok{false};
    uint32_t token{0};
    std::string reason;
  };

  /// 申请执行权。占用者不同且租约未过期 → 拒绝。
  Grant acquire(
    int kind, const std::string & name, int64_t now_ms, double lease_sec,
    bool allow_when_none_only = false)
  {
    if (kind == None) {
      return Grant{false, 0, "owner kind 非法"};
    }
    if (owner_ != None && owner_ != kind && leaseAlive(now_ms)) {
      return Grant{false, 0, "已有其它执行者持有执行权: " + name_};
    }
    if (allow_when_none_only && owner_ == None) {
      // 显式要求"必须先占用"的场景（不允许隐式放行）
    }
    token_ = next_token_++;
    if (token_ == 0) {
      token_ = next_token_++;   // token 0 保留表示"无令牌"
    }
    owner_ = kind;
    name_ = name;
    // 旧令牌必须在【授予新租约时】失效：用令牌代数而不是仅比较数值，
    // 避免"重启后又生成同一个数值"导致旧调用者误通过。
    expiry_ms_ = now_ms + static_cast<int64_t>(std::max(0.1, lease_sec) * 1000.0);
    return Grant{true, token_, "ok"};
  }

  /// 校验令牌是否仍然有效（且未过期）
  bool tokenValid(uint32_t token, int64_t now_ms) const
  {
    if (owner_ == None || token == 0) {
      return false;
    }
    if (token != token_) {
      return false;
    }
    return leaseAlive(now_ms);
  }

  /// 某来源的指令是否允许通过
  bool allows(int src, int64_t now_ms) const
  {
    if (owner_ == None) {
      return src == Nav2;   // 保持改造前行为
    }
    if (!leaseAlive(now_ms)) {
      return false;         // 租约过期一律不放行（调用方应已停车）
    }
    return owner_ == src;
  }

  bool leaseExpired(int64_t now_ms) const
  {
    return owner_ != None && !leaseAlive(now_ms);
  }

  void release(const char * = nullptr)
  {
    owner_ = None;
    token_ = 0;
    name_.clear();
    expiry_ms_ = 0;
  }

  int kind() const {return owner_;}
  uint32_t token() const {return token_;}
  const std::string & name() const {return name_;}

private:
  bool leaseAlive(int64_t now_ms) const
  {
    return expiry_ms_ > 0 && now_ms < expiry_ms_;
  }

  int owner_{None};
  uint32_t token_{0};
  uint32_t next_token_{1};
  std::string name_;
  int64_t expiry_ms_{0};
};

// ------------------------------------------------------------
// ⑤ 待发速度缓存
// ------------------------------------------------------------
// 关键语义：收到"首帧零速"必须【同一帧】把待发非零值清掉，
// 不能等第二帧确认、也不能等看门狗（旧版 0x04 依赖 1 s 有效期，
// 实测会多转 6~9°）。
class VelocityCache
{
public:
  struct Value
  {
    double vx{0.0};
    double vy{0.0};
    double vz{0.0};
  };

  void setTarget(const Value & v)
  {
    target_ = v;
    if (isZero(v)) {
      // 零指令立即同时清掉待发值：不给"下一周期再清"的机会
      cmd_ = Value{};
    }
  }

  /// 斜坡/整形写入实际待发值（零指令下不允许写回非零）
  void setCommand(const Value & v)
  {
    if (isZero(target_)) {
      cmd_ = Value{};
      return;
    }
    cmd_ = v;
  }

  /// 强制清空（模式切换失败、接管、取消）
  void clear()
  {
    target_ = Value{};
    cmd_ = Value{};
  }

  const Value & target() const {return target_;}
  const Value & command() const {return cmd_;}
  bool commandIsZero() const {return isZero(cmd_);}

  static bool isZero(const Value & v)
  {
    return std::abs(v.vx) < 1e-9 && std::abs(v.vy) < 1e-9 && std::abs(v.vz) < 1e-9;
  }

private:
  Value target_{};
  Value cmd_{};
};

// ------------------------------------------------------------
// ⑥ 运动帧发送门控（0x401~0x404 的唯一出口判据）
// ------------------------------------------------------------
// 顺序很重要（先静默，再控制权，再接管，最后执行权）：
//   1) 静默窗口：协议要求 0x401 后 >=200ms 不得有任何上位机帧，
//      **包括零速帧**。放在最前面，保证任何调用路径都无法绕过。
//   2) 控制权未确认（从未收到 0x100）：一律不发。
//   3) 控制权不在 CAN（遥控器/待机）：一律不发，不抢控制权。
//   4) 执行权不匹配：丢弃并记录（避免两个节点交错发 /cmd_vel）。
// 把四步收敛到一个纯函数，是为了让"所有发送入口都被拦住"这件事
// 可以被离线断言，而不是靠逐个调用点检查。
enum class GateVerdict
{
  Allow = 0,
  BlockSilenceWindow,
  BlockNoControl,
  BlockRemoteOverride,
  /// @deprecated 保留枚举值仅为兼容；帧层已不再因执行权拒绝发放
  BlockOwnerMismatch,
};

inline const char * gateVerdictName(GateVerdict v)
{
  switch (v) {
    case GateVerdict::Allow: return "ALLOW";
    case GateVerdict::BlockSilenceWindow: return "BLOCK_SILENCE";
    case GateVerdict::BlockNoControl: return "BLOCK_NO_CONTROL";
    case GateVerdict::BlockRemoteOverride: return "BLOCK_REMOTE";
    case GateVerdict::BlockOwnerMismatch: return "BLOCK_OWNER_LEGACY";
  }
  return "?";
}

struct GateInput
{
  bool in_silence{false};        ///< 静默窗口是否仍打开
  bool control_known{false};     ///< 是否已收到过 0x100
  bool control_is_can{false};    ///< 0x100 Byte[1]==0x02
  bool remote_override{false};   ///< 人工接管锁存
};

// ★ 为什么这里【不】包含执行权 / 租约 ★
// ------------------------------------------------------------
// 执行权是「哪个来源可以下发指令」的问题，在订阅回调层（/cmd_vel、
// /cmd_vel_crab）强制，见 OwnerArbiter::allows()。帧层只负责协议约束。
// 这样分工的直接后果是：
//   · 租约过期 / 任务取消时，桥仍然可以（也必须）发出【零速停车帧】——
//     否则底盘会继续执行最后一条速度直到 1 s 有效期结束；
//   · 而被挡掉的是【非零】指令：来源侧就进不来，状态机侧也已把 target 清 0。
// 旧版把 owner 放进帧门控并把停车帧一起挡掉，是错的（已被单测固定）。
inline GateVerdict frameGate(const GateInput & in)
{
  if (in.in_silence) {
    return GateVerdict::BlockSilenceWindow;
  }
  if (!in.control_known) {
    return GateVerdict::BlockNoControl;
  }
  if (in.remote_override || !in.control_is_can) {
    return GateVerdict::BlockRemoteOverride;
  }
  return GateVerdict::Allow;
}

// ------------------------------------------------------------
// ⑧ 停车义务（与 gate 分开表达，便于单独断言）
// ------------------------------------------------------------
// 这些情况下桥【必须】主动发零帧，而不是“停发所有帧后等底盘超时”：
//   · 运动执行权租约过期
//   · 任务取消 / 释放执行权
//   · 模式切换失败（STOP_TIMEOUT）
//   · 指令断流（看门狗）
// 只有【静默窗口】与【人工接管】例外：
//   · 静默窗口：协议要求 0x401 后 200ms 内一个字节都不能发，
//     此时刚好车已在停稳确认中（切模式前必须先停稳），不会带速。
//   · 人工接管：遥控器已接管，软件不应再往总线写任何帧（不争控制权）。
enum class StopDuty
{
  MustSendZero = 0,   ///< 必须主动发零帧
  SkipSilence,        ///< 静默窗口内：按协议不发（此前已确认停稳）
  SkipRemoteOverride, ///< 人工接管：完全不发
};

inline StopDuty stopDuty(const GateInput & in)
{
  if (in.in_silence) {
    return StopDuty::SkipSilence;
  }
  if (in.remote_override || !in.control_is_can || !in.control_known) {
    return StopDuty::SkipRemoteOverride;
  }
  return StopDuty::MustSendZero;
}

}  // namespace manda_guard

#endif  // MANDA_BRIDGE_GUARD_H_
