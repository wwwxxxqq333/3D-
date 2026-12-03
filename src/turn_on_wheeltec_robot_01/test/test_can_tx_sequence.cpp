// 离线测试：CAN 输出帧序列（模拟 CAN 后端）
// ------------------------------------------------------------
// 与 test_bridge_guard.cpp 的区别：
//   那个测的是"单个守卫的判定"；这个测的是**按桥的真实调用顺序驱动
//   这些守卫后，最终落到 CAN 总线上的帧序列**是否安全。
//
// 模拟器（SimBridge）刻意镜像 manda_can_bridge.cpp 的调用顺序：
//   1) sendFrame 先过 manda_guard::frameGate()（静默→控制权→接管→执行权）
//   2) 状态机在 PREPARE_* 里发零速帧 → 静默窗口结束后发 0x401 → WAIT_*
//   3) 只有 mode_req_.accept() 通过才进 ACTIVE_*
//   4) ACTIVE 只发 VelocityCache::command()
//   5) 停车确认超时 → STOP_TIMEOUT，只发零速
//   6) 执行权过期/取消 → clear + 只发零速
//
// ⚠ 局限（不夸大）：这是"守卫层 + 调用顺序"的模拟，不是完整节点。
//   它证明帧序列在这些时序下是安全的，但不能替代实车 CAN 抓包。
//
// 覆盖评审要求的 5 项：
//   ① 静默窗口内没有其它发送线程插入指令（含零速帧）
//   ② 停车超时 / 模式确认超时后没有非零速度
//   ③ 旧反馈不能激活新模式
//   ④ 租约过期、取消后旧指令不能恢复
//   ⑤ 首帧停车立即清除待发速度
#include "turn_on_wheeltec_robot_01/bridge_guard.h"
#include "turn_on_wheeltec_robot_01/motion_policy.h"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace manda_guard;
using Grant = OwnerArbiter::Grant;

static int g_failures = 0;

static void check(bool cond, const std::string & what)
{
  std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what.c_str());
  if (!cond) {
    ++g_failures;
  }
}

// ------------------------------------------------------------
// 帧
// ------------------------------------------------------------
struct Frame
{
  uint32_t id{0};
  double vx{0.0};
  double vy{0.0};
  double vz{0.0};
  int64_t t_ms{0};
  uint8_t mode_byte{0};    // 0x401 的 Byte0

  bool isMotion() const {return id == 0x401 || id == 0x402 || id == 0x403 || id == 0x404;}
  bool is401() const {return id == 0x401;}
  bool is402() const {return id == 0x402;}
  bool isZero402() const
  {
    return id == 0x402 && std::abs(vx) < 1e-9 && std::abs(vy) < 1e-9 && std::abs(vz) < 1e-9;
  }
  bool isNonZero402() const {return id == 0x402 && !isZero402();}
};

// ------------------------------------------------------------
// 模拟桥
// ------------------------------------------------------------
class SimBridge
{
public:
  SimBridge()
  {
    silence_.setDurationMs(250.0);
    stop_.configure(400.0, 1200.0, 200.0);
    owner_grant_ = arb_.acquire(OwnerArbiter::Crab, "crab", 0, 100.0);
    token_ = owner_grant_.token;
  }

  // ---- 控制权 ----
  void onControlFrame(uint8_t ctrl, int64_t now)
  {
    control_known_ = true;
    control_mode_ = ctrl;
    remote_ = (ctrl != 0x02);
    now_ = now;
  }

  void tick(int64_t now, double dt_ms = 100.0)
  {
    now_ = now;
    dt_ms_ = dt_ms;
  }

  // ---- 发送（唯一出口：只做协议门控，不含执行权）----
  bool send(const Frame & f)
  {
    GateInput in;
    in.in_silence = silence_.blocked(now_);
    in.control_known = control_known_;
    in.control_is_can = (control_mode_ == 0x02);
    in.remote_override = remote_;
    const auto v = frameGate(in);
    last_verdict_ = v;
    if (v != GateVerdict::Allow) {
      ++blocked_;
      return false;
    }
    bus_.push_back(f);
    return true;
  }

  // ---- 来源层：非零指令必须过执行权 ----
  // 这是真实桥的强制点（cmdVelCallback / cmdVelCrabCallback），
  // 与帧层门控分开，保证"租约过期仍能发停车零帧"。
  bool submitFromSource(int src, double vx, double vy, double vz)
  {
    const bool is_zero = std::abs(vx) < 1e-9 && std::abs(vy) < 1e-9 &&
      std::abs(vz) < 1e-9;
    if (!is_zero && !arb_.allows(src, now_)) {
      ++source_rejected_;
      return false;
    }
    return send402(vx, vy, vz);
  }

  bool send401(uint8_t mode)
  {
    Frame f;
    f.id = 0x401;
    f.mode_byte = mode;
    f.t_ms = now_;
    if (!send(f)) {
      return false;
    }
    silence_.onModeRequestSent(now_);
    mode_req_.onRequest(mode, fb_seq_, now_);
    return true;
  }

  bool send402(double vx, double vy, double vz)
  {
    Frame f;
    f.id = 0x402;
    f.vx = vx;
    f.vy = vy;
    f.vz = vz;
    f.t_ms = now_;
    return send(f);
  }

  // ---- 反馈 ----
  void onFeedback(uint8_t mode, uint8_t flag)
  {
    ++fb_seq_;
    ModeReqTracker::Feedback fb;
    fb.seq = fb_seq_;
    fb.mode = mode;
    fb.switch_flag = flag;
    fb.now_ms = now_;
    fb.silence_ms = silence_.durationMs();
    fb_mode_ = mode;
    fb_flag_ = flag;
  }

  bool modeAccepted() const
  {
    ModeReqTracker::Feedback fb;
    fb.seq = fb_seq_;
    fb.mode = fb_mode_;
    fb.switch_flag = fb_flag_;
    fb.now_ms = now_;
    fb.silence_ms = silence_.durationMs();
    return mode_req_.accept(fb);
  }

  // ---- 停车确认 ----
  StopConfirmation::State stopUpdate(bool stopped)
  {
    StopConfirmation::Input in;
    in.fb_fresh = true;
    in.wheel_fresh = true;
    in.fb_stopped = stopped;
    in.wheels_still = stopped;
    in.last_fb_ms = now_;
    in.last_wheel_ms = now_;
    in.now_ms = now_;
    in.dt_ms = dt_ms_;
    return stop_.update(in);
  }

  // ---- 数据 ----
  const std::vector<Frame> & bus() const {return bus_;}
  void clearBus() {bus_.clear();}
  size_t blockedCount() const {return blocked_;}
  SilenceWindow & silence() {return silence_;}
  ModeReqTracker & modeReq() {return mode_req_;}
  OwnerArbiter & owner() {return arb_;}
  VelocityCache & cache() {return cache_;}
  uint32_t token() const {return token_;}
  int64_t now() const {return now_;}
  void setNow(int64_t t) {now_ = t;}

private:
  SilenceWindow silence_;
  StopConfirmation stop_;
  ModeReqTracker mode_req_;
  OwnerArbiter arb_;
  VelocityCache cache_;
  VelocityCache::Value cmd_{};

  std::vector<Frame> bus_;
  size_t blocked_{0};
  size_t source_rejected_{0};
  GateVerdict last_verdict_{GateVerdict::Allow};

  bool control_known_{false};
  uint8_t control_mode_{0};
  bool remote_{false};
  uint32_t fb_seq_{0};
  uint8_t fb_mode_{0};
  uint8_t fb_flag_{1};
  int64_t now_{0};
  double dt_ms_{100.0};

  Grant owner_grant_{};
  uint32_t token_{0};
};

// ------------------------------------------------------------
int main()
{
  std::printf("== ① 静默窗口内任何发送入口都被拦（含零速帧） ==\n");
  {
    SimBridge s;
    s.onControlFrame(0x02, 0);
    s.tick(0);
    // 先让静默窗口结束（模拟上电时序）
    s.silence().disarm();
    check(s.send401(0x02), "0x401#02 发出");
    check(s.silence().blocked(0), "发完立刻处于静默窗口");

    // 现在尝试各种发送入口，全部必须被静默窗口拦住
    const int64_t probes[] = {0, 50, 120, 200, 249};
    for (int64_t t : probes) {
      s.setNow(t);
      const size_t before = s.bus().size();
      s.send402(0.05, 0.0, 0.0);   // 正常速度
      s.send402(0.0, 0.0, 0.0);    // 零速（看门狗/析构补发那种）
      Frame w;
      w.id = 0x403;
      s.send(w);                   // LEGACY 帧
      check(s.bus().size() == before,
        "t+" + std::to_string(t) + "ms 所有发送入口都被拦（bus 未增长）");
    }
    s.setNow(260);
    const size_t before = s.bus().size();
    s.send402(0.0, 0.0, 0.0);
    check(s.bus().size() == before + 1, "t+260ms 静默结束后才允许发送");
    check(s.blockedCount() > 0, "被拦次数被统计（可用于日志/告警）");
  }

  std::printf("== ② 旧反馈 / 切换中反馈不能激活新模式 ==\n");
  {
    SimBridge s;
    s.onControlFrame(0x02, 0);
    s.tick(0);
    s.silence().disarm();
    // 请求前先来几帧 0x01 反馈（seq 1..3）
    for (int i = 0; i < 3; ++i) {
      s.tick(10 * i);
      s.onFeedback(0x01, 0);
    }
    s.tick(100);
    check(s.send401(0x02), "发出 0x401#02（此刻 fb_seq=3）");

    // 队列里尚未处理的旧 0x02 帧（seq 仍是 3）—— 不能算确认
    s.tick(400);
    check(!s.modeAccepted(), "req 时序号相同的旧帧不算确认");

    // 切换中帧
    s.onFeedback(0x02, 1);
    s.tick(420);
    check(!s.modeAccepted(), "切换中(flag=1)不算确认");

    // 模式不匹配
    s.onFeedback(0x01, 0);
    s.tick(440);
    check(!s.modeAccepted(), "模式不匹配不算确认");

    // 正确帧但静默未满（在 250ms 内）
    SimBridge s2;
    s2.onControlFrame(0x02, 0);
    s2.tick(0);
    s2.silence().disarm();
    s2.send401(0x02);            // t=0 发出
    s2.onFeedback(0x02, 0);
    s2.tick(200);
    check(!s2.modeAccepted(), "静默未满(200ms<250ms)不算确认");
    s2.tick(260);
    check(s2.modeAccepted(), "静默满 + 新 seq + 模式匹配 + flag=0 才算确认");
  }

  std::printf("== ③ 停车超时后不得出现非零速度，也不得继续切模式 ==\n");
  {
    SimBridge s;
    s.onControlFrame(0x02, 0);
    int64_t t = 0;
    StopConfirmation::State st = StopConfirmation::State::Waiting;
    // 模拟 PREPARE_02 调用方：只有 Confirmed 才发 0x401，
    // TimedOut 一律进 STOP_TIMEOUT（只发零速），绝不当成已停稳。
    bool mode_request_sent = false;
    while (t < 3000) {
      s.tick(t);
      s.send402(0.0, 0.0, 0.0);          // 停车阶段每周期发零速
      st = s.stopUpdate(false);          // 车一直在动
      if (st == StopConfirmation::State::Confirmed) {
        mode_request_sent = s.send401(0x02);
        break;
      }
      if (st == StopConfirmation::State::TimedOut) {
        break;                           // → STOP_TIMEOUT，不再切模式
      }
      t += 100;
    }
    check(st == StopConfirmation::State::TimedOut, "停车确认超时");
    check(!mode_request_sent, "超时后【没有】发 0x401（不继续切模式）");

    bool any_401 = false;
    bool any_nonzero = false;
    for (const auto & f : s.bus()) {
      if (f.is401()) {
        any_401 = true;
      }
      if (f.isNonZero402()) {
        any_nonzero = true;
      }
    }
    check(!any_401, "整段总线没有 0x401");
    check(!any_nonzero, "整段总线没有非零速度（只有停车帧）");

    // 超时是终态：后续周期不会又"确认"出来
    bool late_confirm = false;
    for (int i = 0; i < 10; ++i) {
      s.tick(t + 100 * (i + 1));
      if (s.stopUpdate(true) == StopConfirmation::State::Confirmed) {
        late_confirm = true;
      }
    }
    check(!late_confirm, "触发超时后即使反馈变静止也不会回到 Confirmed");
  }

  std::printf("== ④ 租约过期 / 取消：【先主动停车】，再禁止非零指令 ==\n");
  {
    SimBridge s;
    s.onControlFrame(0x02, 0);
    s.tick(0);
    s.silence().disarm();
    // 正常跑一段非零横移
    check(s.submitFromSource(OwnerArbiter::Crab, 0.0, 0.05, 0.0),
      "租约内允许下发非零横移");

    // ---- 租约过期 ----
    s.setNow(100001);          // acquire(…,100s) 已过期
    s.clearBus();
    // ① 非零指令必须先被拒（来源层）
    const bool nz = s.submitFromSource(OwnerArbiter::Crab, 0.0, 0.05, 0.0);
    check(!nz, "租约过期后非零指令被拒");
    check(s.bus().empty(), "被拒的非零指令没有落到总线上");
    // ② 停车零帧必须能发出去（不能只看是否“无新帧”）
    const bool z = s.submitFromSource(OwnerArbiter::Crab, 0.0, 0.0, 0.0);
    check(z, "租约过期后【零速停车帧仍可发送】（主动停车）");
    check(s.bus().size() == 1 && s.bus()[0].isZero402(),
      "总线上的这一帧就是 0x402 零速");

    // 再跑几个周期，确认持续零速而不会出现非零
    for (int i = 0; i < 5; ++i) {
      s.setNow(100001 + 100 * (i + 1));
      s.submitFromSource(OwnerArbiter::Crab, 0.0, 0.05, 0.0);  // 应被拒
      s.submitFromSource(OwnerArbiter::Crab, 0.0, 0.0, 0.0);   // 停车帧
    }
    bool any_nonzero = false;
    int zeros = 0;
    for (const auto & f : s.bus()) {
      if (f.isNonZero402()) {
        any_nonzero = true;
      }
      if (f.isZero402()) {
        ++zeros;
      }
    }
    check(!any_nonzero, "过期后整段帧序列无任何非零速度");
    check(zeros >= 6, "持续有零速帧（" + std::to_string(zeros) +
      " 帧），不是“停发等超时”");

    std::printf("     帧序列证据（租约过期后）:\n");
    for (const auto & f : s.bus()) {
      std::printf("       t=%+6lldms  0x%03X  vx=%+.3f vy=%+.3f vz=%+.3f\n",
        static_cast<long long>(f.t_ms), f.id, f.vx, f.vy, f.vz);
    }

    // ---- 取消（缓存清空）后同样只允许零帧 ----
    s.cache().setTarget(VelocityCache::Value{0.05, 0.0, 0.0});
    s.cache().clear();
    check(s.cache().commandIsZero(), "取消后待发缓存被清空");
    s.clearBus();
    s.submitFromSource(OwnerArbiter::Crab, 0.0, 0.0, 0.0);
    check(s.bus().size() == 1 && s.bus()[0].isZero402(),
      "取消后仍会发一帧零速停车");

    // 释放执行权后，旧 token 失效
    s.owner().release("cancel");
    check(!s.owner().tokenValid(s.token(), 0), "释放后旧 token 失效");
    check(!s.owner().allows(OwnerArbiter::Crab, 0), "释放后 Crab 来源不再放行");
    // blockedCount() 是无符号计数，"永远 >= 0"没有信息量，这里改为
    // 断言"停车帧确实发出去了"，那才是要保证的性质。
    check(s.bus().size() == 1 && s.bus()[0].isZero402(),
      "帧层不因执行权丢弃停车帧（停车帧必须真的发出去）");
  }

  std::printf("== ④b 静默窗口 / 人工接管时零帧按协议不发 ==\n");
  {
    // 静默窗口内：连零帧也不发（协议要求 0x401 后 200ms 全静默）
    SimBridge s;
    s.onControlFrame(0x02, 0);
    s.tick(0);
    s.silence().disarm();
    s.send401(0x02);
    s.clearBus();
    s.setNow(100);
    s.submitFromSource(OwnerArbiter::Crab, 0.0, 0.0, 0.0);
    check(s.bus().empty(), "静默窗口内零帧也不发（协议优先）");
    s.setNow(300);
    s.submitFromSource(OwnerArbiter::Crab, 0.0, 0.0, 0.0);
    check(s.bus().size() == 1, "静默结束后零帧立即恢复发送");

    // 人工接管：软件完全不发（不争控制权）
    SimBridge s2;
    s2.onControlFrame(0x02, 0);
    s2.tick(0);
    s2.silence().disarm();
    s2.onControlFrame(0x01, 100);
    s2.clearBus();
    s2.submitFromSource(OwnerArbiter::Crab, 0.0, 0.0, 0.0);
    check(s2.bus().empty(), "人工接管中零帧也不发（由遥控器负责）");
  }

  std::printf("== ⑤ 首帧停车立即清除待发速度（同一帧） ==\n");
  {
    SimBridge s;
    s.onControlFrame(0x02, 0);
    s.tick(0);
    s.silence().disarm();
    s.cache().setTarget(VelocityCache::Value{0.05, 0.0, 0.0});
    s.cache().setCommand(VelocityCache::Value{0.05, 0.0, 0.0});
    check(!s.cache().commandIsZero(), "已有待发非零速度");

    // 收到首帧零速指令
    s.cache().setTarget(VelocityCache::Value{0.0, 0.0, 0.0});
    check(s.cache().commandIsZero(), "同一帧就清空（不等第 2 帧/看门狗）");

    s.clearBus();
    s.send402(0.0, 0.0, 0.0);
    check(s.bus().size() == 1 && s.bus()[0].isZero402(), "下一帧实际发出的是零速");
  }

  std::printf("== ⑥ 遥控接管后不发任何帧，交还后不复活旧速度 ==\n");
  {
    SimBridge s;
    s.onControlFrame(0x02, 0);
    s.tick(0);
    s.silence().disarm();
    s.cache().setTarget(VelocityCache::Value{0.05, 0.0, 0.0});
    s.cache().setCommand(VelocityCache::Value{0.05, 0.0, 0.0});

    s.onControlFrame(0x01, 100);   // 遥控接管
    s.clearBus();
    s.send402(0.05, 0.0, 0.0);
    s.send402(0.0, 0.0, 0.0);
    check(s.bus().empty(), "接管期间连零速帧都不发（不与操作者争总线）");

    // 交还：桥会 clear 缓存，旧速度不得复活
    s.cache().clear();
    s.onControlFrame(0x02, 200);
    check(s.cache().commandIsZero(), "交还后待发速度仍是 0");
  }

  std::printf("== ⑦ 0x02 纯横移在出口不被 |Vx| 门槛归零 ==\n");
  {
    manda_policy::CrabLimits lim;
    lim.max_speed = 0.05;
    lim.max_vy = 0.05;
    const auto e = manda_policy::crabEntry(0.0, 0.05, lim, true);
    check(e.publish && std::abs(e.vy - 0.05) < 1e-9,
      "Vx=0/Vy=0.05 产生有效横移（不是被当成停车）");

    // 出口帧编码：模拟 0x402 的 Vy 大端
    uint8_t hi = 0, lo = 0;
    manda_policy::encodeInt16BE(0.05, 1000.0, hi, lo);
    check(hi == 0x00 && lo == 0x32, "Vy=+0.05 → 00 32");
    manda_policy::encodeInt16BE(-0.05, 1000.0, hi, lo);
    check(hi == 0xFF && lo == 0xCE, "Vy=-0.05 → FF CE");
  }

  if (g_failures == 0) {
    std::printf("\n全部 CAN 帧序列测试通过。\n");
    std::printf("（局限：这是守卫层+调用顺序的模拟，不是完整节点，不能替代实车抓包）\n");
    return 0;
  }
  std::printf("\n%d 项失败。\n", g_failures);
  return 1;
}
