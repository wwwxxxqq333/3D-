// ============================================================
// test_motion_handoff.cpp — 2026-10-29 复核要求的三项针对性验证
// ------------------------------------------------------------
// 这三项都不是"再跑一遍函数"，而是把**缺陷发生时的完整判定链**钉住：
//
//   ① 申请执行权失败  ⇒ 不切模式、不发任何非零速度
//   ② Spin 独占         ⇒ 混入 Nav2 速度/零速不干扰；Spin 自己的零速能停车
//   ③ 模式恢复超时/反馈过期 ⇒ 停车并报失败，绝不返回 SUCCESS
//
// 被测对象是真正跑在桥与协调器里的那份实现：
//   · manda_motion::spinOwnerGate()       （桥：授予 0x04 执行权前）
//   · manda_motion::spinChannelEntry()    （桥：/cmd_vel_spin 入口）
//   · manda_motion::evaluateHandoff()     （桥/协调器共用的交接判定）
//   · manda_guard::OwnerArbiter           （执行权租约与来源隔离）
// 因此这里断言的行为与节点里实际调用的是同一份代码，不是另写一套模拟。
// ============================================================
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "manda_motion_interfaces/motion_handoff.hpp"
#include "turn_on_wheeltec_robot_01/bridge_guard.h"
#include "turn_on_wheeltec_robot_01/motion_policy.h"

namespace
{

int g_failures = 0;

void check(bool cond, const std::string & what)
{
  std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what.c_str());
  if (!cond) {
    ++g_failures;
  }
}

// ============================================================
// 极简"桥 + 协调器"行为模拟器
// ------------------------------------------------------------
// 只模拟与本轮缺陷相关的部分，但**判定全部调用生产代码里的纯函数**：
//   · 申请执行权 → spinOwnerGate + OwnerArbiter::acquire
//   · 收到 /cmd_vel_spin → spinChannelEntry
//   · 收到 /cmd_vel（Nav2）→ OwnerArbiter::allows(Nav2)
//   · 交接 → evaluateHandoff
// 记录"是否切过模式""是否发过非零速度"，用于断言失败路径的干净程度。
// ============================================================
class FakeBridge
{
public:
  FakeBridge(bool spin_enabled, bool control_ok, bool remote, bool estop)
  : spin_enabled_(spin_enabled), control_ok_(control_ok),
    remote_(remote), estop_(estop) {}

  // ---- 协调器侧：申请 0x04 执行权 ----
  struct AcquireResult
  {
    bool success{false};
    uint32_t token{0};
    std::string message;
  };

  AcquireResult acquireSpin(const std::string & name, int now_ms)
  {
    AcquireResult r;
    const auto gate = manda_motion::spinOwnerGate(
      spin_enabled_, control_ok_, remote_, estop_);
    if (!gate.allow) {
      r.message = gate.reason;
      RCLCPP_NOTE("acquire rejected: " + gate.reason);
      return r;                     // ★ 不进入任何 PREPARE_*，不发 0x401
    }
    const auto grant = owner_.acquire(
      manda_guard::OwnerArbiter::Spin, name, now_ms, 60.0);
    if (!grant.ok) {
      r.message = grant.reason;
      return r;
    }
    r.success = true;
    r.token = grant.token;
    ++mode_switch_requests_;        // 桥收到 acquire 后才会 enterState(PREPARE_04)
    return r;
  }

  // ---- 协调器侧：发一帧 /cmd_vel_spin ----
  void publishSpinCmd(double vx, double vy, double wz, int now_ms)
  {
    manda_motion::SpinEntryInput in;
    in.spin_enabled = spin_enabled_;
    in.owner_ok = owner_.allows(manda_guard::OwnerArbiter::Spin, now_ms);
    in.remote_override = remote_;
    in.estop = estop_;
    in.vx = vx;
    in.vy = vy;
    in.wz = wz;
    const auto e = manda_motion::spinChannelEntry(in);
    spin_log_.push_back({e.state, e.wz, e.reason});
    if (e.state == manda_motion::SpinEntryState::AcceptSpin) {
      ++spin_nonzero_sent_;
      last_spin_wz_ = e.wz;
      enter_04_ = true;
    } else if (e.state == manda_motion::SpinEntryState::AcceptStop) {
      // ★ 立即生效：同一帧清零，且触发回 0x01
      last_spin_wz_ = 0.0;
      stop_immediate_ = true;
      ++spin_stop_sent_;
    } else {
      ++spin_rejected_;
    }
  }

  // ---- Nav2 侧：发一堆 /cmd_vel（含非零与零速） ----
  void publishNav2(double vx, double vz, int now_ms)
  {
    const bool ok = owner_.allows(manda_guard::OwnerArbiter::Nav2, now_ms);
    ++nav2_frames_;
    if (ok) {
      ++nav2_accepted_;
      last_spin_wz_ = 0.0;   // 只有真的被接受才会影响旋转意图
    } else {
      ++nav2_dropped_;
    }
  }

  // ---- 交接：等 ACTIVE_01 + owner=NONE ----
  manda_motion::HandoffResult waitHandoff(
    bool seen, double age, double elapsed,
    unsigned stage, unsigned owner, unsigned mode, bool ready) const
  {
    manda_motion::HandoffInput in;
    in.state_seen = seen;
    in.state_age_sec = age;
    in.max_state_age_sec = 1.0;
    in.elapsed_sec = elapsed;
    in.budget_sec = 8.0;
    in.stage = stage;
    in.owner = owner;
    in.actual_mode = mode;
    in.mode_ready = ready;
    return manda_motion::evaluateHandoff(
      in, manda_motion::kStageActive01, manda_motion::kOwnerNone);
  }

  void releaseSpin(int now_ms) {owner_.release("test_release"); (void)now_ms;}

  /// 让执行权先落在 CRAB 手上（模拟"横移还没结束就想原地旋转"）
  void forceCrabOwner(int now_ms)
  {
    owner_.acquire(manda_guard::OwnerArbiter::Crab, "crab_to_pose", now_ms, 60.0);
  }

  int modeSwitchRequests() const {return mode_switch_requests_;}
  int spinNonzeroSent() const {return spin_nonzero_sent_;}
  int spinStopSent() const {return spin_stop_sent_;}
  int spinRejected() const {return spin_rejected_;}
  int nav2Accepted() const {return nav2_accepted_;}
  int nav2Dropped() const {return nav2_dropped_;}
  int nav2Frames() const {return nav2_frames_;}
  double lastSpinWz() const {return last_spin_wz_;}
  bool stopImmediate() const {return stop_immediate_;}
  bool entered04() const {return enter_04_;}

private:
  static void RCLCPP_NOTE(const std::string & s)
  {
    std::printf("    (bridge) %s\n", s.c_str());
  }

  bool spin_enabled_{true};
  bool control_ok_{true};
  bool remote_{false};
  bool estop_{false};
  manda_guard::OwnerArbiter owner_;

  struct SpinLogEntry
  {
    manda_motion::SpinEntryState state;
    double wz;
    std::string reason;
  };
  std::vector<SpinLogEntry> spin_log_;

  int mode_switch_requests_{0};
  int spin_nonzero_sent_{0};
  int spin_stop_sent_{0};
  int spin_rejected_{0};
  int nav2_frames_{0};
  int nav2_accepted_{0};
  int nav2_dropped_{0};
  double last_spin_wz_{0.0};
  bool stop_immediate_{false};
  bool enter_04_{false};
};

}  // namespace

int main()
{
  std::printf("============================================\n");
  std::printf(" 运动交接 / Spin 独占 针对性验证 (2026-10-29)\n");
  std::printf("============================================\n");

  // ============================================================
  // ① 申请执行权失败：不切模式、不发任何非零速度
  // ============================================================
  std::printf("\n== 1. 申请执行权失败 ⇒ 不切模式、不发非零速度 ==\n");
  {
    // (a) enable_spin_mode=false：旧实现只在"收到旋转指令"时才判断，
    //     申请阶段就拒绝；现在必须在授予前拒绝。
    FakeBridge b(false, true, false, false);
    const auto r = b.acquireSpin("multimode_leg_executor", 1000);
    check(!r.success, "enable_spin_mode=false ⇒ 申请被拒");
    check(r.message.find("enable_spin_mode") != std::string::npos,
      "拒绝原因明确写出 enable_spin_mode（现场可直接对号入座）");
    check(b.modeSwitchRequests() == 0, "未发起任何模式切换（不会发 0x401）");
    check(b.spinNonzeroSent() == 0, "未发送任何非零速度");
    check(!b.entered04(), "从未进入 0x04");

    // (b) 人工接管中
    FakeBridge b2(true, true, true, false);
    check(!b2.acquireSpin("multimode_leg_executor", 1000).success,
      "人工接管中 ⇒ 申请被拒");

    // (c) 急停
    FakeBridge b3(true, true, false, true);
    check(!b3.acquireSpin("multimode_leg_executor", 1000).success,
      "急停/故障 ⇒ 申请被拒");

    // (d) 控制权不在 CAN
    FakeBridge b4(true, false, false, false);
    check(!b4.acquireSpin("multimode_leg_executor", 1000).success,
      "控制权未确认 ⇒ 申请被拒");

    // (e) 已被别的执行者占用（0x02 正在横移）
    FakeBridge b5(true, true, false, false);
    b5.acquireSpin("other", 1000);   // 先占住
    check(b5.acquireSpin("multimode_leg_executor", 1000).success,
      "同一 kind 重入仍允许（租约内换名不冲突）");

    FakeBridge b6(true, true, false, false);
    b6.forceCrabOwner(1000);
    const auto r6 = b6.acquireSpin("multimode_leg_executor", 1000);
    check(!r6.success, "执行权在 CRAB 手上 ⇒ 0x04 申请被拒（kind 互斥）");

    // (f) 最关键的组合：申请失败后，即使收到"看起来合理"的旋转指令，
    //     入口也必须全部拒绝（不能靠入口兜底偷偷动起来）
    b.publishSpinCmd(0.0, 0.0, 0.10, 1000);
    check(b.spinNonzeroSent() == 0 && b.spinRejected() > 0,
      "申请失败后 send 旋转指令 ⇒ 入口拒绝，仍无任何非零速度");
    b.publishSpinCmd(0.0, 0.0, 0.0, 1000);
    check(b.spinStopSent() == 0,
      "申请失败后 send 零速 ⇒ 也不接受（避免别的来源用零速顶掉持有者）");
  }

  // ============================================================
  // ② Spin 独占：Nav2 的速度/零速不干扰；Spin 自己的零速能停车
  // ============================================================
  std::printf("\n== 2. Spin 独占：Nav2 混入不干扰，自己的零速能停车 ==\n");
  {
    FakeBridge b(true, true, false, false);
    const auto r = b.acquireSpin("multimode_leg_executor", 1000);
    check(r.success, "拿到 0x04 执行权");

    // Spin 正在转
    b.publishSpinCmd(0.0, 0.0, 0.10, 1000);
    check(b.spinNonzeroSent() == 1 && std::abs(b.lastSpinWz() - 0.10) < 1e-9,
      "自研 Spin 的旋转意图被接受");

    // Nav2 / 平滑器混入：非零前进、非零转弯、零速全都要被丢
    b.publishNav2(0.10, 0.0, 1000);     // 前进
    b.publishNav2(0.0, 0.12, 1000);     // 纯旋转（RotationShim 的形态）
    b.publishNav2(0.0, 0.0, 1000);      // 平滑器零速
    b.publishNav2(0.0, 0.0154, 1000);   // 平滑器"微调残余"（实测中位值）
    check(b.nav2Accepted() == 0, "独占期间 Nav2 的 /cmd_vel 一条都没被接受");
    check(b.nav2Dropped() == b.nav2Frames(),
      "4 类 Nav2 帧全部被丢弃（含纯旋转与零速）");
    check(std::abs(b.lastSpinWz() - 0.10) < 1e-9,
      "Nav2 的零速/微调残余没有清掉 Spin 的旋转意图（旧实现的缺陷）");

    // 自己的零速：立即生效
    b.publishSpinCmd(0.0, 0.0, 0.0, 1000);
    check(b.stopImmediate(), "持有者自己的零速被识别为停车");
    check(std::abs(b.lastSpinWz()) < 1e-12, "停车请求同一帧把目标角速度清零");
    check(b.spinStopSent() == 1, "停车帧被接受（未因 enable/防抖被丢弃）");

    // 反向验证：如果不是持有者发零速，不得清掉旋转意图
    //   （对照组：同一帧在"仍是持有者"时确实是接受的）
    FakeBridge b2(true, true, false, false);
    b2.acquireSpin("multimode_leg_executor", 1000);
    b2.publishSpinCmd(0.0, 0.0, 0.10, 1000);
    b2.publishSpinCmd(0.0, 0.0, 0.0, 1000);
    check(b2.spinStopSent() == 1,
      "对照组：交还前持有者的零速是接受的（立即生效）");

    // 真正交还后再发零速：不应再被接受（否则谁都可能顶掉持有者）
    b2.publishSpinCmd(0.0, 0.0, 0.10, 1000);   // 先恢复一个意图
    b2.releaseSpin(1000);
    b2.publishSpinCmd(0.0, 0.0, 0.0, 1000);
    check(b2.spinStopSent() == 1 && b2.spinRejected() > 0,
      "交还执行权后 /cmd_vel_spin 的零速被拒绝（无执行权不得改目标）");
    check(std::abs(b2.lastSpinWz() - 0.10) < 1e-9,
      "被拒绝的零速没有清掉原有旋转意图");

    FakeBridge b3(true, true, false, false);
    b3.forceCrabOwner(1000);                    // 执行权在 CRAB
    b3.publishSpinCmd(0.0, 0.0, 0.0, 1000);
    check(b3.spinStopSent() == 0 && b3.spinRejected() > 0,
      "执行权不在 SPIN 时 /cmd_vel_spin 的零速也被拒绝（不跨 kind 串道）");

    // 平移分量：不能借 Spin 入口做平移
    FakeBridge b4(true, true, false, false);
    b4.acquireSpin("multimode_leg_executor", 1000);
    b4.publishSpinCmd(0.05, 0.0, 0.10, 1000);
    check(b4.spinNonzeroSent() == 0,
      "带平移分量的指令被拒绝（Spin 入口只做纯旋转）");
  }

  // ============================================================
  // ②b Nav2 行驶→旋转→恢复，以及专用 owner 期间的全入口隔离
  // ------------------------------------------------------------
  // 这里把桥实际使用的命令分类、OwnerArbiter 和 token/模式绑定
  // 串起来；不是复制判断公式。完整 ROS 回调/CAN 仍需真机验证。
  // ============================================================
  std::printf("\n== 2b. Nav2 行驶→旋转→恢复与 owner 全入口隔离 ==\n");
  {
    manda_guard::OwnerArbiter arb;
    const auto arc = manda_policy::classifyNav2Command(
      0.10, 0.12, 0.002, 0.05, true);
    check(!arc.spin_intent && arb.allows(manda_guard::OwnerArbiter::Nav2, 1000),
      "owner=NONE 时 Nav2 圆弧保持 0x01");

    const auto spin = manda_policy::classifyNav2Command(
      0.0, 0.12, 0.002, 0.05, true);
    check(spin.spin_intent, "Nav2 纯旋转意图进入受控 0x04 入口");
    const auto spin_grant = arb.acquire(
      manda_guard::OwnerArbiter::Spin, "nav2_rotation", 1000, 2.0);
    check(spin_grant.ok, "旋转阶段取得 SPIN 执行权");
    check(!arb.allows(manda_guard::OwnerArbiter::Nav2, 1001),
      "SPIN 持有期间 Nav2 非零入口不放行");
    check(!arb.allows(manda_guard::OwnerArbiter::Nav2, 1001),
      "SPIN 持有期间 Nav2 零速入口也不放行");
    check(!manda_motion::ownerMatchesRequestedMode(
        manda_motion::kOwnerSpin, 0, 0x01),
      "SPIN 持有期间无 token 的 0x01 模式请求不放行");

    arb.release("rotation_done");
    check(!arb.tokenValid(spin_grant.token, 1001),
      "旋转取消/完成释放后旧 token 立即失效");
    check(arb.allows(manda_guard::OwnerArbiter::Nav2, 1001),
      "释放后 Nav2 恢复 0x01 通道");
    check(!arb.allows(manda_guard::OwnerArbiter::Spin, 1001),
      "释放后旧 Spin 来源不能恢复旧旋转");
    check(manda_motion::ownerMatchesRequestedMode(
        manda_motion::kOwnerNone, 0, 0x01),
      "释放后无 token 的 0x01 请求仍仅作为兼容 Nav2 请求");

    const auto crab_grant = arb.acquire(
      manda_guard::OwnerArbiter::Crab, "crab_task", 1001, 2.0);
    check(crab_grant.ok, "新 Crab 任务取得执行权");
    check(!arb.allows(manda_guard::OwnerArbiter::Nav2, 1002),
      "CRAB 持有期间 Nav2 非零/零速来源均不放行");
    check(!manda_motion::ownerMatchesRequestedMode(
        manda_motion::kOwnerCrab, 0, 0x01),
      "CRAB 持有期间无 token 的 0x01 模式请求不放行");
    check(!manda_motion::ownerMatchesRequestedMode(
        manda_motion::kOwnerCrab, crab_grant.token, 0x04),
      "CRAB token 不能改请求为 0x04");
    check(arb.leaseExpired(4000), "任务超时后租约失效");
    arb.release("timeout_stop");
    check(!arb.allows(manda_guard::OwnerArbiter::Crab, 4001),
      "超时释放后旧 Crab 速度来源不能恢复");
    const auto next = arb.acquire(
      manda_guard::OwnerArbiter::Nav2, "next_nav2", 4001, 2.0);
    check(next.ok && arb.allows(manda_guard::OwnerArbiter::Nav2, 4002),
      "超时释放后新 Nav2 任务可重新取得 0x01 通道");
  }

  std::printf("\n== 4. 执行权类型与模式请求绑定 ==\n");
  {
    check(manda_motion::ownerMatchesRequestedMode(
        manda_motion::kOwnerCrab, 11, 0x02),
      "CRAB token 只能请求 0x02");
    check(!manda_motion::ownerMatchesRequestedMode(
        manda_motion::kOwnerCrab, 11, 0x04),
      "CRAB token 不得请求 0x04");
    check(!manda_motion::ownerMatchesRequestedMode(
        manda_motion::kOwnerSpin, 12, 0x02),
      "SPIN token 不得请求 0x02");
    check(manda_motion::ownerMatchesRequestedMode(
        manda_motion::kOwnerSpin, 12, 0x04),
      "SPIN token 只能请求 0x04");
    check(manda_motion::ownerMatchesRequestedMode(
        manda_motion::kOwnerNone, 0, 0x01),
      "无 token 的兼容请求仅允许 0x01");
    check(!manda_motion::ownerMatchesRequestedMode(
        manda_motion::kOwnerNone, 0, 0x02),
      "无 token 不得绕过执行权进入 0x02");
  }

  // ============================================================
  // ③ 模式恢复超时 / 反馈过期 ⇒ 停车并报失败，绝不 SUCCESS
  // ============================================================
  std::printf("\n== 3. 交接超时 / 反馈过期 ⇒ 失败，绝不报成功 ==\n");
  {
    FakeBridge b(true, true, false, false);

    // (a) 正常交接：ACTIVE_01 + owner=NONE + 新鲜
    auto ok = b.waitHandoff(
      true, 0.05, 1.0, manda_motion::kStageActive01, manda_motion::kOwnerNone, 1, true);
    check(ok.done() && !ok.failed(), "ACTIVE_01 + owner=NONE + 新鲜 ⇒ 完成");

    // (b) 只到 ACTIVE_01 但 owner 没交还（旧实现的典型假成功场景）
    auto e1 = b.waitHandoff(
      true, 0.05, 2.0, manda_motion::kStageActive01,
      manda_motion::kOwnerSpin, 1, true);
    check(!e1.done(), "owner 仍是 SPIN ⇒ 不算完成");
    check(e1.state == manda_motion::HandoffState::Waiting, "预算内继续等");

    // (c) 等超时 ⇒ 必须失败
    auto e2 = b.waitHandoff(
      true, 0.05, 8.5, manda_motion::kStageActive01,
      manda_motion::kOwnerSpin, 1, true);
    check(e2.failed() && !e2.done(), "超过预算 ⇒ 失败（不是成功）");
    check(e2.detail.find("交接失败") != std::string::npos, "原因写明“交接失败”");
    check(e2.detail.find("owner=") != std::string::npos,
      "原因带实际 stage/owner，现场可直接定位");

    // (d) 反馈过期：stage/owner 看起来完全正确也不能算完成
    auto e3 = b.waitHandoff(
      true, 5.0, 1.0, manda_motion::kStageActive01, manda_motion::kOwnerNone, 1, true);
    check(!e3.done(), "反馈过期(5s) ⇒ 即使 stage/owner 正确也不算完成");
    auto e4 = b.waitHandoff(
      true, 5.0, 9.0, manda_motion::kStageActive01, manda_motion::kOwnerNone, 1, true);
    check(e4.failed(), "反馈过期 + 超预算 ⇒ 失败");

    // (e) 从未收到状态
    auto e5 = b.waitHandoff(
      false, -1.0, 9.0, manda_motion::kStageActive01, manda_motion::kOwnerNone, 1, true);
    check(e5.failed(), "从未收到状态 + 超预算 ⇒ 失败");
    check(e5.detail.find("未收到") != std::string::npos, "原因写明“未收到”");

    // (f) 停在错模式（例如卡在 0x04 / 0x02）
    auto e6 = b.waitHandoff(
      true, 0.05, 9.0, manda_motion::kStageActive04, manda_motion::kOwnerNone, 4, true);
    check(e6.failed(), "卡在 ACTIVE_04 ⇒ 失败（不得当成回到 0x01）");

    // (g) 唯一 Done 条件是三条同时满足：用一个组合穷举确认
    int done_count = 0;
    for (bool fresh : {true, false}) {
      for (unsigned st : {manda_motion::kStageActive01, manda_motion::kStageActive04}) {
        for (unsigned ow : {manda_motion::kOwnerNone, manda_motion::kOwnerSpin}) {
          const auto v = b.waitHandoff(fresh, fresh ? 0.1 : 3.0, 1.0, st, ow, 1, true);
          if (v.done()) {
            ++done_count;
            check(fresh && st == manda_motion::kStageActive01 &&
              ow == manda_motion::kOwnerNone,
              "唯一 Done 组合 = 新鲜 + ACTIVE_01 + owner=NONE");
          }
        }
      }
    }
    check(done_count == 1, "8 种组合里只有 1 种被判定为完成（无“差不多也算” ）");
  }

  std::printf("\n============================================\n");
  if (g_failures == 0) {
    std::printf("全部通过：执行权失败即失败 / Spin 独占隔离 / 交接超时必失败\n");
    return 0;
  }
  std::printf("有 %d 项失败\n", g_failures);
  return 1;
}
