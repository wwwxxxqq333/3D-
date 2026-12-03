// ============================================================
// test_release_idempotency.cpp — 释放请求幂等 + 停稳/回切能完成
//                          （2026-10-29 现场缺陷 复现 + 回归）
// ------------------------------------------------------------
// 现场缺陷（PID 79757，15:18）：
//   执行器 RELEASE 阶段每 100 ms 重发一次释放请求，8.1 s 共 81 次；
//   桥每收到一次就 enterState(PREPARE_RETURN_01)，而 enterState() 会
//   stop_check_.reset() ⇒ 400 ms 停稳确认窗口永远凑不满 ⇒
//   桥一直停在 stage=7 ⇒ 执行器 8 s 预算耗尽 ⇒ code=8，
//   把真正的"无进展(code=11)"原因盖掉。
//
// 本测试**不是只测纯函数**：它按桥的真实调用顺序驱动生产代码里的
// 三个状态类，逐步推进状态机：
//   ① manda_motion::decideReleaseRequest()  ← 桥的 handleReleaseOwner 用它
//   ② manda_guard::StopConfirmation         ← 桥的 PREPARE_RETURN_01 用它
//   ③ manda_guard::ModeReqTracker           ← 桥的 WAIT_RETURN_01 用它
// 每一次"释放服务请求"都真的调用 ①，只有在它返回 start_return_sequence
// 时才允许调用 enterState 语义（这里体现为 StopConfirmation::reset()）。
// 因此"重复请求是否会重置停稳窗口"这件事是被真实断言到的，
// 而不是假设出来的。
//
// 断言：
//   A. 现场重现：不判重（旧行为）⇒ 81 次请求后停稳窗口依旧凑不满
//   B. 修复后：81 次重复请求只引起 1 次进入回切、停稳窗口能凑满
//   C. 停稳后发 0x401#01，用"请求之后的新反馈"确认回切成功
//   D. 令牌不匹配 / 已释放的旧令牌不影响当前持有者
// ============================================================
#include <cstdio>
#include <string>
#include <vector>

#include "manda_motion_interfaces/motion_handoff.hpp"
#include "turn_on_wheeltec_robot_01/bridge_guard.h"

namespace
{

int g_fail = 0;

void check(bool cond, const std::string & what)
{
  std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what.c_str());
  if (!cond) {
    ++g_fail;
  }
}

// ------------------------------------------------------------
// 极简"桥的 RELEASE 处理路径"
// ------------------------------------------------------------
// 与 MandaCanBridge::handleReleaseOwner 的调用顺序一一对应：
//   owner 快照 → decideReleaseRequest → (若 start_return_sequence)
//   resetStopConfirmation + enterState(PREPARE_RETURN_01)
//
// legacy_no_dedup=true 用于**复现旧行为**（每帧都重入 + 重置），
// 以便证明"缺陷是真的、修复是有效的"，而不是只说"我改了"。
class MiniBridge
{
public:
  MiniBridge(bool legacy_no_dedup)
  : legacy_(legacy_no_dedup)
  {
    stop_check_.configure(400.0, 1200.0, 200.0);
    silence_.setDurationMs(250.0);
    // 【关键】横移结束后桥处于 ACTIVE_02（stage=13），不是 ACTIVE_01。
    // 现场日志：交接失败时 "实际 stage=7 owner=2 mode=2"，
    // 即从 ACTIVE_02 进入 PREPARE_RETURN_01。起始状态必须是 0x02。
    stage_ = kStageActive02;
  }

  // ---- 授予执行权（模拟 handleAcquireOwner 成功分支）----
  uint32_t grant(int kind, const std::string & name, int64_t now_ms)
  {
    const auto g = owner_.acquire(kind, name, now_ms, 60.0);
    token_ = g.ok ? g.token : 0;
    return token_;
  }

  // ---- 释放服务（模拟 handleReleaseOwner 全流程）----
  void release(uint32_t req_token, bool return_to_mode_01, int64_t now_ms,
    bool & success, std::string & message)
  {
    const bool owner_none = (owner_.kind() == manda_guard::OwnerArbiter::None);
    if (owner_none && release_token_ != 0) {
      release_token_ = 0;
    }
    const bool already_releasing =
      (release_token_ != 0) && (release_token_ == req_token);
    const bool already_active_01 = (stage_ == kStageActive01);

    // ★ 旧行为：完全不做幂等判定，只要 return_to_mode_01 就重入 ★
    if (legacy_) {
      if (req_token != token_ && !owner_none) {
        success = false;
        message = "token 不匹配";
        return;
      }
      if (return_to_mode_01 && stage_ != kStageActive01) {
        ++enter_return_count_;
        stop_check_.reset();          // ← 缺陷所在：每次都清空停稳窗口
        stage_ = kStagePrepareReturn01;
        release_token_ = req_token;
        success = true;
        message = "已开始主动停车并切回 0x01";
        return;
      }
      success = true;
      message = "执行权已释放";
      owner_.release("legacy");
      release_token_ = 0;
      return;
    }

    const auto d = manda_motion::decideReleaseRequest(
      req_token, owner_.token(), owner_none, already_releasing,
      already_active_01, return_to_mode_01);

    if (!d.accept) {
      success = false;
      message = d.message;
      return;
    }
    if (d.duplicate) {
      success = true;
      message = d.message;
      // ★ 关键：不动状态机、不重置任何计时窗口 ★
      return;
    }
    if (d.clear_owner_now) {
      release_token_ = 0;
      owner_.release("release_service");
      success = true;
      message = d.message;
      return;
    }
    // 需要完整回切时序
    release_token_ = req_token;
    ++enter_return_count_;
    stop_check_.reset();
    stage_ = kStagePrepareReturn01;
    success = true;
    message = d.message;
  }

  // ---- 状态机一拍（模拟 velocityLoop 中 PREPARE_RETURN_01 分支）----
  //   fb_stopped: 0x104 报 Vx/Vy/Vz 已静止
  //   wheels_still: 0x101 四轮轮速已静止
  //   dt_ms: 本拍时长
  void tick(int64_t now_ms, bool fb_stopped, bool wheels_still, double dt_ms)
  {
    if (stage_ != kStagePrepareReturn01) {
      return;
    }
    manda_guard::StopConfirmation::Input in;
    in.fb_fresh = true;
    in.wheel_fresh = true;
    in.fb_stopped = fb_stopped;
    in.wheels_still = wheels_still;
    in.last_fb_ms = now_ms;
    in.last_wheel_ms = now_ms;
    in.now_ms = now_ms;
    in.dt_ms = dt_ms;
    const auto st = stop_check_.update(in);
    if (st == manda_guard::StopConfirmation::State::Confirmed) {
      // 停稳已确认 → 发 0x401#01，进入 WAIT_RETURN_01
      stop_check_.reset();
      sent_401_ms_ = now_ms;
      fb_seq_at_request_ = fb_seq_;
      mode_req_.onRequest(1, fb_seq_at_request_, now_ms);
      silence_.onModeRequestSent(now_ms);
      stage_ = kStageWaitReturn01;
    } else if (st == manda_guard::StopConfirmation::State::TimedOut) {
      stage_ = kStageStopTimeout;   // 保持零速
    }
  }

  // ---- 模拟收到 0x104 反馈（WAIT_RETURN_01 里确认回 0x01）----
  void onFeedback(uint8_t mode, uint8_t switch_flag, int64_t now_ms)
  {
    ++fb_seq_;
    if (stage_ != kStageWaitReturn01) {
      return;
    }
    manda_guard::ModeReqTracker::Feedback fb;
    fb.seq = fb_seq_;
    fb.mode = mode;
    fb.switch_flag = switch_flag;
    fb.now_ms = now_ms;
    fb.silence_ms = 250.0;
    if (mode_req_.accept(fb)) {
      mode_req_.confirmed();
      stage_ = kStageActive01;
      // 回 0x01 已确认 → 才释放执行权
      owner_.release("returned_to_ackermann");
      release_token_ = 0;
    }
  }

  int enter_return_count() const {return enter_return_count_;}
  int stage() const {return stage_;}
  int owner_kind() const {return owner_.kind();}
  uint32_t token() const {return token_;}
  bool stab_window_reset_count() const {return stop_check_.stableMs() == 0.0;}

  static constexpr int kStageActive01 = 3;
  static constexpr int kStageActive02 = 13;
  static constexpr int kStagePrepareReturn01 = 7;
  static constexpr int kStageWaitReturn01 = 8;
  static constexpr int kStageStopTimeout = 15;

private:
  bool legacy_{false};
  manda_guard::OwnerArbiter owner_;
  manda_guard::StopConfirmation stop_check_;
  manda_guard::SilenceWindow silence_;
  manda_guard::ModeReqTracker mode_req_;
  uint32_t token_{0};
  uint32_t release_token_{0};
  int stage_{kStageActive02};
  int enter_return_count_{0};
  int fb_seq_{48000};
  uint32_t fb_seq_at_request_{0};
  int64_t sent_401_ms_{0};
};

// ============================================================
// A. 复现旧行为：每 100 ms 重发 ⇒ 停稳窗口永远凑不满
// ============================================================
void caseA_reproduce_old_defect()
{
  std::printf("\n== A. 复现旧行为（不判重，每 100 ms 重发）==\n");
  MiniBridge b(/*legacy=*/true);
  const uint32_t tk = b.grant(manda_guard::OwnerArbiter::Crab, "crab_to_pose", 0);
  check(tk != 0, "先授予执行权");

  // 8.1 s ≈ 81 拍，每拍发一次释放请求，然后推进一拍状态机（车已静止）
  const int kTicks = 81;
  for (int i = 0; i < kTicks; ++i) {
    const int64_t now = i * 100;
    bool ok = false;
    std::string msg;
    b.release(tk, true, now, ok, msg);
    b.tick(now, /*fb_stopped=*/true, /*wheels_still=*/true, 100.0);
  }
  check(b.enter_return_count() == kTicks,
    "旧行为：81 次请求 ⇒ 81 次进入 PREPARE_RETURN_01（这就是死锁）");
  check(b.stage() == MiniBridge::kStagePrepareReturn01,
    "旧行为：8.1 s 后仍停在 stage=7（与现场日志一致）");
  check(b.owner_kind() != manda_guard::OwnerArbiter::None,
    "旧行为：执行权一直没交还（现场 stage=7 owner=2）");
}

// ============================================================
// B. 修复后：同样的 81 次重复请求 ⇒ 只进入 1 次、停稳能完成、回切成功
// ============================================================
void caseB_fixed_survives_duplicates()
{
  std::printf("\n== B. 修复后：81 次重复请求仍能停稳并回切 ==\n");
  MiniBridge b(/*legacy=*/false);
  const uint32_t tk = b.grant(manda_guard::OwnerArbiter::Crab, "crab_to_pose", 0);
  check(tk != 0, "先授予执行权");

  const int kTicks = 81;
  for (int i = 0; i < kTicks; ++i) {
    const int64_t now = i * 100;
    bool ok = false;
    std::string msg;
    b.release(tk, true, now, ok, msg);
    if (i == 0) {
      check(ok && msg.find("切回 0x01") != std::string::npos,
        "第 1 次请求：受理并开始回切");
    }
    if (i == 1) {
      check(ok, "第 2 次请求：accept=true（幂等，不是报错）");
      check(msg.find("重复") != std::string::npos &&
        msg.find("正在释放") != std::string::npos,
        "第 2 次请求：明确回报“正在释放（重复请求已忽略）”");
    }
    b.tick(now, true, true, 100.0);
  }
  check(b.enter_return_count() == 1,
    "修复后：81 次重复请求只进入 PREPARE_RETURN_01 一次");
  check(b.stage() == MiniBridge::kStageWaitReturn01,
    "停稳在 400 ms 内被确认 ⇒ 已发 0x401#01，进入 WAIT_RETURN_01");
  check(b.owner_kind() != manda_guard::OwnerArbiter::None,
    "WAIT_RETURN_01 期间执行权仍在我手上（确认前不释放）");

  // 回 0x01 确认：先来“切换中”帧，必须不算确认
  b.onFeedback(1, 1, 8400);
  check(b.stage() == MiniBridge::kStageWaitReturn01,
    "切换中(Byte7=1)的帧不算确认");
  // 正常完成帧
  b.onFeedback(1, 0, 8500);
  check(b.stage() == MiniBridge::kStageActive01, "0x104=(01,00) 确认后回到 ACTIVE_01");
  check(b.owner_kind() == manda_guard::OwnerArbiter::None,
    "只有回到 ACTIVE_01 才释放执行权（owner=NONE）");
}

// ============================================================
// C. 令牌不匹配 / 已释放的旧令牌
// ============================================================
void caseC_stale_tokens()
{
  std::printf("\n== C. 令牌隔离 ==\n");
  MiniBridge b(/*legacy=*/false);
  const uint32_t tk1 = b.grant(manda_guard::OwnerArbiter::Crab, "crab_to_pose", 0);

  // C1: 错误令牌
  bool ok = false;
  std::string msg;
  b.release(tk1 + 100, true, 0, ok, msg);
  check(!ok && msg.find("token 不匹配") != std::string::npos,
    "错误令牌 ⇒ 拒绝，且不动任何状态");
  check(b.stage() == MiniBridge::kStageActive02, "错误令牌没有引起状态迁移");

  // C2: 正确令牌 → 完成回切
  b.release(tk1, true, 0, ok, msg);
  check(ok, "正确令牌：受理");
  for (int i = 1; i <= 10; ++i) {
    b.tick(i * 100, true, true, 100.0);
  }
  b.onFeedback(1, 0, 1100);
  check(b.owner_kind() == manda_guard::OwnerArbiter::None, "已释放");

  // C3: 新持有者拿到新令牌后，旧令牌的释放请求不得影响他
  const uint32_t tk2 = b.grant(manda_guard::OwnerArbiter::Crab, "other", 2000);
  check(tk2 != 0 && tk2 != tk1, "新持有者拿到不同的令牌");
  const int stage_before = b.stage();
  const int returns_before = b.enter_return_count();
  b.release(tk1, true, 2000, ok, msg);
  check(!ok, "旧令牌的释放请求被拒绝");
  check(b.owner_kind() == manda_guard::OwnerArbiter::Crab,
    "新持有者的执行权不受旧令牌影响");
  check(b.stage() == stage_before && b.enter_return_count() == returns_before,
    "旧令牌没有触发任何状态迁移 / 回切");

  // C4: 无人持有时重复请求是幂等的
  b.release(tk2, true, 2100, ok, msg);
  for (int i = 1; i <= 10; ++i) {
    b.tick(2100 + i * 100, true, true, 100.0);
  }
  b.onFeedback(1, 0, 3200);
  check(b.owner_kind() == manda_guard::OwnerArbiter::None, "第二次也正常释放");

  // C5: 已回到 ACTIVE_01 且无人持有 ⇒ 重复释放不得再触发回切
  //     ★ 这条对应 2026-10-29 真实服务日志里抓到的缺陷 ★
  //     旧实现下 owner=NONE、stage=ACTIVE_01 时每次释放都会再发一次
  //     0x401#01（日志：270.021/270.032/270.042 连续三条"已受理 -> 停车并
  //     切回 0x01"，随后 state 又从 3 跳到 7）。单元测试原来只查 accept，
  //     所以没抓到；现在同时盯 enter_return_count_。
  {
    const int returns_before = b.enter_return_count();
    bool all_ok = true;
    for (int i = 0; i < 5; ++i) {
      bool ok = false;
      std::string msg;
      b.release(tk2, true, 3300 + i * 10, ok, msg);
      all_ok = all_ok && ok;
    }
    check(all_ok, "无人持有 + ACTIVE_01 时的重复释放全部被接受（不报错）");
    check(b.enter_return_count() == returns_before,
      "重复释放没有再触发回切（回切次数应保持 " +
        std::to_string(returns_before) + "）");
    check(b.stage() == MiniBridge::kStageActive01,
      "重复释放后仍停在 ACTIVE_01");
  }
}

// ============================================================
// D. 停稳确认必须"真的凑满"，不能被重复请求重置
// ============================================================
void caseD_stop_window_completes()
{
  std::printf("\n== D. 停稳窗口在重复请求下仍能凑满 400 ms ==\n");
  MiniBridge b(/*legacy=*/false);
  const uint32_t tk = b.grant(manda_guard::OwnerArbiter::Crab, "crab_to_pose", 0);

  // 每 100 ms 一帧：请求 + 状态机推进；车在 200 ms 后才真正静止
  int64_t now = 0;
  bool still = false;
  for (int i = 0; i < 8; ++i) {
    now = i * 100;
    if (i >= 2) {
      still = true;              // 200 ms 后底盘的 0x104/0x101 才报静止
    }
    bool ok = false;
    std::string msg;
    b.release(tk, true, now, ok, msg);
    b.tick(now, still, still, 100.0);
  }
  check(b.stage() == MiniBridge::kStageWaitReturn01,
    "车静止后 400 ms 内凑满窗口 ⇒ 已经发出 0x401#01");
  check(b.enter_return_count() == 1, "整个过程只进入回切一次");
}

// ============================================================
// E. 纯函数边界（与节点调用的同一份实现）
// ============================================================
void caseE_pure_decisions()
{
  std::printf("\n== E. decideReleaseRequest 边界 ==\n");
  using manda_motion::decideReleaseRequest;

  auto d1 = decideReleaseRequest(7, 7, false, true, false, true);
  check(d1.accept && d1.duplicate && !d1.start_return_sequence,
    "同令牌重复 ⇒ duplicate，且绝不 start_return_sequence");

  auto d2 = decideReleaseRequest(7, 8, false, false, false, true);
  check(!d2.accept, "令牌不匹配 ⇒ 拒绝");

  auto d3 = decideReleaseRequest(7, 7, false, false, true, true);
  check(d3.accept && d3.clear_owner_now && !d3.start_return_sequence,
    "已在 ACTIVE_01 ⇒ 直接释放，不再切换");

  auto d4 = decideReleaseRequest(0, 7, false, false, false, true);
  check(!d4.accept, "token=0 ⇒ 拒绝");

  // ★ 2026-10-29 现场缺陷回归（由真实服务日志抓出）★
  //   旧版本：owner_none 时只设 accept，三个"提前返回"标志全是 false，
  //   于是调用方掉进"完整回切"分支 ⇒ 每次重复释放都重跑一遍 0x401#01
  //   （实测每次多花约 0.7 s，且陈旧令牌也照跑）。
  //   断言必须同时检查"不会触发回切"，只查 accept 是抓不到的。
  auto d5 = decideReleaseRequest(7, 0, true, false, true, true);
  check(d5.accept && d5.duplicate && !d5.start_return_sequence &&
    !d5.clear_owner_now,
    "无人持有 + 已在 ACTIVE_01 ⇒ 幂等接受，且绝不触发回切");

  // 无人持有但还没回 0x01：必须兜底回切（不能让底盘停在 0x02/0x04 无人持有）
  auto d5b = decideReleaseRequest(7, 0, true, false, false, true);
  check(d5b.accept && d5b.start_return_sequence,
    "无人持有 + 不在 ACTIVE_01 ⇒ 仍然回切（安全兜底）");

  auto d6 = decideReleaseRequest(7, 7, false, false, false, true);
  check(d6.accept && d6.start_return_sequence, "正常首次释放 ⇒ 走完整回切时序");
}

}  // namespace

int main()
{
  std::printf("==================================================\n");
  std::printf(" 释放请求幂等 / 停稳回切 验证（2026-10-29）\n");
  std::printf("==================================================\n");
  caseA_reproduce_old_defect();
  caseB_fixed_survives_duplicates();
  caseC_stale_tokens();
  caseD_stop_window_completes();
  caseE_pure_decisions();

  std::printf("\n==================================================\n");
  if (g_fail == 0) {
    std::printf("全部通过\n");
    return 0;
  }
  std::printf("有 %d 项失败\n", g_fail);
  return 1;
}
