// 末端蟹行失败归类 / 重试决策的纯逻辑测试（2026-12-03）
// ============================================================
// 现场事故：航点 2/4 末端蟹行时 EKF 停发 TF 1.012 s，
// crab_to_pose 的 tf_stale_stop_sec=1.0 安全门（正确）触发停车，
// 而此时残差只有 0.016~0.018 m —— 已在 3 cm 最终验收内。
// 旧实现直接判失败，整个 4 航点任务终止。
//
// 本测试锁定：
//   ① 只有“临时 TF 断流”才允许重试；
//   ② 锁存 / 急停 / 接管 / 取消 / 真实定位跳变 一律终止（即使消息含 TF 字样）；
//   ③ 重试必须等 TF 恢复；预算用尽要如实返回 EXHAUSTED；
//   ④ 碰撞/超时/无进展属执行类，不重试（重试只会再撞）；
//   ⑤ 3 cm / 3° 最终验收与“内部 1.5 cm 控制目标”是两件事。
#include "waypoint_action_publisher/terminal_retry.hpp"
#include "waypoint_action_publisher/terminal_precision.hpp"

#include <gtest/gtest.h>

#include <string>

using namespace waypoint_nav;

namespace
{

TerminalFailureInput fail(uint8_t code, const std::string & msg)
{
  TerminalFailureInput in;
  in.succeeded = false;
  in.has_result = true;
  in.result_code = code;
  in.message = msg;
  return in;
}

}  // namespace

// ============================================================
// 一、归类
// ============================================================

TEST(TerminalRetry, SuccessIsSuccess)
{
  TerminalFailureInput in;
  in.succeeded = true;
  in.result_code = kCrabSuccess;
  EXPECT_EQ(classifyTerminalFailure(in), TerminalFailureClass::kSuccess);
}

TEST(TerminalRetry, RealTfStallMessageIsTransient)
{
  // 现场原话
  const auto c = classifyTerminalFailure(fail(kCrabErrNoTf,
    "平移中定位链失效，已停车: odom_combined->base_footprint 已 1012 ms 未更新"
    "（龄期上限 1000 ms）"));
  EXPECT_EQ(c, TerminalFailureClass::kTransientTfStale);
  EXPECT_TRUE(isRetryableTransient(c));
  EXPECT_FALSE(isTerminalFailure(c));
}

TEST(TerminalRetry, LocalizationJumpIsTerminalNotTransient)
{
  // 同为 ERR_NO_TF，但根因是真实定位异常 ⇒ 绝不能当临时断流重试
  const auto c = classifyTerminalFailure(fail(kCrabErrNoTf,
    "平移中定位链失效，已停车: map->odom 定位修正过大: 平移=0.35 m, 转角=0.22 rad；"
    "已停止本段，禁止用跳变判到位"));
  EXPECT_EQ(c, TerminalFailureClass::kLocalizationJump);
  EXPECT_FALSE(isRetryableTransient(c));
  EXPECT_TRUE(isTerminalFailure(c));
}

TEST(TerminalRetry, GuardLatchWinsOverTfMessage)
{
  // 锁存时消息里恰好也写了 TF —— 仍必须终止
  auto in = fail(kCrabErrNoTf, "odom_combined->base_footprint 已 1200 ms 未更新");
  in.guard_denied = true;
  EXPECT_EQ(classifyTerminalFailure(in), TerminalFailureClass::kGuardDenied);
  EXPECT_FALSE(isRetryableTransient(classifyTerminalFailure(in)));
}

TEST(TerminalRetry, EstopAndManualAreTerminal)
{
  auto in = fail(kCrabErrNoTf, "odom_combined->base_footprint 已 1200 ms 未更新");
  in.external_stop = true;
  EXPECT_EQ(classifyTerminalFailure(in), TerminalFailureClass::kExternalStop);
  EXPECT_TRUE(isTerminalFailure(classifyTerminalFailure(in)));

  EXPECT_EQ(classifyTerminalFailure(fail(kCrabErrEstop, "急停")),
    TerminalFailureClass::kExternalStop);
}

TEST(TerminalRetry, LatchedCodeIsGuardDenied)
{
  EXPECT_EQ(classifyTerminalFailure(fail(kCrabErrMotionLatched, "运动保护已锁存")),
    TerminalFailureClass::kGuardDenied);
  EXPECT_TRUE(isTerminalFailure(
    classifyTerminalFailure(fail(kCrabErrMotionLatched, "x"))));
}

TEST(TerminalRetry, CancelIsTerminal)
{
  const auto c = classifyTerminalFailure(fail(kCrabErrCanceled, "调用方取消"));
  EXPECT_EQ(c, TerminalFailureClass::kCanceled);
  EXPECT_TRUE(isTerminalFailure(c));
}

TEST(TerminalRetry, ExecutionFailuresAreNotRetried)
{
  for (uint8_t code : {4u, 11u, 12u, 8u, 6u}) {   // 碰撞/无进展/超时/模式/执行权
    const auto c = classifyTerminalFailure(fail(code, "执行失败"));
    EXPECT_EQ(c, TerminalFailureClass::kExecution) << "code=" << code;
    EXPECT_FALSE(isRetryableTransient(c)) << "code=" << code;
    // 但**不属于**必须终止的安全类（允许“位姿已达标”放行）
    EXPECT_FALSE(isTerminalFailure(c)) << "code=" << code;
  }
}

TEST(TerminalRetry, MissingResultIsNoResult)
{
  TerminalFailureInput in;
  in.succeeded = false;
  in.has_result = false;
  EXPECT_EQ(classifyTerminalFailure(in), TerminalFailureClass::kNoResult);
}

// ============================================================
// 二、重试决策
// ============================================================

namespace
{

CrabRetryPolicy policy1()
{
  CrabRetryPolicy p;
  p.max_retries = 1;
  p.tf_recover_sec = 6.0;
  p.tf_fresh_sec = 0.5;
  return p;
}

}  // namespace

TEST(CrabRetry, RetryWhenTfAlreadyFresh)
{
  CrabRetryState s;
  EXPECT_EQ(decideCrabRetry(TerminalFailureClass::kTransientTfStale, s,
    policy1(), /*tf_fresh=*/true), CrabRetryAction::kRetryNow);
}

TEST(CrabRetry, WaitWhenTfStillStale)
{
  CrabRetryState s;
  EXPECT_EQ(decideCrabRetry(TerminalFailureClass::kTransientTfStale, s,
    policy1(), /*tf_fresh=*/false), CrabRetryAction::kWaitForTf);
}

TEST(CrabRetry, BudgetExhaustion)
{
  CrabRetryState s;
  s.used = 1;
  EXPECT_EQ(decideCrabRetry(TerminalFailureClass::kTransientTfStale, s,
    policy1(), true), CrabRetryAction::kExhausted);
  EXPECT_EQ(decideCrabRetry(TerminalFailureClass::kTransientTfStale, s,
    policy1(), false), CrabRetryAction::kExhausted);
}

TEST(CrabRetry, ZeroBudgetNeverRetries)
{
  CrabRetryPolicy p = policy1();
  p.max_retries = 0;
  CrabRetryState s;
  EXPECT_EQ(decideCrabRetry(TerminalFailureClass::kTransientTfStale, s,
    p, true), CrabRetryAction::kExhausted);
}

TEST(CrabRetry, TerminalClassesNeverRetry)
{
  CrabRetryState s;
  for (auto c : {TerminalFailureClass::kLocalizationJump,
      TerminalFailureClass::kGuardDenied,
      TerminalFailureClass::kExternalStop,
      TerminalFailureClass::kCanceled,
      TerminalFailureClass::kExecution,
      TerminalFailureClass::kNoResult}) {
    EXPECT_EQ(decideCrabRetry(c, s, policy1(), true),
      CrabRetryAction::kNotRetryable) << terminalFailureName(c);
  }
}

// ============================================================
// 三、“内部 1.5cm 目标”与“3cm 最终验收”是两件事
// ============================================================

TEST(CrabRetry, StoppedPoseWithinFinalToleranceCanCompleteWaypoint)
{
  TerminalPolicy policy;   // 3 cm / 3°
  const auto no_progress = fail(kCrabErrNoProgress, "净进展不足");
  // 现场实测：蟹行停车时 0.016~0.018 m，最终状态机再按 yaw 优先策略核验。
  EXPECT_TRUE(isCrabFinalToleranceException(no_progress, 0.018 <= policy.xy_tol_m));
  EXPECT_TRUE(isCrabFinalToleranceException(no_progress, 0.016 <= policy.xy_tol_m));
  // 但内部 1.5cm 控制目标并未达到 —— 这正是“不必再动”的场景
  EXPECT_GT(0.018, 0.015);
  EXPECT_GT(0.016, 0.015);
}

TEST(CrabRetry, PoseOutsideFinalToleranceIsNotAToleranceException)
{
  TerminalPolicy policy;
  const auto no_progress = fail(kCrabErrNoProgress, "净进展不足");
  EXPECT_FALSE(isCrabFinalToleranceException(no_progress, 0.037 <= policy.xy_tol_m));
  EXPECT_TRUE(isCrabFinalToleranceException(no_progress, 0.029 <= policy.xy_tol_m));
}

TEST(CrabRetry, CollisionAndTfFailureAreNeverToleranceExceptions)
{
  TerminalPolicy policy;
  const bool accepted = terminalPoseAccepted(0.018, 2.0, policy);
  EXPECT_FALSE(isCrabFinalToleranceException(
    fail(kCrabErrCollision, "扫掠碰撞"), accepted));
  EXPECT_FALSE(isCrabFinalToleranceException(
    fail(kCrabErrNoTf, "定位链断流"), accepted));
}

TEST(CrabRetry, GuardAndLocalizationFaultOverrideTolerance)
{
  TerminalPolicy policy;
  const bool accepted = terminalPoseAccepted(0.018, 2.0, policy);
  auto latched = fail(kCrabErrNoProgress, "净进展不足");
  latched.guard_denied = true;
  EXPECT_FALSE(isCrabFinalToleranceException(latched, accepted));
  EXPECT_FALSE(isCrabFinalToleranceException(
    fail(kCrabErrNoProgress, "定位跳变"), accepted));
}

// ============================================================
// ★ 2026-12-04：途中（NavigateToPose）ABORTED 的同航点有限重试
// ------------------------------------------------------------
// 锁定：
//   ① 只有 ABORTED 且非取消/非急停/非动作不确定才可重试；
//   ② 取消（外部/末端/近距接管）与动作不确定一律不重试；
//   ③ 已进入末端接管（terminal_stop / near_takeover）绝不重发导航目标；
//   ④ 预算有界：0 / 负数 = 关闭，用尽即终止。
// ============================================================

namespace
{

NavAbortInput navAbort(int8_t code)
{
  NavAbortInput in;
  in.result_code = code;
  return in;
}

}  // namespace

TEST(NavAbortRetry, OnlyAbortedIsRetryable)
{
  EXPECT_TRUE(isRetryableNavAbort(navAbort(kActionResultAborted)));
  EXPECT_FALSE(isRetryableNavAbort(navAbort(kActionResultSucceeded)));
  EXPECT_FALSE(isRetryableNavAbort(navAbort(kActionResultCanceled)));
  EXPECT_FALSE(isRetryableNavAbort(navAbort(kActionResultUnknown)));
}

TEST(NavAbortRetry, CancelAndUncertainNeverRetry)
{
  auto external = navAbort(kActionResultAborted);
  external.external_cancel = true;
  EXPECT_FALSE(isRetryableNavAbort(external));

  auto uncertain = navAbort(kActionResultAborted);
  uncertain.action_uncertain = true;
  EXPECT_FALSE(isRetryableNavAbort(uncertain));
}

TEST(NavAbortRetry, StopAndTerminalPhaseNeverRetry)
{
  auto fault = navAbort(kActionResultAborted);
  fault.fault_stop = true;
  EXPECT_FALSE(isRetryableNavAbort(fault));

  auto terminal = navAbort(kActionResultAborted);
  terminal.terminal_stop = true;
  EXPECT_FALSE(isRetryableNavAbort(terminal));

  auto near = navAbort(kActionResultAborted);
  near.near_takeover = true;
  EXPECT_FALSE(isRetryableNavAbort(near));
}

TEST(NavAbortRetry, BudgetIsBoundedAndZeroDisables)
{
  EXPECT_FALSE(navAbortRetryBudgetLeft(0, 0));
  EXPECT_FALSE(navAbortRetryBudgetLeft(0, -1));
  EXPECT_TRUE(navAbortRetryBudgetLeft(0, 1));
  EXPECT_FALSE(navAbortRetryBudgetLeft(1, 1));
  EXPECT_TRUE(navAbortRetryBudgetLeft(1, 2));
  EXPECT_FALSE(navAbortRetryBudgetLeft(-1, 3));
}
