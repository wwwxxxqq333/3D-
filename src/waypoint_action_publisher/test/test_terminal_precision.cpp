// 末端精度策略单测（纯逻辑，无 ROS 依赖）
// ============================================================
// 覆盖范围：
//   ① 最终 XY 阈值必须是 3 cm，yaw 阈值必须是 3°；
//   ② 阿克曼只在 XY≤3cm 时被取消，不能靠它绕行修正 yaw；
//   ③ 只有停稳 + 执行权交接后，才允许蟹行/旋转；
//   ④ ★ yaw 优先：|yaw|>3° 先旋转；旋转后停稳复测 XY，再蟹行；
//   ⑤ 取消 / 故障不得切换运动模式；
//   ⑥ 进入末端接管后**禁止**再发 NavigateToPose（旧的位置精修已删除）；
//   ⑦ 旧的 5 cm / 10 cm / 0.60 rad 不得再被当作最终验收。
#include "waypoint_action_publisher/terminal_precision.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <string>

using namespace waypoint_nav;

namespace
{

TerminalObservation readyObs(double xy, double yaw_deg)
{
  TerminalObservation o;
  o.xy_err_m = xy;
  o.yaw_err_deg = yaw_deg;
  o.ackermann_active = false;
  o.stop_confirmed = true;
  o.handoff_ready = true;
  o.cause = TerminalCause::NORMAL_ARRIVAL;
  return o;
}

}  // namespace

TEST(TerminalPrecision, ThresholdsAreThreeCmAndThreeDeg)
{
  EXPECT_DOUBLE_EQ(kTerminalXyToleranceM, 0.03);
  EXPECT_DOUBLE_EQ(kTerminalYawToleranceDeg, 3.0);
  EXPECT_NEAR(kTerminalYawToleranceRad, 3.0 * M_PI / 180.0, 1e-12);

  TerminalPolicy p;
  EXPECT_DOUBLE_EQ(p.xy_tol_m, 0.03);
  EXPECT_DOUBLE_EQ(p.yaw_tol_deg, 3.0);
}

TEST(TerminalPrecision, CrabInternalTargetIs15mmAndTighterThanFinal)
{
  // 内部蟹行控制目标 1.5 cm 必须严格小于最终验收 3 cm。
  EXPECT_DOUBLE_EQ(kCrabInternalPositionToleranceM, 0.015);
  EXPECT_LT(kCrabInternalPositionToleranceM, kTerminalXyToleranceM);
}

TEST(TerminalPrecision, StopFinalRecheckCompletesWaypointOnlyWhenAccepted)
{
  // ★ 停车收尾超差：停稳后统一复测，达标则完成该航点。
  //   现场 2026-12-03 13:53：蟹行停车时 XY 0.016~0.018 m（内部 1.5 cm 未达），
  //   但停稳后的最终 3 cm / 3° 验收通过 ⇒ 该航点应完成，而不是终止。
  TerminalPolicy p;
  EXPECT_TRUE(terminalStopFinalAccepted(0.018, 2.65, true, true, p));
  EXPECT_TRUE(terminalStopFinalAccepted(0.029, -2.99, true, true, p));
  // 最终容差仍必须由停稳后的实测值把关，不得用“内部目标差一点”放行。
  EXPECT_FALSE(terminalStopFinalAccepted(0.031, 0.0, true, true, p));
  EXPECT_FALSE(terminalStopFinalAccepted(0.0, 3.01, true, true, p));
  // 未停稳 / 执行权未交还 ⇒ 不得完成航点。
  EXPECT_FALSE(terminalStopFinalAccepted(0.010, 1.0, false, true, p));
  EXPECT_FALSE(terminalStopFinalAccepted(0.010, 1.0, true, false, p));
}

TEST(TerminalPrecision, BoundaryValuesAreInclusive)
{
  TerminalPolicy p;
  EXPECT_TRUE(terminalPoseAccepted(0.03, 3.0, p));
  EXPECT_TRUE(terminalPoseAccepted(0.029, -3.0, p));
  EXPECT_FALSE(terminalPoseAccepted(0.0301, 1.0, p));
  EXPECT_FALSE(terminalPoseAccepted(0.01, 3.01, p));
}

TEST(TerminalPrecision, OldLooseThresholdsAreNotAccepted)
{
  TerminalPolicy p;
  // 旧的 5 cm / 10 cm 位置容差
  EXPECT_FALSE(terminalPoseAccepted(0.05, 0.0, p));
  EXPECT_FALSE(terminalPoseAccepted(0.10, 0.0, p));
  // 旧的 0.60 rad ≈ 34.4° 朝向容差
  EXPECT_FALSE(terminalPoseAccepted(0.0, 34.4, p));
  EXPECT_FALSE(terminalPoseAccepted(0.0, 5.7, p));
}

TEST(TerminalPrecision, AckermannHoldsUntilXyWithinThreeCm)
{
  TerminalPolicy p;
  TerminalState s;

  auto obs = readyObs(0.031, 20.0);
  obs.ackermann_active = true;
  auto d = decideTerminalAction(p, s, obs);
  EXPECT_EQ(d.action, TerminalAction::HOLD_ACKERMANN);

  obs.xy_err_m = 0.030;
  d = decideTerminalAction(p, s, obs);
  EXPECT_EQ(d.action, TerminalAction::CANCEL_ACKERMANN)
    << "XY≤3cm 后必须停止阿克曼，而不是继续用阿克曼修 yaw";
}

TEST(TerminalPrecision, AckermannIsNotUsedForYawWhenPositionReached)
{
  TerminalPolicy p;
  TerminalState s;
  auto obs = readyObs(0.01, 30.0);
  obs.ackermann_active = true;

  const auto d = decideTerminalAction(p, s, obs);
  EXPECT_EQ(d.action, TerminalAction::CANCEL_ACKERMANN);
  EXPECT_NE(d.reason.find("yaw"), std::string::npos);
}

TEST(TerminalPrecision, NoMotionModeSwitchBeforeStopAndHandoff)
{
  TerminalPolicy p;
  TerminalState s;

  auto obs = readyObs(0.01, 30.0);
  obs.stop_confirmed = false;
  EXPECT_EQ(decideTerminalAction(p, s, obs).action,
    TerminalAction::WAIT_HANDOFF);

  obs = readyObs(0.01, 30.0);
  obs.handoff_ready = false;
  EXPECT_EQ(decideTerminalAction(p, s, obs).action,
    TerminalAction::WAIT_HANDOFF);

  obs = readyObs(0.05, 0.0);
  obs.stop_confirmed = false;
  EXPECT_EQ(decideTerminalAction(p, s, obs).action,
    TerminalAction::WAIT_HANDOFF)
    << "位置超差也不能在停稳/交接前直接蟹行";
}

TEST(TerminalPrecision, PositionStageUsesLimitedCrabThenAborts)
{
  TerminalPolicy p;
  p.max_position_adjustments = 2;
  TerminalState s;

  for (int i = 0; i < p.max_position_adjustments; ++i) {
    const auto d = decideTerminalAction(p, s, readyObs(0.05, 1.0));
    EXPECT_EQ(d.action, TerminalAction::CRAB_POSITION);
    ++s.position_adjustments;
  }
  const auto d = decideTerminalAction(p, s, readyObs(0.05, 1.0));
  EXPECT_EQ(d.action, TerminalAction::ABORT)
    << "蟹行次数用尽后不得改用阿克曼绕行";
}

TEST(TerminalPrecision, YawRunsBeforePositionWhenYawOutOfTolerance)
{
  // ★ 2026-12-03：**yaw 优先**（任务书要求）。
  //   现场 15:18 航点 1/4：取消时 XY 0.029 m、停稳后 0.049 m、yaw 13.61°。
  //   那个场景必须“先旋转”，不能用阿克曼，也不能先蟹行。
  TerminalPolicy p;
  TerminalState s;

  auto d = decideTerminalAction(p, s, readyObs(0.049, 13.61));
  EXPECT_EQ(d.action, TerminalAction::ROTATE_YAW)
    << "yaw 超差时必须先安全原地旋转，而不是先蟹行";

  // 旋转完成（停稳复测）后 yaw 达标、位置仍超差 ⇒ 才做蟹行
  ++s.yaw_adjustments;
  d = decideTerminalAction(p, s, readyObs(0.049, 1.0));
  EXPECT_EQ(d.action, TerminalAction::CRAB_POSITION)
    << "旋转结束后必须重新核验 XY，超差则交给蟹行";

  // 蟹行后两者都达标 ⇒ 直接完成航点
  ++s.position_adjustments;
  d = decideTerminalAction(p, s, readyObs(0.020, 2.0));
  EXPECT_EQ(d.action, TerminalAction::ACCEPT);
}

TEST(TerminalPrecision, YawOkOnlyNeedsCrabAndXyOkOnlyNeedsRotation)
{
  TerminalPolicy p;
  TerminalState s;

  // yaw 已达标 ⇒ 直接蟹行修位置
  auto d = decideTerminalAction(p, s, readyObs(0.049, 2.0));
  EXPECT_EQ(d.action, TerminalAction::CRAB_POSITION);

  // XY 已达标 ⇒ 只需旋转
  TerminalState s2;
  d = decideTerminalAction(p, s2, readyObs(0.010, 12.0));
  EXPECT_EQ(d.action, TerminalAction::ROTATE_YAW);

  // 两者都达标 ⇒ 直接完成
  TerminalState s3;
  d = decideTerminalAction(p, s3, readyObs(0.020, 2.0));
  EXPECT_EQ(d.action, TerminalAction::ACCEPT);
}

TEST(TerminalPrecision, MeasuredFieldScenarioNeverReturnsToAckermann)
{
  // ★ 任务书第 7 条：复刻 2026-12-03 15:18 实测场景。
  //
  //   15:18:49  XY=0.029 m ≤ 0.030 m ⇒ 主动取消 Nav2（车速还有 0.077 m/s）
  //   15:18:51  停稳复测 XY=0.049 m / yaw 13.61° ⇒ 旧代码重发导航目标
  //             ⇒ DUBIN(R_min=0.5) 无法规划 ⇒ 恢复动作把车开出 3 m
  //   现在的唯一合法路径：旋转 → 复测 → 蟹行 → 验收。
  //
  // 断言：整个过程不得出现任何“回到阿克曼”的动作。
  TerminalPolicy p;
  p.max_position_adjustments = 2;
  p.max_yaw_adjustments = 1;
  TerminalState s;
  // 这里按真实顺序推进：accept 之前 ackermann_active 恒为 false
  std::string trail;

  // ① 停稳后实测：位置超差 + 朝向超差
  auto obs = readyObs(0.049, 13.61);
  auto d = decideTerminalAction(p, s, obs);
  EXPECT_EQ(d.action, TerminalAction::ROTATE_YAW);
  trail += terminalActionName(d.action);

  // ② 旋转后停稳复测：yaw 达标、位置仍 0.049 m（旋转带来少量漂移）
  ++s.yaw_adjustments;
  obs = readyObs(0.052, 1.5);
  d = decideTerminalAction(p, s, obs);
  EXPECT_EQ(d.action, TerminalAction::CRAB_POSITION);
  trail += "->";
  trail += terminalActionName(d.action);

  // ③ 蟹行收敛到 3 cm 内 ⇒ 完成
  ++s.position_adjustments;
  obs = readyObs(0.018, 2.0);
  d = decideTerminalAction(p, s, obs);
  EXPECT_EQ(d.action, TerminalAction::ACCEPT);
  trail += "->";
  trail += terminalActionName(d.action);

  EXPECT_EQ(trail, "ROTATE_YAW->CRAB_POSITION->ACCEPT");
  EXPECT_EQ(trail.find("ACKERMANN"), std::string::npos)
    << "到点后绝不允许再回到阿克曼（现场会画 R=0.56 m 圆弧）";
}

TEST(TerminalPrecision, TerminalPhaseForbidsAnyNavGoal)
{
  // ★ 任务书第 2/3 条：进入末端接管后禁止再发 NavigateToPose。
  EXPECT_TRUE(terminalPhaseAllowsNavGoal(false))
    << "远距导航阶段必须允许发导航目标";
  EXPECT_FALSE(terminalPhaseAllowsNavGoal(true))
    << "末端阶段必须禁止任何 NavigateToPose（含位置精修/姿态精修）";
}

TEST(TerminalPrecision, YawOkButCrabExhaustedAbortsInsteadOfAckermann)
{
  TerminalPolicy p;
  p.max_position_adjustments = 1;
  TerminalState s;
  s.yaw_adjustments = 1;
  s.position_adjustments = 1;      // 蟹行次数已用尽

  const auto d = decideTerminalAction(p, s, readyObs(0.080, 1.0));
  EXPECT_EQ(d.action, TerminalAction::ABORT)
    << "无安全可行方案时必须停车，不得降级为阿克曼绕行";
}

TEST(TerminalPrecision, PostRotationRecheckCanRequireCrabAgain)
{
  TerminalPolicy p;
  p.max_position_adjustments = 2;
  TerminalState s;
  s.yaw_adjustments = 1;   // 已经旋转过一次

  // 旋转后 XY 漂到 3.2 cm：必须重新做位置微调
  auto d = decideTerminalAction(p, s, readyObs(0.032, 1.0));
  EXPECT_EQ(d.action, TerminalAction::CRAB_POSITION)
    << "旋转结束后必须重新核验 XY，不能只看 yaw";

  // 位置微调一次后达标 ⇒ 接受
  ++s.position_adjustments;
  d = decideTerminalAction(p, s, readyObs(0.028, 2.0));
  EXPECT_EQ(d.action, TerminalAction::ACCEPT);
}

TEST(TerminalPrecision, YawCorrectionIsLimitedToAvoidOscillation)
{
  TerminalPolicy p;
  p.max_yaw_adjustments = 1;
  TerminalState s;

  auto d = decideTerminalAction(p, s, readyObs(0.01, 10.0));
  EXPECT_EQ(d.action, TerminalAction::ROTATE_YAW);
  ++s.yaw_adjustments;

  d = decideTerminalAction(p, s, readyObs(0.01, 10.0));
  EXPECT_EQ(d.action, TerminalAction::ABORT);
}

TEST(TerminalPrecision, CancelAndFaultNeverSwitchMode)
{
  TerminalPolicy p;
  TerminalState s;

  for (auto cause : {TerminalCause::TASK_CANCEL, TerminalCause::FAULT_STOP}) {
    auto obs = readyObs(0.01, 1.0);   // 即使位姿看似达标
    obs.cause = cause;
    const auto d = decideTerminalAction(p, s, obs);
    EXPECT_EQ(d.action, TerminalAction::ABORT)
      << terminalCauseName(cause) << " 不得被当成正常末端接管";
  }
}

TEST(TerminalPrecision, AcceptRequiresBothAxesAndHandoff)
{
  TerminalPolicy p;
  TerminalState s;

  auto obs = readyObs(0.03, 3.0);
  EXPECT_EQ(decideTerminalAction(p, s, obs).action, TerminalAction::ACCEPT);

  obs.handoff_ready = false;
  EXPECT_EQ(decideTerminalAction(p, s, obs).action,
    TerminalAction::WAIT_HANDOFF);
}

namespace
{

void expectSharedFinalAcceptance(const char * entry)
{
  TerminalPolicy policy;
  TerminalState state;
  auto obs = readyObs(0.03, 3.0);
  EXPECT_EQ(decideTerminalAction(policy, state, obs).action,
    TerminalAction::ACCEPT) << entry;
  obs.xy_err_m = 0.0301;
  EXPECT_EQ(decideTerminalAction(policy, state, obs).action,
    TerminalAction::CRAB_POSITION) << entry;
}

}  // namespace

TEST(TerminalPrecisionEntry, NormalNavigationTailUsesThreeCmThreeDeg)
{
  expectSharedFinalAcceptance("normal navigation completion");
}

TEST(TerminalPrecisionEntry, NearTakeoverUsesThreeCmThreeDeg)
{
  expectSharedFinalAcceptance("near takeover");
}

TEST(TerminalPrecisionEntry, NearLegUsesThreeCmThreeDeg)
{
  expectSharedFinalAcceptance("near leg");
}

TEST(TerminalPrecisionEntry, CrabToleranceRecheckUsesThreeCmThreeDeg)
{
  expectSharedFinalAcceptance("terminal crab tolerance recheck");
}

TEST(TerminalPrecision, NonFiniteMeasurementsAbort)
{
  TerminalPolicy p;
  TerminalState s;
  auto obs = readyObs(std::nan(""), 0.0);
  EXPECT_EQ(decideTerminalAction(p, s, obs).action, TerminalAction::ABORT);
  obs = readyObs(0.0, INFINITY);
  EXPECT_EQ(decideTerminalAction(p, s, obs).action, TerminalAction::ABORT);
}

// ============================================================
// 导航过程中的近距接管判定
// ============================================================

namespace
{

NearTakeoverInput navInput(double dist, double yaw_deg, double cmd_vx,
  double odom_vx, double odom_wz, double low_elapsed)
{
  NearTakeoverInput in;
  in.dist_m = dist;
  in.yaw_err_rad = yaw_deg * M_PI / 180.0;
  in.cmd_vx_mps = cmd_vx;
  in.odom_vx_mps = odom_vx;
  in.odom_wz_radps = odom_wz;
  in.low_cmd_elapsed_sec = low_elapsed;
  in.envelope_enabled = true;
  in.envelope_m = 1.0;
  in.xy_tol_m = 0.03;
  in.yaw_tol_rad = 3.0 * M_PI / 180.0;
  in.yaw_ready_xy_m = 0.10;
  in.min_speed_mps = 0.006;
  in.stall_sec = 1.0;
  return in;
}

}  // namespace

TEST(NearTakeover, XyReachedAlwaysStopsAckermann)
{
  EXPECT_EQ(decideNearTakeover(navInput(0.03, 30.0, 0.15, 0.15, 0.1, -1.0)),
    NearTakeoverTrigger::XY_REACHED);
  // 近距功能关闭也必须停（XY≤3cm 是独立的安全/验收边界）
  auto in = navInput(0.02, 30.0, 0.15, 0.15, 0.1, -1.0);
  in.envelope_enabled = false;
  EXPECT_EQ(decideNearTakeover(in), NearTakeoverTrigger::XY_REACHED);
}

TEST(NearTakeover, YawOnlyInsideEnvelope)
{
  // 位置已≤10cm、yaw 5°、且指令已是亚下限圆弧 ⇒ 立刻接管
  // （正是 14:29 事故形态：vx≈0.005 / wz≈0.009）
  EXPECT_EQ(decideNearTakeover(navInput(0.08, 5.0, 0.0047, 0.0, 0.0, -1.0)),
    NearTakeoverTrigger::YAW_ONLY);
  // 同样的 yaw 与距离，但 MPPI 还能发可执行速度 ⇒ 仍在正常收尾，不抢
  EXPECT_EQ(decideNearTakeover(navInput(0.08, 5.0, 0.15, 0.15, 0.1, -1.0)),
    NearTakeoverTrigger::NONE);
  // 仍在 10cm 外 ⇒ 不接管，继续由阿克曼靠近
  EXPECT_EQ(decideNearTakeover(navInput(0.11, 5.0, 0.0047, 0.0, 0.0, -1.0)),
    NearTakeoverTrigger::NONE);
  // yaw 已达标 ⇒ 不因 yaw 接管
  EXPECT_EQ(decideNearTakeover(navInput(0.08, 2.0, 0.0047, 0.0, 0.0, -1.0)),
    NearTakeoverTrigger::NONE);
}

TEST(NearTakeover, DeadbandStallNeedsNonZeroSubMinimumCommand)
{
  // 指令 0.0047（桥会归零）+ 实测已停 + 持续 1.2 s
  EXPECT_EQ(
    decideNearTakeover(navInput(0.50, 1.0, 0.0047, 0.0, 0.0, 1.2)),
    NearTakeoverTrigger::DEADBAND_STALL);
  // 还没到 1 s：继续等，不抢 Nav2
  EXPECT_EQ(
    decideNearTakeover(navInput(0.50, 1.0, 0.0047, 0.0, 0.0, 0.6)),
    NearTakeoverTrigger::NONE);
}

TEST(NearTakeover, DeadbandStallIgnoresPureZeroAndMotion)
{
  // Nav2 恢复/清图阶段是真零速：不得判卡死
  EXPECT_EQ(decideNearTakeover(navInput(0.50, 1.0, 0.0, 0.0, 0.0, 5.0)),
    NearTakeoverTrigger::NONE);
  // 轮子还在动（不同 min_moving_speed 配置）：不接管
  EXPECT_EQ(
    decideNearTakeover(navInput(0.50, 1.0, 0.0047, 0.05, 0.0, 5.0)),
    NearTakeoverTrigger::NONE);
  // 指令高于底盘下限：正常低速行驶，不接管
  EXPECT_EQ(
    decideNearTakeover(navInput(0.50, 1.0, 0.05, 0.05, 0.1, 5.0)),
    NearTakeoverTrigger::NONE);
}

TEST(NearTakeover, OutsideEnvelopeNoTakeover)
{
  // 1.02 m：超出 1 m 包络，即使 yaw 差很大也不接管
  EXPECT_EQ(decideNearTakeover(navInput(1.02, 60.0, 0.005, 0.0, 0.0, 5.0)),
    NearTakeoverTrigger::NONE);
  // 包络关闭：同样不接管
  auto in = navInput(0.50, 60.0, 0.005, 0.0, 0.0, 5.0);
  in.envelope_enabled = false;
  EXPECT_EQ(decideNearTakeover(in), NearTakeoverTrigger::NONE);
}
