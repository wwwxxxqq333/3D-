// Copyright 2026 manda project. MIT.
// rotate_core_logic 纯逻辑单测（无 ROS 依赖）：
//   流新鲜度 / 每目标一次 / 终点精度决策 / 起步触发 / 旋转 tick 判定。

#include <gtest/gtest.h>

#include <cmath>

#include "manda_controller_plugins/rotate_core_logic.hpp"

using namespace manda_bt;  // NOLINT

TEST(RotateCoreLogic, StreamFreshRejectsNeverSeenAndExpired)
{
  EXPECT_FALSE(streamFresh(10.0, -1.0, 1.0));   // 从未收到
  EXPECT_TRUE(streamFresh(10.0, 9.5, 1.0));     // 0.5 s 龄期
  EXPECT_TRUE(streamFresh(10.0, 9.0, 1.0));     // 恰好到期
  EXPECT_FALSE(streamFresh(10.0, 8.9, 1.0));    // 1.1 s
  // 时钟回退（last 在未来）按"不新鲜"处理，宁可保守
  EXPECT_FALSE(streamFresh(10.0, 10.5, 1.0));
}

TEST(RotateCoreLogic, SameGoalUsesPosAndYawEpsilon)
{
  GoalKey a{1.0, 2.0, 0.5, true};
  GoalKey b{1.005, 2.0, 0.5, true};      // 5 mm
  GoalKey c{1.02, 2.0, 0.5, true};       // 20 mm
  GoalKey d{1.0, 2.0, 0.52, true};       // 0.02 rad ≈ 1.15°
  GoalKey inv{1.0, 2.0, 0.5, false};

  EXPECT_TRUE(sameGoal(a, b));
  EXPECT_FALSE(sameGoal(a, c));
  EXPECT_FALSE(sameGoal(a, d));
  EXPECT_FALSE(sameGoal(a, inv));
}

TEST(RotateCoreLogic, RotationBudget)
{
  EXPECT_TRUE(canRotateAgain(0, 2));
  EXPECT_TRUE(canRotateAgain(1, 2));
  EXPECT_FALSE(canRotateAgain(2, 2));
  EXPECT_FALSE(canRotateAgain(0, 0));
}

TEST(RotateCoreLogic, PrecisionAcceptWhenBothWithinTolerance)
{
  const auto r = checkPrecision(0.0, 0.0, 0.0, 0.02, 0.0, 0.05, 0.03, deg2rad(3.0));
  EXPECT_TRUE(r.ok());
  EXPECT_NEAR(r.xy_err, 0.02, 1e-9);
  EXPECT_NEAR(r.yaw_err_deg, rad2deg(0.05), 1e-9);
  EXPECT_EQ(decidePrecisionAction(r), PrecisionAction::kAccept);
}

TEST(RotateCoreLogic, PrecisionRotateOnlyWhenXyOkYawOut)
{
  const auto r = checkPrecision(0.0, 0.0, 0.0, 0.01, 0.0, 0.20, 0.03, deg2rad(3.0));
  EXPECT_TRUE(r.xy_ok);
  EXPECT_FALSE(r.yaw_ok);
  EXPECT_EQ(decidePrecisionAction(r), PrecisionAction::kRotateOnly);
}

TEST(RotateCoreLogic, PrecisionRejectWhenXyOutEvenIfYawPerfect)
{
  const auto r = checkPrecision(0.0, 0.0, 0.0, 0.20, 0.0, 0.0, 0.03, deg2rad(3.0));
  EXPECT_FALSE(r.xy_ok);
  EXPECT_TRUE(r.yaw_ok);
  EXPECT_EQ(decidePrecisionAction(r), PrecisionAction::kReject);
}

TEST(RotateCoreLogic, PrecisionYawErrIsShortestAngle)
{
  // 目标 179°，当前 -179° ⇒ 最短误差 2°
  const auto r = checkPrecision(
    0.0, 0.0, deg2rad(-179.0), 0.0, 0.0, deg2rad(179.0), 0.03, deg2rad(3.0));
  EXPECT_NEAR(std::abs(r.yaw_err_deg), 2.0, 1e-6);
  EXPECT_TRUE(r.yaw_ok);
}

TEST(RotateCoreLogic, StartAlignTriggerIsThresholded)
{
  EXPECT_FALSE(startAlignNeeded(deg2rad(59.0)));
  EXPECT_TRUE(startAlignNeeded(deg2rad(61.0)));
  EXPECT_TRUE(startAlignNeeded(deg2rad(-61.0)));
  // 跨 ±180° 的情况：-179° 与 179° 的差是 2°，不该触发
  EXPECT_FALSE(startAlignNeeded(normRad(deg2rad(179.0) - deg2rad(-179.0))));
}

TEST(RotateCoreLogic, TickReachedBeforeTimeout)
{
  RotateTickInput in;
  in.yaw_err_rad = 0.01;
  in.yaw_tol_rad = 0.03;
  in.elapsed = 100.0;         // 即使超时，已到位优先
  in.timeout = 20.0;
  in.no_motion_limit = 2.5;
  EXPECT_EQ(decideRotateTick(in), RotateTick::kReached);
}

TEST(RotateCoreLogic, TickKeepsGoingWhileMoving)
{
  RotateTickInput in;
  in.yaw_err_rad = 1.0;
  in.elapsed = 3.0;
  in.timeout = 20.0;
  in.yaw_moved = true;
  in.no_motion_elapsed = 0.1;
  in.no_motion_limit = 2.5;
  EXPECT_EQ(decideRotateTick(in), RotateTick::kKeepGoing);
}

TEST(RotateCoreLogic, TickNoMotionWhenYawFrozen)
{
  RotateTickInput in;
  in.yaw_err_rad = 1.0;
  in.elapsed = 3.0;
  in.timeout = 20.0;
  in.yaw_moved = false;
  in.no_motion_elapsed = 3.0;
  in.no_motion_limit = 2.5;
  EXPECT_EQ(decideRotateTick(in), RotateTick::kNoMotion);
}

TEST(RotateCoreLogic, TickTimeout)
{
  RotateTickInput in;
  in.yaw_err_rad = 1.0;
  in.elapsed = 21.0;
  in.timeout = 20.0;
  in.yaw_moved = true;
  in.no_motion_elapsed = 0.1;
  EXPECT_EQ(decideRotateTick(in), RotateTick::kTimeout);
}

TEST(RotateCoreLogic, SafetyChecksTakePrecedenceOverProgress)
{
  RotateTickInput in;
  in.yaw_err_rad = 0.0;      // 已到位
  in.yaw_tol_rad = 0.03;
  in.health_ok = false;
  EXPECT_EQ(decideRotateTick(in), RotateTick::kHealthBad);

  in.health_ok = true;
  in.costmap_fresh = false;
  EXPECT_EQ(decideRotateTick(in), RotateTick::kCostmapStale);

  in.costmap_fresh = true;
  in.path_now_blocked = true;
  EXPECT_EQ(decideRotateTick(in), RotateTick::kObstacleAppeared);
}

// 传感器断流：健康汇总过期 / 代价图过期都必须先停车，且优先级高于"已到位"
TEST(RotateCoreLogic, SensorLossAbortsEvenWhenRotationLooksDone)
{
  RotateTickInput in;
  in.yaw_err_rad = 0.0;        // 看起来已到位
  in.yaw_tol_rad = 0.03;
  in.health_ok = false;        // 但 /perception_health 过期或 ERROR
  EXPECT_EQ(decideRotateTick(in), RotateTick::kHealthBad);

  in.health_ok = true;
  in.costmap_fresh = false;    // 代价图超龄 ⇒ 无法确认障碍，停车
  EXPECT_EQ(decideRotateTick(in), RotateTick::kCostmapStale);
}

// 旋转途中新出现的障碍必须压过"继续转"的判定
TEST(RotateCoreLogic, NewObstacleStopsRotationImmediately)
{
  RotateTickInput in;
  in.yaw_err_rad = 1.2;
  in.elapsed = 1.0;
  in.timeout = 20.0;
  in.yaw_moved = true;
  in.no_motion_elapsed = 0.0;
  in.path_now_blocked = true;
  EXPECT_EQ(decideRotateTick(in), RotateTick::kObstacleAppeared);
}

TEST(RotateCoreLogic, DiagnosticsStringContainsBothErrors)
{
  const auto r = checkPrecision(0.0, 0.0, 0.0, 0.10, 0.0, 0.10, 0.03, deg2rad(3.0));
  const auto s = precisionToString(r, 0.03, 3.0);
  EXPECT_NE(s.find("XY=0.100"), std::string::npos);
  EXPECT_NE(s.find("OUT"), std::string::npos);
  EXPECT_NE(s.find("yaw=+5.7"), std::string::npos);
}
