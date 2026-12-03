// Copyright 2026 manda
//
// 蟹形能力边界（crab_capability.hpp）的回归测试。
//
// 直接对应 2026-10-27 复核第 2 条：
//   "V1.24 协议明确写着 0x02 斜移模式四轮转角范围为 ±90°。
//    旧源码里的 max_steer_angle=45° 属于另一套阿克曼解算，
//    不能直接当成蟹行的物理上限。"
//
// 关键点：
//   · 阿克曼 δ 决定转弯半径 R = L/tan(δ)，与蟹形 φ 无关；
//   · 蟹形 φ 是四轮同向摆角，协议给的是 ±90°；
//   · "协议声明" ≠ "本车已验证"，所以要分三层（协议/实测/是否允许未验证）。

#include <gtest/gtest.h>

#include <cmath>

#include "manda_motion_interfaces/crab_capability.hpp"

using manda_motion::CrabCapability;
using manda_motion::crabDirAllowed;
using manda_motion::crabNeedsReverse;
using manda_motion::crabWheelAngleDeg;
using manda_motion::effectiveCrabDirDeg;
using manda_motion::kCrabProtocolDirDeg;

namespace
{

constexpr double kDeg = M_PI / 180.0;

// ------------------------------------------------------------
// 1. 有效上限的三层语义
// ------------------------------------------------------------
TEST(CrabCapability, ProtocolDefaultIs90)
{
  // 协议 V1.24：0x02 四轮转角 ±90°
  EXPECT_DOUBLE_EQ(kCrabProtocolDirDeg, 90.0);
}

TEST(CrabCapability, UnverifiedAndNotAllowedMeansClosed)
{
  CrabCapability cap;
  cap.protocol_deg = 90.0;
  cap.verified_deg = 0.0;
  cap.allow_unverified = false;
  EXPECT_DOUBLE_EQ(effectiveCrabDirDeg(cap), 0.0)
    << "未标定且不允许未验证时，必须完全不放开横移";
  EXPECT_FALSE(cap.verified());
}

TEST(CrabCapability, UnverifiedButAllowedUsesProtocol)
{
  CrabCapability cap;
  cap.protocol_deg = 90.0;
  cap.verified_deg = 0.0;
  cap.allow_unverified = true;
  EXPECT_DOUBLE_EQ(effectiveCrabDirDeg(cap), 90.0);
}

TEST(CrabCapability, VerifiedSmallerThanProtocolWins)
{
  CrabCapability cap;
  cap.protocol_deg = 90.0;
  cap.verified_deg = 60.0;      // 实车只标到 60°
  cap.allow_unverified = true;
  EXPECT_DOUBLE_EQ(effectiveCrabDirDeg(cap), 60.0)
    << "已标定值不得被协议值覆盖";
}

TEST(CrabCapability, VerifiedLargerThanProtocolIsClamped)
{
  CrabCapability cap;
  cap.protocol_deg = 90.0;
  cap.verified_deg = 120.0;     // 不可能：协议只到 90°
  EXPECT_DOUBLE_EQ(effectiveCrabDirDeg(cap), 90.0);
}

TEST(CrabCapability, VerifiedAloneAllowsCrabWithoutUnverifiedFlag)
{
  CrabCapability cap;
  cap.protocol_deg = 90.0;
  cap.verified_deg = 90.0;
  cap.allow_unverified = false;   // 已标定时这个开关无意义
  EXPECT_DOUBLE_EQ(effectiveCrabDirDeg(cap), 90.0);
}

// ------------------------------------------------------------
// 2. 方向判定
// ------------------------------------------------------------
TEST(CrabCapability, NinetyDegreesIsPureLateral)
{
  // 90° 就是纯侧向横移：轮角 90°，只有 Vy，无 Vx
  EXPECT_NEAR(crabWheelAngleDeg(90.0), 90.0, 1e-9);
  EXPECT_NEAR(crabWheelAngleDeg(-90.0), -90.0, 1e-9);
  // 90° 本身不属于"需要反向"（Vx=0 不是负）
  EXPECT_FALSE(crabNeedsReverse(90.0));
  EXPECT_FALSE(crabNeedsReverse(-90.0));
}

TEST(CrabCapability, ForwardConeAt90CoversHalfPlane)
{
  // limit=90° 且不允许反向 ⇒ Vx>=0 的整个半平面都可达
  EXPECT_TRUE(crabDirAllowed(0.0, 90.0, false));
  EXPECT_TRUE(crabDirAllowed(58.0, 90.0, false));
  EXPECT_TRUE(crabDirAllowed(90.0, 90.0, false));
  EXPECT_FALSE(crabDirAllowed(91.0, 90.0, false));
  EXPECT_FALSE(crabDirAllowed(-91.0, 90.0, false));
}

TEST(CrabCapability, ReverseAt90CoversWholePlane)
{
  // limit=90° 且允许反向 ⇒ 任意方向都可达（前进锥∪后退锥=全平面）
  for (double d = -180.0; d <= 180.0; d += 5.0) {
    EXPECT_TRUE(crabDirAllowed(d, 90.0, true)) << "方向 " << d << "° 不可达";
  }
}

TEST(CrabCapability, ZeroLimitRejectsEverything)
{
  EXPECT_FALSE(crabDirAllowed(0.0, 0.0, true));
  EXPECT_FALSE(crabDirAllowed(45.0, 0.0, false));
}

TEST(CrabCapability, AckermannAngleIsNotCrabAngle)
{
  // 关键回归：把阿克曼的 45° 当蟹形上限时，58° 会被误判不可行。
  // 这不是"参数调紧一点"，是把两套几何混为一谈。
  EXPECT_FALSE(crabDirAllowed(58.0, 45.0, false))
    << "45° 锥下 58° 本来就不行（对照）";
  EXPECT_TRUE(crabDirAllowed(58.0, 90.0, false))
    << "按协议 ±90°，58° 应当可行；若这里失败说明又用了阿克曼角度";
  // 轮角本身 58° 也在 ±90° 内
  EXPECT_LE(std::abs(crabWheelAngleDeg(58.0)), 90.0);
}

TEST(CrabCapability, WheelAngleAtRealFailureDirection)
{
  // 现场 WP3→WP4 需要 -111.7°
  //   等效轮角 = -111.7 + 180 = +68.3°
  EXPECT_NEAR(crabWheelAngleDeg(-111.7), 68.3, 1e-6);
  EXPECT_TRUE(crabNeedsReverse(-111.7));
  // 按协议 ±90°（不允许反向）⇒ 不可行，因为需要 Vx<0
  EXPECT_FALSE(crabDirAllowed(-111.7, 90.0, false));
  // 允许反向后 ⇒ 可行（轮角 68.3° 在 ±90° 内）
  EXPECT_TRUE(crabDirAllowed(-111.7, 90.0, true))
    << "68.3° 轮角在协议范围内，允许反向时这一段单段就能走";
  EXPECT_LE(std::abs(crabWheelAngleDeg(-111.7)), 90.0);
}

// ------------------------------------------------------------
// 3. 角度归一化
// ------------------------------------------------------------
TEST(CrabCapability, AngleNormalization)
{
  EXPECT_NEAR(manda_motion::normDeg180(190.0), -170.0, 1e-9);
  EXPECT_NEAR(manda_motion::normDeg180(-190.0), 170.0, 1e-9);
  EXPECT_NEAR(manda_motion::normDeg180(540.0), 180.0, 1e-9);
  EXPECT_NEAR(manda_motion::normDeg180(-180.0), 180.0, 1e-9);
}

}  // namespace
