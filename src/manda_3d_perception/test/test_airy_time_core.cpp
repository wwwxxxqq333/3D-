// Copyright 2026 manda project. MIT.
// 覆盖：大数绝对时间相减精度、t0 选择、NaN、非单调、跨度超限、时间回退。

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "manda_3d_perception/airy_time_core.hpp"

using manda_3d_perception::computeFrameTime;
using manda_3d_perception::relativeSeconds;
using manda_3d_perception::floatRelativePrecisionOk;
using manda_3d_perception::timeRegressed;
using manda_3d_perception::decideHeaderStamp;
using manda_3d_perception::clockBaseMismatch;
using manda_3d_perception::StampMode;

namespace
{
using Mask = std::vector<std::uint8_t>;
inline Mask mk(std::initializer_list<std::uint8_t> v) { return Mask(v); }
}  // namespace

// ---------------------------------------------------------------- 精度

TEST(AiryTimeCore, RelativeSecondsKeepsMicrosecondAtLargeAbsoluteTime)
{
  // 模拟 2026 年 Unix 时间：1.794e9 s
  const double t0 = 1.794e9;
  const double step = 7.616e-6;  // Airy firing_tss 的最小间隔

  // double 在 t0 处的 ulp —— 这是「绝对时间」本身能被表达的最小增量，
  // 任何相减都不可能优于它。Airy 真实时钟约 4e3 s，ulp 约 4.5e-13，远优于此处。
  const double d_ulp = std::nextafter(t0, std::numeric_limits<double>::infinity()) - t0;
  printf("[info] double ulp at %.3e = %.6e s\n", t0, d_ulp);

  for (int k = 0; k < 8; ++k) {
    const double true_rel = static_cast<double>(k) * step;
    const double abs_t = t0 + true_rel;      // 输入构造本身的量化
    const float rel = relativeSeconds(abs_t, t0);
    const double err = std::fabs(static_cast<double>(rel) - true_rel);
    EXPECT_LE(err, d_ulp + 1e-12) << "k=" << k << " err=" << err << " ulp=" << d_ulp;
    // 工程判据：误差必须远小于 1 us
    EXPECT_LT(err, 1.0e-6) << "k=" << k;
  }
}

TEST(AiryTimeCore, RealLidarClockGivesSubNanosecondResolution)
{
  // 实测雷达时钟约 4029 s：double 在此处的 ulp 约 4.5e-13 s，
  // 相对 Airy 最小 firing 间隔 7.616e-6 s 有约 7 个数量级余量。
  const double t0 = 4029.399989160;
  const double d_ulp = std::nextafter(t0, std::numeric_limits<double>::infinity()) - t0;
  printf("[info] double ulp at lidar clock %.6f = %.6e s\n", t0, d_ulp);
  EXPECT_LT(d_ulp, 1.0e-11);
  const double step = 7.616e-6;
  const double abs_t = t0 + step;
  const float rel = relativeSeconds(abs_t, t0);
  EXPECT_NEAR(static_cast<double>(rel), step, 1.0e-11);
}

TEST(AiryTimeCore, FloatCastOfAbsoluteTimeDestroysFrameResolution)
{
  // 反例记录：1.794e9 s 处 float32 ulp = 128 s。
  // 若先把绝对时间转 float 再相减，0.1 s 的帧内跨度会被完全抹成 0。
  const double t0 = 1.794e9;
  const float f0 = static_cast<float>(t0);
  const float f1 = static_cast<float>(t0 + 0.0999);
  EXPECT_EQ(f0, f1) << "float32 在 1.8e9 处无帧内分辨率";
}

TEST(AiryTimeCore, FloatCastLosesSubMillisecondEvenAtSmallClock)
{
  // 即使雷达时钟只有 4029 s，float32 ulp 仍约 244 us，
  // 远大于 Airy 的最小 firing 间隔 7.616 us。
  const double t0 = 4029.4;
  const float f0 = static_cast<float>(t0);
  const float f1 = static_cast<float>(t0 + 7.616e-6);
  EXPECT_EQ(f0, f1);
}

TEST(AiryTimeCore, DoubleSubtractBeforeCastIsRequired)
{
  // 反例：先把绝对时间转 float 再相减，会丢掉整个帧内分辨率
  const double t0 = 4029.399989160;
  const double step = 7.616e-6;
  const double abs_t = t0 + step;

  const float good = relativeSeconds(abs_t, t0);
  const float bad = static_cast<float>(abs_t) - static_cast<float>(t0);

  EXPECT_NEAR(static_cast<double>(good), step, 1.0e-9);
  // bad 要么被抹成 0，要么误差远大于真值（记录该反模式确实会失真）
  EXPECT_TRUE(bad == 0.0f || std::fabs(static_cast<double>(bad) - step) > 1.0e-7)
    << "bad=" << bad << " step=" << step;
}

TEST(AiryTimeCore, FloatPrecisionOkForTypicalSpan)
{
  double ulp = 0.0;
  EXPECT_TRUE(floatRelativePrecisionOk(0.0999, &ulp));
  EXPECT_LT(ulp, 1.0e-5);
  EXPECT_GT(ulp, 0.0);
}

// ---------------------------------------------------------------- t0 选择

TEST(AiryTimeCore, T0UsesEarliestValidPointTime)
{
  // 第 0 点 xyz 无效但时间最早；第 1、2 点有效。
  // emit_only_valid=true 时无效点不会被输出，t0 应取有效点最小值。
  std::vector<double> t{100.0, 100.05, 100.09};
  Mask valid = mk({0, 1, 1});
  auto r = computeFrameTime(
    t.data(), valid.data(), t.size(), 0.5, true, 0.0, true);

  EXPECT_DOUBLE_EQ(r.t0, 100.05);  // 用有效点，不用无效点的 100.0
  EXPECT_TRUE(r.t0_from_valid_only);
  EXPECT_NEAR(r.t_span, 0.04, 1e-9);
  EXPECT_EQ(r.n_xyz_valid, 2u);
  EXPECT_EQ(r.n_time_finite, 3u);
  EXPECT_EQ(r.n_used_for_t0, 2u);
  // 无效点被跳过，不会产生负相对时间
  EXPECT_EQ(r.n_negative_rel, 0u);
  EXPECT_TRUE(r.ok) << r.reason;
}

TEST(AiryTimeCore, T0CoversAllFinitePointsWhenInvalidAreEmitted)
{
  // emit_only_valid=false 时无效点也会被输出，
  // t0 必须取全体有限点的最小值，否则较早的无效点会得到负相对时间。
  std::vector<double> t{100.0, 100.05, 100.09};
  Mask valid = mk({0, 1, 1});
  auto r = computeFrameTime(
    t.data(), valid.data(), t.size(), 0.5, true, 0.0, false);

  EXPECT_DOUBLE_EQ(r.t0, 100.0);
  EXPECT_FALSE(r.t0_from_valid_only);
  EXPECT_NEAR(r.t_span, 0.09, 1e-9);
  EXPECT_EQ(r.n_used_for_t0, 3u);
  EXPECT_EQ(r.n_negative_rel, 0u);
  EXPECT_TRUE(r.ok) << r.reason;
}

TEST(AiryTimeCore, T0FallsBackToAllFiniteWhenNoValidPoint)
{
  std::vector<double> t{5.0, 5.1};
  Mask valid = mk({0, 0});
  auto r = computeFrameTime(t.data(), valid.data(), t.size(), 0.5, true);

  ASSERT_TRUE(r.ok) << r.reason;
  EXPECT_DOUBLE_EQ(r.t0, 5.0);
  EXPECT_FALSE(r.t0_from_valid_only);
  EXPECT_EQ(r.n_xyz_valid, 0u);
}

TEST(AiryTimeCore, NullValidArrayTreatsAllAsValid)
{
  std::vector<double> t{1.0, 1.2, 1.4};
  auto r = computeFrameTime(t.data(), nullptr, t.size(), 0.5, true);
  ASSERT_TRUE(r.ok) << r.reason;
  EXPECT_DOUBLE_EQ(r.t0, 1.0);
  EXPECT_EQ(r.n_xyz_valid, 3u);
}

// ---------------------------------------------------------------- 异常帧

TEST(AiryTimeCore, AllNaNTimeRejected)
{
  std::vector<double> t{std::nan(""), std::nan("")};
  Mask valid = mk({1, 1});
  auto r = computeFrameTime(t.data(), valid.data(), t.size(), 0.5, true);
  EXPECT_FALSE(r.ok);
  EXPECT_FALSE(r.reason.empty());
}

TEST(AiryTimeCore, PartialNaNTimeSkipsBadPoints)
{
  std::vector<double> t{std::nan(""), 10.0, 10.1};
  Mask valid = mk({1, 1, 1});
  auto r = computeFrameTime(t.data(), valid.data(), t.size(), 0.5, true);
  ASSERT_TRUE(r.ok) << r.reason;
  EXPECT_DOUBLE_EQ(r.t0, 10.0);
  EXPECT_EQ(r.n_time_finite, 2u);
  EXPECT_EQ(r.n_used_for_t0, 2u);
}

TEST(AiryTimeCore, EmptyFrameRejected)
{
  auto r = computeFrameTime(nullptr, nullptr, 0, 0.5, true);
  EXPECT_FALSE(r.ok);
}

TEST(AiryTimeCore, NonMonotonicTimeRejectedWithoutNegative)
{
  // 时间前进但顺序打乱：单调性破坏，但相对时间不为负
  std::vector<double> t{10.0, 10.2, 10.1};
  Mask valid = mk({1, 1, 1});
  auto r = computeFrameTime(t.data(), valid.data(), t.size(), 0.5, true);
  EXPECT_FALSE(r.ok);
  EXPECT_FALSE(r.monotonic);
  EXPECT_EQ(r.n_negative_rel, 0u);
}

TEST(AiryTimeCore, NonMonotonicTimeAcceptedWhenNotRequired)
{
  std::vector<double> t{10.0, 10.2, 10.1};
  Mask valid = mk({1, 1, 1});
  auto r = computeFrameTime(t.data(), valid.data(), t.size(), 0.5, false);
  EXPECT_TRUE(r.ok) << r.reason;
  EXPECT_FALSE(r.monotonic);
}

TEST(AiryTimeCore, ExcessiveSpanRejected)
{
  std::vector<double> t{1.0, 3.0};  // 2 s > 0.5 s
  Mask valid = mk({1, 1});
  auto r = computeFrameTime(t.data(), valid.data(), t.size(), 0.5, true);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.reason.find("span"), std::string::npos);
}

// 实测：Airy 每 10 帧中有 1 帧（带 32° 缺口、height=860）在 ring 95->0
// 交界处出现 1 处约 97 us 的逆序。容差必须能放行，超容差必须拒绝。
TEST(AiryTimeCore, SmallRegressionWithinToleranceAccepted)
{
  // 前一周期末点 10.100000，后一周期首点比它早 97 us（ring 95 -> 0 交界）
  std::vector<double> t{10.0, 10.05, 10.100000, 10.099903};
  Mask valid = mk({1, 1, 1, 1});
  auto r = computeFrameTime(t.data(), valid.data(), t.size(), 0.5, true, 5.0e-4);
  EXPECT_TRUE(r.ok) << r.reason;
  EXPECT_TRUE(r.monotonic);
  EXPECT_EQ(r.n_regress, 1u);
  EXPECT_NEAR(r.max_regress, 97.0e-6, 1e-9);
}

TEST(AiryTimeCore, LargeRegressionBeyondToleranceRejected)
{
  std::vector<double> t{10.0, 10.05, 10.040, 10.100};  // 10 ms 逆序 > 0.5 ms
  Mask valid = mk({1, 1, 1, 1});
  auto r = computeFrameTime(t.data(), valid.data(), t.size(), 0.5, true, 5.0e-4);
  EXPECT_FALSE(r.ok);
  EXPECT_FALSE(r.monotonic);
  EXPECT_EQ(r.n_regress, 1u);
  EXPECT_NEAR(r.max_regress, 0.010, 1e-9);
}

TEST(AiryTimeCore, ZeroToleranceRejectsAnyRegression)
{
  std::vector<double> t{10.0, 10.100000, 10.099903};  // 97 us 逆序
  Mask valid = mk({1, 1, 1});
  auto r = computeFrameTime(t.data(), valid.data(), t.size(), 0.5, true, 0.0);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.n_regress, 1u);
}

TEST(AiryTimeCore, SpanCheckDisabledWhenZero)
{
  std::vector<double> t{1.0, 3.0};
  Mask valid = mk({1, 1});
  auto r = computeFrameTime(t.data(), valid.data(), t.size(), 0.0, true);
  EXPECT_TRUE(r.ok) << r.reason;
  EXPECT_NEAR(r.t_span, 2.0, 1e-12);
}

// ---------------------------------------------------------------- 帧间

TEST(AiryTimeCore, TimeRegressionDetected)
{
  EXPECT_TRUE(timeRegressed(100.0, 99.0, 1e-4));
  EXPECT_FALSE(timeRegressed(100.0, 100.1, 1e-4));
  EXPECT_FALSE(timeRegressed(100.0, 100.0 - 1e-5, 1e-3));
}

TEST(AiryTimeCore, HeaderStampModes)
{
  EXPECT_DOUBLE_EQ(decideHeaderStamp(StampMode::kLidar, 4029.4, 1.794e9), 4029.4);
  EXPECT_DOUBLE_EQ(decideHeaderStamp(StampMode::kHost, 4029.4, 1.794e9), 1.794e9);
}

TEST(AiryTimeCore, ClockBaseMismatchDetection)
{
  // 本次实测：雷达时钟 ~4.0e3 s，主机 ~1.794e9 s
  EXPECT_TRUE(clockBaseMismatch(4029.4, 1.794e9));
  EXPECT_FALSE(clockBaseMismatch(1.794e9, 1.794e9 + 0.1));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
