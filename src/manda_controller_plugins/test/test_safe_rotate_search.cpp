// Copyright 2026 manda project. MIT.
// 覆盖：候选角度生成顺序（最小改动优先 / 方向偏好 / 非法参数）、
//       跳过已试角度、全部失败时返回 false、日志串格式。

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "manda_controller_plugins/safe_rotate_search.hpp"

using manda_bt::buildRotateCandidates;
using manda_bt::preferSignFromBearing;
using manda_bt::rotateCandidatesToString;
using manda_bt::selectRotateDelta;

namespace
{
std::vector<double> expect(std::initializer_list<double> v)
{
  return std::vector<double>(v);
}
}  // namespace

TEST(SafeRotateSearch, CandidatesAscendByMagnitude)
{
  const auto c = buildRotateCandidates(30.0, 150.0, +1);
  EXPECT_EQ(c, expect({30, -30, 60, -60, 90, -90, 120, -120, 150, -150}));
}

TEST(SafeRotateSearch, NegativePreferenceTriesOtherSideFirst)
{
  const auto c = buildRotateCandidates(45.0, 90.0, -1);
  EXPECT_EQ(c, expect({-45, 45, -90, 90}));
}

TEST(SafeRotateSearch, ZeroPreferenceIsDeterministic)
{
  const auto a = buildRotateCandidates(30.0, 60.0, 0);
  const auto b = buildRotateCandidates(30.0, 60.0, 0);
  EXPECT_EQ(a, b);
  EXPECT_EQ(a, expect({30, -30, 60, -60}));
}

TEST(SafeRotateSearch, NeverEmitsZeroAngle)
{
  for (double step : {5.0, 15.0, 30.0, 90.0}) {
    const auto c = buildRotateCandidates(step, 150.0, +1);
    for (double d : c) {
      EXPECT_GT(std::abs(d), 1e-9) << "step=" << step;
    }
  }
}

TEST(SafeRotateSearch, MaxIsRoundedDownToWholeSteps)
{
  // 上限 100 不能给出 120
  const auto c = buildRotateCandidates(30.0, 100.0, +1);
  EXPECT_EQ(c, expect({30, -30, 60, -60, 90, -90}));
}

TEST(SafeRotateSearch, InvalidParametersYieldEmptyList)
{
  EXPECT_TRUE(buildRotateCandidates(0.0, 150.0, +1).empty());
  EXPECT_TRUE(buildRotateCandidates(-30.0, 150.0, +1).empty());
  EXPECT_TRUE(buildRotateCandidates(30.0, 0.0, +1).empty());
  EXPECT_TRUE(buildRotateCandidates(std::nan(""), 150.0, +1).empty());
}

TEST(SafeRotateSearch, PreferSignFromBearing)
{
  EXPECT_EQ(preferSignFromBearing(0.5), +1);
  EXPECT_EQ(preferSignFromBearing(-0.5), -1);
  EXPECT_EQ(preferSignFromBearing(0.01), 0);      // 死区内
  EXPECT_EQ(preferSignFromBearing(std::nan("")), 0);
}

TEST(SafeRotateSearch, SelectsFirstFeasibleInOrder)
{
  const auto c = buildRotateCandidates(30.0, 150.0, +1);
  const std::vector<bool> skip(c.size(), false);

  double deg = 0.0;
  std::size_t idx = 999;
  // 只允许 60°
  const bool ok = selectRotateDelta(
    c, skip, [](double d) {return std::abs(d - 60.0) < 1e-9;}, deg, idx);
  ASSERT_TRUE(ok);
  EXPECT_DOUBLE_EQ(deg, 60.0);
  EXPECT_EQ(idx, 2u);   // +30, -30, +60
}

TEST(SafeRotateSearch, SkipsMaskedCandidates)
{
  const auto c = buildRotateCandidates(30.0, 150.0, +1);
  std::vector<bool> skip(c.size(), false);
  skip[0] = true;   // +30 已试过
  skip[1] = true;   // -30

  double deg = 0.0;
  std::size_t idx = 999;
  const bool ok = selectRotateDelta(c, skip, [](double) {return true;}, deg, idx);
  ASSERT_TRUE(ok);
  EXPECT_DOUBLE_EQ(deg, 60.0);
  EXPECT_EQ(idx, 2u);
}

TEST(SafeRotateSearch, FailsWhenNothingFeasible)
{
  const auto c = buildRotateCandidates(30.0, 150.0, +1);
  const std::vector<bool> skip(c.size(), false);

  double deg = 0.0;
  std::size_t idx = 0;
  const bool ok = selectRotateDelta(c, skip, [](double) {return false;}, deg, idx);
  EXPECT_FALSE(ok);
  EXPECT_EQ(idx, c.size());
}

TEST(SafeRotateSearch, ToleratesShorterSkipMask)
{
  const auto c = buildRotateCandidates(30.0, 60.0, +1);   // 4 个
  const std::vector<bool> skip;                            // 空表

  double deg = 0.0;
  std::size_t idx = 0;
  const bool ok = selectRotateDelta(c, skip, [](double) {return true;}, deg, idx);
  ASSERT_TRUE(ok);
  EXPECT_DOUBLE_EQ(deg, 30.0);
  EXPECT_EQ(idx, 0u);
}

TEST(SafeRotateSearch, LogStringIsCompact)
{
  const auto c = buildRotateCandidates(30.0, 60.0, +1);
  EXPECT_EQ(rotateCandidatesToString(c), "+30,-30,+60,-60");
  EXPECT_EQ(rotateCandidatesToString({}), "");
}
