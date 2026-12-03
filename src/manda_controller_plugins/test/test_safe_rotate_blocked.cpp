// Copyright 2026 manda project. MIT.
// 安全旋转"被阻挡"的离线测试：
//   在合成 OccupancyGrid 上验证 ——
//   ① 空旷区任意角度都通过；
//   ② 障碍只挡得住"扫到它"的角度，其余角度仍可通过；
//   ③ 被挡角度必须被候选选择跳过；
//   ④ 四周净空不足时没有任何候选，函数返回 false（车不动）。

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>

#include "manda_collision_check/sweep_check.hpp"
#include "manda_controller_plugins/safe_rotate_search.hpp"

using manda_collision_check::CostQuery;
using manda_collision_check::Point2;
using manda_collision_check::sweepRotation;

namespace
{
constexpr double kRes = 0.05;

/// 60x60 @0.05 m，原点 (-1.5,-1.5) 的自由图（cost 0）。
nav_msgs::msg::OccupancyGrid makeFreeGrid()
{
  nav_msgs::msg::OccupancyGrid g;
  g.info.resolution = static_cast<float>(kRes);
  g.info.width = 60;
  g.info.height = 60;
  g.info.origin.position.x = -1.5;
  g.info.origin.position.y = -1.5;
  g.info.origin.orientation.w = 1.0;
  g.data.assign(static_cast<std::size_t>(60) * 60, 0);
  return g;
}

/// 画一条水平带：格心 y ∈ [y_lo, y_hi] 的格子标 100。
void drawHorizontalBand(
  nav_msgs::msg::OccupancyGrid & g, double y_lo, double y_hi)
{
  const auto & info = g.info;
  for (std::size_t my = 0; my < info.height; ++my) {
    const double wy = info.origin.position.y + (my + 0.5) * info.resolution;
    if (wy < y_lo || wy > y_hi) {
      continue;
    }
    for (std::size_t mx = 0; mx < info.width; ++mx) {
      g.data[my * info.width + mx] = 100;
    }
  }
}

/// 车体 footprint：0.73 x 0.50（与 param_manda.yaml 一致）
std::vector<Point2> footprint()
{
  return {{-0.365, -0.25}, {-0.365, 0.25}, {0.365, 0.25}, {0.365, -0.25}};
}

CostQuery query(const nav_msgs::msg::OccupancyGrid & g)
{
  return CostQuery{&g, 100, 99, true, true};
}

bool sweepAt(const nav_msgs::msg::OccupancyGrid & g, double deg)
{
  return sweepRotation(
    query(g), footprint(), 0.0, 0.0, 0.0, deg * M_PI / 180.0, 2.0, 0.02).ok;
}
}  // namespace

TEST(SafeRotateSweep, FreeSpaceAcceptsAnyAngle)
{
  auto g = makeFreeGrid();
  for (double deg : {10.0, 30.0, -30.0, 90.0, -90.0, 150.0, -150.0}) {
    EXPECT_TRUE(sweepAt(g, deg)) << "deg=" << deg;
  }
}

TEST(SafeRotateSweep, ObstacleBlocksOnlyAnglesThatSweepIntoIt)
{
  auto g = makeFreeGrid();
  // 仅车体 +y 一侧有墙：格心 0.375 / 0.425 都落在带内 ⇒ 占据 [0.35, 0.45]
  drawHorizontalBand(g, 0.35, 0.45);

  // 小角度：角点最远 y≈0.32 < 0.35 ⇒ 通过
  EXPECT_TRUE(sweepAt(g, +10.0));
  EXPECT_TRUE(sweepAt(g, -10.0));
  // 大角度：角点扫进上方墙 ⇒ 拒绝
  EXPECT_FALSE(sweepAt(g, +30.0));
  EXPECT_FALSE(sweepAt(g, +90.0));
}

TEST(SafeRotateSweep, ObstacleOnBothSidesBlocksAllRotation)
{
  auto g = makeFreeGrid();
  drawHorizontalBand(g, -0.35, -0.25);
  drawHorizontalBand(g, 0.25, 0.35);
  for (double deg : {10.0, 30.0, 90.0, -10.0, -30.0, -90.0}) {
    EXPECT_FALSE(sweepAt(g, deg)) << "两侧夹住仍判通过: " << deg;
  }
}

TEST(SafeRotateSelection, SkipsBlockedCandidateAndPicksSafeOne)
{
  auto g = makeFreeGrid();
  drawHorizontalBand(g, 0.35, 0.45);

  const auto c = manda_bt::buildRotateCandidates(10.0, 60.0, +1);
  const std::vector<bool> skip(c.size(), false);

  double deg = 0.0;
  std::size_t idx = 999;
  const bool found = manda_bt::selectRotateDelta(
    c, skip, [&](double d) {return sweepAt(g, d);}, deg, idx);

  ASSERT_TRUE(found);
  EXPECT_DOUBLE_EQ(deg, 10.0) << "应选第一个安全候选 +10°";
  EXPECT_EQ(idx, 0u);
}

TEST(SafeRotateSelection, NoCandidateWhenAllSidesBlocked)
{
  auto g = makeFreeGrid();
  drawHorizontalBand(g, -0.45, -0.35);
  drawHorizontalBand(g, 0.35, 0.45);

  const auto c = manda_bt::buildRotateCandidates(30.0, 150.0, 0);
  const std::vector<bool> skip(c.size(), false);

  double deg = 0.0;
  std::size_t idx = 0;
  const bool found = manda_bt::selectRotateDelta(
    c, skip, [&](double d) {return sweepAt(g, d);}, deg, idx);

  EXPECT_FALSE(found) << "净空不足时必须无候选（车不动），却选中 " << deg << "°";
}

TEST(SafeRotateSweep, UnknownCellsAreTreatedAsBlocked)
{
  auto g = makeFreeGrid();
  std::fill(g.data.begin(), g.data.end(), static_cast<int8_t>(-1));
  EXPECT_FALSE(sweepAt(g, 30.0));
}
