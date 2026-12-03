// Copyright 2026 manda
//
// leg_supervisor 的回归测试。
//
// 直接对应 2026-10-27 复核意见里的三条要求：
//   (a) 正常绕障、暂时远离目标 —— 不能触发停车
//   (b) 原地来回走、净进展为 0 —— 应触发停车 + 重新决策
//   (c) 重规划后路径长度跳变 —— 不能只靠"距目标多远"判成功/失败
//
// 另有"旋转阶段不判位移""偏离路径""回退"等边界。
//
// 这些用例全部离线可跑，不依赖 ROS、不依赖真机。

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "manda_multimode_navigation/leg_supervisor.hpp"

using manda_supervision::LegPhase;
using manda_supervision::LegSupervisor;
using manda_supervision::PathPolyline;
using manda_supervision::SupervisorAction;
using manda_supervision::SupervisorConfig;
using manda_supervision::SupervisorInput;

namespace
{

// ------------------------------------------------------------
// 工具：把折线按固定弧长步长采样成位姿序列
// ------------------------------------------------------------
struct Pose
{
  double x, y, s;
};

std::vector<Pose> samplePolyline(const PathPolyline & pl,
  const std::vector<std::pair<double, double>> & pts,
  double step)
{
  std::vector<Pose> out;
  for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
    const double x0 = pts[i].first, y0 = pts[i].second;
    const double x1 = pts[i + 1].first, y1 = pts[i + 1].second;
    const double seg = std::hypot(x1 - x0, y1 - y0);
    const int n = std::max(1, static_cast<int>(std::ceil(seg / step)));
    for (int k = 0; k < n; ++k) {
      const double t = static_cast<double>(k) / n;
      const double x = x0 + t * (x1 - x0);
      const double y = y0 + t * (y1 - y0);
      const auto pr = pl.project(x, y);
      out.push_back({x, y, pr.s});
    }
  }
  return out;
}

PathPolyline makePolyline(const std::vector<std::pair<double, double>> & pts)
{
  PathPolyline pl;
  for (const auto & p : pts) {
    pl.add(p.first, p.second);
  }
  return pl;
}

// ------------------------------------------------------------
// 用例 a：正常绕障，途中暂时远离目标
// ------------------------------------------------------------
// 场景：目标 (0,10)，y≈5 处有一道墙，缺口在 x=-8。
// 车必须绕到很左边才能过，途中到目标的**直线距离**从 7 m 涨到 9.4 m。
// 这是"看起来在倒退、实际在前进"的典型情形。
TEST(LegSupervisor, NormalDetourMustNotTrigger)
{
  const std::vector<std::pair<double, double>> pts{
    {0.0, 0.0}, {0.0, 3.0}, {-4.0, 4.0}, {-8.0, 5.0},
    {-8.0, 7.0}, {-4.0, 8.0}, {0.0, 10.0}};
  const auto pl = makePolyline(pts);
  ASSERT_GT(pl.length(), 20.0);

  // 先确认这个用例里"直线距离"确实会增大，否则测不出东西
  const double d_near = std::hypot(0.0 - 0.0, 3.0 - 10.0);
  const double d_far = std::hypot(-8.0 - 0.0, 5.0 - 10.0);
  ASSERT_GT(d_far, d_near + 2.0) << "用例设计错误：直线距离没增大";

  LegSupervisor sup;
  auto poses = samplePolyline(pl, pts, 0.04);   // 0.04 m ≈ 0.2 m/s × 0.2 s

  double t = 0.0;
  int stopped_at = -1;
  for (std::size_t i = 0; i < poses.size(); ++i) {
    SupervisorInput in;
    in.now = t;
    in.x = poses[i].x;
    in.y = poses[i].y;
    in.path_version = 1;
    in.projection_valid = true;
    in.s = poses[i].s;
    in.lateral = 0.0;
    in.phase = LegPhase::DRIVING;

    const auto v = sup.update(in);
    if (v.should_stop()) {
      stopped_at = static_cast<int>(i);
      ADD_FAILURE() << "正常绕障被误判停机 @#" << i
                    << " reason=" << v.reason
                    << " no_progress=" << v.no_progress_sec
                    << "s travelled=" << v.travelled_m
                    << "m gain=" << v.path_gain_m;
      break;
    }
    t += 0.2;
  }
  EXPECT_EQ(stopped_at, -1);
  // 走完了整条路径，弧长进展应该接近全长
  EXPECT_GT(sup.pathGain(), pl.length() - 0.5);
}

// ------------------------------------------------------------
// 用例 b：原地来回走，净进展为 0
// ------------------------------------------------------------
// 车头朝目标，但在原地左右摆动：累计位移不断增长，弧长进度不涨。
// 这正是旧逻辑里"travelled 大但没靠近"的情形，必须停车重决策。
TEST(LegSupervisor, BackAndForthWithNoProgressMustTrigger)
{
  const std::vector<std::pair<double, double>> pts{{0.0, 0.0}, {0.0, 10.0}};
  const auto pl = makePolyline(pts);

  LegSupervisor sup;
  double t = 0.0;
  bool triggered = false;
  std::string reason;
  int k = 0;

  // 模拟 MPPI 在窄口处反复进退：速度 0.2 m/s，每 0.6 m 反向一次。
  // 采样 0.1 s（位移 0.02 m），与真实 controller 频率量级一致。
  double pos = 0.0;
  double dir = 1.0;
  double seg = 0.0;
  while (t < 40.0) {
    pos += dir * 0.02;
    seg += 0.02;
    if (seg >= 0.6) {
      seg = 0.0;
      dir = -dir;
    }
    SupervisorInput in;
    in.now = t;
    in.x = 0.0;
    in.y = pos;
    in.path_version = 1;
    in.projection_valid = true;
    in.s = pl.project(0.0, pos).s;
    in.lateral = 0.0;
    in.phase = LegPhase::DRIVING;

    const auto v = sup.update(in);
    if (v.should_stop()) {
      triggered = true;
      reason = v.reason;
      break;
    }
    t += 0.1;
    ++k;
  }

  EXPECT_TRUE(triggered) << "原地来回却没有触发停车";
  EXPECT_EQ(reason, "jitter") << "应以抖动为理由，实际: " << reason;
}

// ------------------------------------------------------------
// 用例 c：重规划后路径长度跳变
// ------------------------------------------------------------
// 旧逻辑用"到目标直线距离"判断，路径一变长就会前后矛盾。
// 现在以 path_version 重置基准，且只看弧长进展，因此不会误判。
TEST(LegSupervisor, ReplanWithLongerPathMustNotBeJudgedByDistance)
{
  // 第一条路径：短，10 m
  const auto short_pl = makePolyline({{0.0, 0.0}, {0.0, 10.0}});
  // 第二条路径：绕远，约 24 m，长度翻倍还多
  const std::vector<std::pair<double, double>> long_pts{
    {0.0, 0.0}, {-6.0, 2.0}, {-6.0, 9.0}, {0.0, 10.0}};
  const auto long_pl = makePolyline(long_pts);
  ASSERT_GT(long_pl.length(), 1.5 * short_pl.length()) <<
    "用例设计：新路径应明显长于原路径";

  LegSupervisor sup;
  double t = 0.0;

  // ---- 第一段：沿短路径走到 s≈3 ----
  for (double y = 0.0; y <= 3.0; y += 0.04) {
    SupervisorInput in;
    in.now = t;
    in.x = 0.0;
    in.y = y;
    in.path_version = 1;
    in.projection_valid = true;
    in.s = short_pl.project(0.0, y).s;
    in.phase = LegPhase::DRIVING;
    const auto v = sup.update(in);
    EXPECT_FALSE(v.should_stop()) << "短路径正常前进却停机 @" << y;
    t += 0.2;
  }
  const double s_before = sup.bestS();
  ASSERT_GT(s_before, 2.5);

  // ---- 切换路径（模拟 planner 重规划出更长的绕行路线） ----
  // 注意：新路径的 s 从 0 开始，比旧路径的 s 小得多。
  // 若用"绝对弧长"或"到目标距离"判断，这里会立刻误判倒退。
  {
    SupervisorInput in;
    in.now = t;
    in.x = 0.0;
    in.y = 3.0;
    in.path_version = 2;                 // 版本号变 => 基准重置
    in.projection_valid = true;
    in.s = 0.0;
    in.phase = LegPhase::DRIVING;
    const auto v = sup.update(in);
    EXPECT_FALSE(v.should_stop());
    EXPECT_STREQ(v.reason, "path-switched");
    EXPECT_DOUBLE_EQ(sup.bestS(), 0.0) << "换路径后基准必须归零";
  }
  t += 0.2;

  // ---- 沿新路径正常走完，不能因为"路变长了"被判失败 ----
  auto poses = samplePolyline(long_pl, long_pts, 0.04);
  bool stopped = false;
  for (std::size_t i = 0; i < poses.size(); ++i) {
    SupervisorInput in;
    in.now = t;
    in.x = poses[i].x;
    in.y = poses[i].y;
    in.path_version = 2;
    in.projection_valid = true;
    in.s = poses[i].s;
    in.phase = LegPhase::DRIVING;
    const auto v = sup.update(in);
    if (v.should_stop()) {
      stopped = true;
      ADD_FAILURE() << "新路径上正常前进却停机 @#" << i
                    << " reason=" << v.reason;
      break;
    }
    t += 0.2;
  }
  EXPECT_FALSE(stopped);
  EXPECT_GT(sup.pathGain(), long_pl.length() - 0.5);
}

// ------------------------------------------------------------
// 边界：旋转阶段不能按位移判
// ------------------------------------------------------------
TEST(LegSupervisor, RotatingPhaseNeverJudgedByTravel)
{
  LegSupervisor sup;
  double t = 0.0;
  // 原地转 60 秒，位置完全不动，弧长不变
  for (int i = 0; i < 300; ++i) {
    SupervisorInput in;
    in.now = t;
    in.x = 1.0;
    in.y = 2.0;
    in.path_version = 1;
    in.projection_valid = true;
    in.s = 0.0;
    in.phase = LegPhase::ROTATING;
    const auto v = sup.update(in);
    EXPECT_FALSE(v.should_stop()) << "旋转阶段被误判 @" << t;
    t += 0.2;
  }
}

// ------------------------------------------------------------
// 边界：纯停滞（不动也不转）仍需触发
// ------------------------------------------------------------
TEST(LegSupervisor, PureStallMustTrigger)
{
  LegSupervisor sup;
  double t = 0.0;
  bool triggered = false;
  std::string reason;
  for (int i = 0; i < 400; ++i) {
    SupervisorInput in;
    in.now = t;
    in.x = 0.0;
    in.y = 1.0;
    in.path_version = 1;
    in.projection_valid = true;
    in.s = 1.0;
    in.phase = LegPhase::DRIVING;
    const auto v = sup.update(in);
    if (v.should_stop()) {
      triggered = true;
      reason = v.reason;
      break;
    }
    t += 0.2;
  }
  EXPECT_TRUE(triggered);
  EXPECT_EQ(reason, "no-progress");
}

// ------------------------------------------------------------
// 边界：偏离路径太久要停车（车已不在这条路上）
// ------------------------------------------------------------
TEST(LegSupervisor, OffPathTooLongMustTrigger)
{
  SupervisorConfig cfg;
  cfg.off_path_grace_sec = 2.0;
  LegSupervisor sup(cfg);
  double t = 0.0;
  bool triggered = false;
  std::string reason;
  for (int i = 0; i < 100; ++i) {
    SupervisorInput in;
    in.now = t;
    in.x = 5.0;
    in.y = 5.0;
    in.path_version = 1;
    in.projection_valid = true;
    in.s = 0.0;
    in.lateral = 1.5;      // 远超 off_path_lateral_m
    in.phase = LegPhase::DRIVING;
    const auto v = sup.update(in);
    if (v.should_stop()) {
      triggered = true;
      reason = v.reason;
      break;
    }
    t += 0.2;
  }
  EXPECT_TRUE(triggered);
  EXPECT_EQ(reason, "off-path");
}

// ------------------------------------------------------------
// 边界：短暂偏离（正常避让）不能立即停
// ------------------------------------------------------------
TEST(LegSupervisor, BriefOffPathMustNotTrigger)
{
  SupervisorConfig cfg;
  cfg.off_path_grace_sec = 4.0;
  LegSupervisor sup(cfg);
  double t = 0.0;
  // 偏离 1.5 s 后回到路径
  for (int i = 0; i < 8; ++i) {
    SupervisorInput in;
    in.now = t;
    in.x = 3.0;
    in.y = 0.5;
    in.path_version = 1;
    in.projection_valid = true;
    in.s = 0.5;
    in.lateral = 1.2;
    in.phase = LegPhase::DRIVING;
    const auto v = sup.update(in);
    EXPECT_FALSE(v.should_stop()) << "短暂偏离被误判 @" << t;
    t += 0.2;
  }
}

// ------------------------------------------------------------
// PathPolyline 基本正确性
// ------------------------------------------------------------
TEST(PathPolyline, ProjectsAlongArcLength)
{
  const auto pl = makePolyline({{0.0, 0.0}, {3.0, 0.0}, {3.0, 4.0}});
  EXPECT_DOUBLE_EQ(pl.length(), 7.0);

  auto p = pl.project(1.5, 0.5);
  EXPECT_TRUE(p.valid);
  EXPECT_NEAR(p.s, 1.5, 1e-9);
  EXPECT_NEAR(p.lateral, 0.5, 1e-9);

  p = pl.project(2.0, 2.0);
  EXPECT_NEAR(p.s, 5.0, 1e-9);   // 3 + 2
  EXPECT_NEAR(p.remaining, 2.0, 1e-9);

  // 超出端点：夹到端点
  p = pl.project(-1.0, 0.0);
  EXPECT_NEAR(p.s, 0.0, 1e-9);
  p = pl.project(3.0, 10.0);
  EXPECT_NEAR(p.s, 7.0, 1e-9);
}

TEST(PathPolyline, IgnoresDuplicatePoints)
{
  const auto pl = makePolyline({{0.0, 0.0}, {0.0, 0.0}, {1.0, 0.0}});
  EXPECT_DOUBLE_EQ(pl.length(), 1.0);
  EXPECT_EQ(pl.size(), 2u);
}

TEST(PathPolyline, EmptyOrSinglePointIsInvalid)
{
  PathPolyline pl;
  EXPECT_TRUE(pl.empty());
  EXPECT_FALSE(pl.project(0.0, 0.0).valid);
  pl.add(1.0, 1.0);
  EXPECT_TRUE(pl.empty());
  EXPECT_FALSE(pl.project(1.0, 1.0).valid);
}

}  // namespace
