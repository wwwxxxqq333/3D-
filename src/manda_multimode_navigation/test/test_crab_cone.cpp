// Copyright 2026 manda
//
// 蟹形方向锥 + 多段横移折线的回归测试。
//
// 直接对应 2026-10-27 现场失败：WP3→WP4
//   起点 (6.052, 5.479, 84.7°)，目标 (6.847, 5.074)
//   · 车体系需要位移 (-0.330, -0.829)
//   · 所需运动方向 -111.7°，等效轮角 68.3° > max_steer_angle(45°)
//     ⇒ 单段横移几何上不可能
//   · 原地旋转需 0.453 m 净空，两侧障碍在 0.36 m ⇒ 旋转不可能
//   · 阿克曼：Δyaw=176.9° 需弧长 ≥1.54 m，两点仅相距 0.892 m ⇒ 不可能
//   ⇒ 旧候选表（A/B/C/D*/E*）全灭，任务直接失败。
//   而"两段横移"（车身朝向固定）在真实代价图上全程 free ⇒ 本来可以走。
//
// 这些用例把上述结论钉死，防止以后又退化成"只能单段、只能前进"。

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "manda_multimode_navigation/leg_candidates.hpp"

using manda_multimode::Action;
using manda_multimode::ActionKind;
using manda_multimode::Candidate;
using manda_multimode::CrabCone;
using manda_multimode::CrabLeg;
using manda_multimode::generateCandidates;
using manda_multimode::PlannerConfig;
using manda_multimode::Pose2D;
using manda_multimode::solveCrabPolyline;

namespace
{

constexpr double kDeg = M_PI / 180.0;

CrabCone fwdCone(double lim = 45.0)
{
  CrabCone c;
  c.allow_reverse = false;
  c.protocol_dir_deg = lim;
  c.verified_dir_deg = lim;      // 视为已标定，便于单独测方向维
  return c;
}

CrabCone revCone(double lim = 45.0)
{
  CrabCone c;
  c.allow_reverse = true;
  c.protocol_dir_deg = lim;
  c.verified_dir_deg = lim;
  return c;
}

// 现场实测几何
Pose2D wp3() {return Pose2D{6.052, 5.479, 84.7 * kDeg};}
Pose2D wp4() {return Pose2D{6.847, 5.074, -92.2 * kDeg};}

// ------------------------------------------------------------
// 方向锥
// ------------------------------------------------------------
TEST(CrabCone, ForwardOnlyRejectsBackward)
{
  const auto c = fwdCone();
  EXPECT_TRUE(c.contains(0.0));
  EXPECT_TRUE(c.contains(45.0 * kDeg));
  EXPECT_TRUE(c.contains(-45.0 * kDeg));
  EXPECT_FALSE(c.contains(60.0 * kDeg));
  EXPECT_FALSE(c.contains(-60.0 * kDeg));
  // 反向：Vx<0，allow_reverse=false 时一律不行
  EXPECT_FALSE(c.contains(170.0 * kDeg));
  EXPECT_FALSE(c.contains(-170.0 * kDeg));
}

TEST(CrabCone, ReverseAllowsBackwardCone)
{
  const auto c = revCone();
  EXPECT_TRUE(c.contains(0.0));
  EXPECT_TRUE(c.contains(45.0 * kDeg));
  EXPECT_TRUE(c.contains(170.0 * kDeg));
  EXPECT_TRUE(c.contains(-170.0 * kDeg));
  // 中间带（需要轮角 >45°）仍然不行
  EXPECT_FALSE(c.contains(60.0 * kDeg));
  EXPECT_FALSE(c.contains(-111.7 * kDeg));
  EXPECT_FALSE(c.contains(100.0 * kDeg));
}

TEST(CrabCone, WheelAngleMatchesReverseEquivalence)
{
  const auto c = revCone();
  // 前进：轮角 = 方向
  EXPECT_NEAR(c.wheelAngleDeg(30.0 * kDeg), 30.0, 1e-9);
  // 后退：轮角 = 方向 ∓180（取小的那个）
  EXPECT_NEAR(c.wheelAngleDeg(140.0 * kDeg), -40.0, 1e-9);
  EXPECT_NEAR(c.wheelAngleDeg(-140.0 * kDeg), 40.0, 1e-9);
  EXPECT_NEAR(c.wheelAngleDeg(180.0 * kDeg), 0.0, 1e-9);
}

TEST(CrabCone, NeedsReverseMatchesSignOfVx)
{
  const auto c = revCone();
  EXPECT_FALSE(c.needsReverse(30.0 * kDeg));
  EXPECT_FALSE(c.needsReverse(-89.0 * kDeg));
  EXPECT_TRUE(c.needsReverse(-91.0 * kDeg));
  EXPECT_TRUE(c.needsReverse(170.0 * kDeg));
}

TEST(CrabCone, DescribeIsHumanReadable)
{
  EXPECT_NE(fwdCone().describe().find("crab_allow_reverse_vx=false"),
    std::string::npos);
  EXPECT_NE(revCone().describe().find("后退"), std::string::npos);
}

// ------------------------------------------------------------
// 折线求解
// ------------------------------------------------------------
TEST(CrabPolyline, StraightAheadIsOneLeg)
{
  std::vector<CrabLeg> legs;
  ASSERT_TRUE(solveCrabPolyline(1.0, 0.0, fwdCone(), 5.0, legs));
  ASSERT_EQ(legs.size(), 1u);
  EXPECT_NEAR(legs[0].dir_deg, 0.0, 1e-6);
  EXPECT_NEAR(legs[0].length, 1.0, 1e-9);
}

TEST(CrabPolyline, ForwardOnlyCannotGoBackward)
{
  // 只允许前进时，任何组合的 Vx 都 >= 0，bx<0 必然无解。
  // 这是**数学结论**，不是参数没调好。
  std::vector<CrabLeg> legs;
  EXPECT_FALSE(solveCrabPolyline(-0.33, -0.83, fwdCone(), 5.0, legs))
    << "前进-only 居然解出了向后位移，说明锥判据有错";
}

TEST(CrabPolyline, RealWp3ToWp4NeedsTwoLegs)
{
  // 现场几何：车体系 (-0.330, -0.829)，方向 -111.7°（轮角 68.3° > 45°）
  const auto c = revCone(45.0);
  std::vector<CrabLeg> legs;
  ASSERT_TRUE(solveCrabPolyline(-0.330, -0.829, c, 5.0, legs))
    << "两段横移应当有解（-140°×0.86 + -40°×0.43）";
  ASSERT_EQ(legs.size(), 2u);

  // 每段都必须在锥内，且轮角不超限
  for (const auto & lg : legs) {
    EXPECT_TRUE(c.contains(lg.dir_deg * kDeg)) << "段方向 " << lg.dir_deg;
    EXPECT_LE(std::abs(c.wheelAngleDeg(lg.dir_deg * kDeg)), 45.0 + 1e-9)
      << "段方向 " << lg.dir_deg << " 轮角超限";
    EXPECT_GT(lg.length, 0.0);
  }

  // 合成后必须精确等于目标位移
  double sx = 0.0, sy = 0.0;
  for (const auto & lg : legs) {
    sx += lg.length * std::cos(lg.dir_deg * kDeg);
    sy += lg.length * std::sin(lg.dir_deg * kDeg);
  }
  EXPECT_NEAR(sx, -0.330, 0.01);
  EXPECT_NEAR(sy, -0.829, 0.01);

  // 总长应远小于"先转再走"（旋转不可行，仅作量级对照）
  double total = 0.0;
  for (const auto & lg : legs) {
    total += lg.length;
  }
  EXPECT_GT(total, 0.892);      // 折线必然比直线长
  EXPECT_LT(total, 2.0);        // 但不应离谱
}

TEST(CrabPolyline, SingleLegRejectedWhenWheelAngleTooLarge)
{
  // -111.7° 单段需要 68.3° 轮角 ⇒ 即使允许后退也不能单段
  const auto c = revCone(45.0);
  EXPECT_FALSE(c.contains(-111.7 * kDeg));
  std::vector<CrabLeg> legs;
  ASSERT_TRUE(solveCrabPolyline(-0.330, -0.829, c, 0.0, legs));
  EXPECT_EQ(legs.size(), 2u) << "单段不可能，必须是两段";
}

// ------------------------------------------------------------
// 候选生成：现场这一段必须产出可用的蟹形候选
// ------------------------------------------------------------
namespace
{
PlannerConfig fieldCfg(bool allow_reverse)
{
  PlannerConfig cfg;
  cfg.allow_crab = true;
  cfg.crab = allow_reverse ? revCone(45.0) : fwdCone(45.0);
  cfg.crab_build_margin_deg = 5.0;
  cfg.crab_speed = 0.05;
  cfg.yaw_deviation_penalty = 6.0;
  return cfg;
}

const Candidate * findByPrefix(const std::vector<Candidate> & cs,
  const std::string & prefix)
{
  for (const auto & c : cs) {
    if (c.name == prefix) {
      return &c;
    }
  }
  return nullptr;
}
}  // namespace

TEST(CrabCandidates, Wp3ToWp4ProducesTwoLegCrabCandidate)
{
  const auto cfg = fieldCfg(true);
  const auto cands = generateCandidates(wp3(), wp4(), wp4().yaw, cfg);

  const Candidate * g = findByPrefix(cands, "G2") ?
    findByPrefix(cands, "G2") : findByPrefix(cands, "G2-");
  ASSERT_NE(g, nullptr) << "没有生成两段蟹形候选 —— 这段就必然又全灭";

  // 至少有两个 TRANSLATE，且全部保持出发朝向
  int n_trans = 0;
  for (const auto & a : g->actions) {
    if (a.kind == ActionKind::TRANSLATE) {
      ++n_trans;
      EXPECT_NEAR(a.yaw, wp3().yaw, 1e-9) << "横移不应改变车身朝向";
    }
  }
  EXPECT_EQ(n_trans, 2) << "应为两段横移";

  // 递推末位姿应到位
  Pose2D p = wp3();
  for (const auto & a : g->actions) {
    p = manda_multimode::advance(p, a);
  }
  EXPECT_NEAR(p.x, wp4().x, 0.02);
  EXPECT_NEAR(p.y, wp4().y, 0.02);

  // ★ 2026-10-27 复核第 3 条 ★
  //   "平移到第四点"不能算"第四点完成"。
  //   所以**不允许**存在"全部横移、没有末端旋转"的候选：
  //   那种候选只能完成位置转移，剩余朝向误差 176.9°。
  const Candidate * no_rot = findByPrefix(cands, "G2-");
  EXPECT_EQ(no_rot, nullptr)
    << "又生成了\"只到位置不转向步\"的候选 —— 会被选中后返回假成功";
  // G2 必须以 ROTATE 结束
  ASSERT_FALSE(g->actions.empty());
  EXPECT_EQ(g->actions.back().kind, ActionKind::ROTATE)
    << "两段横移候选必须以旋转到 task_yaw 收尾";
  EXPECT_NEAR(g->actions.back().yaw, wp4().yaw, 1e-9);
}

TEST(CrabCandidates, PositionOnlyCandidateIsNotGenerated)
{
  // 同一条几何，反复确认：任何 G* 候选都必须以 task_yaw 收尾。
  const auto cfg = fieldCfg(true);
  const auto cands = generateCandidates(wp3(), wp4(), wp4().yaw, cfg);
  for (const auto & c : cands) {
    if (c.name.empty() || c.name[0] != 'G') {
      continue;
    }
    ASSERT_FALSE(c.actions.empty()) << c.name;
    EXPECT_EQ(c.actions.back().kind, ActionKind::ROTATE)
      << c.name << " 没有以旋转收尾";
    EXPECT_LE(c.yaw_deviation_deg, 5.0)
      << c.name << " 末朝向偏差 " << c.yaw_deviation_deg << "° 超容差";
  }
}

TEST(CrabCandidates, NoCrabCandidateWhenReverseDisabledForBackwardLeg)
{
  // 反向未启用：这一段在数学上无解，不能凭空生成候选
  const auto cfg = fieldCfg(false);
  const auto cands = generateCandidates(wp3(), wp4(), wp4().yaw, cfg);
  EXPECT_EQ(findByPrefix(cands, "G2"), nullptr);
  EXPECT_EQ(findByPrefix(cands, "G2-"), nullptr);
}

TEST(CrabCandidates, NoCrabCandidateWhenCrabDisabled)
{
  auto cfg = fieldCfg(true);
  cfg.allow_crab = false;
  const auto cands = generateCandidates(wp3(), wp4(), wp4().yaw, cfg);
  for (const auto & c : cands) {
    EXPECT_NE(c.name.substr(0, 1), std::string("G"))
      << "allow_crab=false 却生成了蟹形候选 " << c.name;
  }
}

TEST(CrabCandidates, ForwardReachableLegUsesSingleMovementAction)
{
  // 目标在正前方：单段就够。此时 G1 与 B 动作完全相同，
  // 只保留 B（避免候选表里两条一模一样的方案）。
  PlannerConfig cfg = fieldCfg(false);
  const Pose2D s{1.0, 1.0, 0.0};
  const Pose2D g{2.0, 1.2, 0.0};
  const auto cands = generateCandidates(s, g, g.yaw, cfg);
  EXPECT_EQ(findByPrefix(cands, "G1"), nullptr)
    << "单段时不应再生成与 B 重复的 G1";
  const Candidate * b = findByPrefix(cands, "B");
  ASSERT_NE(b, nullptr);
  int n_trans = 0;
  for (const auto & a : b->actions) {
    if (a.kind == ActionKind::TRANSLATE) {
      ++n_trans;
    }
  }
  EXPECT_EQ(n_trans, 1);
}

// ------------------------------------------------------------
// 整条航线的可行性矩阵（记录现场结论，防止回退）
// ------------------------------------------------------------
TEST(CrabCandidates, WholeRouteFeasibilityMatrix)
{
  struct Wp {double x, y, yaw_deg;};
  const Wp wps[5] = {
    {1.521, 2.194, 89.8}, {0.370, -1.124, -92.3}, {6.073, 5.517, 81.9},
    {6.847, 5.074, -92.2}, {2.339, 0.031, -179.8}};

  int fwd_ok = 0, rev_ok = 0;
  for (int i = 0; i < 4; ++i) {
    const Pose2D s{wps[i].x, wps[i].y, wps[i].yaw_deg * kDeg};
    const Pose2D g{wps[i + 1].x, wps[i + 1].y, wps[i + 1].yaw_deg * kDeg};
    const double dx = g.x - s.x, dy = g.y - s.y;
    const double bx = dx * std::cos(s.yaw) + dy * std::sin(s.yaw);
    const double by = -dx * std::sin(s.yaw) + dy * std::cos(s.yaw);

    std::vector<CrabLeg> legs;
    const bool ok_fwd = solveCrabPolyline(bx, by, fwdCone(), 5.0, legs);
    const bool ok_rev = solveCrabPolyline(bx, by, revCone(), 5.0, legs);
    if (ok_fwd) {++fwd_ok;}
    if (ok_rev) {++rev_ok;}

    std::printf(
      "[CRAB-MATRIX] 腿%d→%d 车体系(%+.3f,%+.3f) 前进-only=%s 可反向=%s\n",
      i + 1, i + 2, bx, by,
      ok_fwd ? "可行" : "不可行", ok_rev ? "可行" : "不可行");
  }
  // 现场结论：4 段里只有 1 段能只用前进横移；允许反向后 4 段全通。
  EXPECT_EQ(fwd_ok, 1) << "与现场实测不符（应只有 4→5 段可行）";
  EXPECT_EQ(rev_ok, 4) << "允许反向横移后整条路线应全部可行";
}

// ------------------------------------------------------------
// 协议 ±90° 的效果：不再被阿克曼 45° 误限
// ------------------------------------------------------------
TEST(CrabCandidates, Protocol90WithReverseMakesLegsSingleSegment)
{
  // ★ 复核第 2 条的结论 ★
  //   协议 V1.24 给 0x02 的轮角是 ±90°。用 90° 时，
  //   现场那几段的"所需轮角"都在范围内 ⇒ 单段即可，
  //   不需要 G2 两段折线。
  struct Wp {double x, y, yaw_deg;};
  const Wp wps[5] = {
    {1.521, 2.194, 89.8}, {0.370, -1.124, -92.3}, {6.073, 5.517, 81.9},
    {6.847, 5.074, -92.2}, {2.339, 0.031, -179.8}};

  CrabCone c;
  c.allow_reverse = true;
  c.protocol_dir_deg = 90.0;   // 协议值
  c.verified_dir_deg = 90.0;   // 假设已标定到 90°
  ASSERT_DOUBLE_EQ(c.effectiveDirDeg(), 90.0);

  for (int i = 0; i < 4; ++i) {
    const double psi = wps[i].yaw_deg * kDeg;
    const double dx = wps[i + 1].x - wps[i].x;
    const double dy = wps[i + 1].y - wps[i].y;
    const double bx = dx * std::cos(psi) + dy * std::sin(psi);
    const double by = -dx * std::sin(psi) + dy * std::cos(psi);
    const double phi = std::atan2(by, bx);
    const double wheel = c.wheelAngleDeg(phi);

    std::vector<CrabLeg> legs;
    ASSERT_TRUE(solveCrabPolyline(bx, by, c, 5.0, legs)) << "腿 " << i + 1;
    std::printf(
      "[CRAB-90] 腿%d→%d 方向 %+.1f° 轮角 %+.1f°（限 ±90°）⇒ %zu 段\n",
      i + 1, i + 2, phi * 180.0 / M_PI, wheel, legs.size());
    EXPECT_LE(std::abs(wheel), 90.0 + 1e-9)
      << "协议 ±90° 下轮角应当都在范围内";
    EXPECT_EQ(legs.size(), 1u)
      << "轮角在 ±90° 内时单段就够，不需要拆成两段";
  }
}

}  // namespace
