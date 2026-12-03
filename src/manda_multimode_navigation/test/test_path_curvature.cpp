// Copyright 2026 manda
//
// 曲率估计与 0.02 m 容差的标定测试。
//
// 2026-10-27 复核意见原文：
//   "曲率估计的 0.02 m 容差仍应有已知半径路径的测试依据。"
//
// 本文件用**已知半径的圆弧**做标尺，回答三个问题：
//   ① 理想圆弧上估计器准不准（应 < 1 mm）；
//   ② 真实路点间距（0.08 m）+ 栅格量化（0.05 m）下，误差有多大 ——
//      0.02 m 容差够不够吸收；
//   ③ 容差不会偷偷放宽物理约束：R=0.48 仍必须被拒。

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "manda_multimode_navigation/path_curvature.hpp"

using manda_multimode::circumRadius;
using manda_multimode::CurvatureStats;
using manda_multimode::estimateMinRadius;
using manda_multimode::makeArc;
using manda_multimode::Pt2;
using manda_multimode::quantizePoints;
using manda_multimode::radiusPasses;

namespace
{

// 本车物理最小转弯半径（与 CMake/yaml/底盘四处保持一致）
constexpr double kPhysRMin = 0.50;
// 代码里使用的估计容差
constexpr double kEstTol = 0.02;

// ------------------------------------------------------------
// ① 理想圆弧：估计器本身必须准确
// ------------------------------------------------------------
TEST(PathCurvature, IdealArcIsEstimatedExactly)
{
  for (double R : {0.30, 0.50, 0.80, 1.50, 3.00}) {
    // 点距 ~0.02 m：stride=2 后跨距 ~0.04 m，高于 min_span 门槛
    const double arc_len = R * (60.0 * M_PI / 180.0);
    const std::size_t n = static_cast<std::size_t>(arc_len / 0.02) + 1;
    const auto arc = makeArc(R, n, 60.0);
    const auto st = estimateMinRadius(arc, 2, 0.02);
    ASSERT_TRUE(std::isfinite(st.min_radius))
      << "R=" << R << " 点数=" << n << " 有效组=" << st.triples;
    ASSERT_GT(st.triples, 0u) << "R=" << R;
    EXPECT_NEAR(st.min_radius, R, R * 0.005)
      << "理想圆弧 R=" << R << " 估计 " << st.min_radius;
  }
}

TEST(PathCurvature, SingleTripleMatchesAnalyticRadius)
{
  // 三点在**圆心在原点**、半径 R 的圆上，外接圆半径解析上就等于 R
  const double R = 0.5;
  const double d = 10.0 * M_PI / 180.0;   // 10°
  Pt2 A{R * std::cos(0.0), R * std::sin(0.0)};
  Pt2 B{R * std::cos(d), R * std::sin(d)};
  Pt2 C{R * std::cos(2 * d), R * std::sin(2 * d)};
  EXPECT_NEAR(circumRadius(A, B, C), R, 1e-12);
}

TEST(PathCurvature, PointsTooCloseAreSkipped)
{
  // 已知限制：路点太密（跨距 < min_span）时三点组会被跳过。
  // 不报错、也不给出错误估计，而是“没有约束”。
  const auto arc = makeArc(0.5, 500, 60.0);   // 跨距远小于 0.15
  const auto st = estimateMinRadius(arc, 2, 0.15);
  EXPECT_FALSE(std::isfinite(st.min_radius));
  EXPECT_GT(st.skipped, 0u);
}

TEST(PathCurvature, StraightLineHasInfiniteRadius)
{
  std::vector<Pt2> line;
  for (int i = 0; i < 50; ++i) {
    line.push_back({0.05 * i, 0.0});
  }
  const auto st = estimateMinRadius(line, 2, 0.05);
  EXPECT_FALSE(std::isfinite(st.min_radius)) << "直线不应产生曲率约束";
  EXPECT_GT(st.skipped, 0u);
}

// ------------------------------------------------------------
// ② 精度界限：0.02 m 容差到底在什么前提下成立
// ------------------------------------------------------------
// 三点外接圆的灵敏度（小角度近似）：
//     弓高 h = c²/(8R)       =>   R ≈ c²/(8h)
//     dR/dh = -R/h          =>   dR = (R/h)·σ = 8·R²·σ / c²
// 其中 c 是首末两点跨距，σ 是路点位置的 1σ 误差。
//
// 实测跨距 c≈0.163 m（194 点 / 15.76 m，stride=2）、R=0.5 时：
//     σ=1e-9  => dR≈0.0000 m
//     σ=1e-4  => dR≈0.0075 m   < 0.02 ✓
//     σ=5e-3  => dR≈0.3764 m   ✗ 完全不可靠
//     σ=2.5e-2=> dR≈1.8819 m   ✗（栅格量化）
// 因此 0.02 m 容差的成立前提是：**路点位置精度优于约 0.1 mm**。
// Smac Hybrid(DUBIN) 输出的是按运动基元解析插值出的连续点，满足该前提；
// 若将来换成栅格中心点/低精度插值，这个复核就会失效，必须改回
// “只信规划器配置一致性校验”。
// ------------------------------------------------------------
static std::vector<Pt2> addNoise(const std::vector<Pt2> & pts, double sigma,
  unsigned seed)
{
  std::vector<Pt2> out = pts;
  unsigned state = seed * 2654435761u + 1u;
  auto next = [&]() {
      state = state * 1664525u + 1013904223u;
      return (static_cast<double>(state) / 4294967296.0) * 2.0 - 1.0;
    };
  for (auto & p : out) {
    p.x += sigma * next();
    p.y += sigma * next();
  }
  return out;
}

// 按实测参数：间距 0.081 m、stride 2 => 跨距 0.163 m
template<typename ArcMaker>
double worstUnderestimate(double sigma, ArcMaker maker, double r_lo, double r_hi)
{
  double worst = 0.0;
  for (double R = r_lo; R <= r_hi + 1e-9; R += 0.05) {
    auto clean = maker(R);
    for (unsigned seed = 1; seed <= 6; ++seed) {
      auto noisy = addNoise(clean, sigma, seed);
      const auto st = estimateMinRadius(noisy, 2, 0.15);
      if (!std::isfinite(st.min_radius)) {
        continue;
      }
      worst = std::max(worst, R - st.min_radius);
    }
  }
  return worst;
}

static std::vector<Pt2> realSpacingArc(double R)
{
  const double arc_len = R * (120.0 * M_PI / 180.0);
  const std::size_t n = static_cast<std::size_t>(
    std::max<std::size_t>(8, static_cast<std::size_t>(arc_len / 0.081) + 1));
  return makeArc(R, n, 120.0);
}

TEST(PathCurvature, ToleranceHoldsAtSmacPointPrecision)
{
  // 注意：这里不能直接看"绝对误差"。
  // 大半径路径（R=2 m）的绝对误差本来就大（dR ∝ R²），但 R=1.88 依旧
  // 远大于门限 0.48，不构成误判。真正要保证的是：
  //   **凡是真实 R ≥ R_min 的路径，都不能被判成不合格。**
  int misjudged = 0;
  int cases = 0;
  double worst_at_limit = 0.0;

  for (double R = kPhysRMin; R <= 2.001; R += 0.05) {
    const auto clean = realSpacingArc(R);
    for (unsigned seed = 1; seed <= 6; ++seed) {
      const auto noisy = addNoise(clean, 1e-4, seed);
      const auto st = estimateMinRadius(noisy, 2, 0.15);
      if (!std::isfinite(st.min_radius)) {
        continue;
      }
      ++cases;
      if (!radiusPasses(st.min_radius, kPhysRMin, kEstTol)) {
        ++misjudged;
        ADD_FAILURE() << "真实 R=" << R << " 估计 " << st.min_radius
                      << " 却被判不合格";
      }
      if (R <= kPhysRMin + 0.06) {
        worst_at_limit = std::max(worst_at_limit, R - st.min_radius);
      }
    }
  }

  ASSERT_GT(cases, 50);
  std::printf(
    "[CURV-CALIB] σ=1e-4 m：%d 组真实合法路径，误判 %d 组；"
    "R≈R_min 处最大低估 %.5f m（容差 %.3f m）\n",
    cases, misjudged, worst_at_limit, kEstTol);
  EXPECT_EQ(misjudged, 0);
  EXPECT_LT(worst_at_limit, kEstTol)
    << "在物理极限附近低估超过容差 —— 会误杀合法路径";
}

TEST(PathCurvature, ToleranceBoundaryIsAroundPointPrecision)
{
  // 把“容差何时失效”量化出来，避免以后误以为它万能。
  // 预估：dR = 8R²σ/c²，R=0.5, c=0.163 时要 dR=0.02 需 σ≈2.7e-4
  const double sigma_fail = 0.005;
  const double worst = worstUnderestimate(sigma_fail, realSpacingArc,
      kPhysRMin, 1.0);
  std::printf(
    "[CURV-CALIB] σ=%.3f m（5 mm，栅格/粗插值量级）：最大低估 %.4f m"
    " —— 远超容差，此时本复核不可信\n", sigma_fail, worst);
  EXPECT_GT(worst, kEstTol * 3.0)
    << "粗路点下居然没超容差，说明数据不敏感或公式有误";
}

TEST(PathCurvature, ObservedErrorMatchesAnalyticSensitivity)
{
  // 用公式 dR = 8R²σ/c² 预估，与实测对比（同量级即可）。
  // 这能证明“0.02 m”不是拍出来的，而是可以从参数反推的。
  const double R = 0.60;
  const double spacing = 0.081;
  const double c = 2.0 * spacing;          // stride = 2
  const double sigma = 1e-4;
  const double predicted = 8.0 * R * R * sigma / (c * c);

  auto clean = realSpacingArc(R);
  double worst = 0.0;
  for (unsigned seed = 1; seed <= 30; ++seed) {
    auto noisy = addNoise(clean, sigma, seed);
    const auto st = estimateMinRadius(noisy, 2, 0.15);
    if (!std::isfinite(st.min_radius)) {
      continue;
    }
    worst = std::max(worst, std::abs(st.min_radius - R));
  }
  std::printf(
    "[CURV-CALIB] 解析预估 %.5f m vs 实测最大 %.5f m（R=%.2f, c=%.3f）\n",
    predicted, worst, R, c);
  EXPECT_LT(worst, predicted * 5.0)
    << "实测远超解析预估，说明另有误差源";
  EXPECT_LT(worst, kEstTol);
}

TEST(PathCurvature, CurvatureNearLimitIsNotOverestimated)
{
  // 关键方向性检查：在 R 恰好等于物理极限时，
  // 估计值**不能系统性地偏小**（偏小会把合法路径判成非法）。
  // 用 Smac 量级的路点精度（1e-5）。
  int below = 0;
  int total = 0;
  for (int k = 0; k < 20; ++k) {
    const double R = kPhysRMin + 0.001 * k;   // 0.500 .. 0.519
    const auto arc = realSpacingArc(R);
    for (unsigned seed = 1; seed <= 4; ++seed) {
      const auto noisy = addNoise(arc, 1e-5, seed);
      const auto st = estimateMinRadius(noisy, 2, 0.15);
      if (!std::isfinite(st.min_radius)) {
        continue;
      }
      ++total;
      if (st.min_radius < kPhysRMin - kEstTol) {
        ++below;
      }
    }
  }
  EXPECT_GT(total, 20);
  std::printf(
    "[CURV-CALIB] R≈R_min 的 %d 组里，低于 (R_min - tol) 的有 %d 组\n",
    total, below);
  EXPECT_EQ(below, 0)
    << "合法路径被误判非法，说明 0.02 m 容差不足或估计器有系统偏小";
}

// ------------------------------------------------------------
// ③ 容差不能偷偷放宽物理约束
// ------------------------------------------------------------
TEST(PathCurvature, RadiusBelowLimitIsRejected)
{
  // 容差把门限从 0.50 降到 0.48，这 0.02 是“承认估计有不确定度”，
  // 不是“把物理极限改小”。所以：
  //   · 0.48 恰好在门限上 -> 允许（估计值 0.48 可能来自真实 0.50）
  //   · 0.47 明显低于门限 -> 必须拒绝
  EXPECT_TRUE(radiusPasses(0.48, kPhysRMin, kEstTol))
    << "0.48 是门限本身，应通过；若这里失败说明公式与文档不一致";
  EXPECT_FALSE(radiusPasses(0.47, kPhysRMin, kEstTol))
    << "R=0.47 明显低于 R_min=0.50 却被放行 —— 等于放宽物理约束";
  EXPECT_FALSE(radiusPasses(0.44, kPhysRMin, kEstTol));
  EXPECT_FALSE(radiusPasses(0.00, kPhysRMin, kEstTol));
}

TEST(PathCurvature, RadiusAtOrAboveLimitPasses)
{
  EXPECT_TRUE(radiusPasses(0.50, kPhysRMin, kEstTol));
  EXPECT_TRUE(radiusPasses(0.55, kPhysRMin, kEstTol));
  EXPECT_TRUE(radiusPasses(2.00, kPhysRMin, kEstTol));
  // 纯直线（inf）
  EXPECT_TRUE(radiusPasses(std::numeric_limits<double>::infinity(),
    kPhysRMin, kEstTol));
}

TEST(PathCurvature, ToleranceBoundaryIsExact)
{
  // 门限 = R_min - tol = 0.48，边界行为必须明确
  const double limit = kPhysRMin - kEstTol;
  EXPECT_TRUE(radiusPasses(limit + 1e-9, kPhysRMin, kEstTol));
  EXPECT_FALSE(radiusPasses(limit - 1e-9, kPhysRMin, kEstTol));
}

// ------------------------------------------------------------
// ④ 容差数值本身的合理性：它应当明显小于舒适阈值间距
// ------------------------------------------------------------
TEST(PathCurvature, ToleranceIsSmallerThanComfortGap)
{
  // 舒适阈值 = R_min × 1.15 = 0.575，与 R_min 相差 0.075 m。
  // 容差 0.02 必须小于这个间距的一半，否则"可行"与"舒适"两个区间
  // 会重叠，评分意义就没了。
  const double comfort = kPhysRMin * 1.15;
  const double gap = comfort - kPhysRMin;
  EXPECT_LT(kEstTol, gap * 0.5)
    << "容差 " << kEstTol << " m 相对舒适间距 " << gap << " m 过大";
}

// ------------------------------------------------------------
// ⑤ 真实规划路径样本（存在则跑，用来交叉验证）
// ------------------------------------------------------------
TEST(PathCurvature, RealPlanSampleIfAvailable)
{
  // 该文件由 tools/map_reachability 的抓取脚本产生；
  // 内容是 allow_unknown=true 时规划出的真实路径。
  const char * path = "/nvme/sunrise/manda_cpy/runtime/map_diag_20261027/"
    "plan_-85.2.json";
  FILE * f = std::fopen(path, "r");
  if (!f) {
    GTEST_SKIP() << "无真实路径样本";
  }
  std::fclose(f);

  // 用最小依赖的方式读 JSON 里的 "poses": [[x,y,yaw], ...]
  std::vector<Pt2> pts;
  {
    FILE * fp = std::fopen(path, "r");
    std::string buf;
    char chunk[4096];
    std::size_t n;
    while ((n = std::fread(chunk, 1, sizeof(chunk), fp)) > 0) {
      buf.append(chunk, n);
    }
    std::fclose(fp);

    std::size_t pos = buf.find("\"poses\"");
    if (pos == std::string::npos) {
      GTEST_SKIP() << "样本格式不符";
    }
    // 逐个抓取 [num, num, num]
    while ((pos = buf.find('[', pos)) != std::string::npos) {
      const std::size_t close = buf.find(']', pos);
      if (close == std::string::npos) {
        break;
      }
      const std::string inner = buf.substr(pos + 1, close - pos - 1);
      double x = 0, y = 0;
      if (std::sscanf(inner.c_str(), "%lf , %lf", &x, &y) == 2) {
        pts.push_back({x, y});
      }
      pos = close + 1;
      if (pts.size() > 10000) {
        break;
      }
    }
  }
  if (pts.size() < 10) {
    GTEST_SKIP() << "样本点数不足";
  }

  const auto st = estimateMinRadius(pts, 2, 0.15);
  std::printf(
    "[CURV-CALIB] 真实路径 %zu 点：R_est=%.4f m，有效三点组 %zu，跳过 %zu\n",
    pts.size(), st.min_radius, st.triples, st.skipped);

  ASSERT_GT(st.triples, 0u) << "真实路径上一个有效三点组都没有 —— "
    "说明 stride/min_span 参数与实际路点间距不匹配";
  // 规划器（DUBIN, R_min=0.50）给出的路径不应低于物理极限
  EXPECT_GE(st.min_radius, kPhysRMin - kEstTol)
    << "规划器给出的路径曲率低于物理极限，配置可能不一致";
}

}  // namespace
