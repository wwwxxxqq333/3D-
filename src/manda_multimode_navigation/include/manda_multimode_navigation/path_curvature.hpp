// Copyright 2026 manda
//
// 离散路点的曲率估计（纯逻辑，可离线单测）
// ------------------------------------------------------------
// 2026-10-27 复核意见：
//   "曲率估计的 0.02 m 容差仍应有已知半径路径的测试依据。"
//   也就是说，不能凭感觉写一个数，必须拿"已知半径的圆弧"当标尺，
//   证明：
//     ① 估计器在理想圆弧上足够准（否则容差再大也没意义）；
//     ② 在真实路点间距/量化下，估计误差确实落在 0.02 m 以内
//        （否则 0.02 m 不足以吸收噪声，会误杀合法路径）；
//     ③ R 略低于物理极限（如 0.48 < 0.50）的路径仍然会被拒
//        （否则容差就变成了偷偷放宽物理约束）。
//
// 算法：三点外接圆 R = a·b·c / (4·Area)，等价于 a·b·c / (2·|cross|)。
// 只用于**复核**规划器给出的路径；真正的硬约束由 Smac Hybrid(DUBIN)
// 在构造上保证（它只生成曲率 ≤ 1/R_min 的路径）。

#ifndef MANDA_MULTIMODE_NAVIGATION__PATH_CURVATURE_HPP_
#define MANDA_MULTIMODE_NAVIGATION__PATH_CURVATURE_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace manda_multimode
{

struct Pt2
{
  double x{0.0};
  double y{0.0};
};

struct CurvatureStats
{
  /// 全路径估算出的最小转弯半径；无有效三点组时为 +inf。
  double min_radius{std::numeric_limits<double>::infinity()};
  /// 参与估计的三点组数量。
  std::size_t triples{0};
  /// 被跳过的三点组（跨距过小 / 近似共线）。
  std::size_t skipped{0};
};

/// 用 stride 隔点取三点，估计路径的最小转弯半径。
///
/// \param pts     路点序列
/// \param stride  三点间隔（i-stride, i, i+stride）
/// \param min_span_m  首末两点的最小跨距；太小则噪声主导，跳过
inline CurvatureStats estimateMinRadius(const std::vector<Pt2> & pts,
  std::size_t stride = 2,
  double min_span_m = 0.15)
{
  CurvatureStats out;
  if (pts.size() < 2 * stride + 1) {
    return out;
  }
  for (std::size_t i = stride; i + stride < pts.size(); ++i) {
    const Pt2 & A = pts[i - stride];
    const Pt2 & B = pts[i];
    const Pt2 & C = pts[i + stride];
    const double a = std::hypot(B.x - C.x, B.y - C.y);
    const double b = std::hypot(A.x - C.x, A.y - C.y);
    const double c = std::hypot(A.x - B.x, A.y - B.y);
    if (c < min_span_m || a < 0.02 || b < 0.02) {
      ++out.skipped;
      continue;
    }
    const double cross = std::abs(
      (B.x - A.x) * (C.y - A.y) - (B.y - A.y) * (C.x - A.x));
    // 共线判据必须**无量纲**。
    //   旧写法是 `cross < 1e-4`，但 cross 的量纲是 m²、随跨距平方缩放：
    //   跨距 0.16 m 的正常圆弧 cross≈5e-4（能过），
    //   跨距 0.04 m 的正常圆弧 cross≈3e-5（被误判成直线而跳过）。
    //   结果是"小半径 + 密路点"的弯道完全不被检查 —— 正是最该检查的情形。
    //   现在用三点张角的正弦：sin(B) = cross / (a·c)，与尺度无关。
    const double sin_b = cross / std::max(1e-12, a * c);
    if (sin_b < 1e-3) {
      ++out.skipped;    // 近似共线 => 直线，不构成曲率约束
      continue;
    }
    const double R = (a * b * c) / (2.0 * cross);
    if (std::isfinite(R) && R > 0.0) {
      out.min_radius = std::min(out.min_radius, R);
      ++out.triples;
    }
  }
  return out;
}

/// 单点曲率半径（三点外接圆），供测试逐个三点组验证。
inline double circumRadius(const Pt2 & A, const Pt2 & B, const Pt2 & C)
{
  const double cross = std::abs(
    (B.x - A.x) * (C.y - A.y) - (B.y - A.y) * (C.x - A.x));
  if (cross < 1e-12) {
    return std::numeric_limits<double>::infinity();
  }
  const double a = std::hypot(B.x - C.x, B.y - C.y);
  const double b = std::hypot(A.x - C.x, A.y - C.y);
  const double c = std::hypot(A.x - B.x, A.y - B.y);
  return (a * b * c) / (2.0 * cross);
}

/// 判定一条路径是否满足"物理极限 − 估计容差"。
/// 抽出来是为了让判据本身也被测试覆盖。
inline bool radiusPasses(double estimated_min_r, double physical_r_min,
  double est_tolerance)
{
  if (!std::isfinite(estimated_min_r)) {
    return true;    // 纯直线路径，不构成约束
  }
  return estimated_min_r >= physical_r_min - est_tolerance;
}

/// 生成一段已知半径的圆弧路点（供测试/标定用）。
/// \param n      采样点数（>=3）
/// \param arc_deg 圆弧张角（度）
inline std::vector<Pt2> makeArc(double radius, std::size_t n, double arc_deg,
  double x0 = 0.0, double y0 = 0.0)
{
  std::vector<Pt2> pts;
  if (n < 2) {
    n = 2;
  }
  const double total = arc_deg * M_PI / 180.0;
  for (std::size_t i = 0; i < n; ++i) {
    const double t = total * static_cast<double>(i) /
      static_cast<double>(n - 1);
    // 从正 x 轴开始，圆心在 (x0, y0 + radius)
    pts.push_back({x0 + radius * std::sin(t), y0 + radius - radius * std::cos(t)});
  }
  return pts;
}

/// 把路点量化到 grid 栅格（模拟真实路点落在栅格中心）。
inline std::vector<Pt2> quantizePoints(const std::vector<Pt2> & pts,
  double grid, double origin_x = 0.0, double origin_y = 0.0)
{
  std::vector<Pt2> out;
  out.reserve(pts.size());
  for (const auto & p : pts) {
    const double qx = origin_x +
      grid * std::floor((p.x - origin_x) / grid);
    const double qy = origin_y +
      grid * std::floor((p.y - origin_y) / grid);
    out.push_back({qx, qy});
  }
  return out;
}

}  // namespace manda_multimode

#endif  // MANDA_MULTIMODE_NAVIGATION__PATH_CURVATURE_HPP_
