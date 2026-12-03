// ============================================================
// manda_collision_check — 车体扫掠碰撞检查（header-only）
// ------------------------------------------------------------
// 背景（现场事故，必须记住）：
//   旧实现 rotationSweepSafe() 从 /global_costmap/costmap 读 OccupancyGrid，
//   数值已是【翻译后】的 0~100，却按 253 判定（原始 0~255 量纲）。
//   => cost >= 253 恒为 false，旋转扫掠预检【从未生效】。
//   同一实现还只检查 footprint 的 4 个顶点，长边中段压到障碍也检不出来。
//
// 本库的编码约定（两种来源都支持，阈值显式给出，不再混用）：
//   * map_server /map            : -1 未知, 0..100（100 = 占据）
//   * nav2 /global_costmap/costmap:
//         costmap_2d_publisher 翻译表
//           254 LETHAL    -> 100
//           253 INSCRIBED ->  99
//           255 NO_INFORMATION -> -1
//           1..252        -> 1 + 97*(c-1)/251
//   因此：
//     cost >= lethal_threshold    (默认 100) -> 物理阻挡
//     cost >= inscribed_threshold (默认 99)  -> 中心内切区（软：记录净空，不直接判碰撞）
//     cost < 0                               -> 未知（按策略拒绝或放行但标记）
//     cost == -2 (内部标记)                   -> 越界（按策略拒绝或放行但标记）
//
// 用阈值区分"物理阻挡 / 内切区 / 软代价"是为了避免"把已经膨胀过的代价
// 当成物理尺寸再膨胀一次"（重复膨胀会把 0.75 m 的门洞判成不可通行）。
// ============================================================
#ifndef MANDA_COLLISION_CHECK__SWEEP_CHECK_HPP_
#define MANDA_COLLISION_CHECK__SWEEP_CHECK_HPP_

#include <nav_msgs/msg/occupancy_grid.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

namespace manda_collision_check
{

/// 平面点（base 系或世界系，由调用方约定）
struct Point2
{
  double x{0.0};
  double y{0.0};
};

/// 平面位姿
struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/// 代价查询上下文
struct CostQuery
{
  const nav_msgs::msg::OccupancyGrid * grid{nullptr};
  /// >= 此值视为物理阻挡（翻译后代价图 100 = LETHAL；静态地图 100 = 占据）
  int lethal_threshold{100};
  /// >= 此值（且 < lethal）视为车辆中心内切区，只记录净空，不直接判碰撞
  int inscribed_threshold{99};
  /// 未知格（cost < 0）是否拒绝
  bool treat_unknown_as_blocked{true};
  /// 越界（cost == -2）是否拒绝
  bool treat_out_of_bounds_as_blocked{true};
};

/// 扫掠检查结果
struct SweepResult
{
  bool ok{false};
  /// 全程遇到的最高代价（不含越界/未知的特殊负值）
  int worst_cost{0};
  /// 是否全程只有自由/软代价（没有任何未知或越界被放行）
  bool all_known{true};
  /// 失败时：车体在 base 系的哪个采样点出问题
  Point2 worst_body_point{};
  /// 失败时：同一采样点在**世界系**（代价图坐标系）的位置。
  /// 仅靠 base 系坐标无法在事后定位现场，必须同时记住它落在哪一格。
  Point2 worst_world_point{};
  /// 失败时：平移站号（m，沿路径）或旋转角（deg）
  double worst_station{0.0};
  std::string reason;
};

inline constexpr int kOutOfBoundsCost = -2;

inline double normalizeAngle(double a)
{
  if (!std::isfinite(a)) {
    return 0.0;
  }
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a < 0.0) {
    a += 2.0 * M_PI;
  }
  return a - M_PI;
}

// ------------------------------------------------------------
// 坐标系变换（纯二维刚体变换，2026-10-29 新增）
// ------------------------------------------------------------
// 为什么必须集中在这里：
//   代价图的坐标系不一定是 map：
//     /global_costmap/costmap → map
//     /local_costmap/costmap  → odom_combined（滚动窗口）
//   扫掠（sweepTranslation / sweepRotation）用的是**代价图自己的 frame**。
//   旧实现只把位置点转过去，**车身朝向与前视方向仍是 map 系**，
//   map→odom 一旦有偏航差，车体轮廓和前视方向就整体转偏：
//   可能把"前方空"判成"压障碍"，也可能漏掉真实障碍。
//   这个结构体要求调用方把 (x, y, yaw) 一起转，不能只转一半。
struct Rigid2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  bool identity{true};

  /// 把源坐标系下的位姿变换到目标坐标系
  void applyPose(double ix, double iy, double iyaw,
    double & ox, double & oy, double & oyaw) const
  {
    if (identity) {
      ox = ix;
      oy = iy;
      oyaw = normalizeAngle(iyaw);
      return;
    }
    const double c = std::cos(yaw), s = std::sin(yaw);
    ox = x + c * ix - s * iy;
    oy = y + s * ix + c * iy;
    oyaw = normalizeAngle(iyaw + yaw);
  }

  /// 只变换点（用于目标点/路径点；朝向另行调用 applyPose）
  void applyPoint(double ix, double iy, double & ox, double & oy) const
  {
    if (identity) {
      ox = ix;
      oy = iy;
      return;
    }
    const double c = std::cos(yaw), s = std::sin(yaw);
    ox = x + c * ix - s * iy;
    oy = y + s * ix + c * iy;
  }

  /// 只变换方向向量（长度不变），用于前视方向 ux/uy
  void applyVector(double ix, double iy, double & ox, double & oy) const
  {
    if (identity) {
      ox = ix;
      oy = iy;
      return;
    }
    const double c = std::cos(yaw), s = std::sin(yaw);
    ox = c * ix - s * iy;
    oy = s * ix + c * iy;
  }
};

/// 从 OccupancyGrid 的 origin.orientation 取 yaw（地图 origin 可能带旋转）
inline double gridOriginYaw(const nav_msgs::msg::OccupancyGrid & grid)
{
  const auto & q = grid.info.origin.orientation;
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  if (!std::isfinite(siny_cosp) || !std::isfinite(cosy_cosp)) {
    return 0.0;
  }
  if (std::abs(siny_cosp) < 1e-12 && std::abs(cosy_cosp) < 1e-12) {
    return 0.0;
  }
  return std::atan2(siny_cosp, cosy_cosp);
}

/// 世界坐标 -> 栅格索引。正确处理 origin 的平移与旋转。
inline bool worldToGrid(
  const nav_msgs::msg::OccupancyGrid & grid, double wx, double wy, int & mx, int & my)
{
  const auto & info = grid.info;
  if (info.resolution <= 1e-9 || info.width == 0 || info.height == 0) {
    return false;
  }
  const double ox = info.origin.position.x;
  const double oy = info.origin.position.y;
  const double yaw = gridOriginYaw(grid);
  const double c = std::cos(yaw), s = std::sin(yaw);
  // 逆变换：世界 -> 栅格原点坐标系
  const double dx = wx - ox;
  const double dy = wy - oy;
  const double lx = dx * c + dy * s;
  const double ly = -dx * s + dy * c;
  mx = static_cast<int>(std::floor(lx / info.resolution));
  my = static_cast<int>(std::floor(ly / info.resolution));
  return mx >= 0 && my >= 0 &&
         mx < static_cast<int>(info.width) && my < static_cast<int>(info.height);
}

/// 查询世界坐标处的代价值；越界返回 kOutOfBoundsCost，无图返回 kOutOfBoundsCost
inline int costAt(const CostQuery & q, double wx, double wy)
{
  if (q.grid == nullptr) {
    return kOutOfBoundsCost;
  }
  int mx = 0, my = 0;
  if (!worldToGrid(*q.grid, wx, wy, mx, my)) {
    return kOutOfBoundsCost;
  }
  const auto & info = q.grid->info;
  const size_t idx = static_cast<size_t>(my) * info.width + static_cast<size_t>(mx);
  if (idx >= q.grid->data.size()) {
    return kOutOfBoundsCost;
  }
  return static_cast<int>(q.grid->data[idx]);
}

/// 多边形外接圆半径（用于把"转角步长"换算成车角位移）
inline double polygonCircumradius(const std::vector<Point2> & poly)
{
  double r = 0.0;
  for (const auto & p : poly) {
    r = std::max(r, std::hypot(p.x, p.y));
  }
  return r;
}

/// 多边形包围盒（base 系）
inline void polygonBounds(
  const std::vector<Point2> & poly, double & min_x, double & max_x,
  double & min_y, double & max_y)
{
  min_x = min_y = std::numeric_limits<double>::infinity();
  max_x = max_y = -std::numeric_limits<double>::infinity();
  for (const auto & p : poly) {
    min_x = std::min(min_x, p.x);
    max_x = std::max(max_x, p.x);
    min_y = std::min(min_y, p.y);
    max_y = std::max(max_y, p.y);
  }
  if (!std::isfinite(min_x)) {
    min_x = max_x = min_y = max_y = 0.0;
  }
}

/// 沿多边形【四条边】均匀采样（含每个顶点）
inline std::vector<Point2> polygonOutline(
  const std::vector<Point2> & poly, double step = 0.02)
{
  std::vector<Point2> out;
  const size_t n = poly.size();
  if (n < 3) {
    return out;
  }
  const double ds = std::max(0.005, step);
  for (size_t i = 0; i < n; ++i) {
    const auto & a = poly[i];
    const auto & b = poly[(i + 1) % n];
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    const int k = std::max(1, static_cast<int>(std::ceil(len / ds)));
    for (int j = 0; j < k; ++j) {
      const double t = static_cast<double>(j) / static_cast<double>(k);
      out.push_back(Point2{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t});
    }
  }
  return out;
}

/// 多边形内部栅格采样（扫描线 + 奇偶规则）。
/// ------------------------------------------------------------
/// 为什么必须查内部：nav2 的 footprint_collision_checker 对轮廓点只拒
/// LETHAL，且只看轮廓；而"车体内部压到障碍"在真实世界同样致命
/// （例如一根细柱落在前后轮之间，四角完全不碰）。
inline std::vector<Point2> polygonInterior(
  const std::vector<Point2> & poly, double step = 0.02)
{
  std::vector<Point2> out;
  if (poly.size() < 3) {
    return out;
  }
  const double ds = std::max(0.005, step);
  double min_x = 0, max_x = 0, min_y = 0, max_y = 0;
  polygonBounds(poly, min_x, max_x, min_y, max_y);

  auto inside = [&poly](double x, double y) {
      bool in = false;
      const size_t n = poly.size();
      for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const double yi = poly[i].y, yj = poly[j].y;
        const double xi = poly[i].x, xj = poly[j].x;
        if (((yi > y) != (yj > y)) &&
          (x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-18) + xi))
        {
          in = !in;
        }
      }
      return in;
    };

  // 采样点离边界留 ds/2，避免把"轮廓采样点"重复计入
  for (double y = min_y + ds * 0.5; y < max_y; y += ds) {
    for (double x = min_x + ds * 0.5; x < max_x; x += ds) {
      if (inside(x, y)) {
        out.push_back(Point2{x, y});
      }
    }
  }
  return out;
}

/// 轮廓 + 内部
inline std::vector<Point2> polygonSamples(
  const std::vector<Point2> & poly, double step = 0.02)
{
  auto outline = polygonOutline(poly, step);
  auto interior = polygonInterior(poly, step);
  outline.insert(outline.end(), interior.begin(), interior.end());
  return outline;
}

namespace detail
{
/// 单站检查：把 base 系采样点按 (x,y,yaw) 放到世界系逐个查代价
inline bool checkStation(
  const CostQuery & q, const std::vector<Point2> & samples,
  double x, double y, double yaw, double station, SweepResult & res,
  const char * what)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  for (const auto & p : samples) {
    const double wx = x + p.x * c - p.y * s;
    const double wy = y + p.x * s + p.y * c;
    const int cost = costAt(q, wx, wy);
    if (cost == kOutOfBoundsCost) {
      res.all_known = false;
      if (q.treat_out_of_bounds_as_blocked) {
        res.worst_body_point = p;
        res.worst_world_point = Point2{wx, wy};
        res.worst_station = station;
        char buf[256];
        std::snprintf(
          buf, sizeof(buf),
          "%s: 站 %.3f 车身点(%.3f,%.3f)@世界(%.3f,%.3f) 超出代价图范围/无代价图",
          what, station, p.x, p.y, wx, wy);
        res.reason = buf;
        return false;
      }
      continue;
    }
    if (cost < 0) {
      res.all_known = false;
      if (q.treat_unknown_as_blocked) {
        res.worst_body_point = p;
        res.worst_world_point = Point2{wx, wy};
        res.worst_station = station;
        char buf[256];
        std::snprintf(
          buf, sizeof(buf),
          "%s: 站 %.3f 车身点(%.3f,%.3f)@世界(%.3f,%.3f) 落在未知区域 cost=%d",
          what, station, p.x, p.y, wx, wy, cost);
        res.reason = buf;
        return false;
      }
      continue;
    }
    if (cost > res.worst_cost) {
      res.worst_cost = cost;
    }
    if (cost >= q.lethal_threshold) {
      res.worst_body_point = p;
      res.worst_world_point = Point2{wx, wy};
      res.worst_station = station;
      char buf[256];
      std::snprintf(
        buf, sizeof(buf),
        "%s: 站 %.3f 车身点(%.3f,%.3f)@世界(%.3f,%.3f) 压到物理阻挡 cost=%d (阈值 %d)",
        what, station, p.x, p.y, wx, wy, cost, q.lethal_threshold);
      res.reason = buf;
      return false;
    }
  }
  return true;
}
}  // namespace detail

/// 平移扫掠：车体保持 yaw，车心从 (from_x,from_y) 直线到 (to_x,to_y)。
/// lateral_band > 0 时，额外检查 ±lateral_band 两条平行线（横向容差）。
inline SweepResult sweepTranslation(
  const CostQuery & q, const std::vector<Point2> & footprint,
  double yaw, double from_x, double from_y, double to_x, double to_y,
  double sample_step = 0.02, double lateral_band = 0.0)
{
  SweepResult res;
  if (footprint.size() < 3) {
    res.reason = "footprint 顶点不足 3 个，无法扫掠";
    return res;
  }
  if (q.grid == nullptr) {
    res.reason = "未收到代价图，无法扫掠";
    return res;
  }
  const double dist = std::hypot(to_x - from_x, to_y - from_y);
  const double len = std::max(1e-6, dist);
  const double ux = (to_x - from_x) / len;
  const double uy = (to_y - from_y) / len;
  const double nx = -uy, ny = ux;

  const auto samples = polygonSamples(footprint, sample_step);
  const double ds = std::max(0.005, sample_step);
  const int steps = std::max(1, static_cast<int>(std::ceil(len / ds)));

  const double offsets[3] = {0.0, +std::abs(lateral_band), -std::abs(lateral_band)};
  const int n_off = (std::abs(lateral_band) > 1e-9) ? 3 : 1;

  for (int oi = 0; oi < n_off; ++oi) {
    const double bx = offsets[oi] * nx;
    const double by = offsets[oi] * ny;
    for (int i = 0; i <= steps; ++i) {
      const double t = static_cast<double>(i) / static_cast<double>(steps);
      const double x = from_x + bx + (to_x - from_x) * t;
      const double y = from_y + by + (to_y - from_y) * t;
      if (!detail::checkStation(q, samples, x, y, yaw, t * len, res, "平移扫掠")) {
        return res;
      }
    }
  }
  res.ok = true;
  char buf[192];
  std::snprintf(
    buf, sizeof(buf),
    "平移扫掠 %.2f m 无阻挡（最高代价 %d%s）",
    len, res.worst_cost,
    (std::abs(lateral_band) > 1e-9) ? ", 含 ±横向容差" : "");
  res.reason = buf;
  return res;
}

/// 旋转扫掠：车心固定在 (x,y)，yaw 从 from_yaw 转到 to_yaw。
/// 角度步长同时受 max_step_deg 与"车角位移不超过 sample_step/2"约束。
inline SweepResult sweepRotation(
  const CostQuery & q, const std::vector<Point2> & footprint,
  double x, double y, double from_yaw, double to_yaw,
  double max_step_deg = 3.0, double sample_step = 0.02)
{
  SweepResult res;
  if (footprint.size() < 3) {
    res.reason = "footprint 顶点不足 3 个，无法扫掠";
    return res;
  }
  if (q.grid == nullptr) {
    res.reason = "未收到代价图，无法扫掠";
    return res;
  }
  const auto samples = polygonSamples(footprint, sample_step);
  const double r = std::max(1e-3, polygonCircumradius(footprint));
  // 车角在一次角度步进中移动量 = r * dtheta，要求 <= sample_step/2
  double step_rad = std::max(0.5, std::abs(max_step_deg)) * M_PI / 180.0;
  const double arc_limit = 0.5 * std::max(0.005, sample_step) / r;
  step_rad = std::min(step_rad, std::max(arc_limit, 0.002));

  const double delta = normalizeAngle(to_yaw - from_yaw);
  const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(delta) / step_rad)));
  for (int s = 0; s <= steps; ++s) {
    const double a = from_yaw + delta * static_cast<double>(s) / static_cast<double>(steps);
    if (!detail::checkStation(q, samples, x, y, a, a * 180.0 / M_PI, res, "旋转扫掠")) {
      return res;
    }
  }
  res.ok = true;
  char buf[192];
  std::snprintf(
    buf, sizeof(buf), "旋转扫掠 %.1f° 无阻挡（最高代价 %d, 步长 %.2f°）",
    std::abs(delta) * 180.0 / M_PI, res.worst_cost, step_rad * 180.0 / M_PI);
  res.reason = buf;
  return res;
}

/// 车体在 base 系下的半长/半宽（含 padding）
inline void bodyHalfExtents(
  const std::vector<Point2> & footprint, double padding,
  double & half_len, double & half_wid)
{
  half_len = 0.0;
  half_wid = 0.0;
  for (const auto & p : footprint) {
    half_len = std::max(half_len, std::abs(p.x));
    half_wid = std::max(half_wid, std::abs(p.y));
  }
  half_len += std::max(0.0, padding);
  half_wid += std::max(0.0, padding);
}

/// 把车体 footprint 按 padding 外扩（矩形包围盒近似，与 nav2 footprint_padding 同义）
inline std::vector<Point2> padFootprint(
  const std::vector<Point2> & footprint, double padding)
{
  if (padding <= 0.0) {
    return footprint;
  }
  std::vector<Point2> out;
  const double cx = 0.0, cy = 0.0;
  for (const auto & p : footprint) {
    const double dx = p.x - cx, dy = p.y - cy;
    const double len = std::hypot(dx, dy);
    if (len < 1e-9) {
      out.push_back(p);
      continue;
    }
    out.push_back(Point2{p.x + dx / len * padding, p.y + dy / len * padding});
  }
  return out;
}

}  // namespace manda_collision_check

#endif  // MANDA_COLLISION_CHECK__SWEEP_CHECK_HPP_
