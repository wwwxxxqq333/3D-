// 离线测试：车体扫掠碰撞检查
// ------------------------------------------------------------
// 覆盖现场要求的关键回归：
//   1) OccupancyGrid(-1/0..100) 与 costmap 翻译值混用的量纲错误
//      （旧代码用 253 阈值，恒为 false ⇒ 预检从未生效）
//   2) 障碍在多边形【内部】但不在四角 —— 旧实现查不出来
//   3) 未知区域按策略拒绝
//   4) 越界拒绝
//   5) origin 带旋转的地图坐标换算
//   6) 平移扫掠经过窄门：车体过宽必须被拒绝
#include "manda_collision_check/sweep_check.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using manda_collision_check::CostQuery;
using manda_collision_check::Point2;
using manda_collision_check::SweepResult;

static int g_failures = 0;

static void check(bool cond, const std::string & what)
{
  if (cond) {
    std::printf("  [PASS] %s\n", what.c_str());
  } else {
    std::printf("  [FAIL] %s\n", what.c_str());
    ++g_failures;
  }
}

// 建一张 10 m x 10 m、res=0.05 的地图，原点 (-1,-1)，全部自由
static nav_msgs::msg::OccupancyGrid makeGrid(double yaw = 0.0)
{
  nav_msgs::msg::OccupancyGrid g;
  g.info.resolution = 0.05f;
  g.info.width = 200;
  g.info.height = 200;
  g.info.origin.position.x = -1.0;
  g.info.origin.position.y = -1.0;
  g.info.origin.orientation.z = std::sin(yaw * 0.5);
  g.info.origin.orientation.w = std::cos(yaw * 0.5);
  g.data.assign(static_cast<size_t>(g.info.width) * g.info.height, 0);
  return g;
}

static void setWorld(nav_msgs::msg::OccupancyGrid & g, double wx, double wy, int8_t v)
{
  const double ox = g.info.origin.position.x;
  const double oy = g.info.origin.position.y;
  const double yaw = manda_collision_check::gridOriginYaw(g);
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double dx = wx - ox, dy = wy - oy;
  const double lx = dx * c + dy * s;
  const double ly = -dx * s + dy * c;
  const int mx = static_cast<int>(std::floor(lx / g.info.resolution));
  const int my = static_cast<int>(std::floor(ly / g.info.resolution));
  if (mx < 0 || my < 0 || mx >= static_cast<int>(g.info.width) ||
    my >= static_cast<int>(g.info.height))
  {
    return;
  }
  g.data[static_cast<size_t>(my) * g.info.width + mx] = v;
}

static void fillRect(
  nav_msgs::msg::OccupancyGrid & g, double x0, double y0, double x1, double y1, int8_t v)
{
  const double step = static_cast<double>(g.info.resolution) * 0.5;
  for (double x = x0; x <= x1 + 1e-9; x += step) {
    for (double y = y0; y <= y1 + 1e-9; y += step) {
      setWorld(g, x, y, v);
    }
  }
}

int main()
{
  // 车体 0.73 x 0.50（含 padding 后的近似），原点在车体中心
  const std::vector<Point2> footprint = {
    {-0.365, -0.25}, {-0.365, 0.25}, {0.365, 0.25}, {0.365, -0.25}};

  std::printf("== 1. 空地图：平移/旋转都应通过 ==\n");
  {
    auto g = makeGrid();
    CostQuery q;
    q.grid = &g;
    auto r1 = manda_collision_check::sweepTranslation(
      q, footprint, 0.0, 0.0, 0.0, 1.0, 0.0, 0.02, 0.0);
    check(r1.ok, "空地图 1m 平移通过: " + r1.reason);
    auto r2 = manda_collision_check::sweepRotation(
      q, footprint, 0.0, 0.0, 0.0, M_PI, 3.0, 0.02);
    check(r2.ok, "空地图 180° 旋转通过: " + r2.reason);
  }

  std::printf("== 2. 量纲回归：cost=100 (LETHAL) 必须被拦住 ==\n");
  {
    auto g = makeGrid();
    fillRect(g, 0.6, -1.0, 0.8, 1.0, 100);   // 翻译后的 LETHAL
    CostQuery q;
    q.grid = &g;
    auto r = manda_collision_check::sweepTranslation(
      q, footprint, 0.0, 0.0, 0.0, 2.0, 0.0, 0.02, 0.0);
    check(!r.ok, "cost=100 阻挡被检出: " + r.reason);
    // 旧实现的 253 阈值在这个量纲下永远放行 —— 这正是本次修的真 BUG
    CostQuery legacy = q;
    legacy.lethal_threshold = 253;
    legacy.inscribed_threshold = 253;
    auto r_legacy = manda_collision_check::sweepTranslation(
      legacy, footprint, 0.0, 0.0, 0.0, 2.0, 0.0, 0.02, 0.0);
    check(r_legacy.ok, "复现旧 BUG：阈值 253 时同一障碍被放行");
  }

  std::printf("== 3. 障碍在多边形内部但不在四角 ==\n");
  {
    auto g = makeGrid();
    // 一根 10cm 的柱子正好落在车体中心，四角距离它 > 0.25 m
    fillRect(g, -0.05, -0.05, 0.05, 0.05, 100);
    CostQuery q;
    q.grid = &g;
    auto outline = manda_collision_check::polygonOutline(footprint, 0.02);
    bool corner_only_ok = true;
    // 只查顶点（旧实现）—— 必须复现"漏检"
    const std::vector<Point2> corners = {
      {-0.365, -0.25}, {-0.365, 0.25}, {0.365, 0.25}, {0.365, -0.25}};
    for (const auto & p : corners) {
      if (manda_collision_check::costAt(q, p.x, p.y) >= q.lethal_threshold) {
        corner_only_ok = false;
      }
    }
    check(corner_only_ok, "复现旧 BUG：只查 4 个顶点时内部柱子被放行");
    auto r = manda_collision_check::sweepRotation(
      q, footprint, 0.0, 0.0, 0.0, 0.0, 3.0, 0.02);
    check(!r.ok, "内部采样检出柱子: " + r.reason);
    (void)outline;
  }

  std::printf("== 4. 未知区域 (-1) 按策略拒绝 ==\n");
  {
    auto g = makeGrid();
    fillRect(g, 0.6, -0.3, 0.9, 0.3, -1);
    CostQuery q;
    q.grid = &g;
    q.treat_unknown_as_blocked = true;
    auto r = manda_collision_check::sweepTranslation(
      q, footprint, 0.0, 0.0, 0.0, 2.0, 0.0, 0.02, 0.0);
    check(!r.ok, "未知区域拒绝: " + r.reason);
    q.treat_unknown_as_blocked = false;
    auto r2 = manda_collision_check::sweepTranslation(
      q, footprint, 0.0, 0.0, 0.0, 2.0, 0.0, 0.02, 0.0);
    check(r2.ok && !r2.all_known, "放行未知区域时 all_known=false 仍被标记");
  }

  std::printf("== 5. 越界拒绝 ==\n");
  {
    auto g = makeGrid();
    CostQuery q;
    q.grid = &g;
    auto r = manda_collision_check::sweepTranslation(
      q, footprint, 0.0, 0.0, 0.0, 50.0, 0.0, 0.05, 0.0);
    check(!r.ok, "越界拒绝: " + r.reason);
  }

  std::printf("== 6. 窄门：0.70m 通道能过，0.45m 通道过不去 ==\n");
  {
    auto g = makeGrid();
    // 门墙沿 x=5.0 附近，两段墙体之间留 0.70 m 的门洞 (y ∈ [-0.35, 0.35])
    fillRect(g, 4.9, 0.35, 5.1, 3.0, 100);
    fillRect(g, 4.9, -3.0, 5.1, -0.35, 100);
    CostQuery q;
    q.grid = &g;
    auto r = manda_collision_check::sweepTranslation(
      q, footprint, 0.0, 0.0, 0.0, 6.0, 0.0, 0.02, 0.0);
    // 车体半宽 0.25 ⇒ 每侧余量 10 cm
    check(r.ok, "0.70 m 门洞直线通过: " + r.reason);

    auto g2 = makeGrid();
    fillRect(g2, 4.9, 0.225, 5.1, 3.0, 100);
    fillRect(g2, 4.9, -3.0, 5.1, -0.225, 100);
    CostQuery q2;
    q2.grid = &g2;
    auto r2 = manda_collision_check::sweepTranslation(
      q2, footprint, 0.0, 0.0, 0.0, 6.0, 0.0, 0.02, 0.0);
    check(!r2.ok, "0.45 m 门洞必须拒绝: " + r2.reason);
  }

  std::printf("== 7. 地图 origin 带 90° 旋转 ==\n");
  {
    auto g = makeGrid(M_PI / 2.0);
    // origin=(-1,-1) + 90° ⇒ 有效世界区域 x ∈ (-11,-1], y ∈ [-1, 9)
    fillRect(g, -4.6, -1.0, -4.4, 1.0, 100);
    CostQuery q;
    q.grid = &g;
    auto r = manda_collision_check::sweepTranslation(
      q, footprint, 0.0, -5.0, 0.0, -4.0, 0.0, 0.02, 0.0);
    check(!r.ok, "origin 旋转后仍能正确定位障碍: " + r.reason);
    check(
      manda_collision_check::costAt(q, -4.5, 0.0) >= 100,
      "世界 (-4.5,0) 读回为阻挡");
  }

  std::printf("== 8. 旋转扫掠在 0.70m 通道内必须拒绝 ==\n");
  {
    auto g = makeGrid();
    fillRect(g, 4.9, 0.35, 5.1, 3.0, 100);
    fillRect(g, 4.9, -3.0, 5.1, -0.35, 100);
    CostQuery q;
    q.grid = &g;
    // 车心在门洞正中 (5.0, 0)，旋转直径 0.885 > 通道 0.70 ⇒ 必须拒绝
    auto r = manda_collision_check::sweepRotation(
      q, footprint, 5.0, 0.0, 0.0, M_PI, 3.0, 0.02);
    check(!r.ok, "0.70m 通道内原地旋转被拒绝: " + r.reason);
  }

  // ============================================================
  // 9. Rigid2D：位置 / 朝向 / 方向向量必须一起变换（2026-10-29）
  // ------------------------------------------------------------
  // 缺陷背景：旧实现只把位置转进代价图坐标系，车身朝向与前视方向仍是
  // map 系。map→odom 有偏航差时，车体轮廓整体转偏 ⇒ 误判碰撞或漏判。
  // 这里用"先旋转 90° 再平移"的变换把三条规则钉住。
  // ============================================================
  std::printf("== 9. Rigid2D 位姿/方向变换 ==\n");
  {
    manda_collision_check::Rigid2D tf;
    check(tf.identity, "默认是恒等变换");
    double px = 0.0, py = 0.0, pyaw = 0.0;
    tf.applyPose(1.0, 2.0, 0.3, px, py, pyaw);
    check(std::abs(px - 1.0) < 1e-12 && std::abs(py - 2.0) < 1e-12 &&
      std::abs(pyaw - 0.3) < 1e-12, "恒等变换不改数值");

    // 目标坐标系相对源坐标系：绕 z 转 +90° 并平移 (5, 0)
    //   p_target = R(+90°) * p_source + (5, 0)
    tf.identity = false;
    tf.x = 5.0;
    tf.y = 0.0;
    tf.yaw = M_PI / 2.0;

    tf.applyPoint(1.0, 0.0, px, py);
    check(std::abs(px - 5.0) < 1e-9 && std::abs(py - 1.0) < 1e-9,
      "点 (1,0) → (5,1)（先转 90° 再平移）");

    // 朝向也要加上偏航差，否则车身轮廓会整体转偏
    tf.applyPose(1.0, 0.0, 0.0, px, py, pyaw);
    check(std::abs(pyaw - M_PI / 2.0) < 1e-9,
      "朝向 0 → +90°（位姿必须与位置一起转）");

    // 方向向量只旋转、不平移
    double vx = 0.0, vy = 0.0;
    tf.applyVector(1.0, 0.0, vx, vy);
    check(std::abs(vx) < 1e-9 && std::abs(vy - 1.0) < 1e-9,
      "方向 (1,0) → (0,1)，不含平移");

    // 前视扫掠的正确性：若只转位置、不转方向，扫掠会打到错误的地方。
    // 用 90° 变换后 (1,0) 处应指向 +y 方向。
    check(std::abs(std::hypot(vx, vy) - 1.0) < 1e-12, "方向向量长度不变");
  }

  if (g_failures == 0) {
    std::printf("\n全部扫掠检查测试通过。\n");
    return 0;
  }
  std::printf("\n%d 项失败。\n", g_failures);
  return 1;
}
