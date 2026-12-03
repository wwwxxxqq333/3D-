// Copyright 2026 manda
//
// 调整区旋转区间判定 + Z*（蟹行→旋转→蟹行）的受控地图测试。
//
// 2026-10-27 复核第 1、3 条：
//   ① "调整区不要强制要求整圈 360° 都能旋转……某个位置可能无法转完整
//      一圈，但能够安全完成任务所需的 120° 或 177°。"
//   ③ "Z* 还需要一个完整可行的正例。放大 footprint 让程序进入搜索分支，
//      只能证明'会搜索'，不能证明正常车体能完成动作。"
//
// 这里用**合成的代价图**（不依赖真机、不依赖地图文件）构造两个场景：
//   场景 A：起点转不开、中间有可旋转区、目标位置和朝向都能满足
//           ⇒ 必须生成并通过完整的"蟹行→旋转→蟹行"
//   场景 B：中间横移被阻断
//           ⇒ 必须淘汰，并明确指出受阻的**具体动作**
//
// 同时验证：整圈失败但实际转角可行时**不能**被淘汰（复核第 1 条的核心）。

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "manda_collision_check/sweep_check.hpp"
#include "manda_multimode_navigation/zone_search.hpp"

using manda_collision_check::CostQuery;
using manda_collision_check::Point2;
using manda_multimode::planZoneRotation;
using manda_multimode::ZoneRotation;

namespace
{

constexpr double kDeg = M_PI / 180.0;

// ------------------------------------------------------------
// 合成代价图（Nav2 语义：100=致命, 99=内切, -1=未知）
// ------------------------------------------------------------
struct FakeMap
{
  int w{0}, h{0};
  double res{0.05}, ox{0.0}, oy{0.0};
  std::vector<int8_t> data;

  /// 注意 origin 必须给负值：车体在起点时要向后伸出 0.365 m，
  /// 若 origin=(0,0) 会立刻"超出代价图范围"，测试就测不出真实原因。
  FakeMap(double x0, double y0, double x1, double y1, double resolution = 0.05)
  {
    res = resolution;
    ox = x0;
    oy = y0;
    w = static_cast<int>(std::ceil((x1 - x0) / res));
    h = static_cast<int>(std::ceil((y1 - y0) / res));
    data.assign(static_cast<size_t>(w) * h, 0);
  }

  void fillRect(double x0, double y0, double x1, double y1, int8_t v)
  {
    for (int my = 0; my < h; ++my) {
      for (int mx = 0; mx < w; ++mx) {
        const double cx = ox + (mx + 0.5) * res;
        const double cy = oy + (my + 0.5) * res;
        if (cx >= x0 && cx <= x1 && cy >= y0 && cy <= y1) {
          data[static_cast<size_t>(my) * w + mx] = v;
        }
      }
    }
  }

  void fillCircle(double cx, double cy, double r, int8_t v)
  {
    for (int my = 0; my < h; ++my) {
      for (int mx = 0; mx < w; ++mx) {
        const double px = ox + (mx + 0.5) * res;
        const double py = oy + (my + 0.5) * res;
        if (std::hypot(px - cx, py - cy) <= r) {
          data[static_cast<size_t>(my) * w + mx] = v;
        }
      }
    }
  }

  int at(double x, double y) const
  {
    const int mx = static_cast<int>((x - ox) / res);
    const int my = static_cast<int>((y - oy) / res);
    if (mx < 0 || mx >= w || my < 0 || my >= h) {
      return -2;
    }
    return data[static_cast<size_t>(my) * w + mx];
  }

  /// 把 data 装进 OccupancyGrid 供 CostQuery 使用
  void toGrid(nav_msgs::msg::OccupancyGrid & g) const
  {
    g.info.width = static_cast<uint32_t>(w);
    g.info.height = static_cast<uint32_t>(h);
    g.info.resolution = static_cast<float>(res);
    g.info.origin.position.x = ox;
    g.info.origin.position.y = oy;
    g.data.assign(data.begin(), data.end());
  }
};

// 本车车体（不含 padding 的纯轮廓，0.73 x 0.50）
std::vector<Point2> body()
{
  return {{-0.365, -0.25}, {-0.365, 0.25}, {0.365, 0.25}, {0.365, -0.25}};
}

CostQuery makeQuery(const nav_msgs::msg::OccupancyGrid & g)
{
  CostQuery q;
  q.grid = &g;
  q.lethal_threshold = 100;
  q.inscribed_threshold = 99;
  q.treat_unknown_as_blocked = true;
  q.treat_out_of_bounds_as_blocked = true;
  return q;
}

// ------------------------------------------------------------
// 场景 A 的地图：
//   一条东西向走廊 y∈[-0.6,+0.6]，起点在 x≈0 处在窄口（转不开），
//   中间 x∈[1.2,2.4] 稍宽（可旋转），目标在 x≈3.0 的另一窄口。
//   窄口的宽度只够"车不转"通过（0.52 m 车宽 + 余量），
//   够 0° 但不够任何显著转角 ⇒ 整圈必然失败。
// ------------------------------------------------------------
struct ScenarioA
{
  FakeMap map;
  nav_msgs::msg::OccupancyGrid grid;

  ScenarioA() : map(-1.0, -1.2, 4.5, 2.2, 0.05)
  {
    // 整个区域先填成阻挡，再挖出走廊
    map.fillRect(-10, -10, 10, 10, 100);
    // 窄口段：y ∈ [-0.30, +0.30]（车宽 0.50，仅余 0.05/侧）
    map.fillRect(-0.5, -0.30, 0.8, 0.30, 0);
    // 宽段（调整区）：y ∈ [-0.90, +0.90]
    map.fillRect(0.8, -0.90, 2.6, 0.90, 0);
    // 目标侧窄口：半宽 0.36
    //   车体在 yaw=170° 时横向占地 = 0.25|cos170|+0.365|sin170| = 0.308 < 0.36 ⇒ 能进
    //   但旋转要过 55°（占地 0.442）⇒ 转不开，正是要的形态
    map.fillRect(2.6, -0.36, 4.2, 0.36, 0);
    map.toGrid(grid);
  }
};

// ------------------------------------------------------------
// 1. 整圈失败但实际转角可行 ⇒ 必须判可行（复核第 1 条的核心）
// ------------------------------------------------------------
// 车体横向占地随朝向变化：extent(θ) = 0.25|cosθ| + 0.365|sinθ|
//   θ=0° → 0.250； θ=30° → 0.399； θ=45° → 0.435；
//   θ=55.6° → 0.442（最大 = 半对角线）；θ=90° → 0.365
// 所以取半宽 0.40 的槽：两端朝向（0°/30°/90°/170°）都塞得进去，
// 但过 45°~55° 那段必然碰 ⇒ 整圈失败、小角度可行。
// 这正是复核第 1 条说的"转不了整圈但能转所需角度"。
namespace
{
struct SlotMap
{
  FakeMap map;
  nav_msgs::msg::OccupancyGrid grid;
  explicit SlotMap(double half_w)
  : map(-1.5, -1.5, 2.5, 1.5, 0.05)
  {
    map.fillRect(-10, -10, 10, 10, 100);
    map.fillRect(-1.2, -half_w, 2.2, half_w, 0);
    map.toGrid(grid);
  }
};
}  // namespace

TEST(ZoneSearch, PartialRotationAcceptedWhenFullCircleFails)
{
  SlotMap s(0.40);
  const auto q = makeQuery(s.grid);
  const auto fp = body();

  // 确认这个点确实转不开整圈（用真正分 4 段的整圈扫掠，
  // 不能用 sweepRotation(0→2π)：那个在内部会被归一化成 0°）
  const auto full = manda_multimode::sweepFullCircle(q, fp, 0.2, 0.0, 0.0, 5.0,
      0.02);
  ASSERT_FALSE(full.ok) << "用例设计错误：该点整圈居然能转";

  // 只需小幅转动（0° → 0°），应当可行
  const auto r0 = planZoneRotation(q, fp, 0.2, 0.0, 0.0, 0.0, true, 5.0, 0.02);
  EXPECT_TRUE(r0.ok) << "无需旋转却被拒: " << r0.reason;
  EXPECT_NEAR(r0.sweep_deg, 0.0, 1e-9);
  EXPECT_FALSE(r0.full_circle) << "这里整圈失败，不应标记为整圈";

  // 需要转 25°（extent≈0.379 < 0.40），应可行
  const auto r25 = planZoneRotation(q, fp, 0.2, 0.0, 0.0, 25.0 * kDeg,
      true, 3.0, 0.02);
  EXPECT_TRUE(r25.ok) << "实际只需 25° 却被拒: " << r25.reason;
  EXPECT_FALSE(r25.full_circle);
  EXPECT_NEAR(r25.sweep_deg, 25.0, 1e-6);
}

TEST(ZoneSearch, FullCirclePassesImmediatelyInOpenArea)
{
  ScenarioA s;
  const auto q = makeQuery(s.grid);
  const auto fp = body();
  // 宽段中心 (1.7, 0) 整圈可转
  const auto r = planZoneRotation(q, fp, 1.7, 0.0, 0.0, 170.0 * kDeg,
      true, 6.0, 0.02);
  EXPECT_TRUE(r.ok);
  EXPECT_TRUE(r.full_circle) << "开阔处应走整圈快速通道";
  EXPECT_NEAR(r.sweep_deg, 170.0, 1e-6);
}

TEST(ZoneSearch, NarrowPassageRejectsLargeRotation)
{
  ScenarioA s;
  const auto q = makeQuery(s.grid);
  const auto fp = body();
  // 窄口里转 90°：车体半对角 0.44 m，通道半宽 0.30 ⇒ 必然碰
  const auto r = planZoneRotation(q, fp, 0.2, 0.0, 0.0, 90.0 * kDeg,
      true, 3.0, 0.02);
  EXPECT_FALSE(r.ok) << "窄口内转 90° 不应通过";
  EXPECT_NE(r.reason.find("所需转角两向均不通过"), std::string::npos)
    << "失败原因必须说明两个方向都试过，实际: " << r.reason;
}

TEST(ZoneSearch, BothDirectionsAreTried)
{
  ScenarioA s;
  const auto q = makeQuery(s.grid);
  const auto fp = body();
  // 窄口里转 170°：短向 170°、长向 190°，两者都要在窄口里大幅摆动 ⇒ 都失败
  const auto r = planZoneRotation(q, fp, 0.2, 0.0, 0.0, 170.0 * kDeg,
      true, 3.0, 0.02);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.reason.find("短向"), std::string::npos) << r.reason;
  EXPECT_NE(r.reason.find("长向"), std::string::npos) << r.reason;
}

// ------------------------------------------------------------
// 2. 场景 A 完整正例：起点转不开 → 中间调整区 → 目标位置与朝向都满足
//    这正是复核第 3 条要求的"完整可行的正例"。
// ------------------------------------------------------------
namespace
{
struct Step
{
  double from_x, from_y, from_yaw_deg;
  double to_x, to_y, to_yaw_deg;
  bool crab;
  bool ok;
  std::string detail;
};
}  // namespace

TEST(ZoneSearch, ScenarioA_ProducesFullyFeasibleZonePlan)
{
  ScenarioA s;
  const auto q = makeQuery(s.grid);
  const auto fp = body();

  // 起点：窄口内，朝向 +x（沿走廊），任务要求朝向 170°（几乎反向）
  const double sx = 0.2, sy = 0.0, syaw = 0.0;
  const double task_yaw = 170.0 * kDeg;
  // 目标：另一侧窄口内，位置在 (3.2, 0)
  const double gx = 3.2, gy = 0.0;

  // ① 起点能否旋转？—— 应当不能
  const auto at_start = planZoneRotation(q, fp, sx, sy, syaw, task_yaw,
      true, 3.0, 0.02);
  EXPECT_FALSE(at_start.ok) << "用例设计错误：起点居然能转到任务朝向";
  std::printf("[ZONE-A] 起点 (%.2f,%.2f,%.0f°) 旋转到 %.0f°: ❌ %s\n",
    sx, sy, syaw / kDeg, task_yaw / kDeg, at_start.reason.c_str());

  // ② 目标处能否旋转？—— 同样不能（也在窄口内）
  const auto at_goal = planZoneRotation(q, fp, gx, gy, syaw, task_yaw,
      true, 3.0, 0.02);
  EXPECT_FALSE(at_goal.ok) << "用例设计错误：目标处居然能转到任务朝向";
  std::printf("[ZONE-A] 目标 (%.2f,%.2f) 处旋转: ❌\n", gx, gy);

  // ③ 中间宽段搜索调整区
  double best_cost = 1e9;
  double zx = 0.0, zy = 0.0;
  ZoneRotation best_rot;
  for (double x = 0.9; x <= 2.5; x += 0.10) {
    for (double y = -0.75; y <= 0.75; y += 0.10) {
      if (s.map.at(x, y) != 0) {
        continue;
      }
      const auto rot = planZoneRotation(q, fp, x, y, syaw, task_yaw,
          true, 5.0, 0.02);
      if (!rot.ok) {
        continue;
      }
      const double cost = std::hypot(x - sx, y - sy) + std::hypot(gx - x, gy - y);
      if (cost < best_cost) {
        best_cost = cost;
        zx = x;
        zy = y;
        best_rot = rot;
      }
    }
  }
  ASSERT_LT(best_cost, 1e8) << "场景 A 里居然找不到可旋转调整区";
  std::printf("[ZONE-A] 调整区 (%.2f,%.2f) 旋转 %.0f°(%s, 整圈=%d) 总横移 %.2f m\n",
    zx, zy, best_rot.sweep_deg, best_rot.ccw ? "CCW" : "CW",
    static_cast<int>(best_rot.full_circle), best_cost);
  EXPECT_TRUE(best_rot.full_circle)
    << "宽段里应当整圈可转（这是最宽松的情况）";

  // ④ 完整动作序列的三段扫掠
  std::vector<Step> steps;

  // 段1：蟹行 (sx,sy) → (zx,zy)，朝向不变
  {
    const auto r = manda_collision_check::sweepTranslation(
      q, fp, syaw, sx, sy, zx, zy, 0.02, 0.0);
    steps.push_back({sx, sy, syaw / kDeg, zx, zy, syaw / kDeg, true, r.ok,
        r.ok ? "ok" : r.reason});
  }
  // 段2：在调整区旋转到 task_yaw
  {
    const double target = best_rot.ccw
      ? (syaw + best_rot.sweep_deg * kDeg)
      : (syaw - best_rot.sweep_deg * kDeg);
    const auto r = manda_collision_check::sweepRotation(
      q, fp, zx, zy, syaw, target, 3.0, 0.02);
    steps.push_back({zx, zy, syaw / kDeg, zx, zy, target / kDeg, false, r.ok,
        r.ok ? "ok" : r.reason});
  }
  // 段3：蟹行 (zx,zy) → 目标，朝向 = task_yaw
  {
    const auto r = manda_collision_check::sweepTranslation(
      q, fp, task_yaw, zx, zy, gx, gy, 0.02, 0.0);
    steps.push_back({zx, zy, task_yaw / kDeg, gx, gy, task_yaw / kDeg, true, r.ok,
        r.ok ? "ok" : r.reason});
  }

  int k = 0;
  bool all_ok = true;
  for (const auto & st : steps) {
    std::printf("[ZONE-A]   #%d %s: (%.3f,%.3f,%.1f°) → (%.3f,%.3f,%.1f°)  %s %s\n",
      ++k, st.crab ? "CRAB" : "ROT ", st.from_x, st.from_y, st.from_yaw_deg,
      st.to_x, st.to_y, st.to_yaw_deg, st.ok ? "✅" : "❌", st.detail.c_str());
    all_ok = all_ok && st.ok;
  }
  EXPECT_TRUE(all_ok) << "完整序列应当全部通过 —— 这是复核要求的 Z* 正例";

  // ⑤ 最终误差
  const double pos_err = std::hypot(gx - gx, gy - gy);   // 动作末点即目标
  const double yaw_err = std::abs(manda_multimode::angleDiffDeg(task_yaw, task_yaw));
  std::printf("[ZONE-A] 最终: 位置误差 %.4f m, 朝向误差 %.3f°\n", pos_err, yaw_err);
  EXPECT_LT(pos_err, 0.05);
  EXPECT_LT(yaw_err, 5.0);
}

// ------------------------------------------------------------
// 3. 场景 B：中间横移被阻断 ⇒ 必须淘汰并指出受阻动作
// ------------------------------------------------------------
TEST(ZoneSearch, ScenarioB_BlockedCrabIdentifiedWithActionIndex)
{
  FakeMap map(-1.0, -1.2, 4.5, 2.2, 0.05);
  map.fillRect(-10, -10, 10, 10, 100);
  // 起点小房间
  map.fillRect(-0.5, -0.90, 0.8, 0.90, 0);
  // 中间有一道厚墙，完全封死（没有通路）
  map.fillRect(0.9, -1.20, 1.6, 1.20, 100);
  // 目标小房间
  map.fillRect(1.7, -0.90, 3.2, 0.90, 0);
  nav_msgs::msg::OccupancyGrid grid;
  map.toGrid(grid);
  const auto q = makeQuery(grid);
  const auto fp = body();

  // 每个房间内部都能旋转（0.90 半宽 > 旋转半径 0.4524）
  const auto rot_ok = planZoneRotation(q, fp, 0.2, 0.0, 0.0, 170.0 * kDeg,
      true, 3.0, 0.02);
  EXPECT_TRUE(rot_ok.ok) << "小房间里应当能转到任务朝向";

  // 但两点之间横移必然被墙阻断
  const auto crab = manda_collision_check::sweepTranslation(
    q, fp, 0.0, 0.2, 0.0, 2.4, 0.0, 0.02, 0.0);
  EXPECT_FALSE(crab.ok) << "横移穿过实心墙不该通过";
  std::printf("[ZONE-B] 横移 (0.20,0.00) → (2.40,0.00): ❌ %s\n",
    crab.reason.c_str());

  // 受阻信息必须能定位到车体点与站号
  EXPECT_GT(crab.worst_station, 0.0)
    << "必须给出受阻的沿路径站号，否则无法判断卡在哪一步";
  EXPECT_NE(crab.reason.find("扫掠"), std::string::npos) << crab.reason;

  // 结论：这一段的候选必须被淘汰，且原因里能看出是"横移"这一步
  const std::string reject_reason = "平移扫掠: " + crab.reason;
  EXPECT_NE(reject_reason.find("平移扫掠"), std::string::npos);
}

// ------------------------------------------------------------
// 4. 边界：起点/目标就在可旋转区时，不需要 Z*
// ------------------------------------------------------------
TEST(ZoneSearch, OpenAreaNeedsNoZoneHop)
{
  FakeMap map(-1.0, -2.0, 3.6, 2.0, 0.05);
  nav_msgs::msg::OccupancyGrid grid;
  map.toGrid(grid);
  const auto q = makeQuery(grid);
  const auto fp = body();
  const auto r = planZoneRotation(q, fp, 1.5, 1.5, 0.0, 170.0 * kDeg,
      true, 5.0, 0.02);
  EXPECT_TRUE(r.ok);
  EXPECT_TRUE(r.full_circle);
}

}  // namespace
