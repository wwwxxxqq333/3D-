// Copyright 2026 manda
//
// 调整区旋转可行性（纯逻辑，依赖 manda_collision_check，不依赖 ROS 节点）
// ------------------------------------------------------------
// 2026-10-27 复核第 1 条：
//   "调整区不要强制要求'整圈 360° 都能旋转'。这个条件偏严。
//    某个位置可能无法转完整一圈，但能够安全完成任务所需的 120° 或 177°。"
//
// 这条批评成立。旧实现只做
//     sweepRotation(0 -> 2π)
// 就淘汰，等于要求"该点任何朝向都无碰"，比实际需要严得多：
//   · 蟹形横移不改变朝向，所以到调整区时的朝向 = 出发朝向；
//   · 调整区之后还要再横移到目标，朝向必须 = task_yaw；
//   · 因此真正需要的只是 **从 start.yaw 转到 task_yaw** 这一段。
// 一个只有 1.2 m 宽的走廊，整车转满一圈需要 0.91 m 直径，勉强可行；
// 但若一侧有 0.3 m 的凸起，整圈会失败而"转 177°"完全没问题。
//
// 现在的判定顺序：
//   ① 整圈 360° 通过 ⇒ 直接可用（最宽松，且不挑方向）；
//   ② 否则分别检查**实际所需转角**的两个方向：
//        · 短向：|Δyaw|
//        · 长向：360° - |Δyaw|
//      任一向通过即可用，并记录应该用哪一向执行。
//   ③ 两向都失败 ⇒ 才淘汰，并给出卡住的角度与车体点。
//
// 注意：只用"起点/终点朝向"是不够的，中间角度也必须无碰，
// 所以仍用 sweepRotation(from, to) 做**连续区间**扫掠，不是只查两个端点。

#ifndef MANDA_MULTIMODE_NAVIGATION__ZONE_SEARCH_HPP_
#define MANDA_MULTIMODE_NAVIGATION__ZONE_SEARCH_HPP_

#include <cmath>
#include <string>
#include <vector>

#include "manda_collision_check/sweep_check.hpp"
#include "manda_multimode_navigation/leg_candidates.hpp"

namespace manda_multimode
{

/// 旋转区间判定结果
struct ZoneRotation
{
  bool ok{false};
  /// 是否整圈都无碰（最宽松）
  bool full_circle{false};
  /// 实际需要转过的角度（度，正值）
  double sweep_deg{0.0};
  /// true = 逆时针（yaw 增大）；false = 顺时针
  bool ccw{true};
  /// 失败时的原因（写进候选淘汰说明）
  std::string reason;
};

/// 真正的整圈扫掠。
///
/// ★ 不能用 sweepRotation(0 -> 2π) ★
///   那个函数内部做的是 `normalizeAngle(to_yaw - from_yaw)`，
///   而 normalizeAngle(2π) == 0 ⇒ 只采样了**一个朝向**，
///   "整圈检查"从来没真正发生过。
///   （2026-10-27 复核第 3 条指出的"记录里'旋转处处不可行'和'找到四个
///     可旋转区'矛盾"，根因就是这个：日志说整圈，代码只查了一个角度。）
/// 现在把整圈拆成 4 段 π/2 依次扫掠，每段的 delta 都能被正确归一化。
inline manda_collision_check::SweepResult sweepFullCircle(
  const manda_collision_check::CostQuery & q,
  const std::vector<manda_collision_check::Point2> & footprint,
  double x, double y, double from_yaw,
  double step_deg = 3.0, double sample_step = 0.02)
{
  for (int k = 0; k < 4; ++k) {
    const double a0 = from_yaw + k * M_PI / 2.0;
    const double a1 = from_yaw + (k + 1) * M_PI / 2.0;
    const auto r = manda_collision_check::sweepRotation(
      q, footprint, x, y, a0, a1, step_deg, sample_step);
    if (!r.ok) {
      return r;    // 失败信息已包含站号/车体点
    }
  }
  manda_collision_check::SweepResult ok;
  ok.ok = true;
  ok.reason = "整圈 360° 分 4 段扫掠无阻挡";
  return ok;
}

/// 判断在 (x,y) 处能否从 from_yaw 安全转到 to_yaw。
///
/// \param q            代价图查询
/// \param footprint    车体轮廓
/// \param full_circle_first 是否先尝试整圈（默认 true，最宽松）
/// \param step_deg     扫掠角度步长
inline ZoneRotation planZoneRotation(
  const manda_collision_check::CostQuery & q,
  const std::vector<manda_collision_check::Point2> & footprint,
  double x, double y,
  double from_yaw, double to_yaw,
  bool full_circle_first,
  double step_deg = 3.0,
  double sample_step = 0.02)
{
  ZoneRotation out;

  // ---- ① 整圈优先：通过则任何方向都行，不用挑 ----
  if (full_circle_first) {
    const auto full = sweepFullCircle(
      q, footprint, x, y, from_yaw, step_deg, sample_step);
    if (full.ok) {
      out.ok = true;
      out.full_circle = true;
      out.ccw = true;
      // 实际执行仍只需转到 to_yaw（不必真转一圈）
      out.sweep_deg = std::abs(angleDiffDeg(to_yaw, from_yaw));
      return out;
    }
  }

  // ---- ② 实际所需转角，两个方向分别试 ----
  const double two_pi = 2.0 * M_PI;
  double delta = to_yaw - from_yaw;
  while (delta > M_PI) {delta -= two_pi;}
  while (delta <= -M_PI) {delta += two_pi;}
  const double short_deg = std::abs(delta) * 180.0 / M_PI;

  struct Try
  {
    bool ccw;
    double sweep;
  };
  // 先试短向（省时），再试长向
  const Try order[2] = {
    {delta >= 0.0, short_deg},
    {delta < 0.0, 360.0 - short_deg},
  };

  std::string fail_detail;
  for (const auto & t : order) {
    if (t.sweep < 1e-6) {
      // 无需旋转
      out.ok = true;
      out.sweep_deg = 0.0;
      out.ccw = t.ccw;
      return out;
    }
    const double target = t.ccw ? (from_yaw + t.sweep * M_PI / 180.0)
      : (from_yaw - t.sweep * M_PI / 180.0);
    const auto r = manda_collision_check::sweepRotation(
      q, footprint, x, y, from_yaw, target, step_deg, sample_step);
    if (r.ok) {
      out.ok = true;
      out.full_circle = false;
      out.sweep_deg = t.sweep;
      out.ccw = t.ccw;
      return out;
    }
    if (fail_detail.empty()) {
      fail_detail = r.reason;
    }
  }

  out.ok = false;
  out.reason = "所需转角两向均不通过（短向 " +
    std::to_string(static_cast<int>(short_deg)) + "° / 长向 " +
    std::to_string(static_cast<int>(360.0 - short_deg)) + "°）: " + fail_detail;
  return out;
}

}  // namespace manda_multimode

#endif  // MANDA_MULTIMODE_NAVIGATION__ZONE_SEARCH_HPP_
