// Copyright 2026 manda project. MIT.
//
// rotate_core_logic — 恢复/起步旋转与终点核验的**纯逻辑**
// 无 ROS 依赖，可离线单测。
//
// 本文件只放"给定数值，判定结论"的函数；任何话题订阅、服务调用、
// 速度下发都在 safe_rotate_bt_node.cpp 里。这样现场最容易出问题的
// 判定边界（阈值、滞回、每目标一次、取消、停稳）都能被单测锁住。

#ifndef MANDA_CONTROLLER_PLUGINS__ROTATE_CORE_LOGIC_HPP_
#define MANDA_CONTROLLER_PLUGINS__ROTATE_CORE_LOGIC_HPP_

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>

namespace manda_bt
{

// ============================================================
// 角度工具
// ============================================================
inline double normRad(double a)
{
  return std::remainder(a, 2.0 * M_PI);
}

inline double rad2deg(double r) {return r * 180.0 / M_PI;}
inline double deg2rad(double d) {return d * M_PI / 180.0;}

// ============================================================
// 流新鲜度（传感器断流判定）
// ============================================================
/// @param now      当前时刻（steady 秒）
/// @param last     最近一次收到消息的时刻；<0 表示从未收到
/// @param limit    允许的最大龄期（秒）
/// @return true = 仍然新鲜
inline bool streamFresh(double now, double last, double limit)
{
  if (last < 0.0) {
    return false;
  }
  const double age = now - last;
  // 时钟回退（age<0）不当作新鲜：宁可保守停车
  return age >= 0.0 && age <= limit;
}

// ============================================================
// 每目标一次的锁存
// ============================================================
struct GoalKey
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  bool valid{false};
};

/// 两个目标是否"同一个"。位置 1 cm、朝向 1° 内视为同一目标，
/// 用于"每条任务只做一次起步对齐"。
inline bool sameGoal(const GoalKey & a, const GoalKey & b,
  double pos_eps = 0.01, double yaw_eps_rad = 0.0175)
{
  if (!a.valid || !b.valid) {
    return false;
  }
  if (std::hypot(a.x - b.x, a.y - b.y) > pos_eps) {
    return false;
  }
  return std::abs(normRad(a.yaw - b.yaw)) <= yaw_eps_rad;
}

/// 旋转次数预算：同一目标内最多允许 N 次自动旋转（起步 1 次 + 恢复 1 次等）。
/// 返回 true = 还能再转一次。
inline bool canRotateAgain(std::size_t used, std::size_t budget)
{
  return used < budget;
}

// ============================================================
// 终点精度核验
// ============================================================
struct PrecisionResult
{
  bool xy_ok{false};
  bool yaw_ok{false};
  double xy_err{0.0};        ///< 合成误差，米
  double yaw_err{0.0};       ///< 最短角度误差，弧度（带符号）
  double yaw_err_deg{0.0};

  bool ok() const {return xy_ok && yaw_ok;}
};

inline PrecisionResult checkPrecision(
  double cur_x, double cur_y, double cur_yaw,
  double goal_x, double goal_y, double goal_yaw,
  double xy_tol, double yaw_tol_rad)
{
  PrecisionResult r;
  r.xy_err = std::hypot(goal_x - cur_x, goal_y - cur_y);
  r.yaw_err = normRad(goal_yaw - cur_yaw);
  r.yaw_err_deg = rad2deg(r.yaw_err);
  r.xy_ok = r.xy_err <= xy_tol;
  r.yaw_ok = std::abs(r.yaw_err) <= yaw_tol_rad;
  return r;
}

/// 终点超差时允许的动作决策。
enum class PrecisionAction
{
  kAccept,        ///< 都在容差内 ⇒ 直接成功
  kRotateOnly,    ///< 只有朝向超差，且位置已在容差内 ⇒ 允许原地纠偏
  kReject,        ///< 位置超差 ⇒ 不允许靠旋转冒充成功
};

inline PrecisionAction decidePrecisionAction(const PrecisionResult & r)
{
  if (r.ok()) {
    return PrecisionAction::kAccept;
  }
  if (r.xy_ok && !r.yaw_ok) {
    return PrecisionAction::kRotateOnly;
  }
  return PrecisionAction::kReject;
}

inline const char * precisionActionName(PrecisionAction a)
{
  switch (a) {
    case PrecisionAction::kAccept: return "ACCEPT";
    case PrecisionAction::kRotateOnly: return "ROTATE_ONLY";
    case PrecisionAction::kReject: return "REJECT";
  }
  return "?";
}

// ============================================================
// 起步方向判定（与 RotationShim 的 60°/10° 配套）
// ============================================================
/// 起步是否需要原地对齐。
/// @param bearing_err_rad  目标方位 - 当前朝向（带符号，已归一化）
/// @param trigger_rad      触发阈值（默认 60°）
inline bool startAlignNeeded(double bearing_err_rad, double trigger_rad = 1.0472)
{
  return std::abs(normRad(bearing_err_rad)) > trigger_rad;
}

// ============================================================
// 旋转过程中的"应该继续转吗"判定
// ============================================================
enum class RotateTick
{
  kKeepGoing,
  kReached,
  kTimeout,
  kNoMotion,
  kCostmapStale,
  kHealthBad,
  kObstacleAppeared,
};

inline const char * rotateTickName(RotateTick t)
{
  switch (t) {
    case RotateTick::kKeepGoing: return "keep";
    case RotateTick::kReached: return "reached";
    case RotateTick::kTimeout: return "timeout";
    case RotateTick::kNoMotion: return "no_motion";
    case RotateTick::kCostmapStale: return "costmap_stale";
    case RotateTick::kHealthBad: return "health_bad";
    case RotateTick::kObstacleAppeared: return "obstacle";
  }
  return "?";
}

struct RotateTickInput
{
  double yaw_err_rad{0.0};        ///< 目标 yaw - 当前 yaw
  double yaw_tol_rad{0.03};
  double elapsed{0.0};
  double timeout{20.0};
  bool yaw_moved{false};
  double no_motion_elapsed{0.0};
  double no_motion_limit{2.5};
  bool costmap_fresh{true};
  bool health_ok{true};
  bool path_now_blocked{false};
};

inline RotateTick decideRotateTick(const RotateTickInput & in)
{
  if (in.path_now_blocked) {
    return RotateTick::kObstacleAppeared;
  }
  if (!in.health_ok) {
    return RotateTick::kHealthBad;
  }
  if (!in.costmap_fresh) {
    return RotateTick::kCostmapStale;
  }
  if (std::abs(normRad(in.yaw_err_rad)) <= in.yaw_tol_rad) {
    return RotateTick::kReached;
  }
  if (in.elapsed > in.timeout) {
    return RotateTick::kTimeout;
  }
  if (!in.yaw_moved && in.no_motion_elapsed > in.no_motion_limit) {
    return RotateTick::kNoMotion;
  }
  return RotateTick::kKeepGoing;
}

// ============================================================
// 诊断串（现场 grep）
// ============================================================
inline std::string precisionToString(const PrecisionResult & r, double xy_tol,
  double yaw_tol_deg)
{
  char buf[224];
  std::snprintf(
    buf, sizeof(buf),
    "XY=%.3f m (tol %.3f) %s | yaw=%+.1f° (tol %.1f°) %s",
    r.xy_err, xy_tol, r.xy_ok ? "OK" : "OUT",
    r.yaw_err_deg, yaw_tol_deg, r.yaw_ok ? "OK" : "OUT");
  return std::string(buf);
}

}  // namespace manda_bt

#endif  // MANDA_CONTROLLER_PLUGINS__ROTATE_CORE_LOGIC_HPP_
