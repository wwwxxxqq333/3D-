// Copyright 2026 manda
// Runtime safety predicates. No ROS dependency; used by the live nodes and tests.
#ifndef MANDA_MOTION_INTERFACES__RUNTIME_SAFETY_HPP_
#define MANDA_MOTION_INTERFACES__RUNTIME_SAFETY_HPP_

#include <cmath>
#include <limits>
#include <string>

namespace manda_motion
{
// fb_age_sec is measured when the bridge publishes. It must continue aging
// locally if the subscription stops receiving, even when the cached value is 0.
inline double feedbackAgeSec(double receive_age_sec, double can_age_sec)
{
  if (!std::isfinite(receive_age_sec) || !std::isfinite(can_age_sec) ||
    receive_age_sec < 0.0 || can_age_sec < 0.0)
  {
    return std::numeric_limits<double>::infinity();
  }
  return receive_age_sec + can_age_sec;
}

inline bool freshFeedback(double age_sec, double limit_sec = 1.0)
{
  return std::isfinite(age_sec) && age_sec >= 0.0 &&
         std::isfinite(limit_sec) && limit_sec > 0.0 && age_sec <= limit_sec;
}

inline bool stoppedVelocity(double vx, double vy, double wz,
  double linear_eps = 0.01, double angular_eps = 0.02)
{
  return std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz) &&
         std::hypot(vx, vy) <= linear_eps && std::abs(wz) <= angular_eps;
}

// A safe return to ordinary Nav2 requires physical stop AND a fresh handoff.
// Field names intentionally match MotionState; the template is testable offline.
template<class State>
inline bool readyForOriginal(const State & st, double age_sec,
  unsigned active_01, unsigned owner_none)
{
  return freshFeedback(age_sec) && !st.estop && !st.remote_override &&
         st.fault_flags == 0 && !st.switch_in_progress && st.mode_ready &&
         st.actual_mode == 1 && st.stage == active_01 && st.owner == owner_none &&
         st.owner_token == 0 && stoppedVelocity(st.vx, st.vy, st.vz);
}

// Observe map->odom itself, not robot motion in map. A correction is permitted
// by REP-105, but a large one invalidates the sweep/target used by this crab leg.
// Once rejected, the guard stays rejected until the next goal explicitly resets it.
class LocalizationContinuityGuard
{
public:
  void reset() { seen_ = false; blocked_ = false; }

  bool observe(double x, double y, double yaw, double translation_limit,
    double yaw_limit_rad, std::string & why)
  {
    if (blocked_) {
      why = "定位修正已超限，本段必须停止并重新评估";
      return false;
    }
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
      !std::isfinite(translation_limit) || translation_limit <= 0.0 ||
      !std::isfinite(yaw_limit_rad) || yaw_limit_rad <= 0.0)
    {
      blocked_ = true;
      why = "定位变换或定位突变阈值非法";
      return false;
    }
    if (seen_) {
      const double distance = std::hypot(x - x_, y - y_);
      const double angle = std::abs(std::atan2(std::sin(yaw - yaw_),
          std::cos(yaw - yaw_)));
      if (distance > translation_limit || angle > yaw_limit_rad) {
        blocked_ = true;
        why = "map->odom 定位修正过大: 平移=" + std::to_string(distance) +
          " m, 转角=" + std::to_string(angle) + " rad；已停止本段，禁止用跳变判到位";
        return false;
      }
    }
    seen_ = true;
    x_ = x; y_ = y; yaw_ = yaw;
    return true;
  }

private:
  bool seen_{false}, blocked_{false};
  double x_{0.0}, y_{0.0}, yaw_{0.0};
};

}  // namespace manda_motion
#endif  // MANDA_MOTION_INTERFACES__RUNTIME_SAFETY_HPP_
