// 进度检查器：位置**或**角度变化都算"有进展"
// ============================================================
// 为什么必须自己移植
// ------------------------------------------------------------
//   · `/opt/ros/humble` 的 `libnav2_controller_core.so` 里**没有**
//     `PoseProgressChecker`（`strings | grep -i PoseProgressChecker` 为空）；
//   · 工作区自带的 `src/navigation2-humble` 是 **1.1.6**，而实际运行的是
//     **1.1.20** 的二进制包，源码里也没有这个插件；
//   · 官方是在更新的 Nav2 才加进来的，Humble 的预编译包没有。
//
// 为什么当前行为会误杀正常旋转
// ------------------------------------------------------------
//   现用 `SimpleProgressChecker` 只看**平移**：
//       if (hypot(dx, dy) > required_movement_radius_) { 有进展 }
//   而原地旋转时位移恒为 0 ⇒ 每 movement_time_allowance(=5 s) 到期就判
//   "Failed to make progress"，controller_server 直接 ABORT。
//
//   现场实证（2026-10-29 17:46，航点 3/5，PID 143963）：
//     一次导航目标里 0x04 进出 5 次，每次切换 0.65~1.2 s，
//     净转角≈0、位移≈0 ⇒
//       [ERROR] controller_server: Failed to make progress
//       [WARN]  [follow_path] Aborting handle.   ⇒  Nav2 ABORTED
//   即使旋转本身是成功的，只要它超过 5 s 就会被判死。
//
// 判据（与官方 PoseProgressChecker 同构）
// ------------------------------------------------------------
//   自上次重置以来，满足**任一**即算有进展：
//       · 位置变化 > required_movement_radius_   （米）
//       · 朝向变化 > required_movement_angle_    （弧度）
//   否则当 now - last_check > movement_time_allowance 时返回 false（判卡住）。
//
//   ⚠ `required_movement_angle` **不是目标朝向容差**，它只决定
//     "多小的转动才算没动"。0.10 rad ≈ 5.7°，与角速度 0.12 rad/s 配合
//     意味着"转 ~0.8 s 就算有进展"，足以覆盖一次 0x04 模式切换的耗时。
//
// 另外保留"来回摆动"的保护
// ------------------------------------------------------------
//   只看角度变化会漏掉"左右摆同幅度、净转角为 0"的情形。
//   所以同时记录**累计角度变化量**（不抵消）与**净角度**：
//     · 累计转角 ≥ angle 判据 且 净转角 < net_angle_epsilon_
//       ⇒ 认为在**来回摆**，不算进展。
//   这样"一直原地左右抖"不会被当成有进展。
#ifndef MANDA_CONTROLLER_PLUGINS__POSE_PROGRESS_CHECKER_HPP_
#define MANDA_CONTROLLER_PLUGINS__POSE_PROGRESS_CHECKER_HPP_

#include <chrono>
#include <memory>
#include <string>

#include "nav2_core/progress_checker.hpp"
#include "rclcpp/rclcpp.hpp"

namespace manda_controller_plugins
{

class PoseProgressChecker : public nav2_core::ProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override;

  /// true = 有进展（或还在允许时间内）；false = 判定卡住
  bool check(geometry_msgs::msg::PoseStamped & current_pose) override;

  void reset() override;

protected:
  /// 纯逻辑，便于离线单测：给两帧位姿与时间差，判断是否算有进展。
  /// 返回 true 表示"这一拍算有进展"。
  bool progressed(
    double dx, double dy, double dyaw_abs,
    double required_radius, double required_angle,
    double net_yaw_abs, double net_yaw_eps) const;

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("PoseProgressChecker")};

  double required_movement_radius_{0.10};   // m
  double required_movement_angle_{0.10};    // rad
  double movement_time_allowance_{5.0};     // s
  /// 净转角小于它而累计转角很大 ⇒ 视为来回摆动（不算进展）
  double net_yaw_epsilon_{0.03};            // rad

  bool first_check_{true};
  geometry_msgs::msg::Pose2D base_pose_;
  geometry_msgs::msg::Pose2D prev_pose_;
  rclcpp::Time base_time_;
  double accumulated_yaw_abs_{0.0};         // 累计 |Δyaw|（不抵消）
};

}  // namespace manda_controller_plugins

#endif  // MANDA_CONTROLLER_PLUGINS__POSE_PROGRESS_CHECKER_HPP_
