#include "manda_controller_plugins/pose_progress_checker.hpp"

#include <cmath>
#include <memory>
#include <string>

#include "nav2_util/node_utils.hpp"

namespace manda_controller_plugins
{

namespace
{
/// 从四元数解 yaw（等价 tf2::getYaw）。
/// 自己算而不是依赖 tf2_geometry_msgs：少一个链接依赖，
/// 且这个插件只需要这一个函数，没必要为它引入整个 tf2 转换库。
double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

void PoseProgressChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("PoseProgressChecker: 父节点已失效");
  }
  clock_ = node->get_clock();
  logger_ = node->get_logger();

  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".required_movement_radius", rclcpp::ParameterValue(0.10));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".required_movement_angle", rclcpp::ParameterValue(0.10));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".movement_time_allowance", rclcpp::ParameterValue(5.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".net_yaw_epsilon", rclcpp::ParameterValue(0.03));

  node->get_parameter(plugin_name + ".required_movement_radius", required_movement_radius_);
  node->get_parameter(plugin_name + ".required_movement_angle", required_movement_angle_);
  node->get_parameter(plugin_name + ".movement_time_allowance", movement_time_allowance_);
  node->get_parameter(plugin_name + ".net_yaw_epsilon", net_yaw_epsilon_);

  // 参数合法性：负值一律退回默认，避免"设成 -1 让检查永不触发"的静默失效
  if (required_movement_radius_ < 0.0) {
    required_movement_radius_ = 0.10;
  }
  if (required_movement_angle_ < 0.0) {
    required_movement_angle_ = 0.10;
  }
  if (movement_time_allowance_ <= 0.0) {
    movement_time_allowance_ = 5.0;
  }
  if (net_yaw_epsilon_ < 0.0) {
    net_yaw_epsilon_ = 0.03;
  }

  RCLCPP_INFO(
    logger_,
    "[PoseProgressChecker] radius=%.3f m | angle=%.3f rad (%.1f°) | "
    "time_allowance=%.1f s | net_yaw_eps=%.3f rad"
    "  ⇒ 原地旋转只要累计转角超 %.1f° 就算有进展，不会因缺少平移被判卡住",
    required_movement_radius_, required_movement_angle_,
    required_movement_angle_ * 180.0 / M_PI, movement_time_allowance_,
    net_yaw_epsilon_, required_movement_angle_ * 180.0 / M_PI);
}

bool PoseProgressChecker::progressed(
  double dx, double dy, double dyaw_abs,
  double required_radius, double required_angle,
  double net_yaw_abs, double net_yaw_eps) const
{
  const bool moved = std::hypot(dx, dy) > required_radius;
  const bool turned = dyaw_abs > required_angle;
  if (!moved && !turned) {
    return false;
  }
  // ---- 防"来回摆动被当成有进展" ----
  //   只有转动、没有位移，而且**净转角**也几乎为 0 ⇒ 是在左右抖。
  //   此时不算进展，让上层按 movement_time_allowance 判卡住。
  if (!moved && turned && std::abs(net_yaw_abs) < net_yaw_eps) {
    return false;
  }
  return true;
}

bool PoseProgressChecker::check(geometry_msgs::msg::PoseStamped & current_pose)
{
  geometry_msgs::msg::Pose2D current_pose2d;
  current_pose2d.x = current_pose.pose.position.x;
  current_pose2d.y = current_pose.pose.position.y;
  current_pose2d.theta = yawFromQuaternion(current_pose.pose.orientation);

  if (first_check_) {
    base_pose_ = current_pose2d;
    prev_pose_ = current_pose2d;
    base_time_ = clock_->now();
    first_check_ = false;
    accumulated_yaw_abs_ = 0.0;
    return true;
  }

  // 逐帧累计 |Δyaw|（先归一化到 [-pi, pi]，避免 ±pi 处跳变）
  double step = current_pose2d.theta - prev_pose_.theta;
  while (step > M_PI) {
    step -= 2.0 * M_PI;
  }
  while (step < -M_PI) {
    step += 2.0 * M_PI;
  }
  accumulated_yaw_abs_ += std::abs(step);
  prev_pose_ = current_pose2d;

  // 相对"基准帧"的净变化
  double net_yaw = current_pose2d.theta - base_pose_.theta;
  while (net_yaw > M_PI) {
    net_yaw -= 2.0 * M_PI;
  }
  while (net_yaw < -M_PI) {
    net_yaw += 2.0 * M_PI;
  }

  const double dx = current_pose2d.x - base_pose_.x;
  const double dy = current_pose2d.y - base_pose_.y;

  if (progressed(
      dx, dy, accumulated_yaw_abs_,
      required_movement_radius_, required_movement_angle_,
      net_yaw, net_yaw_epsilon_))
  {
    base_pose_ = current_pose2d;
    base_time_ = clock_->now();
    accumulated_yaw_abs_ = 0.0;
    return true;
  }

  // 没进展：超过允许时间才判卡住
  const double elapsed = (clock_->now() - base_time_).seconds();
  if (elapsed > movement_time_allowance_) {
    RCLCPP_WARN(
      logger_,
      "[PoseProgressChecker] 判卡住：%.1f s 内位移 %.3f m（需 >%.3f）、"
      "累计转角 %.1f°（需 >%.1f°）、净转角 %.1f°",
      elapsed, std::hypot(dx, dy), required_movement_radius_,
      accumulated_yaw_abs_ * 180.0 / M_PI,
      required_movement_angle_ * 180.0 / M_PI,
      net_yaw * 180.0 / M_PI);
    return false;
  }
  return true;
}

void PoseProgressChecker::reset()
{
  first_check_ = true;
  accumulated_yaw_abs_ = 0.0;
}

}  // namespace manda_controller_plugins

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(manda_controller_plugins::PoseProgressChecker, nav2_core::ProgressChecker)
