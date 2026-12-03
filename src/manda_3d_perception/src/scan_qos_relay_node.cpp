// Copyright 2026 manda project. MIT.
//
// scan_qos_relay_node
//   输入: sensor_msgs/LaserScan （默认 /scan_be，best_effort 发布方）
//   输出: sensor_msgs/LaserScan （默认 /scan，reliable + transient_local=false）
//
// 为什么需要它：
//   pointcloud_to_laserscan（Humble）用 rclcpp::SensorDataQoS() 发布 /scan，
//   即 BEST_EFFORT。而本工程原有工具链（localization_watchdog、pose_memory、
//   tools/check_scan_map_fit.py 等）都以 RELIABLE 订阅 /scan —— 因为原
//   LSLIDAR X10 驱动发布 /scan 是 RELIABLE（默认 QoS）。
//   实测：换用 Airy 后这些工具全部报
//     "New publisher discovered on topic '/scan', offering incompatible QoS.
//      Last incompatible policy: RELIABILITY"
//   于是 /scan "有数据但没人收到"，看门狗误报 "从未收到帧数=0"。
//
// 本节点只做 QoS 搬运，不修改任何字段、不改 frame_id、不改时间戳。

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace manda_3d_perception
{

class ScanQosRelay : public rclcpp::Node
{
public:
  ScanQosRelay()
  : Node("scan_qos_relay")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/scan_be");
    output_topic_ = declare_parameter<std::string>("output_topic", "/scan");
    depth_ = declare_parameter<int>("queue_depth", 10);

    // 订阅：必须是 best_effort 才能收到 SensorDataQoS 发布方
    auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(depth_)).best_effort();
    // 发布：reliable，与原有 X10 驱动的行为对齐
    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(depth_)).reliable();

    pub_ = create_publisher<sensor_msgs::msg::LaserScan>(output_topic_, pub_qos);
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      input_topic_, sub_qos,
      std::bind(&ScanQosRelay::onScan, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
      "scan_qos_relay: %s (best_effort) -> %s (reliable), depth=%d",
      input_topic_.c_str(), output_topic_.c_str(), depth_);
  }

private:
  void onScan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
  {
    pub_->publish(*msg);
    ++n_;
    if (n_ % 100 == 0) {
      RCLCPP_INFO(get_logger(),
        "relayed=%llu frame_id='%s' stamp=%d.%09u",
        static_cast<unsigned long long>(n_), msg->header.frame_id.c_str(),
        msg->header.stamp.sec, msg->header.stamp.nanosec);
    }
  }

  std::string input_topic_, output_topic_;
  int depth_ = 10;
  std::uint64_t n_ = 0;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
};

}  // namespace manda_3d_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<manda_3d_perception::ScanQosRelay>());
  rclcpp::shutdown();
  return 0;
}
