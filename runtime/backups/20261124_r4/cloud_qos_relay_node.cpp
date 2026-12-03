// Copyright 2026 manda project. MIT.
//
// cloud_qos_relay_node
//   输入: sensor_msgs/PointCloud2 （默认 /rslidar_points，RELIABLE 发布方）
//   输出: sensor_msgs/PointCloud2 （默认 /rslidar_points_be，BEST_EFFORT 发布方）
//
// 为什么需要它（2026-11-24 实车实测，不是推测）
// ============================================
//   rslidar_sdk 以 **RELIABLE** 发布 /rslidar_points。
//   同一时间窗口、同一话题，用两种 QoS 订阅的实测帧数：
//       RELIABLE     depth=20  ->  9.53 Hz（满帧率）
//       BEST_EFFORT  depth=10  ->  7.03 Hz
//       BEST_EFFORT  depth=5   ->  7.03 Hz
//   独立进程只用 BEST_EFFORT 订阅 -> **4.60 Hz**。
//   纯计数进程不存在"处理不过来"，所以这是 QoS 语义导致的丢帧：
//   RELIABLE 写入端只对 RELIABLE 读取端保证交付，BEST_EFFORT 读取端
//   不参与 ACKNACK，写入端在历史/流控压力下会丢弃它。
//
//   反向验证（同一实验）：起一个"RELIABLE 订阅 + BEST_EFFORT 发布"的中继，
//   再对中继输出用 BEST_EFFORT 订阅 —— **9.97 Hz，零丢失**。
//   ⇒ BE 写入端 -> BE 读取端 完全可靠；只有"RELIABLE 写入 -> BE 读取"会丢。
//
//   受损的下游（都实测是 BEST_EFFORT 订阅）：
//       pointcloud_to_laserscan   -> /scan 只有 4.3~8.6 Hz（应 10 Hz）
//       nav_cloud_self_filter     -> /rslidar_points_nav 同样缺帧
//       motion_guard/localization_watchdog -> 误判"点云断流 2757 ms"
//   下游一起缺帧，最终表现为：AMCL 的 map->odom 断续 -> 控制器 TF 外推失败
//   -> follow_path abort -> motion_guard 锁存 -> 导航栈 inactive。
//
// 本节点只做 QoS 搬运：
//   · 不修改 frame_id
//   · 不修改 header.stamp（原始传感器时间）
//   · 不修改任何点字段（XYZIRT 原样保留）
//   · 不降采样、不做任何滤波

#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include <chrono>

namespace manda_3d_perception
{

class CloudQosRelay : public rclcpp::Node
{
public:
  CloudQosRelay()
  : Node("cloud_qos_relay")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/rslidar_points");
    output_topic_ = declare_parameter<std::string>(
      "output_topic", "/rslidar_points_be");
    depth_ = declare_parameter<int>("queue_depth", 20);

    // 订阅必须是 reliable：发布方（rslidar_sdk）就是 reliable，
    // 且只有 reliable 订阅能拿到 10 Hz 满帧率。
    auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(depth_)).reliable();
    // 发布用 best_effort：下游（pointcloud_to_laserscan / STVL /
    // nav_cloud_self_filter / watchdog）都是 best_effort 订阅，
    // BE->BE 实测零丢失。
    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(depth_)).best_effort();

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_,
                                                           pub_qos);
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, sub_qos,
      std::bind(&CloudQosRelay::onCloud, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
      "cloud_qos_relay: %s (reliable) -> %s (best_effort), depth=%d",
      input_topic_.c_str(), output_topic_.c_str(), depth_);
  }

private:
  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    // 原样转发：frame_id / stamp / 字段定义全部保持
    pub_->publish(*msg);
    ++n_;
    // ★ C++ 侧的权威计数：Python 订阅者跟不上 1.4 MB 的点云
    //   （实测只能 5.07 Hz、最大空档 1.100 s），所以“点云到底多快”
    //   必须由本节点（订阅端是 C++ reliable）来量，不能用 ros2 topic hz。
    const auto now = std::chrono::steady_clock::now();
    if (have_prev_) {
      const double dt = std::chrono::duration<double>(now - prev_arrive_).count();
      if (dt > max_gap_) {
        max_gap_ = dt;
      }
    }
    prev_arrive_ = now;
    have_prev_ = true;

    if (n_ % 50 == 0) {
      double rate = 0.0;
      if (t_first_.time_since_epoch().count() != 0) {
        const double span =
          std::chrono::duration<double>(now - t_first_).count();
        if (span > 0.0) {
          rate = static_cast<double>(n_) / span;
        }
      } else {
        t_first_ = now;
      }
      RCLCPP_INFO(get_logger(),
        "relayed=%llu avg=%.2fHz gap_max=%.3fs stamp=%d.%09u pts=%u",
        static_cast<unsigned long long>(n_), rate, max_gap_,
        msg->header.stamp.sec, msg->header.stamp.nanosec,
        static_cast<unsigned>(msg->width * msg->height));
      max_gap_ = 0.0;
    }
  }

  std::string input_topic_, output_topic_;
  int depth_ = 20;
  std::uint64_t n_ = 0;
  std::chrono::steady_clock::time_point prev_arrive_{};
  std::chrono::steady_clock::time_point t_first_{};
  bool have_prev_ = false;
  double max_gap_ = 0.0;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

}  // namespace manda_3d_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<manda_3d_perception::CloudQosRelay>());
  rclcpp::shutdown();
  return 0;
}
