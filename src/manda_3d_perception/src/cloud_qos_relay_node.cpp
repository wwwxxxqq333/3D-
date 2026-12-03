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

    // ★ 2026-11-24 四轮：区分「真实数据缺失」与「调度/交付停顿」
    //   实测现象：avg 恰好 10.00 Hz，但到达空档 gap_max 达 2.1 s。
    //   平均值不降而空档很大 = 「停 2 秒再猛补 20 帧」，这与丢包不同。
    //   两个量一起看才能定性：
    //     · 到达空档大 + **消息时间戳空档也大** -> 雷达/驱动真的没出帧
    //     · 到达空档大 + 消息时间戳空档正常 -> 只是交付/调度停顿（DDS 突发）
    //   stamp 直接取传感器时间，绝不重新打时间戳。
    const auto now = std::chrono::steady_clock::now();
    const double st = static_cast<double>(msg->header.stamp.sec) +
                      static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
    if (have_prev_) {
      const double dt = std::chrono::duration<double>(now - prev_arrive_).count();
      if (dt > arrival_gap_max_) {
        arrival_gap_max_ = dt;
      }
      const double dst = st - prev_stamp_;
      // 时间戳非单调（驱动重启 / 时钟跳变）时不参与统计，但要报出来
      if (dst < -1e-6) {
        RCLCPP_WARN(get_logger(),
          "stamp 回退 %.3fs（驱动重启或时钟跳变），本次不计入空档", dst);
      } else if (dst > stamp_gap_max_) {
        stamp_gap_max_ = dst;
      }
    }
    prev_arrive_ = now;
    prev_stamp_ = st;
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
        "relayed=%llu avg=%.2fHz arrive_gap_max=%.3fs stamp_gap_max=%.3fs "
        "pts=%u",
        static_cast<unsigned long long>(n_), rate, arrival_gap_max_,
        stamp_gap_max_, static_cast<unsigned>(msg->width * msg->height));
      arrival_gap_max_ = 0.0;
      stamp_gap_max_ = 0.0;
    }
  }

  std::string input_topic_, output_topic_;
  int depth_ = 20;
  std::uint64_t n_ = 0;
  std::chrono::steady_clock::time_point prev_arrive_{};
  std::chrono::steady_clock::time_point t_first_{};
  bool have_prev_ = false;
  double prev_stamp_ = 0.0;
  double arrival_gap_max_ = 0.0;
  double stamp_gap_max_ = 0.0;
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
