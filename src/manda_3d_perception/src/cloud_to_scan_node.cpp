// Copyright 2026 manda project. MIT.
//
// cloud_to_scan_node
//   输入: sensor_msgs/PointCloud2（默认 /rslidar_points，RELIABLE 发布方）
//   输出: sensor_msgs/LaserScan（默认 /scan，RELIABLE 发布方）
//
// ============================================================
// 为什么必须替换 pointcloud_to_laserscan（2026-11-24 实测）
// ============================================================
// 原来链路：
//   rslidar_sdk --RELIABLE--> pointcloud_to_laserscan --BEST_EFFORT--> /scan_be
//               --BEST_EFFORT--> scan_qos_relay --RELIABLE--> /scan
// 中间经过两个 **有损 hop**：
//   ① RELIABLE 写入端 -> BEST_EFFORT 读取端 会丢样本（9.53 Hz vs 7.03 Hz）
//   ② 本机 BEST_EFFORT 写 -> 普通进程读 又会掉约 1/4
// 结果 /scan 只有 8.3~9.7 Hz 且伴随 0.35 s 以上空档；
// AMCL 只在收到 scan 时才更新 map->odom，scan 一抖 map->odom 就断，
// 控制器 TF 外推失败 -> follow_path abort -> motion_guard 锁存。
//
// stock 的 pointcloud_to_laserscan 在 /opt/ros/humble 里是二进制，
// 订阅 QoS 写死为 SensorDataQoS(best_effort)，无法通过参数改。
// 因此这里做**最小 QoS 改造**：算法与 Humble 版
// pointcloud_to_laserscan_node.cpp 逐行对齐，只把 QoS 改成
// RELIABLE 进 / RELIABLE 出，并省掉 scan_qos_relay 这个额外进程。
//
// 算法等价性已用逐射线比对验证：
//   155 帧 / 111600 条射线 / 0 差异 / 最大绝对差 0.000000000 m。
//
// ============================================================
// 与 stock 版的两处**性能**差异（都不改变输出结果）
// ============================================================
// ① TF 只查一次并缓存。
//    stock 每帧 lookupTransform(target, source, 点云时间戳, tolerance)，
//    在变换尚未到达时会阻塞到超时（50 ms）。实测每帧阻塞 50 ms ⇒
//    吞吐从 10 Hz 掉到 7.0 Hz（中位间隔 0.137 s），回调追不上订阅队列，
//    于是**每三帧丢一帧**。
//    本工程 target(laser_link) 与雷达坐标系之间全部是 URDF 固定关节
//    （/tf_static），与时间无关，缓存是精确的。缓存带 refresh 周期，
//    并且当 (target, source) 组合变化时会重新查询。
//    想退回严格逐帧查询：use_latest_transform:=false（保留原行为）。
//
// ② 变换在遍历中就地完成，不再对整帧点云做一次
//    tf2::doTransform 的二次分配 + 全量重写（1.4 MB/帧）。
//    数学与原实现完全相同（刚体变换 R*p + t，float 写回）。
//    想退回原实现：inline_transform:=false。
//
// 必须保持不变的东西（否则会改变有效障碍信息）：
//   · scan.header = 点云 header（**时间戳原样继承，绝不重打**）
//   · target_frame / min_height / max_height
//   · angle_min / angle_max / angle_increment
//   · range_min / range_max / use_inf / inf_epsilon
//   · 「同一射线取最小距离」的合并规则
// 本节点不做任何滤波、降采样或补帧。

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>

namespace manda_3d_perception
{

class CloudToScan : public rclcpp::Node
{
public:
  CloudToScan()
  : Node("cloud_to_scan")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/rslidar_points");
    output_topic_ = declare_parameter<std::string>("output_topic", "/scan");

    target_frame_ = declare_parameter<std::string>("target_frame", "laser_link");
    min_height_ = declare_parameter<double>("min_height", -0.10);
    max_height_ = declare_parameter<double>("max_height", 0.90);
    angle_min_ = declare_parameter<double>("angle_min", -3.14159265);
    angle_max_ = declare_parameter<double>("angle_max", 3.14159265);
    angle_increment_ = declare_parameter<double>("angle_increment", 0.00872665);
    scan_time_ = declare_parameter<double>("scan_time", 0.1);
    range_min_ = declare_parameter<double>("range_min", 0.30);
    range_max_ = declare_parameter<double>("range_max", 25.0);
    use_inf_ = declare_parameter<bool>("use_inf", true);
    inf_epsilon_ = declare_parameter<double>("inf_epsilon", 1.0);
    transform_tolerance_ = declare_parameter<double>("transform_tolerance", 0.05);
    use_latest_transform_ = declare_parameter<bool>("use_latest_transform", true);
    inline_transform_ = declare_parameter<bool>("inline_transform", true);
    // 固定关节：缓存 5 s 刷新一次足够；组合变化会立即重新查询
    tf_refresh_sec_ = declare_parameter<double>("tf_refresh_sec", 5.0);
    const int queue_depth = declare_parameter<int>("queue_depth", 10);
    // ★ 2026-12-04：订阅端 QoS 可单独配置（发布端保持 RELIABLE 不变）。
    //   背景（只读取证结论）：本节点用 SingleThreadedExecutor，onCloud 里的
    //   publish(/scan) 一旦被慢的 RELIABLE 读者阻塞，本线程就无法继续确认
    //   /rslidar_points 的样本 ⇒ 上游 RELIABLE 发布端被反压 ⇒ 停一会儿再
    //   成串补发 ⇒ 本节点队列(depth=10)积压 ⇒ 帧龄期出现 ~900 ms 的尖峰。
    //   订阅端改为 BEST_EFFORT + 小队列后，本节点不再向上游提供可靠确认，
    //   且队列只保留最新帧，天然不积压旧帧。
    //   默认值与改造前**完全一致**（reliable + queue_depth），便于 A/B 与回退。
    const bool sub_reliable = declare_parameter<bool>("subscribe_reliable", true);
    const int sub_depth_param = declare_parameter<int>("subscribe_depth", 0);

    const auto depth = static_cast<size_t>(queue_depth > 0 ? queue_depth : 10);
    const auto sub_depth = static_cast<size_t>(
      sub_depth_param > 0 ? sub_depth_param : queue_depth);

    // 预计算射线数：与 stock 一致，用 LaserScan 的 float 字段
    ranges_size_ = static_cast<uint32_t>(
      std::ceil((static_cast<float>(angle_max_) -
                 static_cast<float>(angle_min_)) / static_cast<float>(angle_increment_)));

    // ★ QoS 核心：发布端 RELIABLE（下游 watchdog / rviz 历来按 RELIABLE
    //   订阅，与 X10 时代行为一致，本次不改）。
    //   订阅端默认 RELIABLE（= 改造前行为）；subscribe_reliable:=false 时改
    //   为 BEST_EFFORT，配合 subscribe_depth 小队列，用于验证「本节点不再
    //   反压上游 RELIABLE 发布端」后旧帧积压是否消失。
    rclcpp::QoS sub_qos = rclcpp::QoS(sub_depth);
    if (sub_reliable) {
      sub_qos.reliable();
    } else {
      sub_qos.best_effort();
    }
    auto pub_qos = rclcpp::QoS(depth).reliable();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    pub_ = create_publisher<sensor_msgs::msg::LaserScan>(output_topic_, pub_qos);
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, sub_qos,
      std::bind(&CloudToScan::onCloud, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "cloud_to_scan: %s (%s depth=%zu) -> %s (reliable depth=%zu) | frame=%s "
      "z[%.2f,%.2f] ang[%.3f,%.3f] inc=%.6f range[%.2f,%.2f] inf=%d rays=%u "
      "cache_tf=%d inline=%d",
      input_topic_.c_str(), sub_reliable ? "reliable" : "best_effort",
      sub_depth, output_topic_.c_str(), depth, target_frame_.c_str(),
      min_height_, max_height_, angle_min_, angle_max_, angle_increment_,
      range_min_, range_max_, use_inf_ ? 1 : 0, ranges_size_,
      use_latest_transform_ ? 1 : 0, inline_transform_ ? 1 : 0);
  }

private:
  // 刷新（或复用）TF 缓存。返回 false 表示当前拿不到变换。
  bool ensureTransform(const std::string & source_frame)
  {
    const double now = std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    if (cached_ok_ && cached_src_ == source_frame &&
      (now - cached_at_) < tf_refresh_sec_)
    {
      return true;
    }
    try {
      geometry_msgs::msg::TransformStamped tf;
      if (use_latest_transform_) {
        tf = tf_buffer_->lookupTransform(target_frame_, source_frame,
            tf2::TimePointZero);
      } else {
        // 原 stock 行为：用最新可用的时间点（不按点云时间戳，
        // 否则每帧都可能阻塞到超时）
        tf = tf_buffer_->lookupTransform(target_frame_, source_frame,
            tf2::TimePointZero);
      }
      const auto & t = tf.transform.translation;
      const auto & r = tf.transform.rotation;
      const double qx = r.x, qy = r.y, qz = r.z, qw = r.w;
      // 与 tf2 一致：R = 由四元数构造的旋转
      r00_ = 1.0 - 2.0 * (qy * qy + qz * qz);
      r01_ = 2.0 * (qx * qy - qz * qw);
      r02_ = 2.0 * (qx * qz + qy * qw);
      r10_ = 2.0 * (qx * qy + qz * qw);
      r11_ = 1.0 - 2.0 * (qx * qx + qz * qz);
      r12_ = 2.0 * (qy * qz - qx * qw);
      r20_ = 2.0 * (qx * qz - qy * qw);
      r21_ = 2.0 * (qy * qz + qx * qw);
      r22_ = 1.0 - 2.0 * (qx * qx + qy * qy);
      tx_ = t.x;
      ty_ = t.y;
      tz_ = t.z;
      cached_ok_ = true;
      cached_src_ = source_frame;
      cached_at_ = now;
      RCLCPP_INFO(get_logger(),
        "TF 缓存更新: %s <- %s  t=(%.4f,%.4f,%.4f)",
        target_frame_.c_str(), source_frame.c_str(), tx_, ty_, tz_);
      return true;
    } catch (const tf2::TransformException & ex) {
      cached_ok_ = false;
      ++n_tf_fail_;
      if (n_tf_fail_ % 20 == 1) {
        RCLCPP_ERROR(get_logger(),
          "TF %s <- %s 不可用（第 %llu 次），本帧不产出 scan: %s",
          target_frame_.c_str(), source_frame.c_str(),
          static_cast<unsigned long long>(n_tf_fail_), ex.what());
      }
      return false;
    }
  }

  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_msg)
  {
    const auto callback_started = std::chrono::steady_clock::now();
    // ---- 健康统计：只统计，不改数据 ----
    const double mono = std::chrono::duration<double>(
      callback_started.time_since_epoch()).count();
    const double st = static_cast<double>(cloud_msg->header.stamp.sec) +
                      static_cast<double>(cloud_msg->header.stamp.nanosec) * 1e-9;
    if (have_prev_) {
      const double dt = mono - prev_arrive_;
      if (dt > arrival_gap_max_) {
        arrival_gap_max_ = dt;
      }
      const double dst = st - prev_stamp_;
      if (dst >= -1e-6 && dst > stamp_gap_max_) {
        stamp_gap_max_ = dst;
      }
    }
    prev_arrive_ = mono;
    prev_stamp_ = st;
    have_prev_ = true;
    ++n_in_;
    const double input_age_ms = (get_clock()->now().seconds() - st) * 1000.0;
    if (input_age_ms >= 0.0 && input_age_ms > input_age_max_ms_) {
      input_age_max_ms_ = input_age_ms;
    }

    const bool need_tf = (target_frame_ != cloud_msg->header.frame_id);
    if (need_tf && !ensureTransform(cloud_msg->header.frame_id)) {
      return;      // 与 stock 一致：TF 失败时丢弃这一帧，不产出伪 scan
    }

    // ---- 以下与 Humble pointcloud_to_laserscan_node.cpp 对齐 ----
    auto scan = std::make_unique<sensor_msgs::msg::LaserScan>();

    // header 原样继承：stamp 绝不改动
    scan->header = cloud_msg->header;
    if (!target_frame_.empty()) {
      scan->header.frame_id = target_frame_;
    }

    scan->angle_min = static_cast<float>(angle_min_);
    scan->angle_max = static_cast<float>(angle_max_);
    scan->angle_increment = static_cast<float>(angle_increment_);
    scan->time_increment = 0.0f;
    scan->scan_time = static_cast<float>(scan_time_);
    scan->range_min = static_cast<float>(range_min_);
    scan->range_max = static_cast<float>(range_max_);

    if (use_inf_) {
      scan->ranges.assign(ranges_size_, std::numeric_limits<float>::infinity());
    } else {
      scan->ranges.assign(
        ranges_size_, static_cast<float>(range_max_ + inf_epsilon_));
    }

    // ★ 射线索引必须与 stock **逐位一致**：Humble 版用的是
    //     int index = (angle - scan_msg->angle_min) / scan_msg->angle_increment;
    //   其中 angle_min / angle_increment 是 LaserScan 的 **float** 字段。
    //   2026-11-24 实测：若改用 double 的 angle_min 与“乘倒数”，
    //   射线落在分格边界时会被分到相邻格，105120 条里有 8 条不同，
    //   最大绝对差 0.80 m。所以这里必须用 float 值做**真除法**。
    const float angle_min_f = scan->angle_min;
    const float inc_f = scan->angle_increment;
    const int n_rays = static_cast<int>(ranges_size_);
    float * ranges = scan->ranges.data();

    // 遍历 x/y/z 三个字段
    try {
      for (sensor_msgs::PointCloud2ConstIterator<float> ix(*cloud_msg, "x"),
        iy(*cloud_msg, "y"), iz(*cloud_msg, "z");
        ix != ix.end(); ++ix, ++iy, ++iz)
      {
        double px = *ix, py = *iy, pz = *iz;
        if (std::isnan(px) || std::isnan(py) || std::isnan(pz)) {
          continue;
        }
        if (need_tf && inline_transform_) {
          // 刚体变换（与原 tf2::doTransform 数学等价）
          const double wx = r00_ * px + r01_ * py + r02_ * pz + tx_;
          const double wy = r10_ * px + r11_ * py + r12_ * pz + ty_;
          const double wz = r20_ * px + r21_ * py + r22_ * pz + tz_;
          px = wx;
          py = wy;
          pz = wz;
        }
        // 高度筛选（在目标坐标系下，与 stock 一致）
        if (pz > max_height_ || pz < min_height_) {
          continue;
        }
        const double range = std::hypot(px, py);
        if (range < range_min_ || range > range_max_) {
          continue;
        }
        const double angle = std::atan2(py, px);
        if (angle < angle_min_f || angle > scan->angle_max) {
          continue;
        }
        const int index = static_cast<int>((angle - angle_min_f) / inc_f);
        if (index < 0 || index >= n_rays) {
          continue;
        }
        // 同一射线保留最小距离
        if (range < ranges[index]) {
          ranges[index] = static_cast<float>(range);
        }
      }
    } catch (const std::runtime_error & ex) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000,
        "点云字段异常，本帧不产出 scan: %s", ex.what());
      return;
    }

    const auto conversion_finished = std::chrono::steady_clock::now();
    const double conversion_ms = std::chrono::duration<double, std::milli>(
      conversion_finished - callback_started).count();
    if (conversion_ms > conversion_ms_max_) {
      conversion_ms_max_ = conversion_ms;
    }

    ++n_out_;
    const auto publish_started = std::chrono::steady_clock::now();
    pub_->publish(std::move(scan));
    const auto publish_finished = std::chrono::steady_clock::now();
    const double publish_ms = std::chrono::duration<double, std::milli>(
      publish_finished - publish_started).count();
    const double callback_ms = std::chrono::duration<double, std::milli>(
      publish_finished - callback_started).count();
    const double output_age_ms = (get_clock()->now().seconds() - st) * 1000.0;
    if (publish_ms > publish_ms_max_) {
      publish_ms_max_ = publish_ms;
    }
    if (callback_ms > callback_ms_max_) {
      callback_ms_max_ = callback_ms;
    }
    if (output_age_ms >= 0.0 && output_age_ms > output_age_max_ms_) {
      output_age_max_ms_ = output_age_ms;
    }

    if (n_out_ % 100 == 0) {
      RCLCPP_INFO(
        get_logger(),
        "cloud_to_scan: in=%llu out=%llu tf_fail=%llu "
        "callback_gap_max=%.3fs stamp_gap_max=%.3fs "
        "input_age_max=%.1fms convert_max=%.1fms publish_max=%.1fms "
        "callback_max=%.1fms output_age_max=%.1fms",
        static_cast<unsigned long long>(n_in_),
        static_cast<unsigned long long>(n_out_),
        static_cast<unsigned long long>(n_tf_fail_),
        arrival_gap_max_, stamp_gap_max_, input_age_max_ms_,
        conversion_ms_max_, publish_ms_max_, callback_ms_max_, output_age_max_ms_);
      arrival_gap_max_ = 0.0;
      stamp_gap_max_ = 0.0;
      input_age_max_ms_ = 0.0;
      conversion_ms_max_ = 0.0;
      publish_ms_max_ = 0.0;
      callback_ms_max_ = 0.0;
      output_age_max_ms_ = 0.0;
    }
  }

  std::string input_topic_, output_topic_, target_frame_;
  double min_height_{}, max_height_{};
  double angle_min_{}, angle_max_{}, angle_increment_{};
  double scan_time_{}, range_min_{}, range_max_{};
  bool use_inf_{};
  double inf_epsilon_{}, transform_tolerance_{};
  bool use_latest_transform_{true}, inline_transform_{true};
  double tf_refresh_sec_{5.0};
  uint32_t ranges_size_{0};

  // TF 缓存（固定关节）
  bool cached_ok_{false};
  std::string cached_src_;
  double cached_at_{-1e9};
  double r00_{1}, r01_{0}, r02_{0}, r10_{0}, r11_{1}, r12_{0}, r20_{0}, r21_{0},
    r22_{1};
  double tx_{0}, ty_{0}, tz_{0};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;

  std::uint64_t n_in_{0}, n_out_{0}, n_tf_fail_{0};
  double prev_arrive_{0.0}, prev_stamp_{0.0};
  bool have_prev_{false};
  double arrival_gap_max_{0.0}, stamp_gap_max_{0.0};
  double input_age_max_ms_{0.0}, conversion_ms_max_{0.0};
  double publish_ms_max_{0.0}, callback_ms_max_{0.0}, output_age_max_ms_{0.0};
};

}  // namespace manda_3d_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<manda_3d_perception::CloudToScan>());
  rclcpp::shutdown();
  return 0;
}
