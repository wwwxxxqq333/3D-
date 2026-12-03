// Copyright 2026 manda project. MIT.
//
// nav_cloud_self_filter_node
//   input : /rslidar_points      (原始 3D 点云，本节点只读，不做任何修改)
//   output: /rslidar_points_nav  (剔除【车体实体内部】回波后的导航专用点云)
//
// 为什么需要它（2026-11-24 实车实测，不是推测）：
//   把一帧 /rslidar_points 按各自时间戳变换到 base_footprint 后统计：
//     · 车体包络内（|前后|<=0.365、|左右|<=0.25）仍有点，其中
//       z ∈ [0.40, 0.50] 共 34 点，集中在距车心 1~6 cm 处
//     · local_costmap 的体素网格里对应出现 3 个体素 z=0.425，
//       车体系坐标 (0.01,-0.02)/(0.05,0.01)/(0.04,-0.06)
//   这些点在车体自身体积内 ⇒ 只能是雷达安装件/线缆/车体顶面的自回波。
//   STVL 的 min_z/max_z 是【视锥距离】不是高度带，挡不住它们
//   （实测 min_z=0.20、点距传感器 0.24 m 时仍被标记）。
//
// 设计边界（刻意保守，避免掩盖真实障碍）：
//   · 只删除【车体包络内】的点：|x|<=half_length, |y|<=half_width,
//     z_min<=z<=z_max （base_footprint 系）。数值来自 URDF body 碰撞盒
//     0.73x0.50 与实测自回波高度。
//   · 车体外的一个点都不删 —— 0.365 m 之外的墙面、低矮障碍全部保留。
//   · 不修改 frame_id / 时间戳 / 字段定义，只重建 points 列表（height=1）。
//   · TF 不可用、字段缺失、点云异常时【原样透传原始点云】并告警：
//     宁可保留自回波，也绝不凭空输出"空点云"被下游当作空闲区域。
//
// 该链条（base_footprint -> base_link -> laser_link -> rslidar）全部是
// URDF 固定关节 ⇒ /tf_static。因此查不到对应时刻时退到最新一次是等价的，
// 不会引入位姿不一致；这一点与"必须用扫描时刻位姿"的定位评估不同。

#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace manda_3d_perception
{

class NavCloudSelfFilter : public rclcpp::Node
{
public:
  NavCloudSelfFilter()
  : Node("nav_cloud_self_filter")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/rslidar_points");
    output_topic_ = declare_parameter<std::string>(
      "output_topic", "/rslidar_points_nav");
    vehicle_frame_ = declare_parameter<std::string>(
      "vehicle_frame", "base_footprint");
    half_length_ = declare_parameter<double>("half_length", 0.365);
    half_width_ = declare_parameter<double>("half_width", 0.25);
    z_min_ = declare_parameter<double>("z_min", -0.10);
    z_max_ = declare_parameter<double>("z_max", 0.50);
    const int queue_depth = declare_parameter<int>("queue_depth", 10);
    // ★ 2026-11-24 四轮：两个 QoS 方向都改成可配，默认值与实测一致。
    //
    // 订阅：原始 /rslidar_points 由 rslidar_sdk 以 **RELIABLE** 发布。
    //   本机实测：RELIABLE 写入 -> BEST_EFFORT 读取 会丢约 1/4~1/2 的帧
    //   （9.53 Hz vs 4.60~7.03 Hz）。所以订阅默认也必须是 RELIABLE。
    //
    // 发布：Nav2 Humble 的 STVL 以 **BEST_EFFORT** 订阅
    //   （`ros2 topic info /rslidar_points_nav --verbose` 实测 local_costmap /
    //    global_costmap 都是 BEST_EFFORT）。若本节点以 RELIABLE 发布，
    //   就是同一个有损组合，STVL 同样会丢帧。
    //   ⇒ 默认改为 BEST_EFFORT 发布：BE 写 -> BE 读实测零丢失。
    //   若将来某个下游确实需要 RELIABLE，把 publish_reliable 设 true 即可。
    const bool sub_reliable = declare_parameter<bool>("subscribe_reliable", true);
    const bool pub_reliable = declare_parameter<bool>("publish_reliable", false);
    const auto depth = static_cast<size_t>(queue_depth > 0 ? queue_depth : 10);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    auto sub_qos = sub_reliable ? rclcpp::QoS(depth).reliable()
                                : rclcpp::QoS(rclcpp::SensorDataQoS().keep_last(depth));
    auto pub_qos = pub_reliable ? rclcpp::QoS(depth).reliable()
                                : rclcpp::QoS(depth).best_effort();
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic_, pub_qos);
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, sub_qos,
      std::bind(&NavCloudSelfFilter::onCloud, this, std::placeholders::_1));
    RCLCPP_INFO(
      get_logger(),
      "nav_cloud_self_filter: %s (%s) -> %s (%s) | 包络 %s: |x|<=%.3f |y|<=%.3f "
      "z[%.2f,%.2f]",
      input_topic_.c_str(), sub_reliable ? "reliable" : "best_effort",
      output_topic_.c_str(), pub_reliable ? "reliable" : "best_effort",
      vehicle_frame_.c_str(),
      half_length_, half_width_, z_min_, z_max_);
  }

private:
  struct FieldOffset
  {
    int offset{-1};
    uint8_t datatype{0};
  };

  static bool findField(
    const sensor_msgs::msg::PointCloud2 & msg, const std::string & name,
    FieldOffset & out)
  {
    for (const auto & f : msg.fields) {
      if (f.name == name) {
        out.offset = static_cast<int>(f.offset);
        out.datatype = f.datatype;
        return true;
      }
    }
    return false;
  }

  static double readCoord(
    const uint8_t * base, const FieldOffset & f)
  {
    if (f.datatype == sensor_msgs::msg::PointField::FLOAT32) {
      float v = 0.0F;
      std::memcpy(&v, base + f.offset, sizeof(float));
      return static_cast<double>(v);
    }
    if (f.datatype == sensor_msgs::msg::PointField::FLOAT64) {
      double v = 0.0;
      std::memcpy(&v, base + f.offset, sizeof(double));
      return v;
    }
    return std::nan("");
  }

  bool lookupVehicleToCloud(
    const std_msgs::msg::Header & header,
    geometry_msgs::msg::TransformStamped & tf_out)
  {
    // ★ base_footprint -> base_link -> laser_link -> rslidar 全部是 URDF
    //   固定关节，由 /tf_static 发布 ⇒ 与时间无关，取最新一次就是精确值。
    //   不要在这里按点云时戳做带超时的查询：实测每帧阻塞 50 ms，
    //   吞吐从 10 Hz 掉到 8.6 Hz（丢 14% 帧）。
    auto fail = [&](const std::string & why) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "取不到 %s -> %s（%s）；本帧原样透传（不产生空闲数据）",
        vehicle_frame_.c_str(), header.frame_id.c_str(), why.c_str());
      return false;
    };
    try {
      tf_out = tf_buffer_->lookupTransform(
        vehicle_frame_, header.frame_id, tf2::TimePointZero);
      return true;
    } catch (const std::exception & e) {
      return fail(e.what());
    }
  }

  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    FieldOffset fx, fy, fz;
    if (!findField(*msg, "x", fx) || !findField(*msg, "y", fy) ||
      !findField(*msg, "z", fz) || msg->point_step == 0 ||
      msg->data.size() < static_cast<size_t>(msg->width) * msg->point_step)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "点云字段/尺寸异常（缺少 x/y/z 或 point_step=0）；本帧原样透传");
      pub_->publish(*msg);
      return;
    }

    geometry_msgs::msg::TransformStamped tf;
    if (!lookupVehicleToCloud(msg->header, tf)) {
      pub_->publish(*msg);
      return;
    }

    // T: cloud -> vehicle（lookupTransform(vehicle, cloud) 的方向）
    const auto & t = tf.transform.translation;
    const auto & r = tf.transform.rotation;
    const double qx = r.x, qy = r.y, qz = r.z, qw = r.w;
    const double r00 = 1.0 - 2.0 * (qy * qy + qz * qz);
    const double r01 = 2.0 * (qx * qy - qz * qw);
    const double r02 = 2.0 * (qx * qz + qy * qw);
    const double r10 = 2.0 * (qx * qy + qz * qw);
    const double r11 = 1.0 - 2.0 * (qx * qx + qz * qz);
    const double r12 = 2.0 * (qy * qz - qx * qw);
    const double r20 = 2.0 * (qx * qz - qy * qw);
    const double r21 = 2.0 * (qy * qz + qx * qw);
    const double r22 = 1.0 - 2.0 * (qx * qx + qy * qy);

    const size_t total = static_cast<size_t>(msg->width) * msg->height;
    const size_t step = msg->point_step;

    std::vector<size_t> keep;
    keep.reserve(total);
    size_t dropped = 0;
    for (size_t i = 0; i < total; ++i) {
      const uint8_t * p = msg->data.data() + i * step;
      const double px = readCoord(p, fx);
      const double py = readCoord(p, fy);
      const double pz = readCoord(p, fz);
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
        keep.push_back(i);          // NaN 点原样保留，交给下游处理
        continue;
      }
      const double vx = r00 * px + r01 * py + r02 * pz + t.x;
      const double vy = r10 * px + r11 * py + r12 * pz + t.y;
      const double vz = r20 * px + r21 * py + r22 * pz + t.z;
      const bool inside = std::fabs(vx) <= half_length_ &&
        std::fabs(vy) <= half_width_ && vz >= z_min_ && vz <= z_max_;
      if (inside) {
        ++dropped;
      } else {
        keep.push_back(i);
      }
    }

    sensor_msgs::msg::PointCloud2 out;
    out.header = msg->header;         // frame_id / stamp 原样保留
    out.fields = msg->fields;         // 字段定义原样保留
    out.is_bigendian = msg->is_bigendian;
    out.point_step = msg->point_step;
    out.height = 1;
    out.width = static_cast<uint32_t>(keep.size());
    out.row_step = static_cast<uint32_t>(keep.size() * step);
    out.is_dense = msg->is_dense;
    out.data.resize(keep.size() * step);
    for (size_t j = 0; j < keep.size(); ++j) {
      std::memcpy(
        out.data.data() + j * step,
        msg->data.data() + keep[j] * step, step);
    }

    pub_->publish(out);

    ++frames_;
    total_dropped_ += dropped;
    if (frames_ % 100 == 0) {
      RCLCPP_INFO(
        get_logger(),
        "帧=%llu 本帧 %zu->%zu（剔除 %zu 自车点）累计剔除 %zu",
        static_cast<unsigned long long>(frames_), total, keep.size(),
        dropped, total_dropped_);
    }
  }

  std::string input_topic_, output_topic_, vehicle_frame_;
  double half_length_{0.365}, half_width_{0.25};
  double z_min_{-0.10}, z_max_{0.50};
  size_t frames_{0}, total_dropped_{0};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

}  // namespace manda_3d_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<manda_3d_perception::NavCloudSelfFilter>());
  rclcpp::shutdown();
  return 0;
}
