// Copyright 2026 manda project. MIT.
//
// perception_health_node
//   只读的 C++ 健康汇总节点，发布 diagnostic_msgs/DiagnosticArray。
//
// ============================================================
// 为什么需要它（2026-11-24）
// ============================================================
// Python 版 watchdog 有两个需求冲突：
//   ① 禁止 Python 高频反序列化 1.4 MB 的 PointCloud2
//      （实测纯 Python 订阅只能 5.07 Hz、最大到达间隔 1.100 s，
//        会把自己拖出的空档当成"点云断流"去锁存 —— 自伤）
//   ② 也不能只用 /scan 代判三维障碍点云的存活
//      （/scan 只反映投影链路，"送到代价图的点云"是另一条链路，
//        自车滤除节点挂掉时 /scan 仍然正常）
//
// 本节点用 C++ 直接读真实数据（反序列化就是一次 memcpy，代价可忽略），
// 把「每个环节的最后一条真实数据的 header.stamp + 龄期 + 帧数」汇总成
// 几百字节的 DiagnosticArray，让 Python 侧只看小消息。
//
// ★ 绝不重新打时间戳、绝不发心跳：
//   报告的 stamp 一律来自消息自带的 header.stamp（传感器时间）。
//   没有数据就是没有数据，龄期会一直涨，不会因为定时器在跑就"看起来健康"。
//
// ★ 时间基准（这里曾经写错过，务必别改回去）：
//   · 「龄期 age」用 **单调时钟** 从「本进程最后一次收到该链路数据」算起，
//     绝不混用系统的 header.stamp 与开机秒数（否则 age ≈ -1.79e9 s，
//     任何阈值比较都为假，节点永远报 OK —— 那正是"假健康"）。
//   · 「到达间隔 arrive_gap」同样用单调时钟做差。
//   · header.stamp 只作为「原始传感器时间戳」原样上报，供人核对。
//
// 检查项（对应任务书第三节）：
//   · 原始点云 /rslidar_points       —— 原始数据时间戳、龄期、帧数
//   · 二维扫描 /scan                 —— 输出链路时间戳、龄期、帧数
//   · 三维障碍 /rslidar_points_nav   —— 实际送进 STVL 的那条链路
//   · TF odom_combined->base_footprint / map->odom_combined
//   · 底盘反馈 /odom_wheel
//   · 代价图 / 运动执行权 —— 用图自省（订阅者是否存在）判断，
//     不猜测、不塞假数据。

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <set>

#include "manda_3d_perception/perception_health_utils.hpp"

namespace manda_3d_perception
{

namespace diag = diagnostic_msgs::msg;

namespace
{
double stampOf(const std_msgs::msg::Header & h)
{
  return static_cast<double>(h.stamp.sec) +
         static_cast<double>(h.stamp.nanosec) * 1e-9;
}

diag::KeyValue kv(const std::string & k, const std::string & v)
{
  diag::KeyValue out;
  out.key = k;
  out.value = v;
  return out;
}

std::string fmt(const char * f, double v)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), f, v);
  return std::string(buf);
}

double steadyNow()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

// 单条链路
struct Chain
{
  std::string topic;
  double last_stamp{0.0};       // 消息自带 header.stamp（只上报，不参与龄期）
  double last_arrive{0.0};      // 单调时钟
  std::uint64_t frames{0};
  double arrive_gap_max{0.0};
  double stamp_gap_max{0.0};
  bool have{false};

  void note(double stamp)
  {
    const double mono = steadyNow();
    if (have) {
      const double d = mono - last_arrive;
      if (d > arrive_gap_max) {
        arrive_gap_max = d;
      }
      const double ds = stamp - last_stamp;
      if (ds >= -1e-6 && ds > stamp_gap_max) {
        stamp_gap_max = ds;
      }
    }
    last_stamp = stamp;
    last_arrive = mono;
    have = true;
    ++frames;
  }

  // 龄期：纯单调时钟，不跨时间域
  double age() const {return have ? (steadyNow() - last_arrive) : -1.0;}
};

class PerceptionHealth : public rclcpp::Node
{
public:
  PerceptionHealth()
  : Node("perception_health")
  {
    cloud_topic_ = declare_parameter<std::string>("cloud_topic", "/rslidar_points");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    nav_cloud_topic_ = declare_parameter<std::string>(
      "nav_cloud_topic", "/rslidar_points_nav");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom_wheel");
    publisher_topic_ = declare_parameter<std::string>(
      "publisher_topic", "/perception_health");
    publish_period_ = declare_parameter<double>("publish_period", 0.5);
    stale_age_ = declare_parameter<double>("stale_age", 1.0);
    warn_age_ = declare_parameter<double>("warn_age", 0.35);

    cloud_.topic = cloud_topic_;
    scan_.topic = scan_topic_;
    nav_cloud_.topic = nav_cloud_topic_;
    odom_.topic = odom_topic_;

    // 原始点云：发布方是 RELIABLE，必须用 RELIABLE 才拿满帧率
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, rclcpp::QoS(10).reliable(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
        cloud_.note(stampOf(m->header));
      });

    // /scan：本工程由 cloud_to_scan 以 RELIABLE 发布
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::QoS(20).reliable(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
        scan_.note(stampOf(m->header));
      });

    // 三维障碍点云：兼容 RELIABLE / BEST_EFFORT 两种发布方
    nav_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      nav_cloud_topic_, rclcpp::SensorDataQoS().keep_last(10),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
        nav_cloud_.note(stampOf(m->header));
      });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS().keep_last(50),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        odom_.note(stampOf(m->header));
      });

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    pub_ = create_publisher<diag::DiagnosticArray>(
      publisher_topic_, rclcpp::QoS(10).reliable());

    timer_ = create_wall_timer(
      std::chrono::duration<double>(publish_period_),
      std::bind(&PerceptionHealth::tick, this));

    RCLCPP_INFO(
      get_logger(),
      "perception_health -> %s | cloud=%s scan=%s nav_cloud=%s odom=%s | "
      "周期=%.2fs warn=%.2fs stale=%.2fs",
      publisher_topic_.c_str(), cloud_topic_.c_str(), scan_topic_.c_str(),
      nav_cloud_topic_.c_str(), odom_topic_.c_str(), publish_period_,
      warn_age_, stale_age_);
  }

private:
  diag::DiagnosticStatus makeStatus(
    const std::string & name, Chain & c, bool require_fresh)
  {
    diag::DiagnosticStatus s;
    s.name = name;
    s.hardware_id = c.topic;

    const double age = c.age();
    if (!c.have) {
      s.level = require_fresh ? diag::DiagnosticStatus::ERROR
                              : diag::DiagnosticStatus::STALE;
      s.message = require_fresh ? "从未收到" : "未启用/无数据";
    } else if (age > stale_age_) {
      s.level = diag::DiagnosticStatus::ERROR;
      s.message = "断流 " + fmt("%.0f", age * 1000.0) + " ms";
    } else if (age > warn_age_) {
      s.level = diag::DiagnosticStatus::WARN;
      s.message = "偏慢 " + fmt("%.0f", age * 1000.0) + " ms";
    } else {
      s.level = diag::DiagnosticStatus::OK;
      s.message = "ok";
    }

    s.values.push_back(kv("topic", c.topic));
    // ★ 真实传感器时间戳（原始 header.stamp，不是重打的心跳时间）
    s.values.push_back(
      kv("last_source_stamp", c.have ? fmt("%.6f", c.last_stamp) : "none"));
    s.values.push_back(kv("age_s", c.have ? fmt("%.3f", age) : "none"));
    s.values.push_back(kv("frames", std::to_string(c.frames)));
    s.values.push_back(kv("arrive_gap_max_s", fmt("%.3f", c.arrive_gap_max)));
    s.values.push_back(kv("stamp_gap_max_s", fmt("%.3f", c.stamp_gap_max)));
    return s;
  }

  diag::DiagnosticStatus makeTfStatus(
    const std::string & name, const std::string & parent,
    const std::string & child)
  {
    diag::DiagnosticStatus s;
    s.name = name;
    s.hardware_id = parent + "->" + child;

    bool ok = false;
    std::string why = "ok";
    double age = -1.0;
    double src_stamp = 0.0;
    try {
      // ★ 用 TimePointZero 取"最新可用"，而不是"按当前时刻"查。
      //   按当前时刻查会在 map->odom 尚未覆盖 now 时报
      //   "extrapolation into the future" —— 那是查询方式的问题，
      //   不代表定位坏了（AMCL 的 map->odom 时间戳是扫描时刻）。
      const auto tf = tf_buffer_->lookupTransform(
        parent, child, tf2::TimePointZero);
      src_stamp = stampOf(tf.header);
      // 两条都是系统时间域，可直接相减得到「TF 最后一条数据有多旧」
      const double ros_now = get_clock()->now().seconds();
      age = ros_now - src_stamp;
      ok = age <= stale_age_;
      if (!ok) {
        why = "TF 时间戳过旧 " + fmt("%.0f", age * 1000.0) + " ms";
      }
    } catch (const tf2::TransformException & ex) {
      why = std::string("TF 不可用: ") + ex.what();
    }

    if (ok) {
      s.level = age > warn_age_ ? diag::DiagnosticStatus::WARN
                                : diag::DiagnosticStatus::OK;
      s.message = "ok";
    } else {
      s.level = diag::DiagnosticStatus::ERROR;
      s.message = why;
    }
    s.values.push_back(kv("parent", parent));
    s.values.push_back(kv("child", child));
    s.values.push_back(kv("available", ok ? "true" : "false"));
    s.values.push_back(
      kv("last_source_stamp", src_stamp > 0.0 ? fmt("%.6f", src_stamp)
                                              : "none"));
    s.values.push_back(kv("age_s", age >= 0.0 ? fmt("%.3f", age) : "none"));
    return s;
  }

  void tick()
  {
    diag::DiagnosticArray arr;
    arr.header.stamp = get_clock()->now();
    arr.header.frame_id = "map";

    arr.status.push_back(makeStatus("点云 原始 /rslidar_points", cloud_, true));
    arr.status.push_back(makeStatus("扫描 /scan", scan_, true));
    arr.status.push_back(
      makeStatus("三维障碍 /rslidar_points_nav", nav_cloud_, false));
    arr.status.push_back(makeStatus("底盘反馈 /odom_wheel", odom_, true));

    arr.status.push_back(
      makeTfStatus("TF 里程计", "odom_combined", "base_footprint"));
    arr.status.push_back(makeTfStatus("TF 定位", "map", "odom_combined"));

    // ---- 代价图 / 运动执行权：用图自省，不塞假数据 ----
    {
      diag::DiagnosticStatus s;
      s.name = "代价图订阅 三维障碍";
      s.hardware_id = nav_cloud_topic_;
      bool local_costmap = false;
      bool global_costmap = false;
      bool cloud_filter = false;
      std::set<std::string> costmap_subscribers;
      for (const auto & endpoint : get_subscriptions_info_by_topic(nav_cloud_topic_)) {
        const auto fqn = fullyQualifiedNodeName(
          endpoint.node_namespace(), endpoint.node_name());
        if (isCostmapEndpoint(fqn)) {
          costmap_subscribers.insert(fqn);
          local_costmap = local_costmap || fqn == "/local_costmap/local_costmap";
          global_costmap = global_costmap || fqn == "/global_costmap/global_costmap";
        }
      }
      for (const auto & endpoint : get_subscriptions_info_by_topic(cloud_topic_)) {
        const auto fqn = fullyQualifiedNodeName(
          endpoint.node_namespace(), endpoint.node_name());
        cloud_filter = cloud_filter || isNavCloudFilterEndpoint(fqn);
      }

      s.level = diag::DiagnosticStatus::OK;
      s.message = "局部/全局 costmap 和自车滤除节点均已订阅";
      if (!cloud_filter) {
        s.level = diag::DiagnosticStatus::ERROR;
        s.message = "原始点云未被 nav_cloud_self_filter 订阅";
      } else if (costmap_subscribers.empty()) {
        s.level = diag::DiagnosticStatus::ERROR;
        s.message = "没有实际 costmap 节点订阅三维障碍点云";
      } else if (!local_costmap || !global_costmap) {
        s.level = diag::DiagnosticStatus::WARN;
        s.message = "部分 STVL costmap 未订阅三维障碍点云";
      }
      s.values.push_back(kv("costmap_subscribers",
          std::to_string(costmap_subscribers.size())));
      std::string costmap_names = "none";
      if (!costmap_subscribers.empty()) {
        costmap_names.clear();
        for (const auto & name : costmap_subscribers) {
          if (!costmap_names.empty()) {
            costmap_names += ",";
          }
          costmap_names += name;
        }
      }
      s.values.push_back(kv("costmap_endpoints", costmap_names));
      s.values.push_back(kv("local_costmap_subscribed", local_costmap ? "true" : "false"));
      s.values.push_back(kv("global_costmap_subscribed", global_costmap ? "true" : "false"));
      s.values.push_back(kv("upstream_filter_subscribed", cloud_filter ? "true" : "false"));
      arr.status.push_back(s);
    }
    {
      diag::DiagnosticStatus s;
      s.name = "运动执行权 /cmd_vel";
      s.hardware_id = "/cmd_vel";
      const auto subs = count_subscribers("/cmd_vel");
      const auto pubs = count_publishers("/cmd_vel");
      s.level = subs > 0 ? diag::DiagnosticStatus::OK
                         : diag::DiagnosticStatus::ERROR;
      s.message = subs > 0 ? "ok" : "没有订阅者（底盘桥不在）";
      s.values.push_back(kv("subscribers", std::to_string(subs)));
      s.values.push_back(kv("publishers", std::to_string(pubs)));
      arr.status.push_back(s);
    }

    pub_->publish(arr);
  }

  std::string cloud_topic_, scan_topic_, nav_cloud_topic_, odom_topic_;
  std::string publisher_topic_;
  double publish_period_{0.5}, stale_age_{1.0}, warn_age_{0.35};

  Chain cloud_, scan_, nav_cloud_, odom_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<diag::DiagnosticArray>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr nav_cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace manda_3d_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<manda_3d_perception::PerceptionHealth>());
  rclcpp::shutdown();
  return 0;
}
