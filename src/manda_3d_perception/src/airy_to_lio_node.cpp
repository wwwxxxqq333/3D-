// Copyright 2026 manda project. MIT.
//
// airy_to_lio_node
//   输入: sensor_msgs/PointCloud2 （默认 /rslidar_points，RoboSense Airy）
//   输出: sensor_msgs/PointCloud2 （固定 /airy_points_for_lio）
//
// 作用：把 Airy 的「逐点绝对时间 timestamp(float64)」转换为 FAST-LIO2
//       velodyne_handler 需要的「逐点相对帧起始时间 time(float32, 秒)」，
//       同时保留 x/y/z/intensity/ring 与 frame_id。
//
// 不做任何空间变换（不改 frame_id 来伪装变换完成）。
// 不修改原始点云话题。

#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

#include "manda_3d_perception/airy_time_core.hpp"

namespace manda_3d_perception
{

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

class AiryToLio : public rclcpp::Node
{
public:
  AiryToLio()
  : Node("airy_to_lio")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/rslidar_points");
    output_topic_ = declare_parameter<std::string>("output_topic", "/airy_points_for_lio");
    time_field_ = declare_parameter<std::string>("time_field", "auto");
    stamp_mode_str_ = declare_parameter<std::string>("stamp_mode", "lidar");
    frame_id_override_ = declare_parameter<std::string>("frame_id_override", "");
    max_span_sec_ = declare_parameter<double>("max_span_sec", 0.5);
    require_monotonic_ = declare_parameter<bool>("require_monotonic", true);
    monotonic_tolerance_sec_ = declare_parameter<double>("monotonic_tolerance_sec", 5.0e-4);
    drop_xyz_invalid_ = declare_parameter<bool>("drop_xyz_invalid", false);
    velodyne_layout_ = declare_parameter<bool>("velodyne_layout", true);
    regress_eps_sec_ = declare_parameter<double>("regress_eps_sec", 1.0e-4);
    stat_every_n_ = declare_parameter<int>("stat_every_n", 20);
    dry_run_ = declare_parameter<bool>("dry_run", false);

    if (stamp_mode_str_ == "host") {
      stamp_mode_ = StampMode::kHost;
    } else if (stamp_mode_str_ == "lidar") {
      stamp_mode_ = StampMode::kLidar;
    } else {
      RCLCPP_ERROR(get_logger(), "stamp_mode must be 'lidar' or 'host', got '%s'; using lidar",
        stamp_mode_str_.c_str());
      stamp_mode_ = StampMode::kLidar;
    }

    auto in_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    auto out_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();

    pub_ = create_publisher<PointCloud2>(output_topic_, out_qos);
    sub_ = create_subscription<PointCloud2>(
      input_topic_, in_qos,
      std::bind(&AiryToLio::onCloud, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
      "airy_to_lio started | in=%s out=%s | time_field=%s stamp_mode=%s "
      "max_span=%.3fs monotonic=%d tol=%.1fus drop_invalid=%d dry_run=%d",
      input_topic_.c_str(), output_topic_.c_str(), time_field_.c_str(),
      stamp_mode_str_.c_str(), max_span_sec_, static_cast<int>(require_monotonic_),
      monotonic_tolerance_sec_ * 1e6, static_cast<int>(drop_xyz_invalid_),
      static_cast<int>(dry_run_));
  }

private:
  const PointField * findField(const PointCloud2 & msg, const std::string & name) const
  {
    for (const auto & f : msg.fields) {
      if (f.name == name) {
        return &f;
      }
    }
    return nullptr;
  }

  // 解析时间字段：优先用户指定，其次 auto 探测
  const PointField * resolveTimeField(const PointCloud2 & msg, std::string * used_name) const
  {
    if (time_field_ != "auto") {
      const PointField * f = findField(msg, time_field_);
      if (f != nullptr) {
        *used_name = f->name;
      }
      return f;
    }
    for (const char * cand : {"timestamp", "time", "t"}) {
      const PointField * f = findField(msg, cand);
      if (f != nullptr) {
        *used_name = f->name;
        return f;
      }
    }
    return nullptr;
  }

  static double readAsDouble(const std::uint8_t * base, const PointField & f)
  {
    const std::uint8_t * p = base + f.offset;
    switch (f.datatype) {
      case PointField::FLOAT64: {
          double v;
          std::memcpy(&v, p, sizeof(double));
          return v;
        }
      case PointField::FLOAT32: {
          float v;
          std::memcpy(&v, p, sizeof(float));
          return static_cast<double>(v);
        }
      case PointField::UINT32: {
          std::uint32_t v;
          std::memcpy(&v, p, sizeof(v));
          return static_cast<double>(v);
        }
      case PointField::INT32: {
          std::int32_t v;
          std::memcpy(&v, p, sizeof(v));
          return static_cast<double>(v);
        }
      default:
        return std::nan("");
    }
  }

  static bool checkXyz(const std::uint8_t * base, const PointField & fx,
    const PointField & fy, const PointField & fz)
  {
    float x, y, z;
    std::memcpy(&x, base + fx.offset, sizeof(float));
    std::memcpy(&y, base + fy.offset, sizeof(float));
    std::memcpy(&z, base + fz.offset, sizeof(float));
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z) &&
           !(x == 0.0f && y == 0.0f && z == 0.0f);
  }

  void onCloud(const PointCloud2::ConstSharedPtr msg)
  {
    const auto t_recv = std::chrono::steady_clock::now();
    ++n_in_;

    const std::size_t n = static_cast<std::size_t>(msg->width) * msg->height;
    if (n == 0) {
      ++n_reject_empty_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "empty cloud (width*height==0)");
      return;
    }

    const PointField * fx = findField(*msg, "x");
    const PointField * fy = findField(*msg, "y");
    const PointField * fz = findField(*msg, "z");
    if (fx == nullptr || fy == nullptr || fz == nullptr) {
      ++n_reject_nofield_;
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
        "missing xyz field; frame rejected (fields=%zu)", msg->fields.size());
      return;
    }
    const PointField * fi = findField(*msg, "intensity");
    const PointField * fr = findField(*msg, "ring");

    std::string used_time_name;
    const PointField * ft = resolveTimeField(*msg, &used_time_name);
    if (ft == nullptr) {
      ++n_reject_notime_;
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
        "time field not found (looked for '%s' then timestamp/time/t); frame rejected",
        time_field_.c_str());
      return;
    }
    if (ft->datatype != PointField::FLOAT64 && ft->datatype != PointField::FLOAT32) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "time field '%s' datatype=%u is not float64/float32", used_time_name.c_str(),
        static_cast<unsigned>(ft->datatype));
    }

    // ---- 第一遍：收集绝对时间与 xyz 有效性 ----
    std::vector<double> abs_time(n);
    std::vector<std::uint8_t> xyz_valid(n, 1);
    const std::uint8_t * base = msg->data.data();
    const std::size_t step = msg->point_step;
    std::size_t n_xyz_invalid = 0;

    for (std::size_t i = 0; i < n; ++i) {
      const std::uint8_t * p = base + i * step;
      const bool v = checkXyz(p, *fx, *fy, *fz);
      xyz_valid[i] = v ? 1 : 0;
      if (!v) {
        ++n_xyz_invalid;
      }
      abs_time[i] = readAsDouble(p, *ft);
    }

    // ---- 时间分析 ----
    // emit_only_valid 必须与下面的写出逻辑严格一致：
    //   drop_xyz_invalid_=true  → 只写有效点 ⇒ t0 可取有效点最小值
    //   drop_xyz_invalid_=false → 无效点也写出 ⇒ t0 必须取全体有限点最小值
    // 否则被写出的无效点会拿到负的相对时间（旧实现即因此误拒约 16% 的帧）。
    const FrameTimeResult tr = computeFrameTime(
      abs_time.data(),
      xyz_valid.data(),
      n, max_span_sec_, require_monotonic_, monotonic_tolerance_sec_,
      drop_xyz_invalid_);

    if (!tr.ok) {
      ++n_reject_time_;
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
        "frame rejected: %s | n=%zu finite=%zu xyz_valid=%zu field='%s' "
        "n_regress=%zu max_regress=%.1fus tol=%.1fus "
        "n_neg=%zu (其中无效点 %zu) t0=%.9f",
        tr.reason.c_str(), n, tr.n_time_finite, tr.n_xyz_valid, used_time_name.c_str(),
        tr.n_regress, tr.max_regress * 1e6, monotonic_tolerance_sec_ * 1e6,
        tr.n_negative_rel, tr.n_negative_rel_invalid, tr.t0);
      return;
    }

    // 容差内的逆序：接受但累计统计（Airy 每 10 帧有 1 帧在 ring95->0 处约 97us）
    if (tr.n_regress > 0) {
      ++n_frames_tolerated_regress_;
      total_regress_ += tr.n_regress;
      if (tr.max_regress > max_regress_seen_) {
        max_regress_seen_ = tr.max_regress;
      }
    }

    // 帧间时间回退检查
    if (have_prev_t0_ && timeRegressed(prev_t0_, tr.t0, regress_eps_sec_)) {
      ++n_regress_;
      RCLCPP_WARN(get_logger(), "time regression: prev_t0=%.9f cur_t0=%.9f (dt=%+.9f)",
        prev_t0_, tr.t0, tr.t0 - prev_t0_);
    }
    prev_t0_ = tr.t0;
    have_prev_t0_ = true;

    // float32 精度检查
    double ulp = 0.0;
    if (!floatRelativePrecisionOk(tr.t_span, &ulp)) {
      ++n_precision_warn_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "float32 relative time resolution marginal: span=%.6f ulp=%.3e", tr.t_span, ulp);
    }

    // ---- 主机时钟（用于 clock base 判断与 host 模式） ----
    const double host_now = static_cast<double>(now().nanoseconds()) * 1.0e-9;
    if (!clock_base_reported_) {
      if (clockBaseMismatch(tr.t0, host_now)) {
        RCLCPP_WARN(get_logger(),
          "CLOCK BASE MISMATCH: lidar t0=%.6f vs host now=%.6f (diff=%.3e s). "
          "Per-point time is still relative and correct; header.stamp follows stamp_mode=%s",
          tr.t0, host_now, tr.t0 - host_now, stamp_mode_str_.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "lidar clock aligned with host: t0=%.6f now=%.6f",
          tr.t0, host_now);
      }
      clock_base_reported_ = true;
    }

    const double out_stamp = decideHeaderStamp(stamp_mode_, tr.t0, host_now);

    // ---- 构造输出 ----
    PointCloud2 out;
    out.header.frame_id = frame_id_override_.empty() ? msg->header.frame_id : frame_id_override_;
    out.header.stamp.sec = static_cast<std::int32_t>(std::floor(out_stamp));
    out.header.stamp.nanosec = static_cast<std::uint32_t>(
      std::llround((out_stamp - std::floor(out_stamp)) * 1e9)) % 1000000000u;

    // 字段布局：默认输出与 FAST-LIO2 的 velodyne_ros::Point 逐字节兼容。
    //
    // velodyne_ros::Point 是 EIGEN_ALIGN16 结构：
    //   struct EIGEN_ALIGN16 Point {
    //     PCL_ADD_POINT4D;   // union{float data[4]; float x,y,z;} = 16 字节
    //     float intensity;   // @16
    //     float time;        // @20
    //     uint16_t ring;     // @24
    //   };                   // alignas(16) => sizeof = 32
    //
    // 因此 x@0 y@4 z@8 (pad@12) intensity@16 time@20 ring@24，point_step=32。
    // 若这里输出紧凑的 24 字节布局（intensity@12），pcl::fromROSMsg 无法映射，
    // pl_orig.points.size() 会为 0，FAST-LIO 持续打印
    //   "No point, skip this scan!"
    // （2026-11-11 实测复现，是第一版真正的失败原因）。
    const bool velodyne_layout = velodyne_layout_;

    std::uint32_t off = 0;
    auto addField = [&out, &off](const char * name, std::uint8_t dt) {
        PointField f;
        f.name = name;
        f.offset = off;
        f.datatype = dt;
        f.count = 1;
        out.fields.push_back(f);
        off += (dt == PointField::UINT16) ? 2u : 4u;
      };
    addField("x", PointField::FLOAT32);
    addField("y", PointField::FLOAT32);
    addField("z", PointField::FLOAT32);
    if (velodyne_layout) {
      off = 16u;                       // 跳过 data[3] 填充位
    }
    addField("intensity", PointField::FLOAT32);
    addField("time", PointField::FLOAT32);
    addField("ring", PointField::UINT16);
    const std::uint32_t point_step = velodyne_layout ? 32u : ((off + 3u) & ~3u);

    out.width = msg->width;
    out.height = msg->height;
    out.is_bigendian = false;
    out.is_dense = true;
    out.point_step = point_step;
    out.width = msg->width;
    out.height = msg->height;
    out.row_step = out.width * point_step;
    out.data.resize(static_cast<std::size_t>(out.row_step) * out.height);

    // 目标偏移
    const std::uint32_t o_x = out.fields[0].offset;
    const std::uint32_t o_y = out.fields[1].offset;
    const std::uint32_t o_z = out.fields[2].offset;
    const std::uint32_t o_i = out.fields[3].offset;
    const std::uint32_t o_t = out.fields[4].offset;
    const std::uint32_t o_r = out.fields[5].offset;

    std::uint8_t * dst = out.data.data();
    std::size_t n_out = 0;
    std::size_t n_nonfinite_time = 0;
    std::size_t n_dropped_invalid = 0;
    float max_rel = 0.0f;

    for (std::size_t i = 0; i < n; ++i) {
      const std::uint8_t * src_p = base + i * step;
      const double at = abs_time[i];
      const bool t_ok = std::isfinite(at);
      if (!t_ok) {
        ++n_nonfinite_time;
        continue;
      }
      const bool v = xyz_valid[i] != 0;
      if (!v && drop_xyz_invalid_) {
        ++n_dropped_invalid;
        continue;
      }

      std::uint8_t * q = dst + n_out * point_step;
      float x, y, z;
      std::memcpy(&x, src_p + fx->offset, sizeof(float));
      std::memcpy(&y, src_p + fy->offset, sizeof(float));
      std::memcpy(&z, src_p + fz->offset, sizeof(float));
      std::memcpy(q + o_x, &x, sizeof(float));
      std::memcpy(q + o_y, &y, sizeof(float));
      std::memcpy(q + o_z, &z, sizeof(float));

      float inten = std::nanf("");
      if (fi != nullptr) {
        std::memcpy(&inten, src_p + fi->offset, sizeof(float));
      }
      std::memcpy(q + o_i, &inten, sizeof(float));

      // ★ 关键：double 域相减，最后才转 float32
      const float rel = relativeSeconds(at, tr.t0);
      std::memcpy(q + o_t, &rel, sizeof(float));
      if (rel > max_rel) {
        max_rel = rel;
      }

      std::uint16_t ring = 0;
      if (fr != nullptr) {
        if (fr->datatype == PointField::UINT16) {
          std::memcpy(&ring, src_p + fr->offset, sizeof(std::uint16_t));
        } else if (fr->datatype == PointField::UINT8) {
          std::uint8_t r8 = 0;
          std::memcpy(&r8, src_p + fr->offset, sizeof(std::uint8_t));
          ring = static_cast<std::uint16_t>(r8);
        }
      }
      std::memcpy(q + o_r, &ring, sizeof(std::uint16_t));

      ++n_out;
    }

    // 结构一致性：未丢弃点时保持原始二维组织（width=通道数, height=方位角数），
    // 一旦丢弃了部分点，二维组织不再成立，折叠为一维（height=1, width=n_out）。
    // 注意：width 必须仍是「每行点数」，不能写成总点数，否则 row_step*height 会
    // 被放大 height 倍（实测会导致 1.8 GB 分配并崩溃）。
    if (n_out == n) {
      out.width = msg->width;
      out.height = msg->height;
    } else {
      out.width = static_cast<std::uint32_t>(n_out);
      out.height = 1;
    }
    out.row_step = out.width * out.point_step;
    out.data.resize(static_cast<std::size_t>(out.row_step) * out.height);

    // 消费端（FAST-LIO velodyne_handler）用「最后一点 time>0」判断是否有逐点时间。
    if (n_out > 0) {
      float last_rel = 0.0f;
      std::memcpy(&last_rel, dst + (n_out - 1) * point_step + o_t, sizeof(float));
      if (last_rel <= 0.0f) {
        ++n_lastzero_warn_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "last point time=%.9f <= 0; FAST-LIO would treat frame as having no per-point time",
          last_rel);
      }
    }

    ++n_out_frames_;
    total_points_out_ += n_out;

    if (!dry_run_) {
      pub_->publish(out);
    }

    const auto t_done = std::chrono::steady_clock::now();
    const double latency_ms =
      std::chrono::duration<double, std::milli>(t_done - t_recv).count();
    latency_sum_ms_ += latency_ms;
    if (latency_ms > latency_max_ms_) {
      latency_max_ms_ = latency_ms;
    }

    if (stat_every_n_ > 0 && (n_out_frames_ % static_cast<std::uint64_t>(stat_every_n_) == 0)) {
      const double avg_lat = latency_sum_ms_ / static_cast<double>(stat_every_n_);
      RCLCPP_INFO(get_logger(),
        "frames=%llu n_in=%zu n_out=%zu xyz_invalid=%zu nonfinite_t=%zu dropped_invalid=%zu | "
        "t0=%.6f span=%.6f max_rel=%.6f | stamp=%.6f mode=%s | lat_avg=%.3fms lat_max=%.3fms | "
        "rej(empty/nofield/notime/time)=%llu/%llu/%llu/%llu regress=%llu | "
        "tol_regress_frames=%llu tol_regress_total=%llu max_regress=%.1fus",
        static_cast<unsigned long long>(n_out_frames_), n, n_out, n_xyz_invalid,
        n_nonfinite_time, n_dropped_invalid,
        tr.t0, tr.t_span, static_cast<double>(max_rel), out_stamp, stamp_mode_str_.c_str(),
        avg_lat, latency_max_ms_,
        static_cast<unsigned long long>(n_reject_empty_),
        static_cast<unsigned long long>(n_reject_nofield_),
        static_cast<unsigned long long>(n_reject_notime_),
        static_cast<unsigned long long>(n_reject_time_),
        static_cast<unsigned long long>(n_regress_),
        static_cast<unsigned long long>(n_frames_tolerated_regress_),
        static_cast<unsigned long long>(total_regress_),
        max_regress_seen_ * 1e6);
      latency_sum_ms_ = 0.0;
    }
  }

  // params
  std::string input_topic_, output_topic_, time_field_, stamp_mode_str_, frame_id_override_;
  double max_span_sec_ = 0.5, regress_eps_sec_ = 1.0e-4, monotonic_tolerance_sec_ = 5.0e-4;
  bool require_monotonic_ = true, drop_xyz_invalid_ = false, dry_run_ = false;
  bool velodyne_layout_ = true;
  int stat_every_n_ = 20;
  StampMode stamp_mode_ = StampMode::kLidar;

  // ros
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr sub_;

  // stats
  std::uint64_t n_in_ = 0, n_out_frames_ = 0, total_points_out_ = 0;
  std::uint64_t n_reject_empty_ = 0, n_reject_nofield_ = 0, n_reject_notime_ = 0,
    n_reject_time_ = 0, n_regress_ = 0, n_precision_warn_ = 0, n_lastzero_warn_ = 0,
    n_frames_tolerated_regress_ = 0, total_regress_ = 0;
  double max_regress_seen_ = 0.0;
  bool have_prev_t0_ = false, clock_base_reported_ = false;
  double prev_t0_ = 0.0;
  double latency_sum_ms_ = 0.0, latency_max_ms_ = 0.0;
};

}  // namespace manda_3d_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<manda_3d_perception::AiryToLio>());
  rclcpp::shutdown();
  return 0;
}
