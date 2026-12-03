#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <iterator>
#include <chrono>
#include <memory>
#include <string>
#include <cmath>
#include <mutex>
#include <thread>
#include <atomic>
#include <sys/select.h>
#include <unistd.h>

// 默认航点输出目录（由 CMakeLists 注入，指向本包源码目录下的 waypoints/）
#ifndef WP_DEFAULT_WAYPOINTS_DIR
#define WP_DEFAULT_WAYPOINTS_DIR "."
#endif

// ============================================================
// position_recorder — 位姿采点记录器
//
// 订阅定位话题，把当前底盘位姿追加保存为 JSON 航点，
// 供 json_waypoint_navigator 读取执行。
//
// 保存触发方式：
//   1) 服务调用:  ros2 service call /save_position std_srvs/srv/Trigger
//   2) 终端输入:  在运行该节点的终端输入 r 并回车
//   3) 定时自动:  -p auto_save:=true -p auto_save_interval:=10.0
//
// 常用参数：
//   topic_type    amcl_pose(默认) / odom / pose_stamped
//   topic_name    /amcl_pose(默认)
//   output_file   current_position.json(默认)
//   save_directory 默认 WP_DEFAULT_WAYPOINTS_DIR
// ============================================================

using json = nlohmann::json;
using namespace std::chrono_literals;
class PositionRecorder : public rclcpp::Node
{
public:
  PositionRecorder()
  : Node("position_recorder")
  {
    // 声明参数
    output_file_ = this->declare_parameter<std::string>(
      "output_file", 
      "current_position.json"
    );
    
    topic_name_ = this->declare_parameter<std::string>(
      "topic_name", 
      "/amcl_pose"
    );
    
    topic_type_ = this->declare_parameter<std::string>(
      "topic_type", 
      "amcl_pose"  // 可选: "amcl_pose", "odom", "pose_stamped"
    );
    
    frame_id_ = this->declare_parameter<std::string>(
      "frame_id", 
      "map"
    );

    save_directory_ = this->declare_parameter<std::string>(
      "save_directory",
      WP_DEFAULT_WAYPOINTS_DIR
    );
    
    auto_save_ = this->declare_parameter<bool>(
      "auto_save", 
      false
    );
    
    auto_save_interval_ = this->declare_parameter<double>(
      "auto_save_interval", 
      5.0
    );

    // manda V2.20 (2026-10-19): 新采点位默认允许到点精修。
    // 旧实现写死 false，导致导航端"超差也不重试"的宽松行为；
    // 现在默认 true，采集时就带上精修标记。
    enable_refine_ = this->declare_parameter<bool>(
      "enable_refine",
      true
    );

    // ★ 2026-10-26 新增：追加/覆盖开关 ★
    //   现场问题：用户以为自己是 5 个点，实际文件里是 10 个 ——
    //   采点一直是【追加】写入的，第二次采点会接在第一次后面，
    //   而导航节点会把 10 个点全部跑一遍（整条路线跑两遂），很难发现。
    //   append_mode=true（默认）：保留旧点，接着往后加（原来的行为）
    //   append_mode=false      ：先清空 position 再写（新路线）
    //   两种模式下都会先备份上一版到 backups/，并且保留 gates 等其它顶层字段。
    append_mode_ = this->declare_parameter<bool>(
      "append_mode",
      true
    );

    // 创建订阅者
    if (topic_type_ == "amcl_pose") {
      auto amcl_qos = rclcpp::QoS(rclcpp::KeepLast(10));
      amcl_qos.reliable();
      amcl_qos.transient_local();
      amcl_subscription_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        topic_name_, 
        amcl_qos,
        std::bind(&PositionRecorder::amcl_callback, this, std::placeholders::_1)
      );
      RCLCPP_INFO(get_logger(), "订阅AMCL定位话题: %s", topic_name_.c_str());
      RCLCPP_INFO(get_logger(), "AMCL订阅QoS: reliable + transient_local（可接收最近一次定位结果）");
    } 
    else if (topic_type_ == "odom") {
      auto odom_qos = rclcpp::QoS(rclcpp::KeepLast(20));
      odom_qos.reliable();
      odom_qos.durability_volatile();
      odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
        topic_name_, 
        odom_qos,
        std::bind(&PositionRecorder::odom_callback, this, std::placeholders::_1)
      );
      RCLCPP_INFO(get_logger(), "订阅里程计话题: %s", topic_name_.c_str());
    }
    else if (topic_type_ == "pose_stamped") {
      auto pose_qos = rclcpp::QoS(rclcpp::KeepLast(10));
      pose_qos.reliable();
      pose_qos.durability_volatile();
      pose_subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        topic_name_, 
        pose_qos,
        std::bind(&PositionRecorder::pose_callback, this, std::placeholders::_1)
      );
      RCLCPP_INFO(get_logger(), "订阅PoseStamped话题: %s", topic_name_.c_str());
    }
    else {
      RCLCPP_ERROR(get_logger(), "不支持的话题类型: %s", topic_type_.c_str());
      RCLCPP_INFO(get_logger(), "支持的类型: amcl_pose, odom, pose_stamped");
      return;
    }

    // 创建保存位置的服务
    save_service_ = this->create_service<std_srvs::srv::Trigger>(
      "save_position",
      std::bind(&PositionRecorder::save_position_callback, this,
                std::placeholders::_1, std::placeholders::_2)
    );

    // 创建定时器用于自动保存
    if (auto_save_) {
      auto_save_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(auto_save_interval_),
        std::bind(&PositionRecorder::auto_save_callback, this)
      );
      RCLCPP_INFO(get_logger(), "自动保存已启用，间隔: %.1f 秒", auto_save_interval_);
    }

    RCLCPP_INFO(get_logger(), "位置记录器已启动");
    RCLCPP_INFO(get_logger(), "输出文件: %s", output_file_.c_str());
    RCLCPP_INFO(get_logger(), "保存目录: %s", save_directory_.c_str());

    // ★ 2026-10-26：把「唯一的那个文件」直接打出来，并报一下现在已有点数 ★
    //   现场反复问"到底存到哪个文件"，因为目录里曾经有多个 json。
    //   现在启动就把全路径 + 现有航点数列出来，看一眼就清楚。
    {
      const std::string full = build_full_output_path();
      RCLCPP_INFO(get_logger(), "========================================");
      RCLCPP_INFO(get_logger(), "★ 航点就是这一个文件（采点写它、导航读它）:");
      RCLCPP_INFO(get_logger(), "    %s", full.c_str());
      bool existed = false;
      const json cur = read_existing_json(full, existed);
      size_t n = 0;
      if (cur.contains("position") && cur["position"].is_array()) {
        n = cur["position"].size();
      }
      RCLCPP_INFO(get_logger(), "    现有航点: %zu 个%s",
        n, existed ? "" : "（文件尚不存在，第一次保存时创建）");
      if (cur.contains("gates") && cur["gates"].is_array()) {
        RCLCPP_INFO(get_logger(), "    门定义: %zu 个（采点会保留，不会被覆盖）",
          cur["gates"].size());
      }
      RCLCPP_INFO(get_logger(), "    模式: %s（按 c 清空后重采 / 改动见 -p append_mode）",
        append_mode_ ? "追加" : "覆盖");
      RCLCPP_INFO(get_logger(), "========================================");
    }

    RCLCPP_INFO(get_logger(), "按Ctrl+C退出，或调用服务保存位置");
    RCLCPP_INFO(get_logger(), "等待首条位姿数据中... 当前话题发布者数量: %zu", this->count_publishers(topic_name_));

    // 启动终端输入线程：输入 r 或 R 后回车可手动保存当前位置
    input_thread_ = std::thread(&PositionRecorder::input_loop, this);

    // 周期性诊断：首条数据到达前输出更明确提示
    startup_diagnose_timer_ = this->create_wall_timer(
      5s,
      std::bind(&PositionRecorder::startup_diagnose_callback, this)
    );
  }

  ~PositionRecorder() override
  {
    keep_running_.store(false);
    if (input_thread_.joinable()) {
      input_thread_.join();
    }
  }

private:
  struct PositionData {
    double x;
    double y;
    double z;
    double roll;
    double pitch;
    double yaw;
    std::string frame_id;
    std::chrono::system_clock::time_point timestamp;
    std::string source_topic;
  };

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_;
  rclcpp::TimerBase::SharedPtr auto_save_timer_;
  rclcpp::TimerBase::SharedPtr startup_diagnose_timer_;
  
  std::string output_file_;
  std::string topic_name_;
  std::string topic_type_;
  std::string frame_id_;
  std::string save_directory_;
  bool auto_save_;
  double auto_save_interval_;
  bool enable_refine_ = true;
  bool append_mode_ = true;
  
  PositionData current_position_;
  bool has_position_data_ = false;
  bool first_data_logged_ = false;
  std::mutex position_mutex_;
  std::thread input_thread_;
  std::atomic<bool> keep_running_{true};

  std::string build_full_output_path() const
  {
    if (!save_directory_.empty() && save_directory_.back() == '/') {
      return save_directory_ + output_file_;
    }
    return save_directory_ + "/" + output_file_;
  }

  /// 读取现有航点文件（整体，保留 gates 等其它顶层字段）。
  /// 文件不存在 / 空 / 解析失败 都返回空 object，不抛异常。
  json read_existing_json(const std::string & full_path, bool & existed) const
  {
    existed = false;
    std::ifstream input_file(full_path);
    if (!input_file.is_open() || input_file.peek() == std::ifstream::traits_type::eof()) {
      return json::object();
    }
    try {
      json j;
      input_file >> j;
      if (j.is_object()) {
        existed = true;
        return j;
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "现有航点文件解析失败（将当作空文件）: %s", e.what());
    }
    return json::object();
  }

  /// 原子写入：先写临时文件，成功后 rename 覆盖。任何异常都不破坏原文件。
  bool write_json_atomic(const std::string & full_path, const json & payload)
  {
    const std::string text = payload.dump(2);
    const std::string tmp_path = full_path + ".tmp";
    {
      std::ofstream file(tmp_path, std::ios::out | std::ios::trunc);
      if (!file.is_open()) {
        RCLCPP_ERROR(get_logger(), "无法打开临时文件: %s", tmp_path.c_str());
        return false;
      }
      file << text;
      file.flush();
      if (!file.good()) {
        RCLCPP_ERROR(get_logger(), "写入临时文件失败: %s", tmp_path.c_str());
        file.close();
        std::remove(tmp_path.c_str());
        return false;
      }
    }
    if (std::rename(tmp_path.c_str(), full_path.c_str()) != 0) {
      RCLCPP_ERROR(get_logger(), "替换航点文件失败: %s", full_path.c_str());
      std::remove(tmp_path.c_str());
      return false;
    }
    return true;
  }

  /// 覆盖前把上一版整文件备份到 <save_directory>/backups/<name>_<时间戳>.json
  std::string backup_current_file(const std::string & full_path) const
  {
    std::ifstream in(full_path, std::ios::binary);
    if (!in.is_open()) {
      return {};
    }
    const std::string content(
      (std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (content.empty()) {
      return {};
    }
    const std::string dir = save_directory_ + "/backups";
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (ec && !std::filesystem::exists(dir)) {
      RCLCPP_WARN(get_logger(), "无法创建备份目录 %s: %s", dir.c_str(), ec.message().c_str());
      return {};
    }
    const std::time_t tt = std::chrono::system_clock::to_time_t(
      std::chrono::system_clock::now());
    std::tm tm{};
    localtime_r(&tt, &tm);
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d-%H%M%S", &tm);

    std::string base = output_file_;
    const auto dot = base.rfind('.');
    if (dot != std::string::npos) {
      base = base.substr(0, dot);
    }
    const std::string out = dir + "/" + base + "_" + stamp + ".json";
    std::ofstream of(out, std::ios::binary | std::ios::trunc);
    if (!of.is_open()) {
      RCLCPP_WARN(get_logger(), "无法写入备份文件: %s", out.c_str());
      return {};
    }
    of << content;
    of.close();
    return of.good() ? out : std::string{};
  }

  void input_loop()
  {
    RCLCPP_INFO(get_logger(),
      "终端输入已启用：r + 回车 = 保存当前位置；c + 回车 = 清空航点列表（保留 gates）");

    while (rclcpp::ok() && keep_running_.load()) {
      fd_set readfds;
      FD_ZERO(&readfds);
      FD_SET(STDIN_FILENO, &readfds);

      timeval timeout;
      timeout.tv_sec = 0;
      timeout.tv_usec = 200000;

      const int ret = select(STDIN_FILENO + 1, &readfds, nullptr, nullptr, &timeout);
      if (ret <= 0) {
        continue;
      }

      if (FD_ISSET(STDIN_FILENO, &readfds)) {
        char c = 0;
        const ssize_t bytes_read = read(STDIN_FILENO, &c, 1);
        if (bytes_read <= 0) {
          continue;
        }

        if (c == 'r' || c == 'R') {
          if (save_position_to_file()) {
            RCLCPP_INFO(get_logger(), "终端触发保存成功");
          } else {
            RCLCPP_WARN(get_logger(), "终端触发保存失败（可能还没有位置数据）");
          }
        } else if (c == 'c' || c == 'C') {
          // 2026-10-26 新增：采新路线时先按 c 清空，避免旧点被一路追加
          // （以前只能手工改 JSON，很容易忘了，结果文件里变成 10 个点）
          if (clear_positions()) {
            RCLCPP_INFO(get_logger(), "终端触发清空航点成功");
          } else {
            RCLCPP_WARN(get_logger(), "终端触发清空航点失败");
          }
        }
      }
    }
  }

  // 四元数转欧拉角
  void quaternionToEuler(double x, double y, double z, double w, 
                         double& roll, double& pitch, double& yaw)
  {
    // roll (x-axis rotation)
    double sinr_cosp = 2 * (w * x + y * z);
    double cosr_cosp = 1 - 2 * (x * x + y * y);
    roll = std::atan2(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    double sinp = 2 * (w * y - z * x);
    if (std::abs(sinp) >= 1)
      pitch = std::copysign(M_PI / 2, sinp); // use 90 degrees if out of range
    else
      pitch = std::asin(sinp);

    // yaw (z-axis rotation)
    double siny_cosp = 2 * (w * z + x * y);
    double cosy_cosp = 1 - 2 * (y * y + z * z);
    yaw = std::atan2(siny_cosp, cosy_cosp);
  }

  void update_position(const geometry_msgs::msg::Pose& pose, 
                       const std::string& frame_id,
                       const std::string& source)
  {
    std::lock_guard<std::mutex> lock(position_mutex_);
    
    current_position_.x = pose.position.x;
    current_position_.y = pose.position.y;
    current_position_.z = pose.position.z;
    current_position_.frame_id = frame_id;
    current_position_.timestamp = std::chrono::system_clock::now();
    current_position_.source_topic = source;
    
    // 转换四元数为欧拉角
    quaternionToEuler(
      pose.orientation.x,
      pose.orientation.y,
      pose.orientation.z,
      pose.orientation.w,
      current_position_.roll,
      current_position_.pitch,
      current_position_.yaw
    );
    
    has_position_data_ = true;

    if (!first_data_logged_) {
      first_data_logged_ = true;
      RCLCPP_INFO(get_logger(),
                  "已收到首条位姿数据，允许保存。frame=%s, source=%s",
                  current_position_.frame_id.c_str(),
                  current_position_.source_topic.c_str());
    }
    
    // 打印当前位置信息
    RCLCPP_INFO_THROTTLE(get_logger(), *this->get_clock(), 5000,
      "当前位置: (%.2f, %.2f, %.2f), 朝向: %.2f rad",
      current_position_.x, current_position_.y, current_position_.z,
      current_position_.yaw);
  }

  void startup_diagnose_callback()
  {
    if (has_position_data_) {
      startup_diagnose_timer_.reset();
      return;
    }

    RCLCPP_WARN(get_logger(),
                "尚未收到位姿数据，暂时无法保存。topic=%s, type=%s, 发布者数量=%zu",
                topic_name_.c_str(),
                topic_type_.c_str(),
                this->count_publishers(topic_name_));
    RCLCPP_WARN(get_logger(),
                "排查建议: 1) 确认定位节点在线 2) 确认topic_name/topic_type参数匹配 3) 尝试 'ros2 topic echo %s --once'",
                topic_name_.c_str());
  }

  void amcl_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    update_position(msg->pose.pose, msg->header.frame_id, topic_name_);
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    update_position(msg->pose.pose, msg->header.frame_id, topic_name_);
  }

  void pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    update_position(msg->pose, msg->header.frame_id, topic_name_);
  }

  void save_position_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    (void)request; // 未使用参数
    
    if (!has_position_data_) {
      response->success = false;
      response->message = "没有可用的位置数据，请先确认定位话题有消息";
      RCLCPP_WARN(get_logger(),
                  "尝试保存位置但无可用数据。topic=%s, type=%s, 发布者数量=%zu",
                  topic_name_.c_str(),
                  topic_type_.c_str(),
                  this->count_publishers(topic_name_));
      return;
    }

    if (save_position_to_file()) {
      response->success = true;
      response->message = "位置已成功保存到文件";
      RCLCPP_INFO(get_logger(), "位置已保存到文件");
    } else {
      response->success = false;
      response->message = "保存位置到文件失败";
      RCLCPP_ERROR(get_logger(), "保存位置到文件失败");
    }
  }

  void auto_save_callback()
  {
    if (has_position_data_) {
      if (save_position_to_file()) {
        RCLCPP_INFO(get_logger(), "自动保存位置到文件");
      } else {
        RCLCPP_ERROR(get_logger(), "自动保存位置失败");
      }
    }
  }

  bool save_position_to_file()
  {
    std::lock_guard<std::mutex> lock(position_mutex_);
    
    if (!has_position_data_) {
      return false;
    }

    // 位姿必须是有限值：NaN/Inf 无法序列化为 JSON，
    // 旧实现会在 dump() 抛异常前先把目标文件截断成 0 字节。
    const double values[] = {
      current_position_.x, current_position_.y, current_position_.z,
      current_position_.roll, current_position_.pitch, current_position_.yaw
    };
    for (double v : values) {
      if (!std::isfinite(v)) {
        RCLCPP_ERROR(get_logger(),
                     "当前位姿包含 NaN/Inf，拒绝保存（保留原文件不变）");
        return false;
      }
    }

    // 构建完整文件路径
    const std::string full_path = build_full_output_path();
    
    RCLCPP_INFO(get_logger(), 
                "保存位置到文件: %s", 
                full_path.c_str());

    try {
      // 当前位姿点（字段与导航节点读取的格式保持一致）
      const json new_position = {
        {"x", current_position_.x},
        {"y", current_position_.y},
        {"z", current_position_.z},
        {"roll", current_position_.roll},
        {"pitch", current_position_.pitch},
        {"yaw", current_position_.yaw},
        {"enable_refine", enable_refine_}
      };

      // ★ 2026-10-26 修：原来只把 existing_json["position"] 搬过来，
      //   【其它顶层字段（尤其是 "gates"）会在每次采点时被静默丢掉】——
      //   后果：重新采一个点，过门定义就没了，过门模块自动关闭且没人发现。
      //   现在改为整个 object 为基底，只重写 position。
      bool existed = false;
      json file_json = read_existing_json(full_path, existed);

      // 统一成数组（兼容旧格式：position 为单个对象）
      json positions = json::array();
      if (file_json.contains("position")) {
        if (file_json["position"].is_array()) {
          positions = file_json["position"];
        } else if (file_json["position"].is_object()) {
          positions.push_back(file_json["position"]);
        }
      }
      if (!append_mode_) {
        if (!positions.empty()) {
          RCLCPP_INFO(get_logger(),
            "append_mode=false：清空原有 %zu 个旧航点，本次从头开始", positions.size());
        }
        positions = json::array();
      }
      positions.push_back(new_position);
      file_json["position"] = positions;

      // 写前先把上一版整文件备份到 backups/（覆盖和追加都备份，代价很小）
      if (existed) {
        const std::string bak = backup_current_file(full_path);
        if (!bak.empty()) {
          RCLCPP_INFO(get_logger(), "已备份上一版航点: %s", bak.c_str());
        }
      }

      if (!write_json_atomic(full_path, file_json)) {
        return false;
      }

      RCLCPP_INFO(get_logger(),
                  "路径点已保存(总计%zu个): (%.3f, %.3f, %.3f), 朝向: %.3f rad",
                  file_json["position"].size(),
                  current_position_.x, current_position_.y, current_position_.z,
                  current_position_.yaw);
      if (file_json["position"].size() > 5) {
        RCLCPP_WARN(get_logger(),
          "⚠ 当前航点文件已有 %zu 个点。采点是【追加】写入的，"
          "如果这是一条新路线，请先按 c 清空（或加 -p append_mode:=false），"
          "否则导航节点会把所有点全部跑一遍。",
          file_json["position"].size());
      }
      return true;
      
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), 
                   "保存位置时出错: %s", 
                   e.what());
      return false;
    }
  }

  /// 清空航点列表但保留 gates 等其它顶层字段（终端按 c 触发）
  bool clear_positions()
  {
    const std::string full_path = build_full_output_path();
    bool existed = false;
    json file_json = read_existing_json(full_path, existed);
    if (!existed) {
      RCLCPP_INFO(get_logger(), "清空航点：文件尚不存在，无需处理");
      return true;
    }
    size_t old_n = 0;
    if (file_json.contains("position") && file_json["position"].is_array()) {
      old_n = file_json["position"].size();
    }
    const std::string bak = backup_current_file(full_path);
    file_json["position"] = json::array();
    if (!write_json_atomic(full_path, file_json)) {
      return false;
    }
    RCLCPP_INFO(get_logger(),
      "已清空航点列表（原有 %zu 个，保留 gates 等其它字段）。备份: %s",
      old_n, bak.empty() ? "（无）" : bak.c_str());
    return true;
  }
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  
  auto node = std::make_shared<PositionRecorder>();
  
  // 打印使用说明
  RCLCPP_INFO(node->get_logger(), "========================================");
  RCLCPP_INFO(node->get_logger(), "位置记录器使用说明:");
  RCLCPP_INFO(node->get_logger(), "1. 调用服务保存当前位置:");
  RCLCPP_INFO(node->get_logger(), "   ros2 service call /save_position std_srvs/srv/Trigger");
  RCLCPP_INFO(node->get_logger(), "2. 或使用参数自动保存:");
  RCLCPP_INFO(node->get_logger(), "   --ros-args -p auto_save:=true -p auto_save_interval:=10.0");
  RCLCPP_INFO(node->get_logger(), "3. 更改话题类型:");
  RCLCPP_INFO(node->get_logger(), "   --ros-args -p topic_type:=odom -p topic_name:=/odom");
  RCLCPP_INFO(node->get_logger(), "4. 在当前终端输入 r 并回车可立即保存当前位置");
  RCLCPP_INFO(node->get_logger(), "5. 更改输出目录:");
  RCLCPP_INFO(node->get_logger(), "   --ros-args -p save_directory:=/abs/dir");
  RCLCPP_INFO(node->get_logger(), "========================================");
  
  rclcpp::spin(node);
  rclcpp::shutdown();
  
  return 0;
}                                                                         