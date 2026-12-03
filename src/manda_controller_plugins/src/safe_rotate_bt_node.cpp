// Copyright 2026 manda project. MIT.
//
// safe_rotate_bt_node — 行为树节点 MandaSafeRotate（三种 mode 共用一个类）
//
// ============================================================
// mode 语义
// ============================================================
//   mode="recovery"（默认）
//     阿克曼跟丢后的恢复：按 30° 步长从最小角度试起，每个候选
//       ① 旋转扫掠（manda_collision_check::sweepRotation）
//       ② 用 ComputePathToPose{use_start=true, start=假设已转到该角度的位姿}
//          向本任务 goal 规划一次
//     两者都过才真正旋转。找不到 ⇒ FAILURE，车不动。
//
//   mode="start"
//     起步对正：算"目标方位 − 当前朝向"。|差| ≤ start_trigger_deg(60°) ⇒
//     立即 SUCCESS（不做任何动作）。> 60° ⇒ 以该角度为固定转角，
//     过扫掠 + 规划预验后转一次，然后 SUCCESS。
//     每目标只执行一次（黑板 goal 变化才重置；同目标内重复 tick 直接 SUCCESS）。
//
//   mode="verify"
//     终点核验：XY ≤ xy_tolerance、|yaw| ≤ yaw_tolerance 才算成功。
//     只有"位置已在容差内、仅朝向超差"时才允许原地纠偏一次；
//     位置超差 ⇒ FAILURE（不得靠一次旋转冒充成功）。
//
// ============================================================
// 为什么不用 nav2 的 <Spin>
// ============================================================
// nav2_behavior_tree/plugins/action/spin_action.cpp 在构造函数里读 spin_dist，
// 之后每拍不再读 ⇒ <Spin spin_dist="{运行期变量}"/> 无效。
//
// ============================================================
// 单执行者保证（不允许多个控制器同时输出速度）
// ============================================================
// 优先申请底盘桥运动执行权：
//   /chassis/acquire_motion_owner {owner_name, requested_mode=4} ⇒ OWNER_SPIN
//   成功 ⇒ 只写 /cmd_vel_spin（桥此时丢弃 /cmd_vel 与 /cmd_vel_crab），
//   并用 /chassis/motion_state 确认 actual_mode==4 && mode_ready 才发 wz
//   结束/中止/halt ⇒ 零速 ×N → /chassis/release_motion_owner(return_to_mode_01)
// 服务不可用 ⇒ 降级写 /cmd_vel_nav 并明确告警（不静默混发）。
//
// ============================================================
// 旋转过程中的持续检查
// ============================================================
//   · 代价图新鲜度（默认 1.5 s）
//   · /perception_health 新鲜度（3 s）+ 任一 ERROR ⇒ 立即停车
//   · 动态障碍：每 recheck_sec(0.2 s) 用最新代价图重做"当前 yaw→目标 yaw"
//     扫掠；新出现阻挡 ⇒ 停车、该候选作废、重新选角
//   · 发了 wz 但朝向不动 > 2.5 s ⇒ 底盘未执行，停车失败
//   · 单候选硬超时 20 s
//   · halt / 目标取消 ⇒ onHalted() 零速 + 释放执行权

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <manda_motion_interfaces/msg/motion_state.hpp>
#include <manda_motion_interfaces/srv/acquire_motion_owner.hpp>
#include <manda_motion_interfaces/srv/release_motion_owner.hpp>
#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"

#include "manda_collision_check/sweep_check.hpp"
#include "manda_controller_plugins/rotate_core_logic.hpp"
#include "manda_controller_plugins/safe_rotate_search.hpp"
#include "manda_motion_interfaces/motion_permission.hpp"

namespace manda_bt
{

namespace
{
/// 解析 "[ [x,y], [x,y], ... ]"；点不足 3 个返回空表。
std::vector<manda_collision_check::Point2> parseFootprint(const std::string & text)
{
  std::vector<double> nums;
  const char * p = text.c_str();
  while (*p != '\0') {
    while (*p != '\0' &&
      !(std::isdigit(static_cast<unsigned char>(*p)) || *p == '-' || *p == '+' ||
      *p == '.'))
    {
      ++p;
    }
    if (*p == '\0') {
      break;
    }
    char * end = nullptr;
    const double v = std::strtod(p, &end);
    if (end == p) {
      ++p;
      continue;
    }
    nums.push_back(v);
    p = end;
  }
  std::vector<manda_collision_check::Point2> pts;
  for (std::size_t i = 0; i + 1 < nums.size(); i += 2) {
    pts.push_back(manda_collision_check::Point2{nums[i], nums[i + 1]});
  }
  return pts;
}

double steadyNow()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

/// 直接从 geometry_msgs 四元数取 yaw。
/// 不用 tf2::getYaw(msg)：那需要 tf2_geometry_msgs 的 fromMsg 符号，
/// 而该符号在本机 /opt 里没有可链接的实现（只在头文件声明）。
double yawFromMsg(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}
}  // namespace

class MandaSafeRotate : public BT::StatefulActionNode
{
public:
  using ComputePath = nav2_msgs::action::ComputePathToPose;
  using GoalHandle = rclcpp_action::Client<ComputePath>::GoalHandle;
  using Acquire = manda_motion_interfaces::srv::AcquireMotionOwner;
  using Release = manda_motion_interfaces::srv::ReleaseMotionOwner;
  using MotionState = manda_motion_interfaces::msg::MotionState;
  /// MotionState.owner 的 SPIN 取值（底盘 OWNER_SPIN），与 MODE_SPIN 同值
  static constexpr uint8_t kOwnerSpin = 4;

  MandaSafeRotate(const std::string & name, const BT::NodeConfiguration & config)
  : BT::StatefulActionNode(name, config)
  {
    if (!config.blackboard->get("node", node_)) {
      RCLCPP_ERROR(rclcpp::get_logger("manda_safe_rotate"),
        "黑板上没有 'node'，MandaSafeRotate 无法访问 ROS 接口");
      return;
    }
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    nav_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(
      "cmd_vel_nav", rclcpp::QoS(10));
    spin_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(
      "/cmd_vel_spin", rclcpp::QoS(10));

    // ============================================================
    // ★ 2026-12-01 架构修正：BT 节点必须自带 callback group + 本地 executor
    // ------------------------------------------------------------
    // 现场事故（可复现）：
    //   [ROTATE] 12.0 s 内未拿到执行权 ⇒ 不转（避免与 Nav2 混发）
    //   [ROTATE] 候选 +30° 规划无响应 ⇒ 跳过
    // 而同一时刻手工 `ros2 service call /chassis/acquire_motion_owner`
    // 立即返回 success=true。也就是说**请求发出去了，响应却永远不被取走**。
    //
    // 根因：Nav2 的 BT 节点（黑板上那个 `node`）本身**不被任何 executor
    // spin**，所有 BT 插件都要自己承担 spin 责任。官方就是这么写的：
    //   /opt/ros/humble/include/nav2_behavior_tree/bt_action_node.hpp:53-56
    //     callback_group_ = node_->create_callback_group(
    //         rclcpp::CallbackGroupType::MutuallyExclusive, false);  ← false!
    //     callback_group_executor_.add_callback_group(
    //         callback_group_, node_->get_node_base_interface());
    //   同文件 :261 与 :351 在 on_tick/on_wait_for_result 里
    //     callback_group_executor_.spin_some();
    // bt_service_node.hpp:54-57 / :198 完全一样。
    //
    // 旧实现用 `node_->create_client<...>(name)`（默认 callback group），
    // 响应既没人 take，`wait_for(0)` 就永远 not_ready：
    //   · acquire：等 12 s 后报“未拿到执行权”
    //   · plan 预验：3 s 后报“规划无响应 ⇒ 跳过”，于是每个候选角度都被
    //     markUsed 掉 ⇒ “无候选同时满足” ⇒ 车不动
    // 即使 costmap/odom 订阅能收到（那是被别的 executor 间接 spin 到的）
    // 也无法弥补 —— service/action 的 response 只在**本组**的 wait set 里。
    // ============================================================
    cbg_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    cbg_exec_.add_callback_group(cbg_, node_->get_node_base_interface());

    plan_cli_ = rclcpp_action::create_client<ComputePath>(
      node_, "compute_path_to_pose", cbg_);
    acquire_cli_ = node_->create_client<Acquire>(
      "/chassis/acquire_motion_owner", rmw_qos_profile_services_default, cbg_);
    release_cli_ = node_->create_client<Release>(
      "/chassis/release_motion_owner", rmw_qos_profile_services_default, cbg_);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("mode", "recovery", "recovery | start | verify"),
      BT::InputPort<std::string>("cmd_vel_topic", "cmd_vel_nav", "降级速度入口"),
      BT::InputPort<std::string>(
        "costmap_topic", "/local_costmap/costmap", "用于扫掠的代价图"),
      BT::InputPort<std::string>("global_frame", "", "留空则用代价图 frame"),
      BT::InputPort<std::string>("robot_base_frame", "base_footprint", "车体 frame"),
      BT::InputPort<std::string>(
        "footprint", "[[-0.365,-0.25],[-0.365,0.25],[0.365,0.25],[0.365,-0.25]]",
        "车体多边形（base 系）"),
      BT::InputPort<double>("spin_speed", 0.10, "旋转角速度 rad/s"),
      BT::InputPort<double>("candidate_step_deg", 30.0, "候选角度步长"),
      BT::InputPort<double>("candidate_max_deg", 150.0, "候选角度上限"),
      BT::InputPort<double>("yaw_tolerance_deg", 3.0, "到位角度容差"),
      BT::InputPort<double>("timeout_sec", 20.0, "单候选旋转硬超时"),
      BT::InputPort<double>("no_motion_timeout_sec", 2.5, "朝向不动多久判失败"),
      BT::InputPort<double>("costmap_wait_sec", 5.0, "等代价图时间"),
      BT::InputPort<double>("costmap_stale_sec", 1.5, "代价图新鲜度阈值"),
      BT::InputPort<double>("health_stale_sec", 3.0, "健康汇总新鲜度阈值"),
      BT::InputPort<double>("recheck_sec", 0.2, "动态障碍重检周期"),
      BT::InputPort<double>("mode_confirm_sec", 3.0, "0x04 确认超时"),
      BT::InputPort<double>("start_trigger_deg", 60.0, "起步旋转触发角"),
      BT::InputPort<double>("xy_tolerance", 0.03, "verify: XY 合成容差"),
      BT::InputPort<bool>("require_plan_check", true, "是否预验旋转后路径"),
      BT::InputPort<double>("plan_check_timeout_sec", 3.0, "单候选规划等待"),
      BT::InputPort<bool>("require_owner", true, "是否申请 OWNER_SPIN"),
      BT::InputPort<bool>(
        "allow_degraded_owner", false,
        "执行权获取失败时是否允许降级写 cmd_vel_topic（仅调试；生产必须 false）"),
      BT::InputPort<double>("timeout_pad_sec", 8.0, "角度超时附加余量"),
      BT::InputPort<double>("min_timeout_sec", 6.0, "角度超时下限"),
      BT::InputPort<double>("max_timeout_sec", 60.0, "角度超时上限"),
      BT::InputPort<double>("settle_sec", 0.8, "终点核验前的最短静稳时间"),
      BT::InputPort<double>("settle_timeout_sec", 12.0,
        "终点核验前等底盘停稳的额外预算（含新订阅 DDS 发现）"),
      BT::InputPort<double>("stable_lin_vel", 0.01, "判停稳的线速度阈值"),
      BT::InputPort<double>("stable_ang_vel", 0.02, "判停稳的角速度阈值"),
      BT::InputPort<std::string>("odom_topic", "/odom_wheel", "判停稳用的里程计"),
      BT::InputPort<int>("max_rotations_per_goal", 2, "每目标旋转次数预算"),
      BT::OutputPort<double>("rotated_deg", "本次实际转角（度）"),
      BT::OutputPort<double>("xy_err_m", "verify: XY 合成误差"),
      BT::OutputPort<double>("yaw_err_deg", "verify: yaw 最短误差(度)"),
    };
  }

  BT::NodeStatus onStart() override
  {
    if (!node_) {
      return BT::NodeStatus::FAILURE;
    }
    t_start_node_ = steadyNow();
    readParams();

    if (!loadGoal()) {
      RCLCPP_ERROR(node_->get_logger(), "[ROTATE:%s] 黑板上没有 goal", mode_.c_str());
      return BT::NodeStatus::FAILURE;
    }

    const GoalKey key{goal_.pose.position.x, goal_.pose.position.y,
      yawFromMsg(goal_.pose.orientation), true};
    if (!sameGoal(key, last_goal_) || !rot_used_valid_) {
      // ★ 新目标 / 抢占：清掉上一条任务的旋转预算与残留执行权，
      //   否则旧 token 会把 /cmd_vel 通道一直占着（OWNER_SPIN 期间
      //   Nav2 的 /cmd_vel 被桥丢弃）。
      if (owner_acquired_ && owner_token_ != 0) {
        releaseTokenInBackground(owner_token_, "新目标抢占");
        RCLCPP_WARN(node_->get_logger(),
          "[ROTATE:%s] 目标已切换 ⇒ 释放上一条任务的 OWNER_SPIN token=%u",
          mode_.c_str(), owner_token_);
      }
      owner_acquired_ = false;
      owner_token_ = 0;
      owner_request_sent_ = false;
      release_future_ = {};
      last_goal_ = key;
      rotations_used_ = 0;
      rot_used_valid_ = true;
      stable_count_ = 0;
      RCLCPP_INFO(node_->get_logger(),
        "[ROTATE:%s] 新目标锁存：(%.2f, %.2f, %+.1f°) 旋转预算重置为 %zu",
        mode_.c_str(), key.x, key.y, rad2deg(key.yaw), max_rotations_);
    }

    if (mode_ == "start") {
      return startStartAlign();
    }
    if (mode_ == "verify") {
      return startVerify();
    }
    if (mode_ == "check_only") {
      return startCheckOnly();
    }
    return startRecovery();
  }

  /// mode="check_only"：**只读**判断"是否已经在目标容差内"，绝不动车。
  ///
  /// ★ 2026-11-30 现场事故（19:57、19:58，连续两次）：
  ///   车已经停在目标上（AMCL 与目标差 2 cm / 0.1°），再发同一个目标时：
  ///     HybridPlanner: failed to create plan, no valid path found.
  ///     Planning algorithm HybridPlanner failed to generate a valid path
  ///   ⇒ RecoveryNode 反复重规划，`恢复次数` 计数一路涨到 11，车一步不动，
  ///     15 s 后 ABORTED。
  ///   根因是 SmacPlannerHybrid 的 minimum_turning_radius=0.5 m：
  ///   起点与终点相距 2 cm（远小于 R_min）时 Dubin 曲线生成不出可行路径。
  ///
  ///   这不是"规划器参数没调好"，而是**根本不该规划**：
  ///   已经在容差内，任务在语义上已经完成了。
  ///   所以把它放在 BT 最外层的 Fallback 里当短路门：
  ///     在容差内 → SUCCESS（整棵树成功，不规划、不动车）
  ///     不在容差内 → FAILURE（Fallback 继续走正常导航）
  BT::NodeStatus startCheckOnly()
  {
    auto_select_ = false;
    if (!readPose()) {
      if (steadyNow() - t_start_node_ > 3.0) {
        RCLCPP_WARN(node_->get_logger(),
          "[ROTATE:check_only] 3 s 内取不到位姿 ⇒ 判不在容差内，交给正常导航");
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }
    double gx = 0.0;
    double gy = 0.0;
    double gyaw = 0.0;
    if (!goalInGlobalFrame(gx, gy, gyaw)) {
      RCLCPP_WARN(node_->get_logger(),
        "[ROTATE:check_only] 目标无法转换到 %s（源 frame=%s）⇒ 交给正常导航",
        global_frame_.c_str(), goal_.header.frame_id.c_str());
      return BT::NodeStatus::FAILURE;
    }
    prec_ = checkPrecision(
      pose_x_, pose_y_, pose_yaw_, gx, gy, gyaw,
      xy_tol_, deg2rad(yaw_tol_deg_));
    setOutput("xy_err_m", prec_.xy_err);
    setOutput("yaw_err_deg", prec_.yaw_err_deg);
    if (decidePrecisionAction(prec_) == PrecisionAction::kAccept) {
      RCLCPP_INFO(node_->get_logger(),
        "[ROTATE:check_only] 已在目标容差内（%s）⇒ 跳过规划与行驶，直接成功",
        precisionToString(prec_, xy_tol_, yaw_tol_deg_).c_str());
      phase_ = Phase::kDone;
      return BT::NodeStatus::SUCCESS;
    }
    RCLCPP_INFO(node_->get_logger(),
      "[ROTATE:check_only] 未达容差（%s）⇒ 交给正常导航",
      precisionToString(prec_, xy_tol_, yaw_tol_deg_).c_str());
    return BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus onRunning() override
  {
    if (!node_) {
      return BT::NodeStatus::FAILURE;
    }
    const BT::NodeStatus st = tickImpl();
    if (st == BT::NodeStatus::FAILURE) {
      // ★ 2026-12-01：BT.CPP v3 的 StatefulActionNode 返回 FAILURE 时
      //   **不会**再调 onHalted()，所以任何“已持有 token 后走 FAILURE”
      //   的路径都会把执行权泄在底盘里（现场曾残留 owner=4 token=5，
      //   之后每次申请都被自己挡住）。统一在这里收尾。
      stopAndReleaseIfHeld("tick FAILURE");
    }
    return st;
  }

  void onHalted() override
  {
    // halt / 取消 / 抢占：同一条收尾路径（零速 + 释放自身 token + 复位）
    stopAndReleaseIfHeld("halt/取消");
  }

  // ============================================================
  // 统一收尾：任何退出路径都必须走这里
  // ------------------------------------------------------------
  // 保证三件事：
  //   ① 先发零速（多拍，覆盖 velocity_smoother / 桥的排队帧）
  //   ② 只释放**自己**的 token（owner_acquired_ && owner_token_ != 0）
  //      —— 别人持有的 token 一律不碰（禁止“自动释放未知 token”自愈）
  //   ③ 释放后由后台线程确认底盘回到 owner==0 且 actual_mode==0x01
  // 全程不阻塞 tree tick（nav2 BtActionServer 是单线程 executor，
  // 在 tick 里 wait_for service 会自锁）。
  // ============================================================
  void stopAndReleaseIfHeld(const char * why)
  {
    publishStop();
    publishStop();
    publishStop();

    const uint32_t token = owner_token_;
    const bool held = owner_acquired_ && token != 0;
    if (held) {
      releaseTokenInBackground(token, why);
    }
    // 先复位标志：避免随后的 onHalted 重复释放
    owner_acquired_ = false;
    owner_token_ = 0;
    owner_request_sent_ = false;
    acquire_sent_at_ = 0.0;
    mode_confirmed_ = false;
    phase_ = Phase::kDone;

    RCLCPP_WARN(node_->get_logger(),
      "[ROTATE:%s] %s ⇒ 已发零速；%s",
      mode_.c_str(), why,
      held ? "OWNER_SPIN token 在后台释放并确认回 0x01" : "未持有执行权，无需释放");
  }

private:
  enum class Phase
  {
    kDone,
    kWaitCostmap,
    kWaitTf,
    kAcquireOwner,
    kPlanning,
    kConfirmMode,
    kRotating,
    kStopping,
    kReleaseOwner,
    kWaitSettle,
  };

  // ------------------------------------------------------------------ 参数
  void readParams()
  {
    getInput("mode", mode_);
    getInput("cmd_vel_topic", cmd_topic_);
    getInput("costmap_topic", costmap_topic_);
    getInput("global_frame", global_frame_);
    if (global_frame_.empty()) {
      // 与 local_costmap 的 global_frame 保持一致（param_manda.yaml:910）。
      // 不能等代价图 header 才知道：start/verify 在不需要旋转时
      // 根本不该依赖代价图（否则代价图一慢就整条任务失败）。
      global_frame_ = "odom_combined";
    }
    getInput("robot_base_frame", base_frame_);
    getInput("footprint", footprint_text_);
    getInput("spin_speed", spin_speed_);
    getInput("candidate_step_deg", step_deg_);
    getInput("candidate_max_deg", max_deg_);
    getInput("yaw_tolerance_deg", yaw_tol_deg_);
    getInput("timeout_sec", timeout_sec_);
    getInput("no_motion_timeout_sec", no_motion_timeout_);
    getInput("costmap_wait_sec", costmap_wait_sec_);
    getInput("costmap_stale_sec", costmap_stale_sec_);
    getInput("health_stale_sec", health_stale_sec_);
    getInput("recheck_sec", recheck_sec_);
    getInput("mode_confirm_sec", mode_confirm_sec_);
    getInput("start_trigger_deg", start_trigger_deg_);
    getInput("xy_tolerance", xy_tol_);
    getInput("require_plan_check", require_plan_check_);
    getInput("plan_check_timeout_sec", plan_timeout_);
    getInput("require_owner", require_owner_);
    getInput("allow_degraded_owner", allow_degraded_owner_);
    getInput("timeout_pad_sec", timeout_pad_);
    getInput("min_timeout_sec", min_timeout_);
    getInput("max_timeout_sec", max_timeout_);
    getInput("settle_sec", settle_sec_);
    getInput("settle_timeout_sec", settle_timeout_sec_);
    getInput("stable_lin_vel", stable_lin_vel_);
    getInput("stable_ang_vel", stable_ang_vel_);
    getInput("odom_topic", odom_topic_);
    int budget = static_cast<int>(max_rotations_);
    getInput("max_rotations_per_goal", budget);
    if (budget > 0) {
      max_rotations_ = static_cast<std::size_t>(budget);
    }

    if (spin_speed_ <= 0.0) {spin_speed_ = 0.10;}
    if (yaw_tol_deg_ <= 0.0) {yaw_tol_deg_ = 3.0;}
    if (recheck_sec_ < 0.05) {recheck_sec_ = 0.05;}
    sanityTimeoutParams();

    if (mode_ != "recovery" && mode_ != "start" && mode_ != "verify" &&
      mode_ != "check_only")
    {
      RCLCPP_ERROR(node_->get_logger(), "[ROTATE] 未知 mode=%s", mode_.c_str());
    }

    footprint_ = parseFootprint(footprint_text_);
    if (footprint_.size() < 3) {
      RCLCPP_ERROR(node_->get_logger(), "[ROTATE] footprint 解析失败: %s",
        footprint_text_.c_str());
    }
    ensureSubscriptions();
  }

  void ensureSubscriptions()
  {
    if (!costmap_sub_ || costmap_topic_ != sub_costmap_topic_) {
      costmap_sub_.reset();
      sub_costmap_topic_ = costmap_topic_;
      costmap_.reset();
      costmap_stamp_ = -1.0;
      costmap_recv_count_ = 0;
      RCLCPP_INFO(node_->get_logger(),
        "[ROTATE:%s] 为本 BT 节点创建代价图订阅: %s",
        mode_.c_str(), costmap_topic_.c_str());
      costmap_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
        costmap_topic_,
        rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
          costmap_ = msg;
          costmap_stamp_ = steadyNow();
          costmap_dirty_ = true;
          if (costmap_recv_count_++ == 0) {
            RCLCPP_INFO(node_->get_logger(),
              "[ROTATE:%s] 代价图首帧到达 %s frame=%s %ux%u",
              mode_.c_str(), costmap_topic_.c_str(),
              msg->header.frame_id.c_str(),
              msg->info.width, msg->info.height);
          }
        },
        subOpts());
    }
    if (!health_sub_) {
      health_sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/perception_health", rclcpp::QoS(10),
        [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
          health_stamp_ = steadyNow();
          health_ever_ = true;
          health_bad_ = false;
          health_bad_name_.clear();
          for (const auto & st : msg->status) {
            if (st.level >= diagnostic_msgs::msg::DiagnosticStatus::ERROR) {
              health_bad_ = true;
              health_bad_name_ = st.name + ":" + st.message;
              break;
            }
          }
        },
        subOpts());
    }
    if (!odom_sub_ || odom_topic_ != sub_odom_topic_) {
      sub_odom_topic_ = odom_topic_;
      odom_stamp_ = -1.0;
      odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        sub_odom_topic_, rclcpp::QoS(20),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          odom_stamp_ = steadyNow();
          odom_vx_ = msg->twist.twist.linear.x;
          odom_vy_ = msg->twist.twist.linear.y;
          odom_wz_ = msg->twist.twist.angular.z;
          if (std::abs(odom_vx_) <= stable_lin_vel_ &&
            std::abs(odom_vy_) <= stable_lin_vel_ &&
            std::abs(odom_wz_) <= stable_ang_vel_)
          {
            ++stable_count_;
          } else {
            stable_count_ = 0;
          }
        },
        subOpts());
    }
    if (!state_sub_) {
      state_sub_ = node_->create_subscription<MotionState>(
        "/chassis/motion_state", rclcpp::QoS(20),
        [this](MotionState::ConstSharedPtr msg) {
          state_stamp_ = steadyNow();
          state_mode_ = msg->actual_mode;
          state_stage_ = msg->stage;
          state_ready_ = msg->mode_ready;
          state_owner_ = msg->owner;
          state_owner_token_ = msg->owner_token;
          state_switch_ = msg->switch_in_progress;
          state_estop_ = msg->estop;
          state_remote_ = msg->remote_override;
        },
        subOpts());
    }
    // ★ 2026-12-02：运动保护状态（锁存后禁止申请执行权/继续旋转）
    if (!guard_status_sub_) {
      auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
      guard_ready_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/motion_guard/ready", qos,
        [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
          guard_ready_.store(msg->data);
        },
        subOpts());
      guard_status_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/motion_guard/status", qos,
        [this](std_msgs::msg::String::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(guard_mutex_);
          guard_status_seen_ = true;
          guard_status_text_ = msg->data;
          guard_status_stamp_ = steadyNow();
          guard_latch_.observe(true, guard_status_text_, guard_ready_.load());
        },
        subOpts());
    }
  }

  bool loadGoal()
  {
    return config().blackboard->get("goal", goal_);
  }

  /// 本插件所有订阅都必须挂在 cbg_ 上。
  ///
  /// ★ 2026-12-01：Nav2 的 BT 节点（黑板上的 `node`）**从不被任何 executor
  ///   spin** —— 官方注释就是 "A regular, non-spinning ROS node"
  ///   （nav2_behavior_tree/bt_action_server.hpp:214），且
  ///   bt_action_server_impl.hpp 里 client_node_ 从未 add_node 到任何 executor。
  ///   所以：
  ///     · TF 能用，是因为 tf2_ros::TransformListener 默认自己开线程 spin；
  ///     · 订阅/service/action 的响应则完全没有人为我们 spin，
  ///       必须本插件自带 callback group + 本地 executor（Nav2 官方
  ///       BtActionNode / BtServiceNode 就是这么做的）。
  ///   把订阅也放进 cbg_，本节点就完全不依赖外部是否 spin。
  rclcpp::SubscriptionOptions subOpts() const
  {
    rclcpp::SubscriptionOptions o;
    o.callback_group = cbg_;
    return o;
  }

  /// 推进本节点自己的 callback group。
  /// service/action 的响应只在所属 callback group 的 wait set 里被 take，
  /// 而 Nav2 的 BT 节点不由任何 executor spin ⇒ 必须自己来（每 tick 一次）。
  void spinOwnerClients()
  {
    cbg_exec_.spin_some(std::chrono::milliseconds(0));
  }

  // ------------------------------------------------------------------ 三模式入口
  BT::NodeStatus startStartAlign()
  {
    // ★ 顺序很关键（2026-11-30 现场修复）：
    //   原实现在判定航向差之前就要求"新鲜代价图"，于是
    //     /local_costmap/costmap 暂时没有发布者
    //   就变成 "拒绝盲转" ⇒ 整个 NavigateToPose 立刻 ABORTED。
    //   现场表现：RViz 点目标毫无反应（日志 `2.0 s 内无新鲜代价图`）。
    //   但航向差 ≤ 60° 时**根本不需要旋转**，也就不需要代价图。
    //   所以：先取位姿 → 算航向差 → 只有真要转时才要求代价图。
    auto_select_ = false;
    if (!readPose()) {
      if (steadyNow() - t_start_node_ > 3.0) {
        RCLCPP_ERROR(node_->get_logger(),
          "[ROTATE:start] 3 s 内取不到位姿 %s→%s ⇒ 无法校验起步方向，判失败",
          global_frame_.c_str(), base_frame_.c_str());
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }
    return decideStartAlign();
  }

  /// 起步方向判定（已在 stepWaitTf 里拿到位姿与新鲜代价图之后调用）。
  BT::NodeStatus decideStartAlign()
  {
    double gx = 0.0;
    double gy = 0.0;
    double gyaw = 0.0;
    if (!goalInGlobalFrame(gx, gy, gyaw)) {
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:start] 目标位姿无法转换到 %s（源 frame=%s）⇒ 判失败",
        global_frame_.c_str(), goal_.header.frame_id.c_str());
      return BT::NodeStatus::FAILURE;
    }
    const double bearing = std::atan2(gy - pose_y_, gx - pose_x_);
    const double err = normRad(bearing - pose_yaw_);

    // ★ 2026-11-30：已经在目标容差内时不做起步旋转。
    //   现场事故（19:57）：车经前一轮已停在 (1.30, 2.29)，新目标 (1.26, 2.31)
    //   只差 4 cm，但 bearing 与实际朝向差 60.2° > start_trigger_deg(60°)
    //   ⇒ 判定"需要起步旋转" ⇒ 代价图恰好不新鲜 ⇒ 立刻 FAILURE ⇒ ABORTED。
    //   语义上这是错的：起点旋转的目的是"朝目标方向起步"，人已经在终点，
    //   没有可走的路径，朝向应交给 controller / 终点核验处理。
    const double goal_dist = std::hypot(gx - pose_x_, gy - pose_y_);
    if (goal_dist <= xy_tol_) {
      RCLCPP_INFO(node_->get_logger(),
        "[ROTATE:start] 已在目标容差内（距目标 %.3f m ≤ %.3f m）⇒ 跳过起步旋转，"
        "朝向交由控制器/终点核验处理（航向差 %+.1f°）",
        goal_dist, xy_tol_, rad2deg(err));
      phase_ = Phase::kDone;
      return BT::NodeStatus::SUCCESS;
    }

    if (!startAlignNeeded(err, deg2rad(start_trigger_deg_))) {
      // ★ 2026-12-01：航向差不大，也可能必须转。
      //   现场（20:07）：车朝向 88.6°（正北），前方 0.30 m 处即是膨胀层，
      //   而 minimum_turning_radius=0.50 m 且 Smac 用 DUBIN（不能倒车）
      //   ⇒ 前进转弯的弧线根本伸不出去，规划器直接报
      //     HybridPlanner: failed to create plan, no valid path found.
      //   而此刻航向差只有 52.4° ≤ 60°，本节点判"无需起步旋转"就放行了，
      //   等于把一辆车头顶着墙的阿克曼车直接丢给规划器。
      //
      //   判据改成**完整车体轮廓平移扫掠**（不再用中心线采样）：
      //   沿车头方向平移 rot_min_clear_，整条车体都不能压到 lethal/未知。
      //   不改动 60°/10° 阈值 —— 这只是在原条件之外补一条几何必要的安全条件。
      std::string why;
      if (frontTraversable(pose_yaw_, rot_min_clear_, why)) {
        RCLCPP_INFO(node_->get_logger(),
          "[ROTATE:start] 航向差 %+.1f° ≤ %.0f° 且车体沿车头前进 %.2f m 无阻挡"
          "（%s）⇒ 无需起步旋转",
          rad2deg(err), start_trigger_deg_, rot_min_clear_, why.c_str());
        phase_ = Phase::kDone;
        return BT::NodeStatus::SUCCESS;
      }
      RCLCPP_WARN(node_->get_logger(),
        "[ROTATE:start] 航向差仅 %+.1f° ≤ %.0f°，但车体无法沿车头前进 %.2f m"
        "（R_min=%.2f m，DUBIN 不能倒车）⇒ 改为先原地转向搜索。原因：%s",
        rad2deg(err), start_trigger_deg_, rot_min_clear_, rot_min_clear_,
        why.c_str());
      // 走与 recovery 相同的候选搜索：每个角度先做旋转扫掠，
      // 再用 ComputePathToPose(start=假设位姿) 预验旋转后能否规划，
      // 两个都通过才真正下发 wz。auto_select_ 由 beginPlanOrRotate 读取。
      auto_select_ = true;
    }
    if (!canRotateAgain(rotations_used_, max_rotations_)) {
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:start] 需要旋转，但本目标预算已用尽（%zu/%zu）"
        "⇒ 判失败（不允许绕过扫掠交给 RotationShim）",
        rotations_used_, max_rotations_);
      return BT::NodeStatus::FAILURE;
    }
    // ★ 2026-11-30：代价图暂时没到不能立即判死。
    //   本节点在 onStart() 里同步走过 readParams()->ensureSubscriptions()，
    //   订阅可能刚建好、第一帧还在路上（transient_local 通常瞬时到达，
    //   但系统负载 9~10 时会延后）。原实现直接 FAILURE 会让整个
    //   NavigateToPose 在没有任何尝试的情况下 ABORTED。
    //   改为：切到 kWaitCostmap，用 costmap_wait_sec_ 预算等它。
    if (!costmapFresh()) {
      if (steadyNow() - t_start_node_ < costmap_wait_sec_) {
        RCLCPP_WARN(node_->get_logger(),
          "[ROTATE:start] 航向差 %.1f° 需要旋转，代价图尚未就绪 ⇒ 等待最多 %.1f s"
          "（不判失败）",
          rad2deg(err), costmap_wait_sec_);
        phase_ = Phase::kWaitCostmap;
        t_phase_ = steadyNow();
        return BT::NodeStatus::RUNNING;
      }
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:start] 航向差 %.1f° 需要旋转，但 %.1f s 内代价图仍不新鲜 ⇒ 判失败",
        rad2deg(err), costmap_wait_sec_);
      return BT::NodeStatus::FAILURE;
    }
    if (!healthOk()) {
      // 健康故障（含"从未收到健康汇总"）时必须停车，不得旋转。
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:start] 航向差 %.1f° 需要旋转，但健康检查未通过"
        "（health_age=%.1fs bad=%s）⇒ 判失败",
        rad2deg(err),
        health_stamp_ < 0.0 ? -1.0 : steadyNow() - health_stamp_,
        health_bad_ ? health_bad_name_.c_str() : "none");
      return BT::NodeStatus::FAILURE;
    }

    // 航向差超过触发阈值：优先用"朝目标方位"的固定转角；若因前方不可通行
    // 进来（auto_select_=true），则交给候选搜索。60°/10° 阈值不变。
    double delta = std::clamp(rad2deg(err), -max_deg_, max_deg_);
    if (auto_select_) {
      RCLCPP_WARN(node_->get_logger(),
        "[ROTATE:start] 按候选搜索决定转角（步长 %.0f°，上限 %.0f°，"
        "每个角度都做旋转扫掠 + 旋转后规划预验）；朝目标方位为 %+.1f°",
        step_deg_, max_deg_, delta);
    } else {
      RCLCPP_WARN(node_->get_logger(),
        "[ROTATE:start] 航向差 %+.1f° > %.0f° ⇒ 起步旋转 %+.1f°",
        rad2deg(err), start_trigger_deg_, delta);
      fixed_delta_deg_ = delta;
    }
    used_.clear();
    phase_ = Phase::kAcquireOwner;
    t_phase_ = steadyNow();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus startRecovery()
  {
    if (!canRotateAgain(rotations_used_, max_rotations_)) {
      RCLCPP_WARN(node_->get_logger(),
        "[ROTATE:recovery] 本目标旋转预算已用尽（%zu/%zu）⇒ 不转",
        rotations_used_, max_rotations_);
      return BT::NodeStatus::FAILURE;
    }
    auto_select_ = true;
    return beginRotationFlow();
  }

  BT::NodeStatus startVerify()
  {
    // 先等底盘停稳（只用 /odom_wheel），停稳后再测 XY/yaw。
    // 代价图只在"确实需要纠偏"时才要求 —— 已达标的目标不该被代价图拦下。
    auto_select_ = false;
    stable_count_ = 0;
    phase_ = Phase::kWaitSettle;
    t_phase_ = steadyNow();
    return BT::NodeStatus::RUNNING;
  }

  /// 终点精度决策：测量 → 判定 → （仅朝向超差时）装配一次纠偏旋转。
  BT::NodeStatus stepVerifyDecide()
  {
    if (!readPose()) {
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:verify] 读不到位姿 %s→%s ⇒ 无法核验",
        global_frame_.c_str(), base_frame_.c_str());
      return BT::NodeStatus::FAILURE;
    }
    double gx = 0.0;
    double gy = 0.0;
    double gyaw = 0.0;
    if (!goalInGlobalFrame(gx, gy, gyaw)) {
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:verify] 目标位姿无法转换到 %s（源 frame=%s）⇒ 判失败",
        global_frame_.c_str(), goal_.header.frame_id.c_str());
      return BT::NodeStatus::FAILURE;
    }
    prec_ = checkPrecision(
      pose_x_, pose_y_, pose_yaw_, gx, gy, gyaw,
      xy_tol_, deg2rad(yaw_tol_deg_));
    setOutput("xy_err_m", prec_.xy_err);
    setOutput("yaw_err_deg", prec_.yaw_err_deg);

    const auto action = decidePrecisionAction(prec_);
    RCLCPP_INFO(node_->get_logger(), "[ROTATE:verify] %s ⇒ %s",
      precisionToString(prec_, xy_tol_, yaw_tol_deg_).c_str(),
      precisionActionName(action));

    if (action == PrecisionAction::kAccept) {
      phase_ = Phase::kDone;
      return BT::NodeStatus::SUCCESS;
    }
    if (action == PrecisionAction::kReject) {
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:verify] 位置超差 %.3f m > %.3f m ⇒ 判失败（不用旋转冒充成功）",
        prec_.xy_err, xy_tol_);
      return BT::NodeStatus::FAILURE;
    }
    // ---- 仅朝向超差 ----
    if (!canRotateAgain(rotations_used_, max_rotations_)) {
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:verify] 朝向超差 %+.1f° 且旋转预算用尽 ⇒ 判失败",
        prec_.yaw_err_deg);
      return BT::NodeStatus::FAILURE;
    }
    if (!costmapFresh()) {
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:verify] 朝向超差但代价图不新鲜 ⇒ 不做纠偏，判失败");
      return BT::NodeStatus::FAILURE;
    }
    if (!healthOk()) {
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:verify] 朝向超差但健康检查未通过 ⇒ 不做纠偏，判失败");
      return BT::NodeStatus::FAILURE;
    }
    std::string why;
    if (!checkRotationSafe(pose_yaw_, normRad(pose_yaw_ + prec_.yaw_err), why)) {
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:verify] 朝向超差但旋转扫掠不通过 ⇒ 判失败：%s", why.c_str());
      return BT::NodeStatus::FAILURE;
    }

    RCLCPP_WARN(node_->get_logger(),
      "[ROTATE:verify] 仅朝向超差 %+.1f° ⇒ 原地纠偏（扫掠通过：%s）",
      prec_.yaw_err_deg, why.c_str());

    fixed_delta_deg_ = prec_.yaw_err_deg;
    used_.clear();
    phase_ = Phase::kAcquireOwner;
    t_phase_ = steadyNow();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus beginRotationFlow()
  {
    used_.clear();
    plan_send_future_ = {};
    plan_result_future_ = {};
    goal_handle_.reset();
    stop_ticks_ = 0;
    yaw_moved_ = false;
    last_recheck_ = 0.0;
    costmap_dirty_ = true;
    // ★ 2026-12-01：这里**不能**无条件清 token。
    //   旧实现直接 owner_token_=0 / owner_acquired_=false，一旦本函数在
    //   "已持有执行权"之后被再次走到（例如 recovery 回到 kPlanning 后
    //   重新选角），token 就从内存里丢掉 → 之后无法释放 → 底盘残留
    //   owner=4 把下一次旋转挡死（现场实测 token=5 残留）。
    //   只有"从未申请/已确认释放"的状态才需要复位。
    if (!owner_acquired_) {
      owner_token_ = 0;
      owner_request_sent_ = false;
      acquire_sent_at_ = 0.0;
    }
    mode_confirmed_ = false;
    phase_ = Phase::kWaitCostmap;
    t_phase_ = steadyNow();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus tickImpl()
  {
    // ★ 推进本节点自己的 callback group：service / action 的响应
    //   只会在所属 callback group 的 wait set 里被 take。
    spinOwnerClients();
    switch (phase_) {
      case Phase::kWaitCostmap: return stepWaitCostmap();
      case Phase::kWaitTf: return stepWaitTf();
      case Phase::kAcquireOwner: return stepAcquireOwner();
      case Phase::kPlanning: return stepPlanning();
      case Phase::kConfirmMode: return stepConfirmMode();
      case Phase::kRotating: return stepRotating();
      case Phase::kStopping: return stepStopping();
      case Phase::kReleaseOwner: return stepReleaseOwner();
      case Phase::kWaitSettle: return stepWaitSettle();
      case Phase::kDone: break;
    }
    return BT::NodeStatus::RUNNING;
  }

  // ------------------------------------------------------------------ 阶段实现
  BT::NodeStatus stepWaitCostmap()
  {
    if (costmapFresh()) {
      if (global_frame_.empty()) {
        global_frame_ = costmap_->header.frame_id;
      }
      RCLCPP_INFO(node_->get_logger(), "[ROTATE:%s] 代价图就绪 %s frame=%s",
        mode_.c_str(), costmap_topic_.c_str(), global_frame_.c_str());
      phase_ = Phase::kWaitTf;
      t_phase_ = steadyNow();
      return BT::NodeStatus::RUNNING;
    }
    if (steadyNow() - t_phase_ > costmap_wait_sec_) {
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:%s] %.1f s 内无新鲜代价图 ⇒ 拒绝盲转", mode_.c_str(),
        costmap_wait_sec_);
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus stepWaitTf()
  {
    if (!readPose()) {
      if (steadyNow() - t_phase_ > costmap_wait_sec_) {
        RCLCPP_ERROR(node_->get_logger(), "[ROTATE:%s] 取不到位姿 ⇒ 拒绝盲转",
          mode_.c_str());
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }
    start_x_ = pose_x_;
    start_y_ = pose_y_;
    start_yaw_ = pose_yaw_;
    last_yaw_ = pose_yaw_;

    if (mode_ == "start") {
      return decideStartAlign();
    }
    if (mode_ == "verify") {
      stable_count_ = 0;
      phase_ = Phase::kWaitSettle;
      t_phase_ = steadyNow();
      return BT::NodeStatus::RUNNING;
    }

    if (!owner_acquired_ && require_owner_) {
      phase_ = Phase::kAcquireOwner;
      t_phase_ = steadyNow();
      return BT::NodeStatus::RUNNING;
    }
    return beginPlanOrRotate();
  }

  BT::NodeStatus beginPlanOrRotate()
  {
    if (!auto_select_) {
      if (!sweepOk(fixed_delta_deg_)) {
        RCLCPP_ERROR(node_->get_logger(),
          "[ROTATE:%s] 固定转角 %+.1f° 扫掠未通过 ⇒ 不转", mode_.c_str(),
          fixed_delta_deg_);
        return BT::NodeStatus::FAILURE;
      }
      candidate_deg_ = fixed_delta_deg_;
      return beginRotation();
    }

    const double gx = goal_.pose.position.x;
    const double gy = goal_.pose.position.y;
    const int prefer = preferSignFromBearing(
      normRad(std::atan2(gy - pose_y_, gx - pose_x_) - pose_yaw_));
    candidates_ = buildRotateCandidates(step_deg_, max_deg_, prefer);
    if (candidates_.empty()) {
      RCLCPP_ERROR(node_->get_logger(), "[ROTATE] 候选表为空（参数非法）");
      return BT::NodeStatus::FAILURE;
    }
    used_.assign(candidates_.size(), false);
    RCLCPP_INFO(node_->get_logger(), "[ROTATE] 候选角度(度): %s 优先=%s",
      rotateCandidatesToString(candidates_).c_str(),
      prefer > 0 ? "正转" : (prefer < 0 ? "反转" : "任意"));
    phase_ = Phase::kPlanning;
    t_phase_ = steadyNow();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus stepAcquireOwner()
  {
    // ★ 2026-12-02：锁存/保护未就绪时不得申请执行权，也不得降级写速度。
    if (guardMotionDenied()) {
      publishStop();
      publishStop();
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:%s] 运动保护已锁存/未就绪（%s）⇒ 不申请 OWNER_SPIN，判失败",
        mode_.c_str(), guardStatusText().c_str());
      return BT::NodeStatus::FAILURE;
    }
    if (!owner_request_sent_) {
      // ---- 前置守卫：底盘已被**别人**持有 0x04 时，不抢也不替人释放 ----
      // 只读观察 /chassis/motion_state。注意 actual_mode==4 也可能是
      // 本节点上一次任务残留（那种情况已由 stopAndReleaseIfHeld 负责释放，
      // 不允许在这里“猜”着释放 —— 猜错会抢掉 CrabToPose 或人工的执行权）。
      if (state_owner_ == kOwnerSpin && !owner_acquired_) {
        RCLCPP_ERROR(node_->get_logger(),
          "[ROTATE] 底盘当前已被 OWNER_SPIN 持有（token=%u, mode_ready=%d）"
          "但与本次请求无关 ⇒ 不抢执行权，本节点判失败。\n"
          "  若确认是本工程上次异常退出的残留，请人工释放：\n"
          "    ros2 service call /chassis/release_motion_owner "
          "manda_motion_interfaces/srv/ReleaseMotionOwner \"{token: %u, "
          "return_to_mode_01: true}\"",
          state_owner_token_, static_cast<int>(state_ready_), state_owner_token_);
        return BT::NodeStatus::FAILURE;
      }
      if (!acquire_cli_->service_is_ready()) {
        if (steadyNow() - t_phase_ > mode_confirm_sec_) {
          if (allow_degraded_owner_) {
            RCLCPP_WARN(node_->get_logger(),
              "[ROTATE] acquire_motion_owner 不可用 ⇒ 按 allow_degraded_owner 降级写 %s"
              "（仅调试；生产配置禁止）", cmd_topic_.c_str());
            require_owner_ = false;
            return beginPlanOrRotate();
          }
          RCLCPP_ERROR(node_->get_logger(),
            "[ROTATE] acquire_motion_owner 在 %.1f s 内不可用（服务未发现）⇒ 不转"
            "（避免与 Nav2 混发速度）", mode_confirm_sec_);
          return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
      }
      auto req = std::make_shared<Acquire::Request>();
      req->owner_name = "nav2_recovery_rotate";
      req->requested_mode = MotionState::MODE_SPIN;
      req->lease_sec = std::max(30.0, max_timeout_ * 1.5);
      owner_future_ = acquire_cli_->async_send_request(req).future;
      owner_request_sent_ = true;
      acquire_sent_at_ = steadyNow();
      t_phase_ = acquire_sent_at_;
      RCLCPP_INFO(node_->get_logger(),
        "[ROTATE] 申请 0x04 执行权（owner=nav2_recovery_rotate lease=%.0f s）",
        req->lease_sec);
      return BT::NodeStatus::RUNNING;
    }

    if (owner_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      // 申请预算：底盘侧 acquire 的语义是“授予执行权 + 开始切 0x04”，
      // 内部要先主动停车、确认停稳、再发模式命令，负载 9~10 时 > 3 s。
      // 这里给 12 s；超时即判失败，**不做任何自动释放/重试**。
      const double owner_wait = std::max(mode_confirm_sec_, 12.0);
      if (steadyNow() - t_phase_ > owner_wait) {
        RCLCPP_ERROR(node_->get_logger(),
          "[ROTATE] %.1f s 内未收到 acquire 响应（服务已发现、请求已发出）"
          "⇒ 判失败不转。\n"
          "  区分方法：看 /chassis/acquire_motion_owner 是否有对应日志；\n"
          "  有请求无响应 = 响应丢失 / 底盘执行权被占；无请求 = 客户端未送达。\n"
          "  当前底盘：owner=%u token=%u actual_mode=%d stage=%d mode_ready=%d",
          owner_wait, static_cast<unsigned>(state_owner_), state_owner_token_,
          static_cast<int>(state_mode_), static_cast<int>(state_stage_),
          static_cast<int>(state_ready_));
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }

    const double rtt = steadyNow() - acquire_sent_at_;
    const auto res = owner_future_.get();
    owner_future_ = {};
    owner_request_sent_ = false;
    if (!res || !res->success) {
      if (allow_degraded_owner_) {
        RCLCPP_WARN(node_->get_logger(),
          "[ROTATE] 申请 0x04 执行权被拒：%s ⇒ 按 allow_degraded_owner 降级写 %s",
          res ? res->message.c_str() : "no response", cmd_topic_.c_str());
        require_owner_ = false;
        return beginPlanOrRotate();
      }
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE] 申请 0x04 执行权被拒（%.0f ms）：%s ⇒ 不转"
        "（生产配置禁止绕过执行权）",
        rtt * 1000.0, res ? res->message.c_str() : "no response");
      return BT::NodeStatus::FAILURE;
    }
    owner_token_ = res->token;
    owner_acquired_ = true;
    RCLCPP_INFO(node_->get_logger(),
      "[ROTATE] 已取得 OWNER_SPIN token=%u（往返 %.0f ms）⇒ 只写 /cmd_vel_spin",
      owner_token_, rtt * 1000.0);
    return beginPlanOrRotate();
  }

  BT::NodeStatus stepPlanning()
  {
    if (plan_send_future_.valid()) {
      if (plan_send_future_.wait_for(std::chrono::seconds(0)) !=
        std::future_status::ready)
      {
        if (steadyNow() - t_plan_ > plan_timeout_) {
          RCLCPP_WARN(node_->get_logger(), "[ROTATE] 候选 %+.0f° 规划无响应 ⇒ 跳过",
            candidate_deg_);
          markUsed(current_index_);
          plan_send_future_ = {};
        }
        return BT::NodeStatus::RUNNING;
      }
      goal_handle_ = plan_send_future_.get();
      plan_send_future_ = {};
      if (!goal_handle_) {
        RCLCPP_WARN(node_->get_logger(), "[ROTATE] 候选 %+.0f° 规划被拒 ⇒ 跳过",
          candidate_deg_);
        markUsed(current_index_);
        return BT::NodeStatus::RUNNING;
      }
      plan_result_future_ = plan_cli_->async_get_result(goal_handle_);
      t_plan_ = steadyNow();
      return BT::NodeStatus::RUNNING;
    }

    if (plan_result_future_.valid()) {
      if (plan_result_future_.wait_for(std::chrono::seconds(0)) !=
        std::future_status::ready)
      {
        if (steadyNow() - t_plan_ > plan_timeout_) {
          RCLCPP_WARN(node_->get_logger(), "[ROTATE] 候选 %+.0f° 规划超时 ⇒ 跳过",
            candidate_deg_);
          if (goal_handle_) {
            plan_cli_->async_cancel_goal(goal_handle_);
          }
          markUsed(current_index_);
          plan_result_future_ = {};
          goal_handle_.reset();
        }
        return BT::NodeStatus::RUNNING;
      }
      const auto result = plan_result_future_.get();
      plan_result_future_ = {};
      goal_handle_.reset();
      const bool ok = (result.code == rclcpp_action::ResultCode::SUCCEEDED) &&
        result.result && !result.result->path.poses.empty();
      if (ok) {
        RCLCPP_INFO(node_->get_logger(),
          "[ROTATE] 候选 %+.0f° 旋转后可行（%zu 点）⇒ 采用",
          candidate_deg_, result.result->path.poses.size());
        return beginRotation();
      }
      RCLCPP_WARN(node_->get_logger(),
        "[ROTATE] 候选 %+.0f° 旋转后不可规划 ⇒ 试下一个", candidate_deg_);
      markUsed(current_index_);
      return BT::NodeStatus::RUNNING;
    }

    if (used_.size() != candidates_.size()) {
      used_.assign(candidates_.size(), false);
    }
    double delta = 0.0;
    std::size_t idx = candidates_.size();
    const bool found = selectRotateDelta(
      candidates_, used_, [this](double d) {return sweepOk(d);}, delta, idx);
    if (!found) {
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE] 无候选同时满足“旋转不碰撞 + 旋转后可规划” ⇒ 车不动，任务结束");
      return BT::NodeStatus::FAILURE;
    }
    candidate_deg_ = delta;
    current_index_ = idx;

    if (!require_plan_check_ || !plan_cli_->action_server_is_ready()) {
      if (require_plan_check_) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
          "[ROTATE] compute_path_to_pose 不可用 ⇒ 本次只做扫掠检查");
      }
      return beginRotation();
    }
    if (!sendPlanCheck(candidate_deg_)) {
      markUsed(idx);
      return BT::NodeStatus::RUNNING;
    }
    t_plan_ = steadyNow();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus beginRotation()
  {
    target_yaw_ = normRad(start_yaw_ + deg2rad(candidate_deg_));
    rotation_timeout_ = angleBasedTimeout(std::abs(candidate_deg_));
    t_phase_ = steadyNow();
    t_last_cmd_ = 0.0;
    last_recheck_ = 0.0;
    last_yaw_ = pose_yaw_;
    t_last_move_ = steadyNow();
    yaw_moved_ = false;
    costmap_dirty_ = false;
    ++rotations_used_;

    const bool need_confirm =
      owner_acquired_ && !(state_mode_ == MotionState::MODE_SPIN && state_ready_);
    if (need_confirm) {
      phase_ = Phase::kConfirmMode;
      return BT::NodeStatus::RUNNING;
    }
    phase_ = Phase::kRotating;
    RCLCPP_WARN(node_->get_logger(),
      "[ROTATE:%s] 开始旋转 %+.1f°（目标 yaw %+.1f°）%.2f rad/s via %s，"
      "超时 %.1f s（按角度计算）",
      mode_.c_str(), candidate_deg_, rad2deg(target_yaw_), spin_speed_,
      owner_acquired_ ? "/cmd_vel_spin" : cmd_topic_.c_str(), rotation_timeout_);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus stepConfirmMode()
  {
    if (state_mode_ == MotionState::MODE_SPIN && state_ready_) {
      mode_confirmed_ = true;
      phase_ = Phase::kRotating;
      RCLCPP_INFO(node_->get_logger(),
        "[ROTATE] 0x04 已确认（mode=0x%02X owner=%u）⇒ 开始下发 wz",
        state_mode_, state_owner_);
      return BT::NodeStatus::RUNNING;
    }
    const double now = steadyNow();
    if (now - t_last_cmd_ >= 0.1) {
      publishSpin((candidate_deg_ > 0.0 ? +1.0 : -1.0) * spin_speed_);
      t_last_cmd_ = now;
    }
    if (now - t_phase_ > mode_confirm_sec_) {
      publishStop();
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE] %.1f s 内未确认 0x04（mode=0x%02X switch=%d estop=%d remote=%d）"
        "⇒ 停车失败",
        mode_confirm_sec_, state_mode_, static_cast<int>(state_switch_),
        static_cast<int>(state_estop_), static_cast<int>(state_remote_));
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus stepRotating()
  {
    // ★ 2026-12-02：锁存后必须立即停转（不等代价图过期、不等超时）。
    if (guardMotionDenied()) {
      stopAndReleaseIfHeld("运动保护锁存");
      RCLCPP_ERROR(node_->get_logger(),
        "[ROTATE:%s] 运动保护已锁存/未就绪（%s）⇒ 立即停转并释放执行权",
        mode_.c_str(), guardStatusText().c_str());
      return BT::NodeStatus::FAILURE;
    }
    if (!readPose()) {
      publishStop();
      RCLCPP_ERROR(node_->get_logger(), "[ROTATE] 旋转中丢失 TF ⇒ 停车");
      return BT::NodeStatus::FAILURE;
    }
    if (std::abs(normRad(pose_yaw_ - last_yaw_)) > 0.02) {
      last_yaw_ = pose_yaw_;
      t_last_move_ = steadyNow();
      yaw_moved_ = true;
    }

    const double now = steadyNow();
    bool blocked = false;
    if (costmap_dirty_ && now - last_recheck_ >= recheck_sec_) {
      last_recheck_ = now;
      costmap_dirty_ = false;
      const auto res = sweepRange(pose_yaw_, target_yaw_);
      if (!res.ok) {
        blocked = true;
        RCLCPP_ERROR(node_->get_logger(),
          "[ROTATE] 旋转途中出现新阻挡 ⇒ 停车并作废该角度：%s", res.reason.c_str());
      }
    }

    RotateTickInput in;
    in.yaw_err_rad = target_yaw_ - pose_yaw_;
    in.yaw_tol_rad = deg2rad(yaw_tol_deg_);
    in.elapsed = now - t_phase_;
    in.timeout = rotation_timeout_;
    in.yaw_moved = yaw_moved_;
    in.no_motion_elapsed = now - t_last_move_;
    in.no_motion_limit = no_motion_timeout_;
    in.costmap_fresh = costmapFresh();
    in.health_ok = healthOk();
    in.path_now_blocked = blocked;

    const auto decision = decideRotateTick(in);
    switch (decision) {
      case RotateTick::kKeepGoing:
        break;
      case RotateTick::kReached:
        publishStop();
        phase_ = Phase::kStopping;
        stop_ticks_ = 0;
        return BT::NodeStatus::RUNNING;
      case RotateTick::kObstacleAppeared:
        publishStop();
        markUsed(current_index_);
        if (!auto_select_) {
          return BT::NodeStatus::FAILURE;
        }
        phase_ = Phase::kPlanning;
        t_phase_ = steadyNow();
        return BT::NodeStatus::RUNNING;
      case RotateTick::kCostmapStale:
      case RotateTick::kHealthBad:
        publishStop();
        RCLCPP_ERROR(node_->get_logger(),
          "[ROTATE] 中止（%s）costmap_age=%.2fs health_age=%.2fs bad=%s",
          rotateTickName(decision), now - costmap_stamp_, now - health_stamp_,
          health_bad_ ? health_bad_name_.c_str() : "none");
        return BT::NodeStatus::FAILURE;
      case RotateTick::kTimeout:
        publishStop();
        RCLCPP_ERROR(node_->get_logger(),
          "[ROTATE] 旋转超时 %.1f s（按 %+.0f° 计算；剩余 %+.1f°）⇒ 停车失败",
          rotation_timeout_, std::abs(candidate_deg_),
          rad2deg(normRad(target_yaw_ - pose_yaw_)));
        return BT::NodeStatus::FAILURE;
      case RotateTick::kNoMotion:
        publishStop();
        RCLCPP_ERROR(node_->get_logger(),
          "[ROTATE] 已下发 wz 但 %.1f s 内朝向无变化 ⇒ 底盘未执行，停车失败",
          no_motion_timeout_);
        return BT::NodeStatus::FAILURE;
    }

    if (now - t_last_cmd_ >= 0.04) {
      const double sign = (normRad(target_yaw_ - pose_yaw_) > 0.0) ? +1.0 : -1.0;
      publishSpin(sign * spin_speed_);
      t_last_cmd_ = now;
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus stepStopping()
  {
    publishStop();
    if (++stop_ticks_ < 3) {
      return BT::NodeStatus::RUNNING;
    }
    const double actual = rad2deg(normRad(last_yaw_ - start_yaw_));
    RCLCPP_WARN(node_->get_logger(),
      "[ROTATE:%s] 旋转结束：目标 %+.1f° 实际 %+.1f° 误差 %+.1f°",
      mode_.c_str(), candidate_deg_, actual,
      std::remainder(actual - candidate_deg_, 360.0));
    setOutput("rotated_deg", actual);

    // 释放执行权走"阶段 + 轮询"，不在 tick 里阻塞等待服务响应
    // （bt_navigator 的 tree tick 与 executor 同线程，阻塞会自锁）。
    if (owner_acquired_) {
      sendReleaseOwner();
      phase_ = Phase::kReleaseOwner;
      t_phase_ = steadyNow();
      return BT::NodeStatus::RUNNING;
    }
    return finishRotation();
  }

  BT::NodeStatus finishRotation()
  {
    // start / verify 都必须在"停稳后"再判定，避免把滑行中的位姿当结果。
    if (mode_ == "verify" || mode_ == "start") {
      stable_count_ = 0;
      phase_ = Phase::kWaitSettle;
      t_phase_ = steadyNow();
      return BT::NodeStatus::RUNNING;
    }
    phase_ = Phase::kDone;
    return BT::NodeStatus::SUCCESS;
  }

  /// 轮询释放结果，最多 release_wait_sec，然后继续。
  BT::NodeStatus stepReleaseOwner()
  {
    if (release_future_.valid()) {
      if (release_future_.wait_for(std::chrono::seconds(0)) ==
        std::future_status::ready)
      {
        const auto res = release_future_.get();
        RCLCPP_INFO(node_->get_logger(), "[ROTATE] 已释放 OWNER_SPIN token=%u：%s",
          released_token_, res ? res->message.c_str() : "no response");
        release_future_ = {};
        owner_acquired_ = false;
        owner_token_ = 0;
        return finishRotation();
      }
      if (steadyNow() - t_phase_ > release_wait_sec_) {
        RCLCPP_WARN(node_->get_logger(),
          "[ROTATE] 释放执行权超时（token=%u）；桥会在租约到期后自动释放，"
          "期间不会响应 /cmd_vel", released_token_);
        release_future_ = {};
        owner_acquired_ = false;
        owner_token_ = 0;
        return finishRotation();
      }
      return BT::NodeStatus::RUNNING;
    }
    return finishRotation();
  }

  /// 停稳判定：不等底盘静止就不做终点测量，避免把"还在滑行"当成最终位姿。
  BT::NodeStatus stepWaitSettle()
  {
    publishStop();
    const double waited = steadyNow() - t_phase_;
    if (waited < settle_sec_) {
      return BT::NodeStatus::RUNNING;
    }
    if (!chassisSettled()) {
      if (waited > settle_sec_ + settle_timeout_sec_) {
        RCLCPP_ERROR(node_->get_logger(),
          "[ROTATE:%s] %.1f s 内底盘未停稳（|v|=%.3f |wz|=%.3f）⇒ 判失败",
          mode_.c_str(), waited, odom_vx_, odom_wz_);
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }
    RCLCPP_INFO(node_->get_logger(),
      "[ROTATE:%s] 底盘已停稳（%.1f s，|v|=%.3f |wz|=%.3f）⇒ 开始核验",
      mode_.c_str(), waited, odom_vx_, odom_wz_);
    if (mode_ == "start") {
      phase_ = Phase::kDone;
      return BT::NodeStatus::SUCCESS;
    }
    return stepVerifyDecide();
  }

  // ------------------------------------------------------------------ 工具
  /// 按角度计算有限超时：|Δ| / (ω·180/π) + pad，再夹在 [min,max]。
  /// 目的：小角度（如终点 3° 纠偏）不再白等固定的 20 s；
  ///       大角度（如 150°）也不会因为固定值过小而必然超时。
  double angleBasedTimeout(double abs_deg) const
  {
    const double omega_deg = std::max(1e-3, spin_speed_) * 180.0 / M_PI;
    const double need = abs_deg / omega_deg + timeout_pad_;
    return std::clamp(need, min_timeout_, std::max(min_timeout_, max_timeout_));
  }

  void sanityTimeoutParams()
  {
    if (timeout_pad_ < 1.0) {timeout_pad_ = 8.0;}
    if (min_timeout_ <= 0.0) {min_timeout_ = 6.0;}
    if (max_timeout_ <= min_timeout_) {max_timeout_ = 60.0;}
    if (settle_sec_ < 0.0) {settle_sec_ = 0.8;}
    if (stable_lin_vel_ <= 0.0) {stable_lin_vel_ = 0.01;}
    if (stable_ang_vel_ <= 0.0) {stable_ang_vel_ = 0.02;}
    if (odom_topic_.empty()) {odom_topic_ = "/odom_wheel";}
  }

  /// 底盘是否已停稳：连续若干帧 |v| <= 阈值，且持续 settle_sec。
  bool chassisSettled() const
  {
    if (odom_stamp_ < 0.0 || !streamFresh(steadyNow(), odom_stamp_, 1.0)) {
      return false;
    }
    return stable_count_ >= kStableSamples;
  }

  bool costmapFresh() const
  {
    return costmap_ != nullptr &&
           streamFresh(steadyNow(), costmap_stamp_, costmap_stale_sec_);
  }

  /// 沿 dir_rad 方向能否**整车体**前进 probe_len 而不碰障碍。
  ///
  /// ★ 2026-12-01：从"中心线采样"改为**完整车体轮廓平移扫掠**。
  ///   旧实现只沿一条中心线逐点查代价，车体有宽度（0.73 m × 0.50 m），
  ///   贴着膨胀层时中心线仍可能落在空闲格，于是误报"前方 0.55 m 可通行"，
  ///   而实际车头已经压线。现场事故：车在 position_2 朝向 88.6°，
  ///   正前方 0.30 m 即不可通行，中心线探测却判通过 ⇒ StartAlign 放行
  ///   ⇒ Smac(DUBIN, R_min=0.50 m) 必然规划失败 ⇒ 恢复旋转拿不到执行权
  ///   ⇒ 车一步不动、任务 ABORTED。
  ///
  /// 参数 why 返回失败原因（含出问题的车身点与站号），便于现场定位。
  bool frontTraversable(double dir_rad, double probe_len, std::string & why) const
  {
    if (!costmap_) {
      why = "未收到代价图";
      return false;      // 无数据按不可通行处理（fail-closed）
    }
    if (footprint_.size() < 3) {
      why = "footprint 顶点不足 3 个";
      return false;
    }
    manda_collision_check::CostQuery q;
    q.grid = costmap_.get();
    q.lethal_threshold = 100;
    q.inscribed_threshold = 99;
    q.treat_unknown_as_blocked = true;
    q.treat_out_of_bounds_as_blocked = true;
    // 车体朝向保持不变，车心沿 dir_rad 平移 —— 这正是"阿克曼只能朝车头
    // 方向前进"的几何约束。dir_rad 由调用方给出（通常是 pose_yaw_）。
    const auto res = manda_collision_check::sweepTranslation(
      q, footprint_, pose_yaw_,
      pose_x_, pose_y_,
      pose_x_ + probe_len * std::cos(dir_rad),
      pose_y_ + probe_len * std::sin(dir_rad),
      0.02);
    why = res.reason;
    return res.ok;
  }

  bool healthOk() const
  {
    if (!health_ever_) {
      return false;   // 从未收到健康汇总 ⇒ 拒绝盲转
    }
    if (!streamFresh(steadyNow(), health_stamp_, health_stale_sec_)) {
      return false;
    }
    return !health_bad_;
  }

  void publishSpin(double wz)
  {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = 0.0;
    cmd.angular.z = wz;
    if (owner_acquired_ && spin_pub_) {
      spin_pub_->publish(cmd);
    } else if (nav_pub_) {
      nav_pub_->publish(cmd);
    }
  }

  void publishStop()
  {
    geometry_msgs::msg::Twist z;
    z.linear.x = 0.0;
    z.angular.z = 0.0;
    if (spin_pub_) {
      spin_pub_->publish(z);
    }
    if (nav_pub_) {
      nav_pub_->publish(z);
    }
  }

  /// 在 tick 线程内发起释放（不阻塞），由 stepReleaseOwner 轮询结果。
  void sendReleaseOwner()
  {
    released_token_ = owner_token_;
    if (!release_cli_->service_is_ready()) {
      RCLCPP_WARN(node_->get_logger(),
        "[ROTATE] release_motion_owner 不可用（token=%u）；租约到期后桥会自动释放",
        released_token_);
      release_future_ = {};
      owner_acquired_ = false;
      owner_token_ = 0;
      return;
    }
    auto req = std::make_shared<Release::Request>();
    req->token = released_token_;
    req->return_to_mode_01 = true;
    release_future_ = release_cli_->async_send_request(req).future;
  }

  /// 后台释放：独立 node + executor，绝不会阻塞 tree tick。
  ///
  /// ★ 2026-12-01 增强：释放后继续**确认底盘真的回到 0x01**
  ///   （`/chassis/motion_state`: owner==0 && stage==ACTIVE_01 且
  ///   actual_mode==MODE_ACKERMANN）。桥的 release 语义是"开始主动停车
  ///   → 确认停稳 → 显式切回 0x01"，是异步的；只发请求不确认，就会留下
  ///   "以为释放了、其实还卡在 PREPARE_RETURN_01"的假象（现场见过
  ///   actual_mode 一直是 4、owner 一直是 4）。这正是统一清理要求的
  ///   "零速、释放自身 token、模式确认"三件套的第三件。
  void releaseTokenInBackground(uint32_t token, const char * why)
  {
    if (!node_) {
      return;
    }
    std::thread([token, why]() {
      try {
        auto bg = std::make_shared<rclcpp::Node>("manda_rotate_owner_release");
        auto cli = bg->create_client<Release>("/chassis/release_motion_owner");
        if (!cli->wait_for_service(std::chrono::seconds(2))) {
          RCLCPP_WARN(bg->get_logger(),
            "[ROTATE] 后台释放：release_motion_owner 不可用；租约到期后自动释放");
          return;
        }
        auto req = std::make_shared<Release::Request>();
        req->token = token;
        req->return_to_mode_01 = true;

        // ---- 先订阅状态，再发释放请求（避免错过中间态）----
        std::atomic<bool> released{false};
        std::atomic<int> last_mode{-1};
        std::atomic<int> last_stage{-1};
        std::atomic<unsigned> last_owner{999};
        std::atomic<bool> back_to_01{false};
        auto sub = bg->create_subscription<MotionState>(
          "/chassis/motion_state", rclcpp::QoS(50),
          [&](MotionState::ConstSharedPtr m) {
            last_mode = m->actual_mode;
            last_stage = m->stage;
            last_owner = m->owner;
            if (m->owner == 0 && m->actual_mode == MotionState::MODE_ACKERMANN) {
              back_to_01 = true;
            }
          });

        auto fut = cli->async_send_request(req).future;
        rclcpp::executors::SingleThreadedExecutor ex;
        ex.add_node(bg);
        if (ex.spin_until_future_complete(fut, std::chrono::seconds(3)) ==
          rclcpp::FutureReturnCode::SUCCESS)
        {
          const auto res = fut.get();
          released = true;
          RCLCPP_INFO(bg->get_logger(), "[ROTATE] 后台释放 token=%u（%s）成功：%s",
            token, why, res ? res->message.c_str() : "no response");
        } else {
          RCLCPP_WARN(bg->get_logger(), "[ROTATE] 后台释放 token=%u（%s）超时",
            token, why);
        }

        // ---- 等模式确认：owner 归零且 actual_mode 回 0x01 ----
        const auto deadline = std::chrono::steady_clock::now() +
          std::chrono::seconds(8);
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
          ex.spin_some(std::chrono::milliseconds(50));
          if (back_to_01.load()) {
            break;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        if (back_to_01.load()) {
          RCLCPP_INFO(bg->get_logger(),
            "[ROTATE] 模式确认完成 token=%u：owner=0 actual_mode=0x01 stage=%d",
            token, last_stage.load());
        } else {
          RCLCPP_ERROR(bg->get_logger(),
            "[ROTATE] 模式确认失败 token=%u：8 s 内未回到 0x01"
            "（owner=%u actual_mode=%d stage=%d，released=%d）\\n"
            "  底盘可能卡在 PREPARE_RETURN_01；下一次旋转会被'已被 OWNER_SPIN"
            " 持有'挡住。请现场确认后人工处理。",
            token, last_owner.load(), last_mode.load(), last_stage.load(),
            static_cast<int>(released.load()));
        }
        (void)sub;
      } catch (const std::exception & e) {
        RCLCPP_WARN(rclcpp::get_logger("manda_rotate_owner_release"),
          "[ROTATE] 后台释放异常：%s", e.what());
      }
    }).detach();
  }

  void markUsed(std::size_t idx)
  {
    if (idx < used_.size()) {
      used_[idx] = true;
    }
  }

  manda_collision_check::SweepResult sweepRange(double from_yaw, double to_yaw)
  {
    manda_collision_check::CostQuery q;
    q.grid = costmap_.get();
    q.lethal_threshold = 100;
    q.inscribed_threshold = 99;
    q.treat_unknown_as_blocked = true;
    q.treat_out_of_bounds_as_blocked = true;
    return manda_collision_check::sweepRotation(
      q, footprint_, pose_x_, pose_y_, from_yaw, to_yaw, 3.0, 0.02);
  }

  bool sweepOk(double delta_deg)
  {
    if (!costmap_) {
      return false;
    }
    const double to_yaw = normRad(pose_yaw_ + deg2rad(delta_deg));
    const auto res = sweepRange(pose_yaw_, to_yaw);
    RCLCPP_INFO(node_->get_logger(), "[ROTATE] 扫掠 %+.0f°: %s %s",
      delta_deg, res.ok ? "通过" : "拒绝", res.reason.c_str());
    return res.ok;
  }

  bool checkRotationSafe(double from_yaw, double to_yaw, std::string & reason)
  {
    if (!costmap_) {
      reason = "无代价图";
      return false;
    }
    const auto res = sweepRange(from_yaw, to_yaw);
    reason = res.reason;
    return res.ok;
  }

  /// 把黑板上的 goal 转换到 global_frame_（代价图/里程计系）。
  /// 目标来自 RViz，通常是 map 系；而位姿取自 odom_combined。
  /// 不转换直接相减是坐标系错误（曾导致航向差算错）。
  bool goalInGlobalFrame(double & gx, double & gy, double & gyaw)
  {
    gx = goal_.pose.position.x;
    gy = goal_.pose.position.y;
    gyaw = yawFromMsg(goal_.pose.orientation);
    const std::string & src = goal_.header.frame_id;
    if (src.empty() || src == global_frame_) {
      return true;
    }
    if (!tf_buffer_) {
      return false;
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(
        global_frame_, src, tf2::TimePointZero, tf2::durationFromSec(0.2));
      const double t_yaw = yawFromMsg(tf.transform.rotation);
      const double c = std::cos(t_yaw);
      const double s = std::sin(t_yaw);
      const double nx = tf.transform.translation.x + c * gx - s * gy;
      const double ny = tf.transform.translation.y + s * gx + c * gy;
      gx = nx;
      gy = ny;
      gyaw = t_yaw + gyaw;
      return true;
    } catch (const std::exception & e) {
      RCLCPP_WARN(node_->get_logger(),
        "[ROTATE] 目标换算 %s→%s 失败: %s", src.c_str(), global_frame_.c_str(),
        e.what());
      return false;
    }
  }

  bool readPose()
  {
    if (!tf_buffer_ || global_frame_.empty()) {
      return false;
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(
        global_frame_, base_frame_, tf2::TimePointZero, tf2::durationFromSec(0.1));
      pose_x_ = tf.transform.translation.x;
      pose_y_ = tf.transform.translation.y;
      pose_yaw_ = yawFromMsg(tf.transform.rotation);
      return true;
    } catch (const std::exception & e) {
      RCLCPP_DEBUG(node_->get_logger(), "[ROTATE] TF 失败: %s", e.what());
      return false;
    }
  }

  bool sendPlanCheck(double delta_deg)
  {
    const double hyp_yaw = normRad(start_yaw_ + deg2rad(delta_deg));
    ComputePath::Goal req;
    req.use_start = true;
    req.start.header.frame_id = global_frame_;
    req.start.header.stamp = node_->now();
    req.start.pose.position.x = pose_x_;
    req.start.pose.position.y = pose_y_;
    req.start.pose.position.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, hyp_yaw);
    req.start.pose.orientation.x = q.x();
    req.start.pose.orientation.y = q.y();
    req.start.pose.orientation.z = q.z();
    req.start.pose.orientation.w = q.w();
    req.goal = goal_;
    req.goal.header.stamp = node_->now();
    plan_send_future_ = plan_cli_->async_send_goal(req);
    RCLCPP_INFO(node_->get_logger(),
      "[ROTATE] 预验 %+.0f°：起点 (%.2f, %.2f, %+.1f°) → 目标",
      delta_deg, pose_x_, pose_y_, rad2deg(hyp_yaw));
    return true;
  }

  // ------------------------------------------------------------------ 成员
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr nav_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr spin_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr health_sub_;
  rclcpp::Subscription<MotionState>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  // ★ 2026-12-02：运动保护许可（锁存后不得再申请执行权 / 不得继续旋转）
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr guard_ready_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr guard_status_sub_;
  mutable std::mutex guard_mutex_;
  manda_motion::GuardLatchTracker guard_latch_;
  bool guard_status_seen_ = false;
  std::string guard_status_text_;
  double guard_status_stamp_ = -1.0;
  double guard_status_max_age_sec_ = 3.0;
  std::atomic<bool> guard_ready_{false};

  std::string guardStatusText() const
  {
    std::lock_guard<std::mutex> lock(guard_mutex_);
    return guard_status_seen_ ? guard_status_text_ : "尚未收到 /motion_guard/status";
  }

  /// 锁存/保护未就绪时为 true。UNKNOWN 按兼容处理（不阻断单独调试）。
  bool guardMotionDenied() const
  {
    manda_motion::GuardSnapshot s;
    {
      std::lock_guard<std::mutex> lock(guard_mutex_);
      s.latched = guard_latch_.latched();
      s.status_seen = guard_status_seen_;
      s.ready = guard_status_seen_ &&
        manda_motion::classifyGuardStatusText(guard_status_text_).ready;
      if (guard_status_seen_ && guard_status_stamp_ >= 0.0) {
        s.status_age_sec = steadyNow() - guard_status_stamp_;
      }
    }
    const auto p = manda_motion::decideGuardPermission(s, guard_status_max_age_sec_);
    return p == manda_motion::GuardPermission::kDenyLatched ||
           p == manda_motion::GuardPermission::kDenyFault;
  }
  rclcpp_action::Client<ComputePath>::SharedPtr plan_cli_;
  rclcpp::Client<Acquire>::SharedPtr acquire_cli_;
  rclcpp::Client<Release>::SharedPtr release_cli_;

  // ---- 本节点私有的 callback group 与本地 executor ----
  // Nav2 的 BT 节点不被任何 executor spin（见构造函数注释），
  // service/action 的响应必须由本插件自己 spin 才能被 take。
  rclcpp::CallbackGroup::SharedPtr cbg_;
  rclcpp::executors::SingleThreadedExecutor cbg_exec_;

  std::string mode_{"recovery"};
  std::string cmd_topic_{"cmd_vel_nav"};
  std::string costmap_topic_{"/local_costmap/costmap"};
  std::string sub_costmap_topic_;
  std::string global_frame_;
  std::string base_frame_{"base_footprint"};
  std::string footprint_text_;

  std::vector<manda_collision_check::Point2> footprint_;
  std::vector<double> candidates_;
  std::vector<bool> used_;

  nav_msgs::msg::OccupancyGrid::ConstSharedPtr costmap_;
  double costmap_stamp_{-1.0};
  /// 代价图收到帧数（仅用于"首帧到达"日志，定位订阅问题）
  std::size_t costmap_recv_count_{0};
  bool costmap_dirty_{false};

  double health_stamp_{-1.0};
  bool health_ever_{false};
  bool health_bad_{false};
  std::string health_bad_name_;

  double state_stamp_{-1.0};
  uint8_t state_mode_{0};
  uint8_t state_stage_{0};
  bool state_ready_{false};
  uint8_t state_owner_{0};
  /// 底盘当前的执行权 token（用于自愈“上次旋转失败但没释放”的残留）
  uint32_t state_owner_token_{0};
  bool state_switch_{false};
  bool state_estop_{false};
  bool state_remote_{false};

  Phase phase_{Phase::kDone};
  double t_phase_{0.0};
  double t_start_node_{0.0};
  double t_plan_{0.0};
  double t_last_cmd_{0.0};
  double t_last_move_{0.0};
  double last_recheck_{0.0};

  double pose_x_{0.0};
  double pose_y_{0.0};
  double pose_yaw_{0.0};
  double last_yaw_{0.0};
  double start_x_{0.0};
  double start_y_{0.0};
  double start_yaw_{0.0};
  double target_yaw_{0.0};

  std::size_t current_index_{0};
  std::size_t stop_ticks_{0};
  std::size_t rotations_used_{0};
  std::size_t max_rotations_{2};
  double candidate_deg_{0.0};
  double fixed_delta_deg_{0.0};
  bool auto_select_{false};
  bool yaw_moved_{false};

  double spin_speed_{0.10};
  double step_deg_{30.0};
  double max_deg_{150.0};
  double yaw_tol_deg_{3.0};
  double xy_tol_{0.03};
  double timeout_sec_{20.0};      // 仅作为 max 兜底（见 max_timeout_）
  double timeout_pad_{8.0};
  double min_timeout_{6.0};
  double max_timeout_{60.0};
  double rotation_timeout_{20.0};
  /// 起步"前方可达性"探测长度：DUBIN 前进转弯至少需要 R_min 的空间
  double rot_min_clear_{0.55};
  double settle_sec_{0.8};
  double settle_timeout_sec_{12.0};
  double stable_lin_vel_{0.01};
  double stable_ang_vel_{0.02};
  std::string odom_topic_{"/odom_wheel"};
  std::string sub_odom_topic_;
  double odom_stamp_{-1.0};
  double odom_vx_{0.0};
  double odom_vy_{0.0};
  double odom_wz_{0.0};
  int stable_count_{0};
  static constexpr int kStableSamples = 10;   // 20 Hz × 0.5 s
  bool allow_degraded_owner_{false};
  double release_wait_sec_{1.5};
  uint32_t released_token_{0};
  double no_motion_timeout_{2.5};
  double costmap_wait_sec_{5.0};
  double costmap_stale_sec_{1.5};
  double health_stale_sec_{3.0};
  double recheck_sec_{0.2};
  double mode_confirm_sec_{3.0};
  double start_trigger_deg_{60.0};
  double plan_timeout_{3.0};
  bool require_plan_check_{true};
  bool require_owner_{true};

  bool owner_request_sent_{false};
  /// acquire 请求发出时刻（算往返延迟，区分"没送达"与"响应丢失"）
  double acquire_sent_at_{0.0};
  bool owner_acquired_{false};
  bool mode_confirmed_{false};
  uint32_t owner_token_{0};

  geometry_msgs::msg::PoseStamped goal_;
  GoalKey last_goal_;
  bool rot_used_valid_{false};
  PrecisionResult prec_;

  std::shared_future<std::shared_ptr<Acquire::Response>> owner_future_;
  std::shared_future<std::shared_ptr<Release::Response>> release_future_;
  std::shared_future<GoalHandle::SharedPtr> plan_send_future_;
  std::shared_future<rclcpp_action::Client<ComputePath>::WrappedResult>
  plan_result_future_;
  GoalHandle::SharedPtr goal_handle_;
};

}  // namespace manda_bt

// 注册集中放在 bt_plugins_register.cpp：一个 .so 里只能有一个
// BT_REGISTER_NODES 展开的 BT_RegisterNodesFromPlugin 符号。
namespace manda_bt
{
void registerMandaSafeRotate(BT::BehaviorTreeFactory & factory)
{
  factory.registerNodeType<MandaSafeRotate>("MandaSafeRotate");
}
}  // namespace manda_bt
