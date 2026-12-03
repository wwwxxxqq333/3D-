// ============================================================
// crab_to_pose_node.cpp — 受控横移/斜移执行器（0x02 + 0x402 Vx/Vy）
// ------------------------------------------------------------
// 定位：只在 0x02 中闭环平移，【不同时执行车身旋转】(Vz ≡ 0)。
//
// 硬性约束（实施方案第 9 节）：
//   · 必须用实时位姿闭环，禁止"速度 × 固定时间"
//   · 地图误差先转换到当前车体坐标
//   · 接近目标按制动距离减速
//   · 持续检查 TF / 代价图 / CAN 反馈 / 模式 / 执行权 / 制动预测 / 净进展
//   · 取消/故障一律先停车（首帧零速立即生效）
//   · 不自己切换模式语义：通过执行权 + RequestMotionMode 服务向桥申请
// ============================================================
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

#include "manda_motion_interfaces/action/crab_to_pose.hpp"
#include "manda_motion_interfaces/crab_capability.hpp"
#include "manda_motion_interfaces/motion_handoff.hpp"
#include "manda_motion_interfaces/motion_permission.hpp"
#include "manda_motion_interfaces/msg/motion_state.hpp"
#include "manda_motion_interfaces/runtime_safety.hpp"
#include "manda_motion_interfaces/srv/acquire_motion_owner.hpp"
#include "manda_motion_interfaces/srv/release_motion_owner.hpp"
#include "manda_motion_interfaces/srv/request_motion_mode.hpp"
#include "manda_collision_check/sweep_check.hpp"
#include "manda_multimode_navigation/tf_advance.hpp"

#include "tf2/utils.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

using namespace std::chrono_literals;

namespace
{
double normalizeAngle(double a)
{
  return manda_collision_check::normalizeAngle(a);
}
}  // namespace

class CrabToPoseNode : public rclcpp::Node
{
public:
  using CrabToPose = manda_motion_interfaces::action::CrabToPose;
  using GoalHandle = rclcpp_action::ServerGoalHandle<CrabToPose>;
  using MotionState = manda_motion_interfaces::msg::MotionState;

  CrabToPoseNode()
  : Node("crab_to_pose")
  {
    // ---- 参数 ----
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    robot_base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_footprint");
    cmd_topic_ = declare_parameter<std::string>("cmd_topic", "/cmd_vel_crab");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom_wheel");
    costmap_topic_ = declare_parameter<std::string>("costmap_topic", "/global_costmap/costmap");
    state_topic_ = declare_parameter<std::string>("chassis_state_topic", "/chassis/motion_state");

    max_speed_ = declare_parameter<double>("max_speed", 0.05);
    min_speed_ = declare_parameter<double>("min_speed", 0.008);
    accel_ = declare_parameter<double>("accel", 0.05);
    decel_ = declare_parameter<double>("decel", 0.05);
    // ★ 2026-12-02：最终位置阶段统一 3cm；内层停止目标默认取一半（1.5cm），
    //   避免停在“刚好踩线”的位置被外层 3cm 验收判失败。
    pos_tol_ = declare_parameter<double>("position_tolerance", 0.015);
    // ★ 2026-12-02：与最终朝向验收统一为 3°（旧 5° 会在旋转后用尽预算时超差）
    yaw_hold_tol_deg_ = declare_parameter<double>("yaw_hold_tolerance_deg", 3.0);
    yaw_abort_tol_deg_ = declare_parameter<double>("yaw_abort_tolerance_deg", 15.0);
    control_hz_ = declare_parameter<double>("control_hz", 20.0);
    default_timeout_sec_ = declare_parameter<double>("timeout_sec", 60.0);
    mode_timeout_sec_ = declare_parameter<double>("mode_timeout_sec", 4.0);
    owner_timeout_sec_ = declare_parameter<double>("owner_timeout_sec", 3.0);
    stop_verify_sec_ = declare_parameter<double>("stop_verify_sec", 3.0);
    // ★ 2026-10-29：交接预算【单一参数源】★
    //   报告曾经一处写 10 s、一处写 8 s，实际生效值不唯一。
    //   现在只有本参数决定"等回 0x01 + 释放执行权"的硬超时，
    //   且该超时从进入 RELEASE 阶段单独计时（不受动作总超时影响）。
    mode_handoff_budget_sec_ = declare_parameter<double>(
      "mode_handoff_budget_sec", 8.0);
    if (mode_handoff_budget_sec_ < 3.0) {
      mode_handoff_budget_sec_ = 3.0;
    }
    still_speed_eps_ = declare_parameter<double>("still_speed_eps", 0.008);
    costmap_stale_sec_ = declare_parameter<double>("costmap_stale_sec", 3.0);
    // ★ 2026-10-29：横移执行中也要卡 TF 新鲜度（两段分判 + 时间戳推进）★
    //   横移要闭环位姿，一旦 map→odom_combined 或 odom→base 停了，
    //   继续发速度就是拿旧位姿在开。之前只看“能不能查到”，查得到旧值
    //   也照样跑，于是表现成“没停但越走越偏”。
    tf_stale_stop_sec_ = declare_parameter<double>("tf_stale_stop_sec", 1.0);
    loc_stale_stop_sec_ = declare_parameter<double>("loc_stale_stop_sec", 5.0);
    tf_stall_detect_sec_ = declare_parameter<double>("tf_stall_detect_sec", 1.0);
    loc_stall_detect_sec_ = declare_parameter<double>("loc_stall_detect_sec", 1.2);
    odom_frame_name_ = declare_parameter<std::string>("odom_frame", "odom_combined");
    // ★ 2026-10-28 真机缺陷：运行中与预检必须用【不同的】代价图 ★
    //   -costmap_topic（默认全局）只用于【全段预检】：需要大范围覆盖整条路径；
    //   - run_costmap_topic（默认局部）用于【运行中】的制动前视扫掠。
    //   原因（实测）：
    //     /global_costmap/costmap 实际发布间隔 中位 2000 ms、最大 2000 ms，
    //     而 costmap_stale_sec=3.0 ⇒ 余量只 1 s，中途丢一帧就变 4 s，
    //     于是误报“代价图已 3 秒未更新”并中止横移。
    //     实测 2026-10-28 position_3→position_4：已横移 0.533/0.736 m
    //     然后因该误报中止（code=3）。
    //     /local_costmap/costmap 实测间隔稳定 600 ms，且含实时障碍层，
    //     本身就比静态为主的全局图更适合“运行中看前方有没有人”。
    run_costmap_topic_ = declare_parameter<std::string>(
      "run_costmap_topic", "/local_costmap/costmap");
    localization_jump_m_ = declare_parameter<double>("localization_jump_m", 0.05);
    localization_jump_yaw_deg_ = declare_parameter<double>("localization_jump_yaw_deg", 3.0);
    no_progress_sec_ = declare_parameter<double>("no_progress_sec", 4.0);
    no_progress_dist_m_ = declare_parameter<double>("no_progress_dist", 0.02);
    brake_margin_m_ = declare_parameter<double>("brake_margin", 0.10);
    // 制动前视的反应时间：前视长度 = v*reaction + v²/(2*decel) + brake_margin
    brake_reaction_sec_ = declare_parameter<double>("brake_reaction_sec", 0.5);
    sample_step_ = declare_parameter<double>("sweep_sample_step", 0.02);
    treat_unknown_as_blocked_ = declare_parameter<bool>("treat_unknown_as_blocked", true);
    require_wheel_ready_ = declare_parameter<bool>("require_wheel_ready", true);
    // 方向吸附容差（度）：越界量不超过它时把速度向量旋到能力边界。
    // 本车能力锥恰为 ±90°，纯侧移的前向分量受 TF 噪声影响会在 0 附近变号，
    // 方向会从 +89.9° 跳到 +90.3°；不吸附就会整段中止（实车已触发）。
    dir_snap_tol_deg_ = declare_parameter<double>("crab_dir_snap_tol_deg", 1.5);
    // x 残差死区（米）★ 2026-10-28 真机缺陷修正 ★
    //   allow_reverse_vx=false 时，方向锥是 [0°,+90°]，**无法产生负 Vx**。
    //   纯 90° 侧移的起步抹胎会把车推向 -x 几毫米，于是残差 ex<0，
    //   方向从 90° 爬向 91°、92°……最终越过吸附容差，整段被中止。
    //   实测（15:41:57 本次）：方向 90.06° → 91.06° → 91.50° ⇒ 中止，
    //   只走了 0.097 m/0.30 m。而这几毫米 x 误差本来就不可能靠纯侧移修正。
    //   处理：|ex| < 本值时把 ex 当作 0（指令成纯侧移），
    //   位置是否到达仍用完整 remaining + pos_tol 判定。
    //   本值远小于 pos_tol(0.05)，不影响到位精度。
    steer_x_deadband_ = declare_parameter<double>("steer_x_deadband", 0.015);
    owner_name_ = declare_parameter<std::string>("owner_name", "crab_to_pose");
    ackermann_mode_ = declare_parameter<int>("ackermann_mode", 1);
    crab_mode_ = declare_parameter<int>("crab_mode", 2);
    // 蟹形方向锥（必须与底盘桥使用**同一个**有效值）
    //   协议 V1.24: 0x02 四轮转角 ±90°；阿克曼的 max_steer_angle
    //   是前轮转角，不能当蟹形上限。
    allow_reverse_vx_ = declare_parameter<bool>("crab_allow_reverse_vx", false);
    {
      manda_motion::CrabCapability cap;
      cap.protocol_deg = declare_parameter<double>(
        "crab_protocol_dir_deg", manda_motion::kCrabProtocolDirDeg);
      cap.verified_deg = declare_parameter<double>("crab_dir_verified_deg", 0.0);
      cap.allow_unverified = declare_parameter<bool>(
        "crab_allow_unverified_start", false);
      max_dir_deg_ = manda_motion::effectiveCrabDirDeg(cap);
      RCLCPP_INFO(get_logger(),
        "[CRAB-CAP] 有效轮角上限 %.1f°（协议 %.1f° / 实测 %.1f° / 允许未验证 %d）",
        max_dir_deg_, cap.protocol_deg, cap.verified_deg,
        static_cast<int>(cap.allow_unverified));
    }

    // footprint（与 nav2 一致：0.73 x 0.50 的 Manda 车体）
    const std::string fp = declare_parameter<std::string>(
      "footprint", "[ [-0.365, -0.25], [-0.365, 0.25], [0.365, 0.25], [0.365, -0.25] ]");
    footprint_padding_ = declare_parameter<double>("footprint_padding", 0.01);
    loadFootprint(fp);

    if (control_hz_ <= 0.0) {
      control_hz_ = 20.0;
    }
    if (max_speed_ <= 0.0) {
      max_speed_ = 0.05;
    }
    if (decel_ <= 0.0) {
      decel_ = 0.05;
    }

    // ---- 接口 ----
    costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        // ★ 2026-10-26：写侧加锁；读侧必须先取快照（见 snapshotCostmap）★
        //   否则扫掠期间回调替换 costmap_，旧图析构 ⇒ 悬垂指针 ⇒ SIGSEGV
        std::lock_guard<std::mutex> lock(grid_mutex_);
        costmap_ = msg;
        costmap_stamp_ = std::chrono::steady_clock::now();
      });

    // 运行中用的实时图（局部滚动窗口，5 Hz；见 run_costmap_topic 注释）
    run_costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      run_costmap_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(grid_mutex_);
        run_costmap_ = msg;
        run_costmap_stamp_ = std::chrono::steady_clock::now();
      });

    state_sub_ = create_subscription<MotionState>(
      state_topic_, rclcpp::QoS(rclcpp::KeepLast(10)),
      [this](const MotionState::SharedPtr msg) {
        // 消息含 std::string，非平凡拷贝：必须加锁
        std::lock_guard<std::mutex> lock(state_mutex_);
        last_state_ = *msg;
        state_stamp_ = std::chrono::steady_clock::now();
        state_seen_ = true;
      });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(rclcpp::KeepLast(10)),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        odom_vx_.store(msg->twist.twist.linear.x);
        odom_vy_.store(msg->twist.twist.linear.y);
        odom_stamp_ = std::chrono::steady_clock::now();
      });

    // ============================================================
    // ★ 2026-12-02：运动保护许可
    // ------------------------------------------------------------
    // 18:34 锁存后木行仍跑了几厘米，直到局部代价图停发才中止。
    // 现在：目标准入 + 每拍都检查；锁存即停，并报“锁存”而不是“代价图故障”。
    // ============================================================
    guard_status_max_age_sec_ = declare_parameter<double>(
      "guard_status_max_age_sec", 3.0);
    if (guard_status_max_age_sec_ <= 0.0) {
      guard_status_max_age_sec_ = 3.0;
    }
    {
      auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
      guard_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/motion_guard/ready", qos,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          guard_ready_.store(msg->data);
        });
      guard_status_sub_ = create_subscription<std_msgs::msg::String>(
        "/motion_guard/status", qos,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(guard_mutex_);
          guard_status_seen_ = true;
          guard_status_text_ = msg->data;
          guard_status_stamp_ = std::chrono::steady_clock::now();
          guard_latch_.observe(true, guard_status_text_, guard_ready_.load());
        });
    }

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_topic_, 10);

    service_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    acquire_cli_ = create_client<manda_motion_interfaces::srv::AcquireMotionOwner>(
      "/chassis/acquire_motion_owner", rmw_qos_profile_services_default, service_cb_group_);
    release_cli_ = create_client<manda_motion_interfaces::srv::ReleaseMotionOwner>(
      "/chassis/release_motion_owner", rmw_qos_profile_services_default, service_cb_group_);
    mode_cli_ = create_client<manda_motion_interfaces::srv::RequestMotionMode>(
      "/chassis/request_motion_mode", rmw_qos_profile_services_default, service_cb_group_);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    action_server_ = rclcpp_action::create_server<CrabToPose>(
      this, "crab_to_pose",
      std::bind(&CrabToPoseNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&CrabToPoseNode::handleCancel, this, std::placeholders::_1),
      std::bind(&CrabToPoseNode::handleAccepted, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
      "CrabToPose 已就绪 | max_speed=%.3f m/s pos_tol=%.3f m yaw_hold=%.1f° "
      "control=%.0fHz require_wheel_ready=%d",
      max_speed_, pos_tol_, yaw_hold_tol_deg_, control_hz_,
      static_cast<int>(require_wheel_ready_));
  }

  // 退出时必须留下一帧零速：执行器被 Ctrl+C / 被杀时，
  // 不能指望上层或看门狗替你停（看门狗要 0.5s，车可能已经动了）。
  ~CrabToPoseNode() override
  {
    cancel_requested_.store(true);
    if (timer_) {
      timer_->cancel();
    }
    if (cmd_pub_) {
      geometry_msgs::msg::Twist t;   // 全零
      cmd_pub_->publish(t);
      RCLCPP_WARN(get_logger(), "CrabToPose 退出：已发布零速");
    }
  }

private:
  // ============================================================
  // 目标接收
  // ============================================================
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const CrabToPose::Goal> goal)
  {
    if (!std::isfinite(goal->target.pose.position.x) ||
      !std::isfinite(goal->target.pose.position.y) ||
      !std::isfinite(goal->keep_yaw))
    {
      RCLCPP_ERROR(get_logger(), "目标非法（NaN/Inf），拒绝");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal->target.header.frame_id != frame_id_ &&
      !goal->target.header.frame_id.empty())
    {
      RCLCPP_ERROR(get_logger(), "目标坐标系 %s != %s，拒绝",
        goal->target.header.frame_id.c_str(), frame_id_.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (active_) {
      RCLCPP_WARN(get_logger(), "已有横移动作在执行，拒绝新目标");
      return rclcpp_action::GoalResponse::REJECT;
    }
    // ★ 2026-12-02：锁存/保护未就绪时不得接受新蟹行目标。
    {
      std::string why;
      const auto perm = guardPermission(&why);
      if (perm != manda_motion::GuardPermission::kAllow &&
        perm != manda_motion::GuardPermission::kUnknown)
      {
        RCLCPP_ERROR(get_logger(),
          "拒绝新蟹行目标：运动保护%s（%s）",
          manda_motion::guardPermissionName(perm), why.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  /// 当前运动许可（以 /motion_guard/status 状态串 + 接收龄期为准）。
  manda_motion::GuardPermission guardPermission(std::string * why = nullptr) const
  {
    manda_motion::GuardSnapshot s;
    {
      std::lock_guard<std::mutex> lock(guard_mutex_);
      s.latched = guard_latch_.latched();
      s.status_seen = guard_status_seen_;
      s.ready = guard_status_seen_ &&
        manda_motion::classifyGuardStatusText(guard_status_text_).ready;
      if (guard_status_seen_) {
        s.status_age_sec = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - guard_status_stamp_).count();
      }
      if (why != nullptr) {
        *why = guard_status_seen_ ? guard_status_text_ : "从未收到 /motion_guard/status";
      }
    }
    return manda_motion::decideGuardPermission(s, guard_status_max_age_sec_);
  }

  /// 锁存/保护未就绪时立即停车并中止（不等代价图过期）。
  bool abortIfMotionDenied(const char * stage)
  {
    const auto perm = guardPermission();
    if (perm == manda_motion::GuardPermission::kAllow ||
      perm == manda_motion::GuardPermission::kUnknown)
    {
      return false;
    }
    std::string why;
    (void)guardPermission(&why);
    publishStop();
    abortWith(CrabToPose::Result::ERR_MOTION_LATCHED,
      std::string("运动保护") + manda_motion::guardPermissionName(perm) +
      "（" + why + "）⇒ 立即停止横移；与代价图新鲜度无关，"
      "人工重启导航栈前禁止任何新目标");
    RCLCPP_ERROR(get_logger(), "[%s] 运动保护拒绝运动：%s", stage, why.c_str());
    return true;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle>)
  {
    RCLCPP_WARN(get_logger(), "收到取消请求 -> 立即停车");
    cancel_requested_.store(true);
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandle> gh)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      active_ = true;
      current_goal_ = gh;
      cancel_requested_.store(false);
    }
    // 定时器驱动状态机，不阻塞执行器
    resetExecution(*gh->get_goal());
    phase_ = Phase::WAIT_OWNER;
    startPhaseClock();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / control_hz_),
      std::bind(&CrabToPoseNode::tick, this));
  }

  // ============================================================
  // 状态机
  // ============================================================
  enum class Phase
  {
    IDLE,
    WAIT_OWNER,
    WAIT_MODE,
    PRE_CHECK,
    RUN,
    HOLD_YAW,
    STOP_VERIFY,
    RELEASE,
    DONE,
  };

  /// 释放执行权的子状态（2026-10-29）
  ///   只有 Idle 会发请求，Accepted 之后只轮询状态 —— 避免每 100 ms
  ///   重发一次把桥的停稳确认窗口反复清零（现场 8.1 s 发了 81 次）。
  enum class ReleaseStage
  {
    Idle,       ///< 本阶段唯一允许发请求的状态
    Sending,    ///< 等待本次请求的响应
    Accepted,   ///< 请求已被受理：只轮询，永不再发
  };

  void resetExecution(const CrabToPose::Goal & goal)
  {
    goal_ = goal;
    max_speed_goal_ = (goal.max_speed > 0.0) ? goal.max_speed : max_speed_;
    timeout_sec_ = (goal.timeout_sec > 0.0) ? goal.timeout_sec : default_timeout_sec_;
    token_ = 0;
    localization_guard_.reset();
    acquire_future_.reset();
    request_future_.reset();
    release_future_.reset();
    // ★ 2026-10-29：每个新目标都必须从 Idle 开始，否则第二次横移会
    //   沿用上次的 Accepted 状态而永不发释放请求。★
    release_stage_ = ReleaseStage::Idle;
    release_started_ = false;
    release_accepted_ = false;
    mode_confirmed_ = false;
    mode_request_sent_ = false;
    pre_checked_ = false;
    still_ms_ = 0.0;
    pre_check_margin_ = 0.0;
    initial_remaining_ = std::max(
      1e-3, std::hypot(
        goal_.target.pose.position.x - 0.0,
        goal_.target.pose.position.y - 0.0));
    best_remaining_ = std::numeric_limits<double>::infinity();
    best_remaining_stamp_ = std::chrono::steady_clock::now();
    start_stamp_ = std::chrono::steady_clock::now();
    hold_yaw_target_ = goal.keep_yaw;
    last_result_code_ = CrabToPose::Result::SUCCESS;
    last_result_msg_.clear();
  }

  void startPhaseClock() {phase_stamp_ = std::chrono::steady_clock::now();}

  double phaseElapsed() const
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now() - phase_stamp_).count();
  }

  double totalElapsed() const
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_stamp_).count();
  }

  // ---- 位姿 ----
  /// 定位链新鲜度（两段分判 + 时间戳推进 + 时间戳回退）。
  /// 与 leg_executor 用同一套纯逻辑（tf_advance.hpp），避免两处语义分叉。
  bool tfChainsFresh(std::string & why)
  {
    const double now_sec = this->now().seconds();
    manda_multimode::TfSegmentVerdict v_odom;
    manda_multimode::TfSegmentVerdict v_map;
    try {
      const auto tf = tf_buffer_->lookupTransform(
        odom_frame_name_, robot_base_frame_, tf2::TimePointZero,
        tf2::durationFromSec(0.1));
      const double stamp = tf2::timeToSec(tf2::TimePoint(
        std::chrono::seconds(tf.header.stamp.sec) +
        std::chrono::nanoseconds(tf.header.stamp.nanosec)));
      v_odom = manda_multimode::judgeTfSegment(
        now_sec, stamp, odom_watch_seen_, odom_watch_stamp_,
        odom_watch_change_sec_, tf_stale_stop_sec_, tf_stall_detect_sec_,
        "odom_combined->" + robot_base_frame_);
    } catch (const std::exception & e) {
      v_odom.lookup_failed = true;
      v_odom.reason = std::string("odom_combined->") + robot_base_frame_ +
        " 不可用: " + e.what();
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(
        frame_id_, odom_frame_name_, tf2::TimePointZero,
        tf2::durationFromSec(0.1));
      const double stamp = tf2::timeToSec(tf2::TimePoint(
        std::chrono::seconds(tf.header.stamp.sec) +
        std::chrono::nanoseconds(tf.header.stamp.nanosec)));
      v_map = manda_multimode::judgeTfSegment(
        now_sec, stamp, loc_watch_seen_, loc_watch_stamp_,
        loc_watch_change_sec_, loc_stale_stop_sec_, loc_stall_detect_sec_,
        "map->" + odom_frame_name_);
    } catch (const std::exception & e) {
      v_map.lookup_failed = true;
      v_map.reason = std::string("map->") + odom_frame_name_ +
        " 不可用: " + e.what();
    }
    const auto c = manda_multimode::combineTfChains(v_odom, v_map);
    why = c.reason;
    return c.ok;
  }

  bool lookupPose(geometry_msgs::msg::PoseStamped & out, std::string & why)
  {
    try {
      auto tf = tf_buffer_->lookupTransform(
        frame_id_, robot_base_frame_, tf2::TimePointZero,
        tf2::durationFromSec(0.1));
      out.header = tf.header;
      out.header.frame_id = frame_id_;
      out.pose.position.x = tf.transform.translation.x;
      out.pose.position.y = tf.transform.translation.y;
      out.pose.position.z = 0.0;
      out.pose.orientation = tf.transform.rotation;
      return true;
    } catch (const std::exception & e) {
      why = std::string("TF 查询失败: ") + e.what();
      return false;
    }
  }

  bool costmapFresh(
    std::string & why, nav_msgs::msg::OccupancyGrid::SharedPtr & out_grid)
  {
    std::lock_guard<std::mutex> lock(grid_mutex_);
    if (!costmap_) {
      why = "未收到代价图 " + costmap_topic_;
      return false;
    }
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - costmap_stamp_).count();
    if (age > costmap_stale_sec_) {
      why = "代价图已 " + std::to_string(static_cast<int>(age)) + " 秒未更新";
      return false;
    }
    out_grid = costmap_;      // 快照：调用方持有引用，扫掠期间不会悬垂
    return true;
  }

  /// 运行时必须取得配置的运行图；失效即停车，不自动降级到预检图。
  bool runCostmapFresh(
    std::string & why, nav_msgs::msg::OccupancyGrid::SharedPtr & out_grid)
  {
    std::lock_guard<std::mutex> lock(grid_mutex_);
    if (!run_costmap_) {
      why = "未收到配置的运行图 " + run_costmap_topic_ + "；不自动退回预检图继续运动";
      return false;
    }
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - run_costmap_stamp_).count();
    if (!std::isfinite(age) || age < 0.0 || age > costmap_stale_sec_) {
      why = "运行图 " + run_costmap_topic_ + " 已过期，停止横移";
      return false;
    }
    out_grid = run_costmap_;
    return true;
  }

  manda_collision_check::CostQuery makeQuery(
    const nav_msgs::msg::OccupancyGrid::SharedPtr & grid) const
  {
    manda_collision_check::CostQuery q;
    q.grid = grid.get();
    q.treat_unknown_as_blocked = treat_unknown_as_blocked_;
    q.treat_out_of_bounds_as_blocked = true;
    q.lethal_threshold = 100;
    q.inscribed_threshold = 99;
    return q;
  }

  // ============================================================
  // 状态快照（2026-10-29：消除跨线程无锁读）
  // ------------------------------------------------------------
  // 缺陷：state_sub_ 回调在 state_mutex_ 保护下写 last_state_，
  //   而 tick() / publishFeedback() / doRelease() 全部直接裸读。
  //   MotionState 含 std::string(reason)，并发读写属于未定义行为；
  //   表现与协调器里已修过的"长扫掠段间歇 SIGSEGV"是同一类
  //   （leg_executor 已改成 last_state_snapshot()，这里漏改）。
  // 现在所有读取都必须走下面三个加锁入口。
  // ============================================================
  MotionState stateSnapshot(double * feedback_age = nullptr) const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (feedback_age) {
      const double receive_age = state_seen_ ? std::chrono::duration<double>(
        std::chrono::steady_clock::now() - state_stamp_).count() : -1.0;
      *feedback_age = manda_motion::feedbackAgeSec(receive_age, last_state_.fb_age_sec);
    }
    return last_state_;
  }

  bool stateSeen() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return state_seen_;
  }

  double stateAgeSec() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const double receive_age = state_seen_ ? std::chrono::duration<double>(
      std::chrono::steady_clock::now() - state_stamp_).count() : -1.0;
    return manda_motion::feedbackAgeSec(receive_age, last_state_.fb_age_sec);
  }

  /// 位姿换算到代价图坐标系（见 Rigid2D 说明：位姿/方向必须一起转）
  bool frameTransform(
    const std::string & target, manda_collision_check::Rigid2D & out,
    std::string & why) const
  {
    if (target.empty() || target == frame_id_) {
      out = manda_collision_check::Rigid2D{};
      return true;
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(
        target, frame_id_, tf2::TimePointZero, tf2::durationFromSec(0.3));
      out.identity = false;
      out.x = tf.transform.translation.x;
      out.y = tf.transform.translation.y;
      out.yaw = tf2::getYaw(tf.transform.rotation);
      return true;
    } catch (const std::exception & e) {
      why = std::string("无法把位姿转换到代价图坐标系 ") + target + ": " + e.what();
      return false;
    }
  }

  // ---- 速度下发 ----
  void publishCrab(double vx, double vy)
  {
    geometry_msgs::msg::Twist t;
    t.linear.x = vx;
    t.linear.y = vy;
    t.angular.z = 0.0;   // 0x02 下 Vz 必须为 0
    cmd_pub_->publish(t);
  }

  void publishStop()
  {
    geometry_msgs::msg::Twist t;
    cmd_pub_->publish(t);
  }

  // ---- 结束 ----
  void finish(uint8_t code, const std::string & msg, bool canceled = false)
  {
    auto gh = current_goal_;
    if (!gh) {
      return;
    }
    auto result = std::make_shared<CrabToPose::Result>();
    result->result_code = code;
    result->message = msg;
    geometry_msgs::msg::PoseStamped p;
    std::string why;
    if (lookupPose(p, why)) {
      result->final_pose = p;
      result->position_error = std::hypot(
        p.pose.position.x - goal_.target.pose.position.x,
        p.pose.position.y - goal_.target.pose.position.y);
      result->yaw_error = std::abs(normalizeAngle(tf2::getYaw(p.pose.orientation) - goal_.keep_yaw));
    }
    if (timer_) {
      timer_->cancel();
      timer_.reset();
    }
    if (canceled) {
      gh->canceled(result);
    } else if (code == CrabToPose::Result::SUCCESS) {
      gh->succeed(result);
    } else {
      gh->abort(result);
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      active_ = false;
      current_goal_.reset();
    }
    phase_ = Phase::IDLE;
    RCLCPP_INFO(get_logger(), "横移动作结束: code=%u %s", code, msg.c_str());
  }

  void abortWith(uint8_t code, const std::string & msg)
  {
    // 任何失败都必须先停车，并把执行权交还（交还流程由 RELEASE 阶段完成）
    publishStop();
    last_result_code_ = code;
    last_result_msg_ = msg;
    phase_ = Phase::RELEASE;
    startPhaseClock();
    RCLCPP_ERROR(get_logger(), "[CRAB] 失败 code=%u: %s", code, msg.c_str());
  }

  // ---- 反馈 ----
  void publishFeedback(const std::string & phase, double err, double yaw_err,
    double remaining, double progress, double margin)
  {
    auto gh = current_goal_;
    if (!gh) {
      return;
    }
    auto fb = std::make_shared<CrabToPose::Feedback>();
    geometry_msgs::msg::PoseStamped p;
    std::string why;
    if (lookupPose(p, why)) {
      fb->current_pose = p;
    }
    fb->position_error = err;
    fb->yaw_error = yaw_err;
    fb->remaining_distance = remaining;
    fb->progress = progress;
    fb->min_clearance = margin;
    fb->actual_mode = stateSnapshot().actual_mode;   // 加锁快照，禁止裸读
    fb->phase = phase;
    gh->publish_feedback(fb);
  }

  // ---- 主体 ----
  // 2026-10-28: 方向锥能力运行中刷新
  // ------------------------------------------------------------
  // max_dir_deg_ / allow_reverse_vx_ 原本只在构造时读一次。
  // 标定流程（运行时临时开放 → 实测 → 恢复）不重启节点，
  // 不刷新就会在本节点这一层误拒：
  //   · 标定时仍按旧值 0° 拦截，尽管桥已接受；
  //   · 写入实测值但未重启时仍按旧值报“超范围”。
  // 本函数只让参数生效，判定仍用同一个 crabDirAllowed()。
  void refreshCrabCapability()
  {
    manda_motion::CrabCapability cap;
    cap.protocol_deg = get_parameter("crab_protocol_dir_deg").as_double();
    cap.verified_deg = get_parameter("crab_dir_verified_deg").as_double();
    cap.allow_unverified = get_parameter("crab_allow_unverified_start").as_bool();
    const double eff = manda_motion::effectiveCrabDirDeg(cap);
    const bool rev = get_parameter("crab_allow_reverse_vx").as_bool();

    if (std::abs(eff - max_dir_deg_) < 1e-9 && rev == allow_reverse_vx_) {
      return;   // 无变化，不打日志（本函数 20 Hz 调用）
    }
    max_dir_deg_ = eff;
    allow_reverse_vx_ = rev;
    RCLCPP_INFO(get_logger(),
      "[CRAB-CAP] 运行参数已刷新: 有效轮角上限 %.1f°（协议 %.1f° / 实测 %.1f° / "
      "允许未验证 %d / 允许反向 %d）",
      max_dir_deg_, cap.protocol_deg, cap.verified_deg,
      static_cast<int>(cap.allow_unverified), static_cast<int>(rev));
  }

  void tick()
  {
    if (!current_goal_) {
      return;
    }
    // ★ 2026-12-02：锁存/保护未就绪 ⇒ 立即停车中止，不等代价图过期。
    if (abortIfMotionDenied("tick")) {
      return;
    }
    if (cancel_requested_.load()) {
      publishStop();
      cancel_requested_.store(false);
      abortWith(CrabToPose::Result::ERR_CANCELED, "调用方取消");
      return;
    }
    if (totalElapsed() > timeout_sec_ + mode_timeout_sec_ + stop_verify_sec_ +
      owner_timeout_sec_ + 5.0)
    {
      // ★ 2026-10-29：RELEASE 阶段不受总超时打断 ★
      //   交接（停车 → 回 0x01 → 释放执行权）有自己的预算，
      //   若在这里再 abortWith(ERR_TIMEOUT) 会重入 RELEASE 并覆盖
      //   已经算出的"交接未完成"原因，让日志自相矛盾。
      if (phase_ != Phase::RELEASE) {
        abortWith(CrabToPose::Result::ERR_TIMEOUT, "动作总超时");
        return;
      }
    }

    // 2026-10-28: 每拍刷新方向锋能力
    // ------------------------------------------------------------
    // 为什么必须刷新：max_dir_deg_ 原本只在构造时算一次。
    // 标定流程是“运行时临时开放 → 测 → 恢复”，不重启节点，
    // 因此不刷新会出现两种误拒绝：
    //   ① 标定时：本节点仍按旧值 0° 拦截，明明桥已接受；
    //   ② 标定后写入实测值但未重启：仍按旧值报“超范围”。
    // 刷新只让参数生效，不改变判定语义（仍用同一个 crabDirAllowed）。
    refreshCrabCapability();

    // ★ 2026-10-29：先过 TF 新鲜度门控，再进各阶段 ★
    //   必须在分发之前：否则 doRun 里虽然也会查，但 HOLD_YAW 等阶段
    //   仍可能用旧位姿动作。这里统一拦一次，失败即 abort。
    if (!guardTfFreshness()) {
      return;
    }

    switch (phase_) {
      case Phase::WAIT_OWNER: doWaitOwner(); break;
      case Phase::WAIT_MODE: doWaitMode(); break;
      case Phase::PRE_CHECK: doPreCheck(); break;
      case Phase::RUN: doRun(); break;
      case Phase::HOLD_YAW: doHoldYaw(); break;
      case Phase::STOP_VERIFY: doStopVerify(); break;
      case Phase::RELEASE: doRelease(); break;
      case Phase::DONE:
      case Phase::IDLE:
      default: break;
    }
  }

  bool checkLocalizationContinuity(std::string & why)
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(
        frame_id_, odom_frame_name_, tf2::TimePointZero, tf2::durationFromSec(0.1));
      return localization_guard_.observe(tf.transform.translation.x,
        tf.transform.translation.y, tf2::getYaw(tf.transform.rotation),
        localization_jump_m_, localization_jump_yaw_deg_ * M_PI / 180.0, why);
    } catch (const std::exception & e) {
      why = std::string("定位连续性检查无法读取 map->odom: ") + e.what();
      return false;
    }
  }

  /// 运行阶段（RUN / HOLD_YAW）的 TF 新鲜度门控。
  ///
  /// 只在这两个阶段生效：PRE_CHECK 之前还没动，掉了也不会撞；
  /// RELEASE 阶段已经停车，掉了也不影响安全，此时报错反而会
  /// 覆盖"交接未完成"的真实原因。
  bool guardTfFreshness()
  {
    if (phase_ != Phase::RUN && phase_ != Phase::HOLD_YAW) {
      return true;
    }
    std::string why;
    if (tfChainsFresh(why) && checkLocalizationContinuity(why)) {
      return true;
    }
    publishStop();
    abortWith(CrabToPose::Result::ERR_NO_TF, "平移中定位链失效，已停车: " + why);
    RCLCPP_ERROR(get_logger(), "[CRAB-TF] %s", why.c_str());
    return false;
  }

  // ============================================================
  // 阶段 1：申请唯一运动执行权
  // ============================================================
  void doWaitOwner()  {
    if (!acquire_future_.has_value()) {
      if (!acquire_cli_->service_is_ready()) {
        if (phaseElapsed() > owner_timeout_sec_) {
          abortWith(CrabToPose::Result::ERR_OWNER_BUSY,
            "执行权服务 /chassis/acquire_motion_owner 不可用");
        }
        return;
      }
      auto req = std::make_shared<manda_motion_interfaces::srv::AcquireMotionOwner::Request>();
      req->owner_name = owner_name_;
      req->requested_mode = static_cast<uint8_t>(crab_mode_);
      req->lease_sec = timeout_sec_ + 20.0;
      acquire_future_ = acquire_cli_->async_send_request(req);
      return;
    }
    if (acquire_future_->wait_for(0s) != std::future_status::ready) {
      if (phaseElapsed() > owner_timeout_sec_) {
        abortWith(CrabToPose::Result::ERR_OWNER_BUSY, "申请执行权超时");
      }
      return;
    }
    auto res = acquire_future_->get();
    acquire_future_.reset();
    if (!res || !res->success) {
      abortWith(CrabToPose::Result::ERR_OWNER_BUSY,
        "执行权申请被拒绝: " + (res ? res->message : std::string("无响应")));
      return;
    }
    token_ = res->token;
    RCLCPP_INFO(get_logger(), "[CRAB] 已取得执行权 token=%u", token_);

    // 先显式请求 0x02（带轮角验证要求），再等确认
    requestMode();
    phase_ = Phase::WAIT_MODE;
    startPhaseClock();
  }

  void requestMode()
  {
    if (!mode_cli_->service_is_ready()) {
      return;
    }
    // ============================================================
    // ★ 2026-10-29：require_wheel_ready 从【目标】到【桥】必须真生效 ★
    // ------------------------------------------------------------
    // 旧实现只用节点参数，goal 里的 require_wheel_ready 被完全忽略，
    // 于是"目标要求先到位再起步、桥实际不要求"这种不一致无法被发现。
    // 现在取【单调或】(yaml 为下限，目标可追加要求)：
    //   effective = 参数(yaml) || goal
    // 语义：
    //   · yaml=true  ⇒ 永远要求（调用方无法暗中放宽）；
    //   · yaml=false ⇒ 调用方可以按本次任务要求更严。
    // 注意：本车 VCU 是"先驱动后转向"，若设 true 必须已在现场确认
    //   VCU 会先摆轮；否则桥会在 crab_steer_ready_timeout_ms 后
    //   报 kFaultWheelNotReady 停车（这是有意的保守行为）。
    // ============================================================
    const bool effective_require = require_wheel_ready_ || goal_.require_wheel_ready;
    if (effective_require != require_wheel_ready_) {
      RCLCPP_INFO(get_logger(),
        "[CRAB] 本次目标显式要求'四轮到位后再起步'（节点参数=%d, 目标=%d）"
        "⇒ 按 %d 请求桥",
        static_cast<int>(require_wheel_ready_),
        static_cast<int>(goal_.require_wheel_ready),
        static_cast<int>(effective_require));
    }
    auto req = std::make_shared<manda_motion_interfaces::srv::RequestMotionMode::Request>();
    req->token = token_;
    req->requested_mode = static_cast<uint8_t>(crab_mode_);
    req->require_wheel_ready = effective_require;
    req->speed_ref = max_speed_goal_;
    request_future_ = mode_cli_->async_send_request(req);
  }

  // ============================================================
  // 阶段 2：等待 0x02 确认（真实 CAN 反馈，不用缓存重发）
  // ============================================================
  void doWaitMode()
  {
    if (!mode_request_sent_) {
      if (!request_future_.has_value()) {
        requestMode();
        if (!request_future_.has_value()) {
          if (phaseElapsed() > mode_timeout_sec_) {
            abortWith(CrabToPose::Result::ERR_MODE_REJECTED,
              "模式请求服务不可用");
          }
          return;
        }
      }
      if (request_future_->wait_for(0s) == std::future_status::ready) {
        auto res = request_future_->get();
        request_future_.reset();
        mode_request_sent_ = true;
        if (!res || !res->success) {
          abortWith(CrabToPose::Result::ERR_MODE_REJECTED,
            "0x02 请求被拒绝: " + (res ? res->message : std::string("无响应")));
          return;
        }
        RCLCPP_INFO(get_logger(), "[CRAB] 0x02 请求已受理: %s", res->message.c_str());
      } else if (phaseElapsed() > mode_timeout_sec_) {
        abortWith(CrabToPose::Result::ERR_MODE_REJECTED, "0x02 请求响应超时");
      }
      return;
    }

    if (!stateSeen()) {
      if (phaseElapsed() > mode_timeout_sec_) {
        abortWith(CrabToPose::Result::ERR_MODE_TIMEOUT,
          "未收到 /chassis/motion_state");
      }
      return;
    }
    // 只接受【新鲜】状态：fb_age_sec 由桥按真实 0x104 帧时间计算
    const double state_age = stateAgeSec();
    if (state_age > 1.0) {
      if (phaseElapsed() > mode_timeout_sec_) {
        abortWith(CrabToPose::Result::ERR_MODE_TIMEOUT, "底盘状态已过期");
      }
      return;
    }
    const MotionState st = stateSnapshot();
    if (st.estop) {
      abortWith(CrabToPose::Result::ERR_ESTOP, "底盘急停/故障，取消横移");
      return;
    }
    if (st.remote_override) {
      abortWith(CrabToPose::Result::ERR_ESTOP, "人工接管中，取消横移");
      return;
    }
    if (st.mode_ready &&
      st.actual_mode == static_cast<uint8_t>(crab_mode_) &&
      st.owner_token == token_)
    {
      RCLCPP_INFO(get_logger(),
        "[CRAB] 0x02 已确认 (fb_seq=%u, age=%.0fms, wheel_verified=%d)",
        st.fb_seq, st.fb_age_sec * 1000.0,
        static_cast<int>(st.wheel_angle_verified));
      phase_ = Phase::PRE_CHECK;
      startPhaseClock();
      return;
    }
    if (phaseElapsed() > mode_timeout_sec_) {
      abortWith(CrabToPose::Result::ERR_MODE_TIMEOUT,
        "等待 0x02 确认超时 (当前模式=" + std::to_string(st.actual_mode) +
        ", stage=" + std::to_string(st.stage) + ")");
    }
  }

  // ============================================================
  // 阶段 3：全段预检（整条平移扫掠，含车体内部）
  // ============================================================
  void doPreCheck()
  {
    std::string why;
    if (!tfChainsFresh(why) || !checkLocalizationContinuity(why)) {
      abortWith(CrabToPose::Result::ERR_NO_TF, why);
      return;
    }
    geometry_msgs::msg::PoseStamped p;
    if (!lookupPose(p, why)) {
      abortWith(CrabToPose::Result::ERR_NO_TF, why);
      return;
    }
    nav_msgs::msg::OccupancyGrid::SharedPtr grid;
    if (!costmapFresh(why, grid)) {
      abortWith(CrabToPose::Result::ERR_NO_COSTMAP, why);
      return;
    }
    const double yaw = tf2::getYaw(p.pose.orientation);
    const auto q = makeQuery(grid);
    // ★ 2026-10-29：位姿（位置 + 朝向）必须整体转换到代价图坐标系 ★
    //   只转位置会把车体轮廓转偏；yaw 不转则等于"车身朝向错了一个
    //   map→costmap 的偏航角"，扫掠结果不可信。
    manda_collision_check::Rigid2D tf;
    if (!frameTransform(grid->header.frame_id, tf, why)) {
      abortWith(CrabToPose::Result::ERR_NO_TF, why);
      return;
    }
    double sx = 0.0, sy = 0.0, syaw = 0.0;
    tf.applyPose(p.pose.position.x, p.pose.position.y, yaw, sx, sy, syaw);
    double gx = 0.0, gy = 0.0;
    tf.applyPoint(goal_.target.pose.position.x, goal_.target.pose.position.y, gx, gy);
    const auto r = manda_collision_check::sweepTranslation(
      q, footprint_,
      syaw,
      sx, sy,
      gx, gy,
      sample_step_, 0.0);
    if (!r.ok) {
      abortWith(CrabToPose::Result::ERR_COLLISION, "全段平移预检失败: " + r.reason);
      return;
    }
    pre_check_margin_ = 1.0;
    pre_checked_ = true;
    best_remaining_ = std::hypot(
      goal_.target.pose.position.x - p.pose.position.x,
      goal_.target.pose.position.y - p.pose.position.y);
    initial_remaining_ = std::max(1e-3, best_remaining_);
    best_remaining_stamp_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(get_logger(), "[CRAB] 全段预检通过: %s", r.reason.c_str());
    phase_ = Phase::RUN;
    startPhaseClock();
  }

  // ============================================================
  // 阶段 4：闭环平移
  // ============================================================
  void doRun()
  {
    std::string why;
    double feedback_age = 0.0;
    const MotionState st = stateSnapshot(&feedback_age);
    if (st.estop) {
      abortWith(CrabToPose::Result::ERR_ESTOP, "底盘急停");
      return;
    }
    if (st.remote_override) {
      abortWith(CrabToPose::Result::ERR_ESTOP, "人工接管");
      return;
    }
    if (!manda_motion::freshFeedback(feedback_age) || st.fault_flags != 0 ||
      st.switch_in_progress || st.owner_token != token_) {
      abortWith(CrabToPose::Result::ERR_MODE_TIMEOUT,
        "平移中底盘反馈过期、故障或执行权失效，已停车");
      return;
    }
    if (!st.mode_ready ||
      st.actual_mode != static_cast<uint8_t>(crab_mode_))
    {
      abortWith(CrabToPose::Result::ERR_MODE_TIMEOUT,
        "0x02 模式丢失 (actual=" + std::to_string(st.actual_mode) + ")");
      return;
    }

    geometry_msgs::msg::PoseStamped p;
    if (!lookupPose(p, why)) {
      abortWith(CrabToPose::Result::ERR_NO_TF, why);
      return;
    }
    nav_msgs::msg::OccupancyGrid::SharedPtr grid;
    if (!runCostmapFresh(why, grid)) {
      // ★ 2026-12-02：区分“真代价图断流”与“导航栈被运动保护 PAUSE”。
      //   后者会让 local_costmap 随 controller_server 去激活而停发，
      //   报成“代价图故障”会把人引到错误方向。
      const auto perm = guardPermission();
      if (perm == manda_motion::GuardPermission::kDenyLatched ||
        perm == manda_motion::GuardPermission::kDenyFault)
      {
        std::string guard_why;
        (void)guardPermission(&guard_why);
        publishStop();
        abortWith(CrabToPose::Result::ERR_MOTION_LATCHED,
          std::string("运动保护") + manda_motion::guardPermissionName(perm) +
          "（" + guard_why + "）⇒ 已停止横移。代价图停发是导航栈被 PAUSE "
          "的结果，不是地图源故障；需人工重启导航栈");
        return;
      }
      abortWith(CrabToPose::Result::ERR_NO_COSTMAP, why);
      return;
    }

    const double x = p.pose.position.x;
    const double y = p.pose.position.y;
    const double yaw = tf2::getYaw(p.pose.orientation);
    const double gx = goal_.target.pose.position.x;
    const double gy = goal_.target.pose.position.y;

    // 地图误差 -> 当前车体坐标
    const double dx = gx - x;
    const double dy = gy - y;
    const double ex_b = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double ey_b = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    const double remaining = std::hypot(dx, dy);

    // yaw 保持检查：超限先停车，由上层用 0x04 校正后重试
    const double yaw_err = normalizeAngle(yaw - goal_.keep_yaw);
    const double yaw_err_deg = std::abs(yaw_err) * 180.0 / M_PI;
    if (yaw_err_deg > yaw_abort_tol_deg_) {
      abortWith(CrabToPose::Result::ERR_YAW_DRIFT,
        "平移中车头漂移 " + std::to_string(static_cast<int>(yaw_err_deg)) +
        "° 超过门限，先停车再用 0x04 校正");
      return;
    }
    if (yaw_err_deg > yaw_hold_tol_deg_) {
      // 轻度超限：停车并交回上层校正（不在 0x02 里加 Vz）
      abortWith(CrabToPose::Result::ERR_YAW_DRIFT,
        "平移中车头漂移 " + std::to_string(static_cast<int>(yaw_err_deg)) +
        "° 超过保持目标，停车校正");
      return;
    }

    // 到位判定：位置 + 实测速度（不是"速度×时间"）
    if (remaining <= pos_tol_ &&
      manda_motion::stoppedVelocity(st.vx, st.vy, st.vz, still_speed_eps_)) {
      publishStop();
      phase_ = Phase::STOP_VERIFY;
      startPhaseClock();
      publishFeedback("到位判定中", remaining, yaw_err, remaining, 1.0, pre_check_margin_);
      return;
    }

    // 净进展检查
    if (remaining < best_remaining_ - no_progress_dist_m_) {
      best_remaining_ = remaining;
      best_remaining_stamp_ = std::chrono::steady_clock::now();
    } else if (std::chrono::duration<double>(
        std::chrono::steady_clock::now() - best_remaining_stamp_).count() >
      no_progress_sec_ && remaining > pos_tol_)
    {
      abortWith(CrabToPose::Result::ERR_NO_PROGRESS,
        "净进展不足（剩余 " + std::to_string(remaining) + " m）");
      return;
    }

    // 制动距离减速：v = sqrt(2*a*(remaining - pos_tol/2))
    const double brake_room = std::max(0.0, remaining - pos_tol_ * 0.5);
    double v = std::min(max_speed_goal_, std::sqrt(2.0 * decel_ * brake_room));
    if (remaining > pos_tol_ * 2.0) {
      v = std::max(v, std::min(max_speed_goal_, min_speed_));
    } else {
      v = std::min(v, min_speed_);
    }
    if (remaining < 1e-6) {
      v = 0.0;
    }

    // 执行中的制动预测扫掠：只检查未来 brake + margin 的一段
    // ★ 2026-10-27 复核第 3 条：把制动距离口径写清楚 ★
    //   复核要求"确认横移时是否持续检查最新障碍物，以及当前速度下的制动范围"。
    //   这里每拍用**最新的**代价图快照做一次前视扫掠，前视长度取
    //        look = v * brake_reaction_sec + v²/(2*decel) + brake_margin
    //   即"反应时间走过的距离 + 纯制动距离 + 安全余量"，
    //   而不是原来硬编码的 v*0.5。
    //   当前值：v=0.05, reaction=0.5 s, decel=0.05 ⇒
    //       0.025 + 0.025 + 0.10 = 0.150 m
    //   大于实际制动距离 0.025 m，余量充足。
    const double brake_dist =
      v * std::max(0.0, brake_reaction_sec_) + v * v / (2.0 * std::max(1e-6, decel_));
    const double look = std::min(remaining, brake_dist + brake_margin_m_);
    if (look > 0.02 && remaining > 1e-6) {
      const double ux = dx / remaining;
      const double uy = dy / remaining;
      const auto q = makeQuery(grid);
      // ★ 2026-10-29：位置、朝向、前视方向必须**一起**转到代价图坐标系 ★
      //   运行图默认是局部滚动窗（global_frame=odom_combined），而这里的
      //   x/y/yaw 都是 map 系。旧实现只转位置，朝向与前视方向仍是 map 系：
      //   map→odom 一旦有偏航差（长走廊常见），车体轮廓和前视方向就整体转偏，
      //   于是"前方明明空"被判碰撞，或反过来漏掉真实障碍。
      manda_collision_check::Rigid2D tf;
      if (!frameTransform(grid->header.frame_id, tf, why)) {
        abortWith(CrabToPose::Result::ERR_NO_TF, why);
        return;
      }
      double qx = 0.0, qy = 0.0, qyaw = 0.0;
      tf.applyPose(x, y, yaw, qx, qy, qyaw);
      double gux = 0.0, guy = 0.0;
      tf.applyVector(ux, uy, gux, guy);
      const auto r = manda_collision_check::sweepTranslation(
        q, footprint_, qyaw, qx, qy, qx + gux * look, qy + guy * look,
        sample_step_, 0.0);
      if (!r.ok) {
        // 障碍出现 / 地图更新导致前方不再通行 ⇒ 立即停车
        abortWith(CrabToPose::Result::ERR_COLLISION,
          "执行中制动前视扫掠失败（前视 " + std::to_string(look) +
          " m，含反应+制动+余量）: " + r.reason);
        return;
      }
    }

    // ★ 2026-10-28：x 残差死区 ★
    //   方向锥 [0°,+90°] 里没有负 Vx，纯侧移修不了 -x 残差。
    //   起步抹胎留下的几毫米 -x 会让方向从 90° 向 91° 爬，
    //   最终越过吸附容差整段中止（实测 90.06→91.06→91.50 ⇒ 中止）。
    //   |ex| < steer_x_deadband_ 时按 0 处理，保持纯侧移。
    //   是否到位仍用完整 remaining 与 pos_tol 判定，不放宽。
    const double ex_cmd =
      (std::abs(ex_b) < steer_x_deadband_) ? 0.0 : ex_b;
    const double rem_cmd = std::hypot(ex_cmd, ey_b);
    const double vx0 = (rem_cmd > 1e-6) ? (ex_cmd / rem_cmd) * v : 0.0;
    const double vy0 = (rem_cmd > 1e-6) ? (ey_b / rem_cmd) * v : 0.0;

    // ★ 2026-10-28 新增：方向小量吸附 ★
    //   纯 90° 侧移时 ex_b 只有零点几毫米，TF 噪声会让它变号，
    //   方向从 +89.9° 跳到 +90.3° ⇒ 需要 Vx<0 ⇒ 被整条拒绝并中止。
    //   实测就在 90.3° 上触发过。越界量 <= dir_snap_tol_deg 时把
    //   速度向量旋到能力边界（仍在锥内），合速度不变。
    double vx = vx0;
    double vy = vy0;
    {
      const double rel0 = std::atan2(vy0, vx0) * 180.0 / M_PI;
      if (manda_motion::crabSnapDirToCone(vx, vy, max_dir_deg_,
          allow_reverse_vx_, dir_snap_tol_deg_))
      {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
          "[CRAB-DIR] 方向 %+.2f° 越界 %.2f°，已吸附到 %+.2f°（上限 %.1f°，仍在锥内）",
          rel0, std::abs(std::atan2(vy, vx) * 180.0 / M_PI - rel0),
          std::atan2(vy, vx) * 180.0 / M_PI, max_dir_deg_);
      }
    }

    // ★ 2026-10-27 新增：方向能力保护 ★
    //   桥在拒绝时**整条向量作废并停车**（不再只把 Vx 清 0）。
    //   如果不在这里提前拦，车会因一次被拒而突然停住、或只侧向漂，
    //   两种都不是我们要的行为。包络方向是执行期间实时算的
    //   （受位姿抖动影响），所以协调器的静态校验不够，这里必须兜一次。
    {
      const double rel_deg = std::atan2(vy, vx) * 180.0 / M_PI;
      if (!manda_motion::crabDirAllowed(rel_deg, max_dir_deg_, allow_reverse_vx_)) {
        char buf[288];
        std::snprintf(buf, sizeof(buf),
          "横移方向 %.1f°（相对车头）不在允许范围（有效轮角上限 %.1f°，"
          "反向%s）。桥会整条拒绝并停车，已提前中止。",
          rel_deg, max_dir_deg_, allow_reverse_vx_ ? "已允许" : "未允许");
        abortWith(CrabToPose::Result::ERR_WHEEL_NOT_READY, buf);
        return;
      }
    }

    publishCrab(vx, vy);

    publishFeedback("平移中", remaining, yaw_err, remaining,
      1.0 - remaining / std::max(1e-6, initial_remaining_), pre_check_margin_);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "[CRAB-RUN] pos(%.3f,%.3f,%.1f°) -> (%.3f,%.3f) body_err(%.3f,%.3f) "
      "rem=%.3f v=%.3f cmd(%.3f,%.3f) yaw_err=%.1f°",
      x, y, yaw * 180.0 / M_PI, gx, gy, ex_b, ey_b, remaining, v, vx, vy, yaw_err_deg);
  }

  void doHoldYaw()
  {
    // 预留：若将来把 0x04 校正内嵌到本执行器，在此实现。
    // 当前策略：先停车 → 由多模式协调器用 0x04 校正 → 重新预检后重试。
    abortWith(CrabToPose::Result::ERR_YAW_DRIFT, "需要先校正车头朝向");
  }

  // ============================================================
  // 阶段 5：停稳确认（用实测速度，不用定时器猜）
  // ============================================================
  void doStopVerify()
  {
    publishStop();
    std::string why;
    geometry_msgs::msg::PoseStamped p;
    if (!tfChainsFresh(why) || !checkLocalizationContinuity(why) || !lookupPose(p, why)) {
      abortWith(CrabToPose::Result::ERR_NO_TF, "收尾定位复核失败: " + why);
      return;
    }
    double age = 0.0;
    const auto st = stateSnapshot(&age);
    if (!manda_motion::freshFeedback(age) || st.estop || st.remote_override ||
      st.fault_flags != 0 || st.owner_token != token_) {
      abortWith(CrabToPose::Result::ERR_MODE_TIMEOUT, "收尾底盘反馈/执行权失效");
      return;
    }
    const bool pose_ok = std::hypot(p.pose.position.x - goal_.target.pose.position.x,
      p.pose.position.y - goal_.target.pose.position.y) <= pos_tol_ &&
      std::abs(normalizeAngle(tf2::getYaw(p.pose.orientation) - goal_.keep_yaw)) <=
      yaw_hold_tol_deg_ * M_PI / 180.0;
    if (!pose_ok) {
      abortWith(CrabToPose::Result::ERR_NO_PROGRESS, "停车期间位姿已离开到位容差");
      return;
    }
    if (manda_motion::stoppedVelocity(st.vx, st.vy, st.vz, still_speed_eps_)) {
      still_ms_ += 1000.0 / control_hz_;
    } else {
      still_ms_ = 0.0;
    }
    if (still_ms_ >= 300.0) {
      phase_ = Phase::RELEASE;
      startPhaseClock();
      return;
    }
    if (phaseElapsed() > stop_verify_sec_) {
      abortWith(CrabToPose::Result::ERR_NOT_STOPPED, "停车确认超时");
    }
  }

  // ============================================================
  // 阶段 6：交还执行权（显式回 0x01）
  // ------------------------------------------------------------
  // ★ 2026-10-29 修正 ①（交接未完成不得报成功）★
  //   旧实现 `if (back_to_ack || phaseElapsed() > stop_verify_sec_)` 的
  //   超时分支沿用 last_result_code_，于是桥没回到 0x01 也会报"横移到位"。
  //   现在：只有【新鲜状态 + ACTIVE_01 + OWNER_NONE】才算成功。
  //
  // ★ 2026-10-29 修正 ②（本次）：释放请求必须只发一次 ★
  //   旧实现用 `release_future_.has_value()` 判断"是否已发过请求"，
  //   但拿到响应后会 reset() 它 ⇒ 下一拍又变成"没发过"⇒ 再发。
  //   现场后果（PID 79757，15:18）：8.1 s 内发了 81 次，
  //   桥每次都 enterState(PREPARE_RETURN_01) 并重置 400 ms 停稳确认窗口
  //   ⇒ 桥永远停不下来 ⇒ 执行器 8 s 预算耗尽 → code=8。
  //   现在用显式状态机 release_stage_：
  //     Idle     —— 只在这里允许发请求；
  //     Sending  —— 等本次响应；
  //     Accepted —— 只轮询状态，**永不再发请求**。
  // ============================================================
  void doRelease()
  {
    // 交接有自己的**独立硬超时**：从第一次进入 RELEASE 起算，
    // 之后即使因重入再次进入也不重置预算（否则会被无限延长）。
    if (!release_started_) {
      release_started_ = true;
      release_start_stamp_ = std::chrono::steady_clock::now();
    }
    publishStop();

    // ---- 1) Idle：本阶段唯一允许发请求的地方 ----
    if (release_stage_ == ReleaseStage::Idle) {
      if (token_ == 0) {
        // 从未取得执行权（例如在申请阶段就失败了）：无需释放，直接看状态
        release_stage_ = ReleaseStage::Accepted;
      } else if (!release_cli_->service_is_ready()) {
        if (releaseElapsed() > owner_timeout_sec_) {
          setHandoffFailure("释放执行权服务不可用（/chassis/release_motion_owner）");
        }
        return;
      } else {
        auto req = std::make_shared<
          manda_motion_interfaces::srv::ReleaseMotionOwner::Request>();
        req->token = token_;
        req->return_to_mode_01 = true;
        release_future_ = release_cli_->async_send_request(req);
        release_stage_ = ReleaseStage::Sending;
        release_req_stamp_ = std::chrono::steady_clock::now();
        RCLCPP_INFO(get_logger(),
          "[CRAB] 已发送释放请求（token=%u，本阶段只发这一次）", token_);
        return;
      }
    }

    // ---- 2) Sending：等本次响应；拿到后进入 Accepted ----
    if (release_stage_ == ReleaseStage::Sending) {
      if (!release_future_.has_value()) {
        // 理论上不会发生（只有 Idle 会清空 future）——保守转 Accepted
        release_stage_ = ReleaseStage::Accepted;
      } else if (release_future_->wait_for(0s) != std::future_status::ready) {
        if (releaseElapsed() > handoffBudgetSec()) {
          setHandoffFailure("释放执行权响应超时");
        }
        return;
      } else {
        auto res = release_future_->get();
        release_future_.reset();
        release_accepted_ = (res != nullptr);
        RCLCPP_INFO(get_logger(), "[CRAB] 释放请求已受理: %s",
          res ? res->message.c_str() : "无响应");
        release_stage_ = ReleaseStage::Accepted;   // ★ 之后只轮询，不再发
      }
    }

    // ---- 3) Accepted：只等"实际状态回到 ACTIVE_01 + owner NONE" ----
    // 等桥真正回到 0x01 且释放 owner，才算交接完成。
    // 陈旧状态不能当依据（桥可能已经掉线，缓存里还留着 ACTIVE_01）。
    double feedback_age = 0.0;
    const MotionState st = stateSnapshot(&feedback_age);
    const bool seen = stateSeen();
    manda_motion::HandoffInput hi;
    hi.state_seen = seen;
    hi.state_age_sec = seen ? feedback_age : -1.0;
    hi.max_state_age_sec = 1.0;
    hi.elapsed_sec = releaseElapsed();
    hi.budget_sec = handoffBudgetSec();
    hi.stage = st.stage;
    hi.owner = st.owner;
    hi.actual_mode = st.actual_mode;
    hi.mode_ready = st.mode_ready;

    if (hi.elapsed_sec > hi.budget_sec) {
      setHandoffFailure("回切交接已超过独立硬超时");
      return;
    }
    const auto verdict = manda_motion::evaluateHandoff(
      hi, MotionState::STAGE_ACTIVE_01, MotionState::OWNER_NONE);

    if (verdict.done() && manda_motion::readyForOriginal(
        st, feedback_age, MotionState::STAGE_ACTIVE_01, MotionState::OWNER_NONE)) {
      RCLCPP_INFO(get_logger(), "[CRAB] %s", verdict.detail.c_str());
      token_ = 0;
      if (last_result_code_ == CrabToPose::Result::SUCCESS) {
        std::string why;
        geometry_msgs::msg::PoseStamped p;
        if (!tfChainsFresh(why) || !checkLocalizationContinuity(why) || !lookupPose(p, why)) {
          finish(CrabToPose::Result::ERR_NO_TF, "交接后定位复核失败: " + why);
        } else if (std::hypot(p.pose.position.x - goal_.target.pose.position.x,
            p.pose.position.y - goal_.target.pose.position.y) > pos_tol_ ||
          std::abs(normalizeAngle(tf2::getYaw(p.pose.orientation) - goal_.keep_yaw)) >
          yaw_hold_tol_deg_ * M_PI / 180.0) {
          finish(CrabToPose::Result::ERR_NO_PROGRESS, "交接后位姿不在到位容差内");
        } else {
          finish(CrabToPose::Result::SUCCESS, "横移到位");
        }
      } else {
        finish(last_result_code_, last_result_msg_);
      }
      return;
    }
    if (verdict.failed() || releaseElapsed() > handoffBudgetSec()) {
      setHandoffFailure(verdict.detail + "；未确认新鲜停稳/无故障状态");
    }
  }

  /// 交接失败时**保留最初失败原因**，同时把交接失败记进消息。
  ///   旧实现无论主因是什么都会把 code 覆盖成 ERR_MODE_TIMEOUT，
  ///   于是"无进展(code=11)"这种真实死因被"交接失败(code=8/12)"盖掉。
  ///   现在：若已有非 SUCCESS 的主因，保留该 code，只追加交接说明。
  void setHandoffFailure(const std::string & why)
  {
    RCLCPP_ERROR(get_logger(), "[CRAB] 交接未完成: %s", why.c_str());
    if (last_result_code_ == CrabToPose::Result::SUCCESS) {
      // 横移本身成功，但控制权没交回来 —— 绝不能算成功
      last_result_code_ = CrabToPose::Result::ERR_MODE_TIMEOUT;
      last_result_msg_ = "横移已到位但交接未完成: " + why;
    } else {
      // 保留主因（如 ERR_NO_PROGRESS），只追加交接说明
      last_result_msg_ += " | 且交接未完成: " + why;
    }
    token_ = 0;
    finish(last_result_code_, last_result_msg_);
  }

  /// 交接预算：等"回到 0x01 + 释放执行权"的独立硬超时。
  /// 该值由参数 mode_handoff_budget_sec 唯一决定（与协调器同名同义），
  /// 不是由 stop_verify/mode_timeout/owner_timeout 相加推出来的。
  double handoffBudgetSec() const
  {
    return mode_handoff_budget_sec_;
  }

  /// 从第一次进入 RELEASE 起算，重入不重置 —— 保证是**硬**超时。
  double releaseElapsed() const
  {
    if (!release_started_) {
      return 0.0;
    }
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now() - release_start_stamp_).count();
  }

  // ---- 数据 ----
  void loadFootprint(const std::string & text)
  {
    footprint_.clear();
    // 极简 JSON 解析：只接受 [[x,y],[x,y],...]，不引入额外依赖
    std::string s = text;
    for (char & c : s) {
      if (c == '[' || c == ']' || c == ',') {
        c = ' ';
      }
    }
    std::istringstream is(s);
    double a = 0.0, b = 0.0;
    while (is >> a >> b) {
      footprint_.push_back(manda_collision_check::Point2{a, b});
    }
    if (footprint_.size() < 3) {
      RCLCPP_ERROR(get_logger(),
        "footprint 解析失败（<3 个顶点），横移将因无法确认安全而被拒绝");
      footprint_.clear();
      return;
    }
    footprint_ = manda_collision_check::padFootprint(footprint_, footprint_padding_);
    RCLCPP_INFO(get_logger(), "footprint: %zu 个顶点 (已含 padding %.3f m)",
      footprint_.size(), footprint_padding_);
  }

  // ---- 成员 ----
  std::string frame_id_, robot_base_frame_, cmd_topic_, odom_topic_, costmap_topic_,
    state_topic_, owner_name_;
  /// 运行中用的实时代价图（局部滚动窗口）
  std::string run_costmap_topic_;
  double max_speed_{0.05}, min_speed_{0.008}, accel_{0.05}, decel_{0.05};
  double pos_tol_{0.05}, yaw_hold_tol_deg_{5.0}, yaw_abort_tol_deg_{15.0};
  double control_hz_{20.0}, default_timeout_sec_{60.0}, mode_timeout_sec_{4.0};
  double owner_timeout_sec_{3.0}, stop_verify_sec_{3.0}, still_speed_eps_{0.008};
  /// 交还执行权 + 等回 0x01 的独立硬超时（秒）。唯一参数源。
  double mode_handoff_budget_sec_{8.0};
  double localization_jump_m_{0.05}, localization_jump_yaw_deg_{3.0};
  manda_motion::LocalizationContinuityGuard localization_guard_;
  /// RELEASE 阶段的起点（重入不重置 ⇒ 硬超时）
  bool release_started_{false};
  std::chrono::steady_clock::time_point release_start_stamp_{};
  /// 释放请求子状态（Idle/Sending/Accepted），见 doRelease()
  ReleaseStage release_stage_{ReleaseStage::Idle};
  bool release_accepted_{false};
  std::chrono::steady_clock::time_point release_req_stamp_{};
  double costmap_stale_sec_{3.0}, no_progress_sec_{4.0}, no_progress_dist_m_{0.02};
  // ---- TF 新鲜度（两段分判 + 时间戳推进）----
  double tf_stale_stop_sec_{1.0}, loc_stale_stop_sec_{5.0};
  double tf_stall_detect_sec_{1.0}, loc_stall_detect_sec_{1.2};
  std::string odom_frame_name_{"odom_combined"};
  bool odom_watch_seen_{false}, loc_watch_seen_{false};
  double odom_watch_stamp_{-1.0}, loc_watch_stamp_{-1.0};
  double odom_watch_change_sec_{0.0}, loc_watch_change_sec_{0.0};
  double brake_margin_m_{0.10}, sample_step_{0.02}, footprint_padding_{0.01};
  /// 制动前视的反应时间（秒）。前视 = v*reaction + v²/(2*decel) + margin
  double brake_reaction_sec_{0.5};
  bool treat_unknown_as_blocked_{true}, require_wheel_ready_{true};
  /// 方向吸附容差（度），0 = 关闭
  double dir_snap_tol_deg_{1.5};
  /// x 残差死区（米）：|ex|<本值时视为 0（纯侧移修不了负 x）
  double steer_x_deadband_{0.015};
  // 蟹形方向锥：allow_reverse_vx_ 必须与桥的 crab_allow_reverse_vx 一致
  bool allow_reverse_vx_{false};
  double max_dir_deg_{45.0};
  int ackermann_mode_{1}, crab_mode_{2};

  std::vector<manda_collision_check::Point2> footprint_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  /// 运行中用的实时代价图订阅（局部滚动窗口）
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr run_costmap_sub_;
  rclcpp::Subscription<MotionState>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::CallbackGroup::SharedPtr service_cb_group_;
  rclcpp::Client<manda_motion_interfaces::srv::AcquireMotionOwner>::SharedPtr acquire_cli_;
  rclcpp::Client<manda_motion_interfaces::srv::ReleaseMotionOwner>::SharedPtr release_cli_;
  rclcpp::Client<manda_motion_interfaces::srv::RequestMotionMode>::SharedPtr mode_cli_;
  rclcpp_action::Server<CrabToPose>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr timer_;

  // ★ 2026-12-02：运动保护许可（/motion_guard/status 是唯一判定依据）
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr guard_ready_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr guard_status_sub_;
  mutable std::mutex guard_mutex_;
  manda_motion::GuardLatchTracker guard_latch_;
  bool guard_status_seen_ = false;
  std::string guard_status_text_;
  std::chrono::steady_clock::time_point guard_status_stamp_{};
  double guard_status_max_age_sec_ = 3.0;
  std::atomic<bool> guard_ready_{false};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  // 2026-10-26: 多线程执行器下这些数据被订阅回调与 tick() 并发访问
  mutable std::mutex grid_mutex_;
  mutable std::mutex state_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr costmap_;
  std::chrono::steady_clock::time_point costmap_stamp_{};
  /// 运行图快照与时间戳（与 costmap_ 共用 grid_mutex_ 保护）
  nav_msgs::msg::OccupancyGrid::SharedPtr run_costmap_;
  std::chrono::steady_clock::time_point run_costmap_stamp_{};
  bool run_costmap_warned_{false};
  MotionState last_state_;
  std::chrono::steady_clock::time_point state_stamp_{};
  bool state_seen_{false};
  std::atomic<float> odom_vx_{0.0f};
  std::atomic<float> odom_vy_{0.0f};
  std::chrono::steady_clock::time_point odom_stamp_{};

  std::mutex mutex_;
  bool active_{false};
  std::shared_ptr<GoalHandle> current_goal_;
  std::atomic_bool cancel_requested_{false};
  CrabToPose::Goal goal_{};

  Phase phase_{Phase::IDLE};
  std::chrono::steady_clock::time_point phase_stamp_{};
  std::chrono::steady_clock::time_point start_stamp_{};
  double max_speed_goal_{0.05}, timeout_sec_{60.0};
  uint32_t token_{0};
  bool mode_request_sent_{false};
  bool mode_confirmed_{false};
  bool pre_checked_{false};
  double pre_check_margin_{0.0};
  double initial_remaining_{1.0};
  double best_remaining_{1e9};
  std::chrono::steady_clock::time_point best_remaining_stamp_{};
  double still_ms_{0.0};
  double hold_yaw_target_{0.0};
  uint8_t last_result_code_{0};
  std::string last_result_msg_;
  std::optional<std::shared_future<
      std::shared_ptr<manda_motion_interfaces::srv::AcquireMotionOwner::Response>>>
    acquire_future_;
  std::optional<std::shared_future<
      std::shared_ptr<manda_motion_interfaces::srv::RequestMotionMode::Response>>>
    request_future_;
  std::optional<std::shared_future<
      std::shared_ptr<manda_motion_interfaces::srv::ReleaseMotionOwner::Response>>>
    release_future_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CrabToPoseNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
