
#include <plan_manage/scan_replan_fsm.h>
#include <plan_manage/reference_path_utils.h>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
  template <typename T>
  T load_parameter(rclcpp::Node *node, const std::string &name, const T &default_value)
  {
    if (!node->has_parameter(name)) node->declare_parameter<T>(name, default_value);
    return node->get_parameter(name).get_value<T>();
  }
} // namespace

namespace scan_planner
{

  void SCANReplanFSM::init(rclcpp::Node *node)
  {
    node_ = node;
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    trigger_ = false;
    have_target_ = false;
    have_odom_ = false;
    have_new_target_ = false;
    rviz_height_ready_ = false;
    go2_execution_frozen_ = false;
    flag_escape_emergency_ = true;
    need_hover_stop_ = false;
    replan_fail_count_ = 0;
    last_freeze_update_time_ = node_->now();

    /*  fsm param  */
    navi_mode_ = load_parameter<int>(node_, "fsm.navi_mode", -1);
    replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_replan", -1.0);
    no_replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_no_replan", -1.0);
    planning_horizon_ = load_parameter<double>(node_, "fsm.planning_horizon", -1.0);
    emergency_time_ = load_parameter<double>(node_, "fsm.emergency_time", 1.0);
    enable_fail_safe_ = load_parameter<bool>(node_, "fsm.fail_safe", true);
    max_replan_fail_count_ = load_parameter<int>(node_, "fsm.max_replan_fail_count", 1000);
    self_inflation_z_up_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_up", 0.0);
    self_inflation_z_down_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_down", 0.0);
    self_double_cylinder_radius_ = load_parameter<double>(node_, "grid_map.double_cylinder_radius", 0.0);
    self_double_cylinder_offset_ = load_parameter<double>(node_, "grid_map.double_cylinder_offset", 0.0);
    self_footprint_length_ = load_parameter<double>(node_, "grid_map.footprint_length", 0.0);
    self_footprint_width_ = load_parameter<double>(node_, "grid_map.footprint_width", 0.0);
    self_footprint_margin_ = load_parameter<double>(node_, "grid_map.footprint_margin", 0.0);
    self_body_min_height_ = load_parameter<double>(node_, "grid_map.body_min_height", 0.0);
    self_body_max_height_ = load_parameter<double>(node_, "grid_map.body_max_height", 0.0);
    self_body_reference_height_ =
        load_parameter<double>(node_, "grid_map.body_reference_height", 0.0);
    self_ground_height_ = load_parameter<double>(node_, "grid_map.ground_height", 0.0);
    body_height_ = load_parameter<double>(node_, "grid_map.body_height", 0.0);

    if (std::abs(self_body_reference_height_ - body_height_) > 1e-3)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "[geometry] grid_map.body_reference_height (%.3f) != grid_map.body_height "
                  "(%.3f): reference path z and collision z-band use different reference "
                  "heights", self_body_reference_height_, body_height_);
    }
    if (self_footprint_length_ > 1e-6 && self_footprint_width_ > 1e-6)
    {
      RCLCPP_INFO(node_->get_logger(),
                  "[geometry] footprint=%.3fx%.3f m + margin %.3f | body z [%.3f, %.3f] "
                  "above ground %.3f | reference height %.3f | query band relative to "
                  "reference [%.3f, %.3f] m",
                  self_footprint_length_, self_footprint_width_, self_footprint_margin_,
                  self_body_min_height_, self_body_max_height_, self_ground_height_,
                  self_body_reference_height_,
                  self_body_min_height_ - self_body_reference_height_,
                  self_body_max_height_ - self_body_reference_height_);
    }
    else
    {
      RCLCPP_WARN(node_->get_logger(),
                  "[geometry] footprint_length/width not set -> legacy double-cylinder "
                  "collision (center-voxel only); low obstacles can be missed");
    }
    reference_path_min_distance_ =
        load_parameter<double>(node_, "fsm.reference_path_min_distance", 0.5);
    reference_path_simplify_tolerance_ =
        load_parameter<double>(node_, "fsm.reference_path_simplify_tolerance", 0.0);
    self_inflation_frame_id_ = load_parameter<std::string>(node_, "grid_map.frame_id", "world");

    if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
    {
      const auto flat_waypoints = load_parameter<std::vector<double>>(node_, "fsm.waypoints", {});
      if (flat_waypoints.empty() || flat_waypoints.size() % 3 != 0)
        throw std::runtime_error("navi_mode=2 requires non-empty fsm.waypoints with x,y,z triples");
      waypoint_num_ = static_cast<int>(flat_waypoints.size() / 3);
      preset_waypoints_.resize(waypoint_num_);
      for (int i = 0; i < waypoint_num_; i++)
      {
        preset_waypoints_[i] = Eigen::Vector3d(flat_waypoints[3 * i], flat_waypoints[3 * i + 1],
                                               flat_waypoints[3 * i + 2]);
      }
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(node_));
    planner_manager_.reset(new SCANPlannerManager);
    planner_manager_->initPlanModules(node_, visualization_);

    /* callback */
    // ★ 独立的存活心跳定时器（20 Hz）：
    //   execFSMCallback 内部的 A*/B 样条优化可能阻塞数秒，如果心跳只在
    //   那里发，下游会把"正在重规划"误判成"规划器已死"并撤销执行许可。
    heartbeat_cb_group_ =
        node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    heartbeat_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(50),
        [this]() {
          data_disp_.header.stamp = node_->now();
          data_disp_pub_->publish(data_disp_);
        },
        heartbeat_cb_group_);

    exec_timer_ = node_->create_wall_timer(std::chrono::milliseconds(10),
                                           std::bind(&SCANReplanFSM::execFSMCallback, this));
    safety_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                             std::bind(&SCANReplanFSM::checkCollisionCallback, this));
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "body_pose", rclcpp::SensorDataQoS(),
        std::bind(&SCANReplanFSM::odometryCallback, this, std::placeholders::_1));
    go2_execution_frozen_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "planning/go2_execution_frozen", 10,
        std::bind(&SCANReplanFSM::go2ExecutionFrozenCallback, this, std::placeholders::_1));

    bspline_pub_ = node_->create_publisher<scan_planner_msgs::msg::Bspline>("planning/bspline", 10);
    data_disp_pub_ = node_->create_publisher<scan_planner_msgs::msg::DataDisp>("planning/data_display", 100);
    self_inflation_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
        "self_inflation", rclcpp::QoS(1).reliable().transient_local());

    // 三维足迹碰撞查询服务：运行期校验与规划器共用同一套判定
    voxel_probe_srv_ = node_->create_service<scan_planner_msgs::srv::VoxelProbe>(
        "voxel_probe",
        std::bind(&SCANReplanFSM::handleVoxelProbe, this, std::placeholders::_1,
                  std::placeholders::_2));

    check_footprint_srv_ = node_->create_service<scan_planner_msgs::srv::CheckFootprint>(
        "check_footprint",
        std::bind(&SCANReplanFSM::handleCheckFootprint, this,
                  std::placeholders::_1, std::placeholders::_2));

    // 显式清除已确认移除的障碍：自动清除不保证发生（见 srv 注释）
    clear_region_srv_ = node_->create_service<scan_planner_msgs::srv::ClearRegion>(
        "clear_region",
        std::bind(&SCANReplanFSM::handleClearRegion, this,
                  std::placeholders::_1, std::placeholders::_2));

    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET)
      goal_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "move_base_simple/goal", 1,
          std::bind(&SCANReplanFSM::rvizGoalCallback, this, std::placeholders::_1));
    else if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
      path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
          "initial_path", rclcpp::QoS(1).reliable().transient_local(),
          std::bind(&SCANReplanFSM::pathCallback, this, std::placeholders::_1));
    else if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
      RCLCPP_INFO(node_->get_logger(), "Preset waypoint mode will start after the first odometry message");
    else
      throw std::runtime_error("fsm.navi_mode must be 1, 2, or 3");
  }

  void SCANReplanFSM::planGlobalTrajbyGivenWps()
  {
    std::vector<Eigen::Vector3d> wps = preset_waypoints_;

    for (size_t i = 0; i < wps.size(); i++)
    {
      visualization_->displayGoalPoint(wps[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
    }

    active_waypoints_ = wps;
    current_wp_ = 0;
    trigger_ = true;
    init_pt_ = odomReferencePos();

    if (planNextWaypoint())
    {
      changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory to first preset waypoint");
    }
  }

  void SCANReplanFSM::rvizGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg)
  {
    if (!msg)
      return;

    if (!rviz_height_ready_)
    {
      RCLCPP_WARN(node_->get_logger(), "Ignore RViz goal before receiving initial body pose");
      return;
    }

    auto path = std::make_shared<nav_msgs::msg::Path>();
    path->header = msg->header;
    path->poses.push_back(*msg);
    waypointCallback(path);
  }

  void SCANReplanFSM::waypointCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg)
  {
    if (!msg || msg->poses.empty())
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Empty waypoint message; ignoring");
      return;
    }

    if (msg->poses[0].pose.position.z < -0.1)
      return;

    cout << "Triggered!" << endl;
    trigger_ = true;
    init_pt_ = odomReferencePos();

    bool success = false;
    end_pt_ << msg->poses[0].pose.position.x, msg->poses[0].pose.position.y, rviz_goal_height_;
    success = planner_manager_->planGlobalTraj(odomReferencePos(), odom_vel_, Eigen::Vector3d::Zero(), end_pt_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (success)
      success = adjustGlobalTargetIfOccupied();

    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    if (success)
    {

      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_.setZero();
      have_target_ = true;
      have_new_target_ = true;

      /*** FSM ***/
      if (exec_state_ == WAIT_TARGET)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else if (exec_state_ == EXEC_TRAJ)
        changeFSMExecState(REPLAN_TRAJ, "TRIG");

      // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory");
    }
  }

  bool SCANReplanFSM::planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints)
  {
    if (waypoints.size() < 2)
    {
      RCLCPP_WARN(node_->get_logger(), "Reference path requires at least two points");
      return false;
    }

    end_pt_ = waypoints.back();
    std::vector<Eigen::Vector3d> reference_waypoints(waypoints.begin() + 1, waypoints.end());

    for (size_t i = 0; i < waypoints.size(); i++)
    {
      visualization_->displayGoalPoint(waypoints[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
    }

    bool success = planner_manager_->planGlobalTrajWaypoints(
        waypoints.front(),
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(),
        reference_waypoints,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from waypoints");
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, static_cast<int>(waypoints.size()) - 1);

    return true;
  }

  bool SCANReplanFSM::planNextWaypoint()
  {
    if (current_wp_ < 0 || current_wp_ >= (int)active_waypoints_.size())
    {
      RCLCPP_WARN(node_->get_logger(), "[navi_mode=%d] No active waypoint to plan", navi_mode_);
      return false;
    }

    end_pt_ = active_waypoints_[current_wp_];
    setStartStateFromOdomOrCurrentTraj();

    bool success = planner_manager_->planGlobalTraj(
        start_pt_,
        start_vel_,
        start_acc_,
        end_pt_,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      RCLCPP_ERROR(node_->get_logger(), "[navi_mode=%d] Unable to generate trajectory to waypoint %d",
                   navi_mode_, current_wp_ + 1);
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, current_wp_);
    RCLCPP_INFO(node_->get_logger(), "[navi_mode=%d] Planning to waypoint %d/%zu: [%.2f, %.2f, %.2f]",
                navi_mode_, current_wp_ + 1, active_waypoints_.size(), end_pt_(0), end_pt_(1), end_pt_(2));

    return true;
  }

  bool SCANReplanFSM::isWaypointSequenceMode() const
  {
    return navi_mode_ == NAVI_MODE::PRESET_TARGET;
  }

  bool SCANReplanFSM::adjustGlobalTargetIfOccupied()
  {
    auto map = planner_manager_->grid_map_;
    auto &global_data = planner_manager_->global_data_;
    const double duration = global_data.global_duration_;
    if (!map || duration < 1e-3)
      return true;

    constexpr double sample_dt = 0.05;
    const int sample_num = std::max(1, static_cast<int>(std::ceil(duration / sample_dt)));
    const Eigen::Vector3d final_pt = global_data.global_traj_.evaluate(duration);
    const Eigen::Vector3d final_prev = global_data.global_traj_.evaluate(duration * (sample_num - 1) / sample_num);
    const int final_occ = map->getInflateOccupancy(final_pt, estimateYawFromSegment(final_prev, final_pt));
    RCLCPP_INFO(node_->get_logger(),
                "[target-check] final=[%.3f, %.3f, %.3f] prev=[%.3f, %.3f, %.3f] occ=%d "
                "| query z band=[%.3f, %.3f] yaw=%.3f",
                final_pt(0), final_pt(1), final_pt(2), final_prev(0), final_prev(1),
                final_prev(2), final_occ,
                final_pt(2) + self_body_min_height_ - self_body_reference_height_,
                final_pt(2) + self_body_max_height_ - self_body_reference_height_,
                estimateYawFromSegment(final_prev, final_pt));
    if (final_occ > 0)
    {
      Eigen::Vector3i hit;
      Eigen::Vector3d hit_pos;
      if (map->findFootprintOccupiedVoxel(final_pt, estimateYawFromSegment(final_prev, final_pt),
                                          hit, hit_pos))
      {
        RCLCPP_WARN(node_->get_logger(),
                    "[target-check] occupied voxel id=(%d, %d, %d) world=(%.3f, %.3f, %.3f)",
                    hit(0), hit(1), hit(2), hit_pos(0), hit_pos(1), hit_pos(2));
      }
    }
    if (final_occ <= 0)
      return true;

    for (int i = sample_num; i >= 0; --i)
    {
      const double t = duration * i / sample_num;
      const double prev_t = duration * std::max(0, i - 1) / sample_num;
      const Eigen::Vector3d pt = global_data.global_traj_.evaluate(t);
      const Eigen::Vector3d prev_pt = global_data.global_traj_.evaluate(prev_t);

      if (map->getInflateOccupancy(pt, estimateYawFromSegment(prev_pt, pt)) == 0)
      {
        const Eigen::Vector3d raw_end = end_pt_;
        end_pt_ = pt;
        global_data.global_duration_ = t;
        global_data.last_progress_time_ = std::min(global_data.last_progress_time_, t);
        RCLCPP_WARN(node_->get_logger(),
                    "Target [%.2f, %.2f, %.2f] is occupied; using [%.2f, %.2f, %.2f]",
                    raw_end(0), raw_end(1), raw_end(2), end_pt_(0), end_pt_(1), end_pt_(2));
        return true;
      }
    }

    RCLCPP_ERROR(node_->get_logger(),
                 "Target is occupied and no collision-free point was found on the global trajectory");
    return false;
  }

  void SCANReplanFSM::pathCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg)
  {
    if (!msg || msg->poses.empty())
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Received empty initial_path; ignoring");
      return;
    }

    if (!have_odom_)
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "No odometry yet; ignoring initial_path");
      return;
    }

    std::vector<Eigen::Vector3d> waypoints;
    std::string path_error;
    if (!prepareReferenceWaypoints(*msg, body_height_, reference_path_min_distance_,
                                   waypoints, &path_error,
                                   reference_path_simplify_tolerance_))
    {
      RCLCPP_WARN(node_->get_logger(), "Ignoring initial_path: %s", path_error.c_str());
      return;
    }

    RCLCPP_INFO(node_->get_logger(),
                "Reference path reduced from %zu poses to %zu trajectory waypoints",
                msg->poses.size(), waypoints.size());

    // ---- 统一几何报告：全部在同一个世界系（grid_map.frame_id）里打印 ----
    {
      auto map = planner_manager_->grid_map_;
      double pct_z_min = std::numeric_limits<double>::max();
      double pct_z_max = std::numeric_limits<double>::lowest();
      for (const auto &ps : msg->poses)
      {
        pct_z_min = std::min(pct_z_min, ps.pose.position.z);
        pct_z_max = std::max(pct_z_max, ps.pose.position.z);
      }
      double wp_z_min = std::numeric_limits<double>::max();
      double wp_z_max = std::numeric_limits<double>::lowest();
      for (const auto &wp : waypoints)
      {
        wp_z_min = std::min(wp_z_min, wp(2));
        wp_z_max = std::max(wp_z_max, wp(2));
      }
      const double b_min = self_body_min_height_ - self_body_reference_height_;
      const double b_max = self_body_max_height_ - self_body_reference_height_;
      RCLCPP_INFO(node_->get_logger(),
                  "[geometry] frame=%s ground_z=%.3f | body_ref(odom)=[%.3f, %.3f, %.3f] "
                  "| lidar_optical=[%.3f, %.3f, %.3f] | body_z_world=[%.3f, %.3f] "
                  "| PCT_path_z=[%.3f, %.3f] -> +body_height(%.3f)=[%.3f, %.3f] "
                  "| SCAN query z=[%.3f, %.3f] (offsets [%.3f, %.3f])",
                  self_inflation_frame_id_.c_str(), self_ground_height_,
                  odom_pos_(0), odom_pos_(1), odom_pos_(2),
                  map->getSensorPosition()(0), map->getSensorPosition()(1),
                  map->getSensorPosition()(2),
                  odom_pos_(2) + self_body_min_height_,
                  odom_pos_(2) + self_body_max_height_,
                  pct_z_min, pct_z_max, body_height_, wp_z_min, wp_z_max,
                  wp_z_min + b_min, wp_z_min + b_max, b_min, b_max);
      if (!map->hasSensorPose())
      {
        RCLCPP_WARN(node_->get_logger(),
                    "[geometry] lidar optical center not received yet; "
                    "sensor_pose is required before any cloud update");
      }
    }

    trigger_ = true;
    end_pt_ = waypoints.back();
    bool success = planGlobalTrajByWaypoints(waypoints);

    if (success)
    {
      /*** FSM ***/
      if (exec_state_ == WAIT_TARGET)
      {
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      }
      else if (exec_state_ == EXEC_TRAJ)
      {
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      }

      RCLCPP_INFO(node_->get_logger(), "Reference path accepted");
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from reference path");
    }
  }

  void SCANReplanFSM::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg)
  {
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET && !rviz_height_ready_)
    {
      rviz_goal_height_ = odom_pos_(2) + body_height_;
      rviz_height_ready_ = true;
      RCLCPP_INFO(node_->get_logger(), "Set RViz goal height from initial body_pose z: %.3f", rviz_goal_height_);
    }

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    //odom_acc_ = estimateAcc( msg );

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    have_odom_ = true;
    publishSelfInflationMarker();
    if (navi_mode_ == NAVI_MODE::PRESET_TARGET && !preset_started_)
    {
      preset_started_ = true;
      planGlobalTrajbyGivenWps();
    }
  }

  void SCANReplanFSM::go2ExecutionFrozenCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg)
  {
    go2_execution_frozen_ = msg->data;
  }

  void SCANReplanFSM::updateLocalTrajTimeFreeze()
  {
    const rclcpp::Time now = node_->now();
    double dt = (now - last_freeze_update_time_).seconds();
    last_freeze_update_time_ = now;

    if (dt <= 0.0 || dt > 0.2)
      return;

    LocalTrajData *info = &planner_manager_->local_data_;
    if (go2_execution_frozen_ && info->start_time_.seconds() > 1e-5)
      info->start_time_ += rclcpp::Duration::from_seconds(dt);
  }

  double SCANReplanFSM::getOdomYaw() const
  {
    Eigen::Vector3d heading = odom_orient_.toRotationMatrix().col(0);
    if (heading.head<2>().squaredNorm() < 1e-8)
      return 0.0;
    return std::atan2(heading(1), heading(0));
  }

  double SCANReplanFSM::estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const
  {
    Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
    if (diff.squaredNorm() < 1e-8)
      return getOdomYaw();
    return std::atan2(diff(1), diff(0));
  }

  void SCANReplanFSM::publishSelfInflationMarker()
  {
    const bool footprint_mode = self_footprint_length_ > 1e-6 && self_footprint_width_ > 1e-6;

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = self_inflation_frame_id_.empty() ? "world" : self_inflation_frame_id_;
    marker.header.stamp = node_->now();
    marker.ns = "self_inflation";
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.color.r = 0.1;
    marker.color.g = 0.6;
    marker.color.b = 1.0;
    marker.color.a = 0.4;
    marker.lifetime = rclcpp::Duration::from_seconds(0.2);

    if (footprint_mode)
    {
      // 定向长方体：长轴沿车头，z 带与碰撞查询一致
      const double b_min = self_body_min_height_ - self_body_reference_height_;
      const double b_max = self_body_max_height_ - self_body_reference_height_;
      marker.type = visualization_msgs::msg::Marker::CUBE;
      marker.id = 0;
      marker.pose.position.x = odom_pos_(0);
      marker.pose.position.y = odom_pos_(1);
      marker.pose.position.z = odom_pos_(2) + 0.5 * (b_min + b_max);
      const double yaw = getOdomYaw();
      marker.pose.orientation.x = 0.0;
      marker.pose.orientation.y = 0.0;
      marker.pose.orientation.z = std::sin(0.5 * yaw);
      marker.pose.orientation.w = std::cos(0.5 * yaw);
      marker.scale.x = self_footprint_length_ + 2.0 * self_footprint_margin_;
      marker.scale.y = self_footprint_width_ + 2.0 * self_footprint_margin_;
      marker.scale.z = std::max(1e-3, b_max - b_min);
      self_inflation_pub_->publish(marker);
      return;
    }

    const double radius = std::max(0.0, self_double_cylinder_radius_);
    const double z_up = std::max(0.0, self_inflation_z_up_);
    const double z_down = std::max(0.0, self_inflation_z_down_);
    marker.type = visualization_msgs::msg::Marker::CYLINDER;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 2.0 * radius;
    marker.scale.y = 2.0 * radius;
    marker.scale.z = std::max(1e-3, z_up + z_down);

    Eigen::Vector3d center = odom_pos_;
    center(2) += 0.5 * (z_up - z_down);

    Eigen::Vector3d heading(std::cos(getOdomYaw()), std::sin(getOdomYaw()), 0.0);
    Eigen::Vector3d front = center + self_double_cylinder_offset_ * heading;
    Eigen::Vector3d rear = center - self_double_cylinder_offset_ * heading;

    marker.id = 0;
    marker.pose.position.x = front(0);
    marker.pose.position.y = front(1);
    marker.pose.position.z = front(2);
    self_inflation_pub_->publish(marker);

    marker.id = 1;
    marker.pose.position.x = rear(0);
    marker.pose.position.y = rear(1);
    marker.pose.position.z = rear(2);
    self_inflation_pub_->publish(marker);
  }

  void SCANReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continuously_called_times_++;
    else
      continuously_called_times_ = 1;

    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  std::pair<int, SCANReplanFSM::FSM_EXEC_STATE> SCANReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continuously_called_times_, exec_state_);
  }

  void SCANReplanFSM::printFSMExecState()
  {
    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};

    cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
  }

  void SCANReplanFSM::execFSMCallback()
  {
    updateLocalTrajTimeFreeze();

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!trigger_)
        cout << "wait for goal." << endl;
      fsm_num = 0;
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        return;
      }
      if (!trigger_)
      {
        return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_)
        return;
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case GEN_NEW_TRAJ:
    {
      setStartStateFromOdomOrCurrentTraj();

      // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      // start_yaw_(1) = start_yaw_(2) = 0.0;

      bool flag_random_poly_init;
      if (timesOfConsecutiveStateCalls().first == 1)
        flag_random_poly_init = false;
      else
        flag_random_poly_init = true;

      bool success = callReboundReplan(true, flag_random_poly_init);
      if (success)
      {

        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
      }
      else
      {
        replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      if (planFromCurrentTraj())
      {
        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
      }
      else
      {
        replan_fail_count_++;
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->local_data_;
      rclcpp::Time time_now = node_->now();
      double t_cur = (time_now - info->start_time_).seconds();
      t_cur = min(info->duration_, t_cur);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      if (isWaypointSequenceMode() &&
          current_wp_ + 1 < (int)active_waypoints_.size() &&
          (end_pt_ - odom_pos_).norm() < 0.5)
      {
        current_wp_++;
        if (planNextWaypoint())
        {
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
          return;
        }
        replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        return;
      }

      /* && (end_pt_ - pos).norm() < 0.5 */
      if (t_cur > info->duration_ - 1e-2)
      {
        const auto &global_data = planner_manager_->global_data_;
        const bool reference_path_has_next_window =
            navi_mode_ == NAVI_MODE::REFERENCE_PATH &&
            global_data.last_progress_time_ < global_data.global_duration_ - 1e-3;

        // In reference-path mode, a local B-spline covers only one planning
        // horizon.  Finishing that spline does not mean that the complete PCT
        // route has been reached: request the next local window and keep the
        // global target active.
        if (reference_path_has_next_window)
        {
          RCLCPP_INFO(node_->get_logger(),
                      "Local reference window complete (%.2f/%.2fs); continuing along the global path",
                      global_data.last_progress_time_, global_data.global_duration_);
          changeFSMExecState(REPLAN_TRAJ, "FSM");
          return;
        }

        if (isWaypointSequenceMode() && current_wp_ + 1 < (int)active_waypoints_.size())
        {
          current_wp_++;
          if (planNextWaypoint())
          {
            changeFSMExecState(GEN_NEW_TRAJ, "FSM");
            return;
          }
          replan_fail_count_++;
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
          return;
        }

        if (isWaypointSequenceMode())
        {
          active_waypoints_.clear();
          current_wp_ = 0;
        }

        have_target_ = false;

        changeFSMExecState(WAIT_TARGET, "FSM");
        return;
      }
      else if ((end_pt_ - pos).norm() < no_replan_thresh_)
      {
        // cout << "near end" << endl;
        return;
      }
      else if ((info->start_pos_ - pos).norm() < replan_thresh_)
      {
        // cout << "near start" << endl;
        return;
      }
      else
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }
      break;
    }

    case EMERGENCY_STOP:
    {

      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odomReferencePos());
      }
      else
      {
        if (enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        else if (enable_fail_safe_ && need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          RCLCPP_INFO(node_->get_logger(),
                      "Exiting EMERGENCY_STOP; switching to WAIT_TARGET for a new target");
          need_hover_stop_ = false;
          have_target_ = false;
          trigger_ = false;
          changeFSMExecState(WAIT_TARGET, "EMERGENCY_EXIT");
        }
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    finishProcess();
  }

  void SCANReplanFSM::finishProcess()
  {
    if (replan_fail_count_ >= max_replan_fail_count_)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "Replan failed %d times; emergency stop and wait for a new target", replan_fail_count_);
      replan_fail_count_ = 0;
      need_hover_stop_ = true;
      flag_escape_emergency_ = true;
      changeFSMExecState(EMERGENCY_STOP, "finishProcess");
    }
  }

  bool SCANReplanFSM::planFromCurrentTraj()
  {
    LocalTrajData *info = &planner_manager_->local_data_;
    rclcpp::Time time_now = node_->now();
    double t_cur = (time_now - info->start_time_).seconds();
    t_cur = std::min(std::max(t_cur, 0.0), info->duration_);

    //cout << "info->velocity_traj_=" << info->velocity_traj_.get_control_points() << endl;

    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
      start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
      start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

      bool success = callReboundReplan(false, false);
      if (!success)
      {
        success = callReboundReplan(true, false);
        if (!success)
        {
          success = callReboundReplan(true, true);
          if (!success)
            return false;
        }
      }

      return true;
    }

    start_pt_ = odomReferencePos();
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }

    if (!planner_manager_->planGlobalTraj(
            start_pt_,
            start_vel_,
            start_acc_,
            end_pt_,
            Eigen::Vector3d::Zero(),
            Eigen::Vector3d::Zero()))
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "[navi_mode=%d] Unable to refresh global trajectory from odom to current target", navi_mode_);
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    bool success = callReboundReplan(true, false);
    if (!success)
    {
      success = callReboundReplan(true, true);
      if (!success)
        return false;
    }

    return true;
  }

  void SCANReplanFSM::setStartStateFromOdomOrCurrentTraj()
  {
    start_pt_ = odomReferencePos();
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    LocalTrajData *info = &planner_manager_->local_data_;
    if (info->start_time_.seconds() < 1e-5 || info->duration_ <= 1e-5)
      return;

    const double raw_t_cur = (node_->now() - info->start_time_).seconds();
    if (raw_t_cur < -1e-3 || raw_t_cur > info->duration_ + 0.2)
      return;

    const double t_cur = std::min(std::max(raw_t_cur, 0.0), info->duration_);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }
  }

  void SCANReplanFSM::checkCollisionCallback()
  {
    updateLocalTrajTimeFreeze();

    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;

    if (exec_state_ == WAIT_TARGET || info->start_time_.seconds() < 1e-5)
      return;

    /* ---------- check trajectory ---------- */
    constexpr double time_step = 0.01;
    double t_cur = (node_->now() - info->start_time_).seconds();
    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
        break;

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t);
      Eigen::Vector3d pos_next = info->position_traj_.evaluateDeBoorT(std::min(t + time_step, info->duration_));
      if (map->getInflateOccupancy(pos, estimateYawFromSegment(pos, pos_next)))
      {
        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          return;
        }
        else
        {
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            RCLCPP_WARN(node_->get_logger(), "Obstacle discovered; emergency stop in %.3fs", t - t_cur);
            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            //ROS_WARN("current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool SCANReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {

    getLocalTarget();

    bool plan_success =
        planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_, (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj);
    have_new_target_ = false;

    cout << "final_plan_success=" << plan_success << endl;

    if (plan_success)
    {

      auto info = &planner_manager_->local_data_;

      /* publish traj */
      scan_planner_msgs::msg::Bspline bspline;
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;

      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::msg::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      Eigen::VectorXd knots = info->position_traj_.getKnot();
      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      // 发布控制点上的**真实航向**（来自速度方向）。
      // 下游用它在车体系下判断 v·heading < 0 是否为倒车；
      // 没有 yaw_pts 时只能用航向转折代替，那是错误的判据。
      const int num_cp = static_cast<int>(pos_pts.cols());
      bspline.yaw_pts.reserve(num_cp);
      for (int i = 0; i < num_cp; ++i)
      {
        const double t_cp = info->position_traj_.getTimeSum() *
                            (num_cp > 1 ? static_cast<double>(i) / (num_cp - 1) : 0.0);
        const Eigen::Vector3d v = info->velocity_traj_.evaluateDeBoorT(t_cp);
        const double yaw = (v.head<2>().norm() > 1e-6)
                               ? std::atan2(v(1), v(0))
                               : getOdomYaw();
        bspline.yaw_pts.push_back(yaw);
      }
      bspline.yaw_dt = num_cp > 1 ? info->position_traj_.getTimeSum() / (num_cp - 1) : 0.0;

      bspline_pub_->publish(bspline);
    }

    return plan_success;
  }

  bool SCANReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {    // stop_pos 必须是轨迹参考点（已加 body_height）；否则停止轨迹的 z
    // 会落在地面，碰撞查询会把地面本身当成障碍。
    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    scan_planner_msgs::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    // 停止轨迹也要给出航向，否则下游会报 reverse INCOMPLETE
    const int num_cp = static_cast<int>(pos_pts.cols());
    bspline.yaw_pts.reserve(num_cp);
    for (int i = 0; i < num_cp; ++i)
    {
      bspline.yaw_pts.push_back(getOdomYaw());
    }
    bspline.yaw_dt = num_cp > 1 ? info->position_traj_.getTimeSum() / (num_cp - 1) : 0.0;

    bspline_pub_->publish(bspline);

    return true;
  }

  void SCANReplanFSM::handleClearRegion(
      const std::shared_ptr<scan_planner_msgs::srv::ClearRegion::Request> request,
      std::shared_ptr<scan_planner_msgs::srv::ClearRegion::Response> response)
  {
    auto map = planner_manager_->grid_map_;
    if (!map)
    {
      response->success = false;
      response->message = "grid_map 不可用";
      return;
    }

    const Eigen::Vector3d lo(std::min(request->min_corner.x, request->max_corner.x),
                             std::min(request->min_corner.y, request->max_corner.y),
                             std::min(request->min_corner.z, request->max_corner.z));
    const Eigen::Vector3d hi(std::max(request->min_corner.x, request->max_corner.x),
                             std::max(request->min_corner.y, request->max_corner.y),
                             std::max(request->min_corner.z, request->max_corner.z));

    const double res = map->getResolution();
    int cleared = 0;
    for (double x = lo(0); x <= hi(0) + 1e-9; x += res)
      for (double y = lo(1); y <= hi(1) + 1e-9; y += res)
        for (double z = lo(2); z <= hi(2) + 1e-9; z += res)
        {
          // 保护：不清车体当前位置附近的体素（否则会把车自己抹掉后穿墙）
          const Eigen::Vector3d d = Eigen::Vector3d(x, y, z) - odom_pos_;
          if (d.head<2>().norm() < 1.2 && std::fabs(d(2)) < 0.8)
            continue;
          const Eigen::Vector3i idx(
              static_cast<int>(std::floor(x / res)),
              static_cast<int>(std::floor(y / res)),
              static_cast<int>(std::floor(z / res)));
          if (!map->isInMap(idx))
            continue;
          if (map->isOccupiedRawPublic(idx))
          {
            map->clearVoxelPublic(idx);
            cleared++;
          }
        }

    response->success = true;
    response->cleared_voxels = cleared;
    response->message = "cleared " + std::to_string(cleared) +
                        " voxels in box [" + std::to_string(lo(0)) + "," +
                        std::to_string(lo(1)) + "," + std::to_string(lo(2)) + "]-[" +
                        std::to_string(hi(0)) + "," + std::to_string(hi(1)) + "," +
                        std::to_string(hi(2)) + "]";
    RCLCPP_WARN(node_->get_logger(), "[clear-region] %s", response->message.c_str());
  }

  void SCANReplanFSM::handleVoxelProbe(
      const std::shared_ptr<scan_planner_msgs::srv::VoxelProbe::Request> request,
      std::shared_ptr<scan_planner_msgs::srv::VoxelProbe::Response> response)
  {
    auto map = planner_manager_->grid_map_;
    if (!map)
    {
      response->in_map = false;
      response->note = "grid map 未初始化";
      return;
    }
    Eigen::Vector3d pos(request->position.x, request->position.y,
                        request->position.z);
    auto f = map->probeVoxelPublic(pos);
    response->in_map = f.in_map;
    response->idx_x = f.idx(0);
    response->idx_y = f.idx(1);
    response->idx_z = f.idx(2);
    response->log_odds_raw = f.log_odds;
    response->occupied_raw = f.occupied_raw;
    response->unknown = f.unknown;
    response->min_occupancy_log = f.min_occupancy_log;
    response->clamp_min_log = f.clamp_min_log;
    response->clamp_max_log = f.clamp_max_log;
    response->count_hit = f.count_hit;
    response->count_hit_and_miss = f.count_hit_and_miss;
    response->is_ray_end = f.is_ray_end;
    response->is_traversed = f.is_traversed;
    response->inflate_count = f.inflate_count;
    response->inflate_from_other = f.inflate_from_other;
    response->inflate_source_world.x = f.inflate_src_idx(0) * map->resolutionPublic();
    response->inflate_source_world.y = f.inflate_src_idx(1) * map->resolutionPublic();
    response->inflate_source_world.z = f.inflate_src_idx(2) * map->resolutionPublic();
    response->inflate_source_log_odds = f.inflate_src_log_odds;
    response->sensor_origin.x = f.sensor_origin(0);
    response->sensor_origin.y = f.sensor_origin(1);
    response->sensor_origin.z = f.sensor_origin(2);
    response->proj_points_cnt = f.proj_points_cnt;
    response->raycast_num = f.raycast_num;
    response->in_local_update_range = f.in_local_update_range;
    response->note = f.inflate_src_found ? "inflate 来源已定位" : "";
  }

  void SCANReplanFSM::handleCheckFootprint(
      const std::shared_ptr<scan_planner_msgs::srv::CheckFootprint::Request> request,
      std::shared_ptr<scan_planner_msgs::srv::CheckFootprint::Response> response)
  {
    auto map = planner_manager_->grid_map_;
    response->model = (self_footprint_length_ > 1e-6 && self_footprint_width_ > 1e-6)
                          ? "footprint-volume"
                          : "legacy-double-cylinder";
    response->footprint_length = self_footprint_length_;
    response->footprint_width = self_footprint_width_;
    response->footprint_margin = self_footprint_margin_;
    response->z_offset_min = self_body_min_height_ - self_body_reference_height_;
    response->z_offset_max = self_body_max_height_ - self_body_reference_height_;
    response->hit_voxel_valid = false;

    if (!map)
    {
      response->occupancy = -1;
      return;
    }

    const Eigen::Vector3d pos(request->position.x, request->position.y,
                              request->position.z);
    const int occ = map->getInflateOccupancy(pos, request->yaw);
    response->occupancy = occ;

    if (occ > 0)
    {
      Eigen::Vector3i hit;
      Eigen::Vector3d hit_pos;
      if (map->findFootprintOccupiedVoxel(pos, request->yaw, hit, hit_pos))
      {
        response->hit_voxel_valid = true;
        response->hit_voxel_world.x = hit_pos(0);
        response->hit_voxel_world.y = hit_pos(1);
        response->hit_voxel_world.z = hit_pos(2);
      }
    }
  }

  void SCANReplanFSM::getLocalTarget()
  {
    const double max_vel = planner_manager_->pp_.max_vel_;
    const double max_acc = planner_manager_->pp_.max_acc_;
    const double duration = planner_manager_->global_data_.global_duration_;
    double t_step = max_vel > 1e-6 ? planning_horizon_ / 20.0 / max_vel : 0.01;
    t_step = std::max(t_step, 0.01);

    double t_proj = 0.0;
    double min_dist_to_start = 9999.0;
    for (double t = 0.0; t < duration; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      double dist_to_start = (pos_t - start_pt_).norm();
      if (dist_to_start < min_dist_to_start)
      {
        min_dist_to_start = dist_to_start;
        t_proj = t;
      }
    }

    double target_t = duration;
    double total_dist = 0.0;
    bool target_found = false;
    Eigen::Vector3d prev_pos = planner_manager_->global_data_.getPosition(t_proj);
    local_target_pt_ = end_pt_;

    for (double t = t_proj; t < duration; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      total_dist += (pos_t - prev_pos).norm();
      if (total_dist >= planning_horizon_)
      {
        local_target_pt_ = pos_t;
        target_t = t;
        target_found = true;
        break;
      }
      prev_pos = pos_t;
    }
    planner_manager_->global_data_.last_progress_time_ = target_found ? target_t : duration;

    auto targetOccupancy = [&](const Eigen::Vector3d &pt) {
      return planner_manager_->grid_map_->getInflateOccupancy(pt, estimateYawFromSegment(odom_pos_, pt));
    };

    if (targetOccupancy(local_target_pt_) != 0)
    {
      bool found_free_target = false;
      double adjusted_t = target_t;

      for (double dt = 0.0; dt <= duration; dt += t_step)
      {
        double t_forward = target_t + dt;
        if (t_forward <= duration)
        {
          Eigen::Vector3d pt = planner_manager_->global_data_.getPosition(t_forward);
          if (targetOccupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_forward;
            found_free_target = true;
            break;
          }
        }

        double t_backward = target_t - dt;
        if (t_backward >= std::max(0.0, t_proj))
        {
          Eigen::Vector3d pt = planner_manager_->global_data_.getPosition(t_backward);
          if (targetOccupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_backward;
            found_free_target = true;
            break;
          }
        }
      }

      if (found_free_target)
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "Local target was adjusted to a nearby collision-free point");
        target_t = adjusted_t;
      }
      else
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "Local target is in collision and no nearby free target was found");
      }
    }

    const double braking_distance = max_acc > 1e-6
        ? (max_vel * max_vel) / (2.0 * max_acc)
        : std::numeric_limits<double>::infinity();
    if ((end_pt_ - local_target_pt_).norm() < braking_distance)
    {
      // local_target_vel_ = (end_pt_ - init_pt_).normalized() * planner_manager_->pp_.max_vel_ * (( end_pt_ - local_target_pt_ ).norm() / ((planner_manager_->pp_.max_vel_*planner_manager_->pp_.max_vel_)/(2*planner_manager_->pp_.max_acc_)));
      // cout << "A" << endl;
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(target_t);
      if (local_target_vel_.norm() > max_vel)
        local_target_vel_ = local_target_vel_.normalized() * max_vel;
      // cout << "AA" << endl;
    }
  }

} // namespace scan_planner
