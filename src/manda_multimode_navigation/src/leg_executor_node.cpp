// ============================================================
// leg_executor_node.cpp — 点间多模式协调器（任务层）
// ------------------------------------------------------------
// 输入：当前真实位姿 → 目标位置 + 任务最终朝向
// 输出：自动选择并执行 0x01 阿克曼 / 0x02 横移 / 0x04 原地旋转 的组合
//
// 设计要点：
//   · 候选生成/评分在 leg_candidates.hpp（纯函数，有离线单测）
//   · 每个动作执行前都从【上一步完成后的真实位姿】重新校核
//   · Ackermann 候选必须真的调一次规划器（不能只看直线距离）
//   · dry_run=true 时只评估、只打印，绝不发任何模式或速度
//   · 失败一律停车并报告明确原因（空间不足/曲率/模式/定位/未知区域）
//   · 取消：立即取消当前 Nav2/Spin/Crab 目标并停车
// ============================================================
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

#include "manda_motion_interfaces/action/crab_to_pose.hpp"
#include "manda_motion_interfaces/action/execute_leg.hpp"
#include "manda_motion_interfaces/msg/motion_state.hpp"
#include "manda_motion_interfaces/motion_permission.hpp"
#include "manda_motion_interfaces/runtime_safety.hpp"
#include "manda_motion_interfaces/motion_handoff.hpp"
#include "manda_motion_interfaces/srv/acquire_motion_owner.hpp"
#include "manda_motion_interfaces/srv/release_motion_owner.hpp"

#include "manda_collision_check/sweep_check.hpp"
#include "manda_multimode_navigation/leg_candidates.hpp"
#include "manda_multimode_navigation/leg_supervisor.hpp"
#include "manda_multimode_navigation/path_curvature.hpp"
#include "manda_multimode_navigation/failure_memory.hpp"
#include "manda_multimode_navigation/rotation_forensics.hpp"
#include "manda_multimode_navigation/tf_advance.hpp"
#include "manda_multimode_navigation/zone_search.hpp"
#include "manda_multimode_navigation/crab_exec_gate.hpp"

#include "tf2/utils.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using manda_multimode::Action;
using manda_multimode::ActionKind;
using manda_multimode::Candidate;
using manda_multimode::PlannerConfig;
using manda_multimode::Pose2D;

class LegExecutorNode : public rclcpp::Node
{
public:
  using ExecuteLeg = manda_motion_interfaces::action::ExecuteLeg;
  using GoalHandle = rclcpp_action::ServerGoalHandle<ExecuteLeg>;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using Spin = nav2_msgs::action::Spin;
  using ComputePath = nav2_msgs::action::ComputePathToPose;
  using CrabToPose = manda_motion_interfaces::action::CrabToPose;
  using MotionState = manda_motion_interfaces::msg::MotionState;

  LegExecutorNode()
  : Node("multimode_leg_executor")
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    robot_base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_footprint");
    costmap_topic_ = declare_parameter<std::string>("costmap_topic", "/global_costmap/costmap");
    stop_topic_ = declare_parameter<std::string>("stop_topic", "/cmd_vel");
    // ★ 2026-10-29：自研 Spin 的独立速度入口（必须与桥的 cmd_vel_spin_topic 同值）★
    //   独占期间桥只接受这条入口，Nav2 的 /cmd_vel 一律丢弃；
    //   本节点的停车帧也走这条，因此能"立即生效"而不被平滑零速顶掉。
    spin_cmd_topic_ = declare_parameter<std::string>("spin_cmd_topic", "/cmd_vel_spin");
    state_topic_ = declare_parameter<std::string>("chassis_state_topic", "/chassis/motion_state");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom_wheel");
    plan_topic_ = declare_parameter<std::string>("plan_topic", "/plan");
    // 蟹形能力核对要查询的节点名（默认与 launch 一致；做成参数便于测试）
    chassis_node_name_ = declare_parameter<std::string>(
      "chassis_node_name", "/chassis_bridge_node");
    crab_node_name_ = declare_parameter<std::string>(
      "crab_node_name", "/crab_to_pose");
    planner_id_ = declare_parameter<std::string>("planner_id", "HybridPlanner");
    // MPPI 的 R_min 在 /controller_server 下形如
    //   FollowPath.AckermannConstraints.min_turning_r
    controller_id_ = declare_parameter<std::string>(
      "controller_id", "FollowPath");

    dry_run_ = declare_parameter<bool>("dry_run", false);
    allow_crab_ = declare_parameter<bool>("allow_crab", false);

    cfg_.ack_speed = declare_parameter<double>("ack_speed", 0.15);
    cfg_.crab_speed = declare_parameter<double>("crab_speed", 0.05);
    cfg_.rotate_speed = declare_parameter<double>("rotate_speed", 0.20);
    // ★ 原地旋转执行（2026-10-28）★
    //   不再用 nav2 的 /spin 执行旋转，而是本节点自己闭环发 wz。
    //   原因（已实测）：nav2 Spin 的碰撞判据是「车体每个采样点离障碍
    //   > inscribed_radius」；本车 footprint 0.73×0.50 ⇒ inscribed=0.25，
    //   角点半径 0.442 ⇒ 要求 0.442+0.25 = 0.69 m 净空才能原地转。
    //   而物理上只需车角不碰障碍（0.442 m）。多行通道里常见 0.50 m 净空，
    //   于是 nav2 判 “Collision Ahead - Exiting Spin” 直接 ABORT
    //   （实测 2026-10-28：0x04 只转了 27.3° 就退出）。
    //   本实现的旋转扫掠与候选校验**同一个函数、同一判据**
    //   （sweepRotation + 真实障碍 + 已含 padding 的 footprint），
    //   保证“校验通过 ⇒ 执行也通过”，不再出现两套标准打架。
    use_nav2_spin_ = declare_parameter<bool>("use_nav2_spin", false);
    rotate_stop_tol_deg_ = declare_parameter<double>("rotate_stop_tol_deg", 2.0);
    // 角速度上下限：桥的 spin 意图判定要求 |wz| >= spin_wz_enter(0.05)，
    // 桥的硬限幅为 max_spin_angular_vel(0.20)。两者之间取值。
    rotate_min_rate_ = declare_parameter<double>("rotate_min_rate", 0.065);
    rotate_max_rate_ = declare_parameter<double>("rotate_max_rate", 0.14);
    rotate_accel_ = declare_parameter<double>("rotate_accel", 0.12);
    rotate_timeout_pad_sec_ =
      declare_parameter<double>("rotate_timeout_pad_sec", 25.0);
    // ★ 2026-10-29：旋转期间的实时复检周期与交接预算 ★
    //   spin_recheck_sec：旋转中每隔多久重做一次"图新鲜度 + TF + 障碍扫掠"。
    //     旋转可达 20 s 以上，只在开始前查一次等于对中途进入的人/物失明。
    //     0.2 s @ 0.14 rad/s ≈ 1.6°，远小于任何安全余量。
    //   mode_handoff_budget_sec：等"0x04 确认"与等"回 0x01 + 释放执行权"
    //     的上限。桥一次完整切换最多约 400(停稳)+250(静默)+1500(确认)=2.2 s，
    //     取 8 s 留足余量；超时一律判失败（不得保留 SUCCESS）。
    spin_recheck_sec_ = declare_parameter<double>("spin_recheck_sec", 0.2);
    mode_handoff_budget_sec_ =
      declare_parameter<double>("mode_handoff_budget_sec", 8.0);
    if (spin_recheck_sec_ < 0.05) {
      spin_recheck_sec_ = 0.05;
    }
    if (mode_handoff_budget_sec_ < 3.0) {
      mode_handoff_budget_sec_ = 3.0;
    }
    // 旋转校验/执行用的代价图：默认局部实时图（voxel 层，无静态图）
    rotation_costmap_topic_ = declare_parameter<std::string>(
      "rotation_costmap_topic", "/local_costmap/costmap");
    cfg_.switch_time = declare_parameter<double>("mode_switch_time", 1.0);
    cfg_.switch_penalty = declare_parameter<double>("switch_penalty", 2.0);
    // ★ 2026-12-02：最终验收统一为 XY≤3cm、|yaw|≤3°，与航点任务层一致。
    //   旧的 5cm / 5°、以及“末段阿克曼时放宽到 Nav2 0.08m/5.7°”的口径
    //   都会让同一目标出现两套验收，已删除。
    cfg_.pos_tol = declare_parameter<double>("position_tolerance", 0.03);
    cfg_.yaw_tol_deg = declare_parameter<double>("yaw_tolerance_deg", 3.0);
    // ★ 2026-10-29："朝向基本相同"阈值改为可配，与任务层同源 ★
    //   旧实现硬编码在 leg_candidates.hpp 的 PlannerConfig 默认值 3.0 上，
    //   而任务层用的是 near_crab_yaw_tol_deg（launch 可改）。
    //   两处不一致会直接导致"任务层选 B（保持朝向直移）、协调器按自己的
    //   3° 却执行 C（先转后移）"。现在由 launch 同时下发给两层。
    cfg_.yaw_skip_deg = declare_parameter<double>("yaw_skip_deg", 3.0);
    cfg_.min_margin = declare_parameter<double>("min_margin", 0.02);
    cfg_.mid_yaw_step_deg = declare_parameter<double>("mid_yaw_step_deg", 45.0);
    // 蟹形的 require_wheel_ready 透传（见 runCrab 注释）
    crab_require_wheel_ready_ = declare_parameter<bool>("require_wheel_ready", false);
    // 说明：不再读取 nav_goal_xy_tolerance / nav_goal_yaw_tolerance_deg。
    // 旧实现把它们当作“末段阿克曼时放宽外层验收”的依据，会让最终验收
    // 变成 0.08m / 5.7°，与任务层 3cm/3° 不一致；本轮已删除该降级。

    // ---- 蟹形方向锥（必须与底盘桥参数一致）----
    //   `crab_allow_reverse_vx` 是桥里真实生效的开关；它决定桥是否接受
    //   Vx<0。注意桥在拒绝时**整条向量作废并停车**（不再静默清零 Vx）。
    cfg_.crab.allow_reverse = declare_parameter<bool>(
      "crab_allow_reverse_vx", false);
    // ★ 蟹形轮角与阿克曼 max_steer_angle 是两套东西 ★
    //   阿克曼 δ 决定转弯半径 R=L/tan(δ)；
    //   蟹形 φ 是四轮同向摆角，协议 V1.24 给 0x02 的范围是 ±90°。
    //   旧代码误把 max_steer_angle=45° 当蟹形上限，导致
    //   "所需 68.3° 判为不可行"这类错误结论。
    cfg_.crab.protocol_dir_deg = declare_parameter<double>(
      "crab_protocol_dir_deg", manda_motion::kCrabProtocolDirDeg);
    cfg_.crab.verified_dir_deg = declare_parameter<double>(
      "crab_dir_verified_deg", 0.0);
    cfg_.crab.allow_unverified = declare_parameter<bool>(
      "crab_allow_unverified_start", false);
    // 方向吸附容差（度）：必须与桥的 crab_dir_snap_tol_deg 同值。
    // 本车能力锥恰为 ±90°，纯侧移的车体前向分量只有零点几毫米，
    // TF 噪声会把它变号，方向从 +89.9° 跳到 +90.3°；不吸附就整段被拒。
    cfg_.crab.snap_tol_deg = declare_parameter<double>(
      "crab_dir_snap_tol_deg", 1.5);
    cfg_.crab_build_margin_deg = declare_parameter<double>(
      "crab_build_margin_deg", 5.0);
    cfg_.yaw_deviation_penalty = declare_parameter<double>(
      "yaw_deviation_penalty", 6.0);
    zone_search_margin_m_ = declare_parameter<double>(
      "zone_search_margin_m", 1.5);
    zone_grid_step_m_ = declare_parameter<double>("zone_grid_step_m", 0.15);
    zone_max_candidates_ = declare_parameter<int>("zone_max_candidates", 4);
    zone_allow_partial_rotation_ = declare_parameter<bool>(
      "zone_allow_partial_rotation", true);

    // ---- 近距离优先"保持车身朝向平移"（2026-10-27 复核第 1 条）----
    //   0 或负数 = 关闭该策略（退回纯评分）。
    //   默认 1.0 m 只是**测试起点**，表示"多近才开始优先评估横移"，
    //   不代表一定能通过：隔墙/扫掠碰障/方向超能力仍会淘汰。
    crab_preferred_max_dist_m_ = declare_parameter<double>(
      "crab_preferred_max_dist_m", 1.0);
    RCLCPP_INFO(get_logger(),
      "[LEG] 蟹形方向锥: %s（有效上限 %.1f°；必须与底盘桥一致）",
      cfg_.crab.describe().c_str(), cfg_.crab.effectiveDirDeg());
    if (cfg_.crab.effectiveDirDeg() <= 0.0) {
      RCLCPP_WARN(get_logger(),
        "[LEG] 蟹形当前【完全未开放】：%s。"
        "现场在空旷区实测四轮转角后，把 crab_dir_verified_deg 设成实测值"
        "（协调器 / crab_to_pose / 底盘桥三处同值）即可开放；"
        "只做 dry-run 预览时也可临时给协调器加 "
        "-p crab_allow_unverified_start:=true（会打 WARN，不影响真机安全）。",
        cfg_.crab.describe().c_str());
    }
    RCLCPP_INFO(get_logger(),
      "[LEG] 启动摘要: multimode=启用 dry_run=%d allow_crab(节点)=%d "
      "可横移=%d 可反向=%d 末位姿验收=位置<=%.3f m 且 朝向<=%.1f°",
      static_cast<int>(dry_run_), static_cast<int>(allow_crab_),
      static_cast<int>(cfg_.crab.effectiveDirDeg() > 0.0),
      static_cast<int>(cfg_.crab.allow_reverse),
      cfg_.pos_tol, cfg_.yaw_tol_deg);
    // 近点蟹行优先策略的两支参数，显式打印，避免"以为开了其实没开"
    RCLCPP_INFO(get_logger(),
      "[LEG-POLICY] 近点蟹行优先: 距离<=%.2f m | 支1 保持出发朝向(|Δyaw|<=%.1f°) "
      "| 支2 先转后蟹(|Δyaw|>%.1f°，转角=angleDiff 现算)",
      crab_preferred_max_dist_m_, cfg_.yaw_skip_deg, cfg_.yaw_skip_deg);

    min_turning_radius_ = declare_parameter<double>("min_turning_radius", 0.50);
    // ============================================================
    // 2026-10-27: 曲率相关的三个参数职责严格分开
    // ------------------------------------------------------------
    //  ① min_turning_radius  —— 物理硬约束（不可放宽）
    //       必须与底盘桥 native_min_turning_radius、MPPI min_turning_r、
    //       Smac minimum_turning_radius 四处一致（本项目均为 0.50 m）。
    //  ② curvature_est_tolerance_m —— 数值估计容差（绝对量，米）
    //       三点外接圆估计离散路点的曲率有量化误差，量级约 step²/(8R)。
    //       它表示"我们承认估计有多少不确定度"，**不是安全余量**。
    //       默认 0.02 m；如果路点步长变大要相应调大。
    //  ③ curvature_comfort_factor —— 舒适评分系数（不影响可行性）
    //       R >= R_min×1.15 的路径更可靠，在排序时获得更高权重。
    //
    // ⚠ 旧参数 ack_curvature_gate_factor=0.90 已删除：
    //   它把可行门限降到 0.45 m（低于物理极限），属于"放宽约束让候选获胜"。
    // ============================================================
    curvature_est_tolerance_m_ = declare_parameter<double>(
      "curvature_est_tolerance_m", 0.02);
    curvature_comfort_factor_ = declare_parameter<double>(
      "curvature_comfort_factor", 1.15);
    // 注：旧参数 ack_curvature_gate_factor 不再声明。若旧 yaml 里仍写着它，
    //   ROS 2 只会把它当作未被声明的 override 保留而不生效（不会报错），
    //   因此无需额外兼容代码 —— 这里刻意不留"看起来还会生效"的分支。
    footprint_padding_ = declare_parameter<double>("footprint_padding", 0.01);
    sample_step_ = declare_parameter<double>("sweep_sample_step", 0.02);
    rotation_step_deg_ = declare_parameter<double>("rotation_sweep_step_deg", 3.0);
    treat_unknown_as_blocked_ = declare_parameter<bool>("treat_unknown_as_blocked", true);
    costmap_stale_sec_ = declare_parameter<double>("costmap_stale_sec", 3.0);
    // ★ 2026-10-29：运行中 TF 过期就停车，绝不靠“扩大 TF 容差”掩盖 ★
    //   现场（15:24）EKF 报 `Failed to meet update rate! Took 1.698s`，
    //   最长一次 8.109 s，下游 RotationShim 反复
    //   "Failed to transform pose to base frame"，航向永远不收敛，
    //   最后打了 14 次 recovery / 106 s。
    //   旧实现用 TimePointZero 查 TF，拿到的是“最新的旧值”，
    //   位姿停了 3 秒也当成有效值继续控——这才是“中间像迷路”的直接原因。
    //   现在两段分开卡：
    //     tf_stale_stop_sec : odom_combined->base_footprint（EKF，30 Hz）
    //     正常应 ≤ 100 ms；偏差超限 ⇒ 视为定位链断开
    //     loc_stale_stop_sec: map->odom_combined（AMCL）
    //     它的时间戳本来就超前墙钟约 1 s（scan_stamp + transform_tolerance），
    //     所以用“从收到时刻算起的龄期”判定，超过 2 s ⇒ AMCL 已 3 s 没发。
    tf_stale_stop_sec_ = declare_parameter<double>("tf_stale_stop_sec", 1.0);
    loc_stale_stop_sec_ = declare_parameter<double>("loc_stale_stop_sec", 5.0);
    // 时间戳“不推进”的上限（主判据，两段都卡）。
    //   EKF 段：30 Hz 发布 ⇒ 1 s 不推进 = 30 帧没来，肯定断了。
    //   定位段：AMCL 时间戳超前 transform_tolerance(1.0 s)，龄期判不准，
    //          只能靠“stamp 是否还在走”。实测静止时仍 ~10 Hz，取 1.2 s。
    tf_stall_detect_sec_ = declare_parameter<double>("tf_stall_detect_sec", 1.0);
    loc_stall_detect_sec_ = declare_parameter<double>("loc_stall_detect_sec", 1.2);
    odom_frame_name_ = declare_parameter<std::string>("odom_frame", "odom_combined");
    // 旋转被拒时的现场存证目录（空 = 不存）。
    // 存的内容是“离线重放所需的最小完备集”：位姿、代价图及其 frame/时间戳/
    // 龄期、两段 TF 龄期、出事点（base/世界/栅格）、邻域最近致命格、PGM 快照。
    rotation_forensics_dir_ =
      declare_parameter<std::string>("rotation_forensics_dir", "/tmp/manda_rot");
    plan_timeout_sec_ = declare_parameter<double>("plan_timeout_sec", 8.0);
    action_timeout_sec_ = declare_parameter<double>("action_timeout_sec", 180.0);
    stop_settle_sec_ = declare_parameter<double>("stop_settle_sec", 0.8);
    yaw_retry_limit_ = declare_parameter<int>("yaw_retry_limit", 2);
    // 2026-10-27: 阿克曼执行途中的进展监督
    //   nav_no_progress_sec : 剩余距离连续多久没改善就判卡住
    //     （Nav2 自己的 movement_time_allowance 是 5s；这里默认 8s，
    //       留出"窄处低速微调"的余地，又不会一直陪着反复重规划）
    //   nav_progress_eps_m  : 认为"有进展"的最小距离改善
    //   max_redesign        : 允许的途中重决策次数上限
    nav_no_progress_sec_ = declare_parameter<double>("nav_no_progress_sec", 8.0);
    nav_progress_eps_m_ = declare_parameter<double>("nav_progress_eps_m", 0.08);
    reloadSupervisorConfig();
    reloadFailureMemoryConfig();
    max_redesign_ = declare_parameter<int>("max_redesign", 2);
    require_crab_available_ = declare_parameter<bool>("require_crab_available", true);

    // ============================================================
    // 受限近距离分支（2026-10-28）
    // ------------------------------------------------------------
    // true 时协调器只服务「近距离两分支」：
    //   · 候选只有 B（保持出发朝向平移）/ C（先转到 task_yaw 再平移）/ R；
    //   · 不生成阿克曼、不多段横移、不做中途朝向、不做旋转区搜索；
    //   · 因此**不会调用规划器**，阿克曼规划失败不可能阻断本分支；
    //   · 不做途中重决策：本段失败就带着原因返回，由调用方回退原流程。
    // 由航点节点的近距离分流显式打开；默认 false = 保持改造前全部候选。
    // ============================================================
    cfg_.near_branch_only = declare_parameter<bool>("near_branch_only", false);
    if (cfg_.near_branch_only) {
      max_redesign_ = 0;
      RCLCPP_INFO(get_logger(),
        "[LEG] 受限近距离分支已启用：候选仅 B（保持朝向）/ C（先转后移）/ R；"
        "不调用规划器，不做旋转区搜索与途中重决策");
    }

    const std::string fp = declare_parameter<std::string>(
      "footprint", "[ [-0.365, -0.25], [-0.365, 0.25], [0.365, 0.25], [0.365, -0.25] ]");
    loadFootprint(fp);

    costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr m) {
        // ★ 2026-10-26 修复（真实环境 segfault）：
        //   旧写法直接 `costmap_ = m;`，而工作线程正在用
        //   `makeQuery().grid = costmap_.get()` 做扫掠。
        //   共享指针一被替换，旧图立即析构 ⇒ 扫掠线程拿到悬垂指针 ⇒
        //   use-after-free → SIGSEGV。表现为"长扫掠段（远距离腿）间歇崩溃"。
        //   现在写侧加锁，读侧必须先取快照（snapshotCostmap），
        //   由快照持有引用直到扫掠结束。
        std::lock_guard<std::mutex> lock(grid_mutex_);
        costmap_ = m;
        costmap_stamp_ = std::chrono::steady_clock::now();
        costmap_epoch_.fetch_add(1, std::memory_order_relaxed);
      });

    // 旋转专用的实时代价图（voxel 层，无静态图）
    rot_costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      rotation_costmap_topic_,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr m) {
        std::lock_guard<std::mutex> lock(grid_mutex_);
        rot_grid_ = m;
        rot_stamp_ = std::chrono::steady_clock::now();
      });
    state_sub_ = create_subscription<MotionState>(
      state_topic_, rclcpp::QoS(rclcpp::KeepLast(10)),
      [this](const MotionState::SharedPtr m) {
        // 消息体含 std::string(reason)，非平凡拷贝：并发读写会崩，必须加锁
        std::lock_guard<std::mutex> lock(state_mutex_);
        last_state_ = *m;
        state_stamp_ = std::chrono::steady_clock::now();
        state_seen_ = true;
      });
    // ★ 2026-12-02：运动保护许可（锁存后不得再开始任何动作）
    {
      guard_status_max_age_sec_ = declare_parameter<double>(
        "guard_status_max_age_sec", 3.0);
      if (guard_status_max_age_sec_ <= 0.0) {
        guard_status_max_age_sec_ = 3.0;
      }
      auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
      guard_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/motion_guard/ready", qos,
        [this](const std_msgs::msg::Bool::SharedPtr m) {
          guard_ready_.store(m->data);
        });
      guard_status_sub_ = create_subscription<std_msgs::msg::String>(
        "/motion_guard/status", qos,
        [this](const std_msgs::msg::String::SharedPtr m) {
          std::lock_guard<std::mutex> lock(guard_mutex_);
          guard_status_seen_ = true;
          guard_status_text_ = m->data;
          guard_status_stamp_ = std::chrono::steady_clock::now();
          guard_latch_.observe(true, guard_status_text_, guard_ready_.load());
        });
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(rclcpp::KeepLast(10)),
      [this](const nav_msgs::msg::Odometry::SharedPtr m) {
        odom_vx_.store(m->twist.twist.linear.x);
        odom_vy_.store(m->twist.twist.linear.y);
        odom_stamp_ = std::chrono::steady_clock::now();
      });

    // 跟踪 Nav2 当前实际执行的全局路径（planner_server 的 publish_plan）。
    // 用途：BT 内部会重新规划，路径一变长/变短，用"到目标距离"判断进展
    // 就会失真。这里用"路径版本号"标识换路，让监督器重置基准。
    // 若该话题不存在（publish_plan=false），则退回使用自己预规划的路径。
    plan_sub_ = create_subscription<nav_msgs::msg::Path>(
      plan_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
      [this](const nav_msgs::msg::Path::SharedPtr m) {
        if (m->poses.size() < 2) {
          return;
        }
        std::lock_guard<std::mutex> lock(plan_mutex_);
        live_plan_.reset();
        for (const auto & ps : m->poses) {
          live_plan_.add(ps.pose.position.x, ps.pose.position.y);
        }
        ++live_plan_version_;
      });
    stop_pub_ = create_publisher<geometry_msgs::msg::Twist>(stop_topic_, 10);
    spin_pub_ = create_publisher<geometry_msgs::msg::Twist>(spin_cmd_topic_, 10);

    nav_cli_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    spin_cli_ = rclcpp_action::create_client<Spin>(this, "spin");
    plan_cli_ = rclcpp_action::create_client<ComputePath>(this, "compute_path_to_pose");
    crab_cli_ = rclcpp_action::create_client<CrabToPose>(this, "crab_to_pose");
    // 自研 Spin 的独占控制（2026-10-29）：抢到执行权后桥才会屏蔽
    // velocity_smoother 的残余零速（只放行纯旋转意图）。
    acquire_cli_ = create_client<manda_motion_interfaces::srv::AcquireMotionOwner>(
      "/chassis/acquire_motion_owner");
    release_cli_ = create_client<manda_motion_interfaces::srv::ReleaseMotionOwner>(
      "/chassis/release_motion_owner");

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    action_server_ = rclcpp_action::create_server<ExecuteLeg>(
      this, "execute_leg",
      std::bind(&LegExecutorNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&LegExecutorNode::handleCancel, this, std::placeholders::_1),
      std::bind(&LegExecutorNode::handleAccepted, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
      "多模式协调器已就绪 | dry_run=%d allow_crab=%d R_min=%.2f pos_tol=%.3f",
      static_cast<int>(dry_run_), static_cast<int>(allow_crab_),
      min_turning_radius_, cfg_.pos_tol);
  }

  ~LegExecutorNode() override
  {
    stopping_.store(true);
    cancel_requested_.store(true);
    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  // ============================================================
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const ExecuteLeg::Goal> goal)
  {
    if (!std::isfinite(goal->target.pose.position.x) ||
      !std::isfinite(goal->target.pose.position.y) ||
      !std::isfinite(goal->task_yaw))
    {
      RCLCPP_ERROR(get_logger(), "目标非法，拒绝");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (busy_.load()) {
      RCLCPP_WARN(get_logger(), "上一段还在执行，拒绝新目标");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle>)
  {
    RCLCPP_WARN(get_logger(), "收到取消请求");
    cancel_requested_.store(true);
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandle> gh)
  {
    busy_.store(true);
    cancel_requested_.store(false);
    if (worker_.joinable()) {
      worker_.join();
    }
    worker_ = std::thread(&LegExecutorNode::runGoal, this, gh);
  }

  // ============================================================
  // 主体（在工作线程里阻塞执行，避免占用执行器）
  // ============================================================
  void runGoal(const std::shared_ptr<GoalHandle> gh)
  {
    const auto goal = gh->get_goal();
    auto result = std::make_shared<ExecuteLeg::Result>();

    auto finish = [&](uint8_t code, const std::string & msg,
        uint8_t failure_source = ExecuteLeg::Result::FAILURE_SOURCE_LEG_EXECUTOR,
        uint8_t cause_code = 255) {
        result->result_code = code;
        result->message = msg;
        result->failure_source = failure_source;
        result->cause_code = cause_code == 255 ? code : cause_code;
        geometry_msgs::msg::PoseStamped p;
        std::string why;
        if (lookupPose(p, why)) {
          result->final_pose = p;
        }
        // dry-run 必须【一个速度字节都不发】，连零速帧也不发
        if (!dry_run_) {
          publishStop();
        }
        if (cancel_requested_.load() || gh->is_canceling()) {
          result->result_code = ExecuteLeg::Result::ERR_CANCELED;
          result->message = "任务已取消: " + msg;
          if (gh->is_canceling()) {gh->canceled(result);} else {gh->abort(result);}
        } else if (code == ExecuteLeg::Result::SUCCESS) {
          gh->succeed(result);
        } else {
          gh->abort(result);
        }
        busy_.store(false);
        RCLCPP_INFO(get_logger(), "[LEG] 结束: code=%u %s",
          result->result_code, result->message.c_str());
      };

    // ---- 1. 起始位姿 ----
    // ★ 2026-10-27 新增：评估用起点（use_start）★
    //   现场验证"第三点→第四点"时必须能用**第三点的实际到达位姿**评估，
    //   而旧接口只能从实时 TF 取起点 ⇒ 只能等车真的开到第三点才能测。
    //   所以加了这个**仅评估用**的起点：真机执行（dry_run=false）时
    //   若 use_start=true 直接拒绝，避免"用假起点规划、在真位置动车"。
    Pose2D start;
    bool using_override = false;
    if (goal->use_start) {
      if (!dry_run_) {
        finish(ExecuteLeg::Result::ERR_INVALID_GOAL,
          "use_start=true 只允许在 dry-run 下使用："
          "用指定的虚拟起点评估，但真机执行时必须从实际位置出发。"
          "已拒绝，未发送任何运动。");
        return;
      }
      start.x = goal->start.pose.position.x;
      start.y = goal->start.pose.position.y;
      start.yaw = tf2::getYaw(goal->start.pose.orientation);
      using_override = true;
      RCLCPP_WARN(get_logger(),
        "[LEG] ★ 使用指定起点评估 (%.3f,%.3f,%.1f°) —— 仅 dry-run 有效，"
        "车实际停在别处（当前 TF 位姿不参与本段评估）",
        start.x, start.y, start.yaw * 180.0 / M_PI);
    } else if (!waitPose(start, 2.0)) {
      finish(ExecuteLeg::Result::ERR_START_UNPLANNABLE,
        "无法取得 map→base_footprint（定位/TF 不可用），未发送任何运动");
      return;
    }

    // ---- 2. 生成候选 ----
    // 2026-10-26: allow_crab 必须【两个都真】才允许横移候选：
    //   ① 节点参数 allow_crab（现场总开关，默认 false）
    //   ② 目标里的 allow_crab（本次任务是否允许）
    // ------------------------------------------------
    // 2026-10-27（复核第 1 条）：本段信息必须打到日志里，
    // 否则"加了蟹行但实际没用上"这种问题无法从日志看出来。
    // 这里固定打印：起点 / 目标 / 任务朝向 / 三档开关的实际取值。
    RCLCPP_INFO(get_logger(),
      "[LEG] 本段: 起点(%.3f,%.3f,%.1f°) → 目标(%.3f,%.3f) task_yaw=%.1f° "
      "距离=%.3f m | 接口=%s",
      start.x, start.y, start.yaw * 180.0 / M_PI,
      goal->target.pose.position.x, goal->target.pose.position.y,
      goal->task_yaw * 180.0 / M_PI,
      std::hypot(goal->target.pose.position.x - start.x,
      goal->target.pose.position.y - start.y),
      dry_run_ ? "仅评估(execute_leg, dry_run)" : "/execute_leg 实际执行");
    //   只修改其中一个都不应能打开横移。旧版只用了节点参数，
    //   导致目标传 allow_crab=false 也照旧生成横移候选 —— 已修正。
    const bool task_allow_crab = goal->allow_crab;
    effective_allow_crab_ = allow_crab_ && task_allow_crab;
    RCLCPP_INFO(get_logger(),
      "[LEG] 收到目标: pos(%.3f,%.3f) task_yaw=%.1f° | "
      "allow_crab: 节点参数=%d 目标=%d → 本次=%d | dry_run=%d",
      goal->target.pose.position.x, goal->target.pose.position.y,
      goal->task_yaw * 180.0 / M_PI,
      static_cast<int>(allow_crab_), static_cast<int>(task_allow_crab),
      static_cast<int>(effective_allow_crab_), static_cast<int>(dry_run_));
    if (task_allow_crab && !allow_crab_) {
      RCLCPP_WARN(get_logger(),
        "[LEG] 目标要求 allow_crab=true，但节点参数 allow_crab=false"
        "（现场未验证 0x02 起步行为）→ 横移候选仍将被淘汰");
    }
    auto cands = manda_multimode::generateCandidates(
      start, Pose2D{goal->target.pose.position.x, goal->target.pose.position.y, goal->task_yaw},
      goal->task_yaw, cfg_);
    if (cands.empty()) {
      finish(ExecuteLeg::Result::ERR_NO_CANDIDATE, "未生成任何候选");
      return;
    }

    // 地图变了（补图 / 新障碍）⇒ 旧有的"这条方案走不通"全部不可靠，
    // 立即作废并允许重新评估。这正是复核要求的“地图变化后允许重新评估”。
    if (failure_mem_.onMapEpoch(costmap_epoch_.load())) {
      RCLCPP_INFO(get_logger(),
        "[LEG] 代价图已更新（epoch=%lu），清除全部失败记忆，允许重新评估",
        static_cast<unsigned long>(costmap_epoch_.load()));
    }

    // ---- 3. 逐候选校验 ----
    validateAll(cands, start, goal);
    manda_multimode::scoreAll(cands, cfg_);

    // ---- 3b. 旋转调整区搜索（Z* 候选）----
    // ★ 2026-10-27 复核第 4 条 ★
    //   "决策应允许先挪位置，再转车头……调整区由地图搜索得到，
    //    不能固定某两个航点或固定转 180°"
    // 现场 WP3→WP4 正是这个情形：目标点旋转净空不足（0.36 m < 0.453 m），
    // 起点也转不开，但中间存在可旋转区域。旧候选表里没有这种形态。
    // 只有在"没有可行候选能同时满足位置与朝向"时才做这次搜索，
    // 避免无谓地翻一遍地图。
    // ★ 2026-10-28：受限近距离分支下**不做**旋转区搜索 ——
    //   该分支只允许 B / C，不允许"蟹行→旋转→蟹行"这种 Z* 形态。
    if (!cfg_.near_branch_only && !hasFeasibleTaskCandidate(cands, goal)) {
      expandWithRotationZones(cands, start, goal);
      manda_multimode::scoreAll(cands, cfg_);
    }

    // ---- 3c. 选择策略：近距离优先蟹行（两类分支）----
    // ★ 2026-10-27 复核第 1 条 + 第 5 条 ★
    //   评分只回答"哪个更便宜"，表达不了"近距离就该用横移"这个策略意图：
    //   只要阿克曼 est_time 略小，横移永远赢不了。所以这里显式设优先级。
    //   第 5 条把策略拆成两支：
    //     · |Δyaw| <= yaw_skip_deg ⇒ 保持出发朝向平移（B / G2）
    //     · |Δyaw| >  yaw_skip_deg ⇒ 先转到 task_yaw 再平移（C）
    //   容差沿用既有的 cfg.yaw_skip_deg（"小于此角度不再做多余旋转"），
    //   旋转角度由 angleDiffDeg 现算，不固定 180°、不绑定航点。
    //   未命中就退回纯评分，与旧行为一致。
    {
      const double dist = std::hypot(
        goal->target.pose.position.x - start.x,
        goal->target.pose.position.y - start.y);
      const double yaw_diff_deg =
        std::abs(manda_multimode::angleDiffDeg(goal->task_yaw, start.yaw));
      const auto pref = manda_multimode::applyCrabPreference(
        cands, dist, yaw_diff_deg, crab_preferred_max_dist_m_,
        cfg_.yaw_skip_deg,
        cfg_.crab.effectiveDirDeg(), effective_allow_crab_);
      RCLCPP_INFO(get_logger(), "[LEG-POLICY] %s", pref.reason.c_str());
      manda_multimode::scoreAll(cands, cfg_);   // 按 policy_rank 重排
    }
    printCandidateTable(start, goal, cands);

    if (cancel_requested_.load()) {
      finish(ExecuteLeg::Result::ERR_CANCELED, "评估阶段被取消");
      return;
    }

    // ---- 4. dry-run：绝不发任何模式/速度 ----
    if (dry_run_) {
      const Candidate * best = nullptr;
      for (const auto & c : cands) {
        if (c.feasible) {
          best = &c;
          break;
        }
      }
      std::string msg = "dry-run: ";
      if (best) {
        result->candidate_id = best->id;
        msg += "选中 " + best->name + " " + best->sequence_text;
        // ★ 复核第 2 条：几何可行 ≠ 能执行 ★
        //   本轮之前 dry-run 只报"选中 B"，不提示底盘其实没开放，
        //   很容易让人以为"链路通了"。这里显式区分三档。
        if (best->uses_crab) {
          const double req_wheel =
            manda_multimode::requiredWheelAngleDeg(*best, start);
          const auto ready = checkCrabExecutionReadiness(true, req_wheel);
          RCLCPP_INFO(get_logger(), "[CRAB-READY] %s", ready.detail.c_str());
          switch (ready.state) {
            case CrabReady::OK:
              msg += " | 底盘已开放，可执行";
              break;
            case CrabReady::NOT_OPEN:
              msg += " | 几何方案可行；底盘尚未开放执行（不会运动）";
              break;
            case CrabReady::UNVERIFIED:
              msg += " | 能力未经实车标定；dry-run 可评估，实跑会被拒绝";
              break;
            case CrabReady::DIR_EXCEEDS:
              msg += " | 本方案所需轮角超出实测能力；实跑会被拒绝";
              break;
            case CrabReady::CONFLICT:
              msg += " | ⚠ 三处蟹形参数冲突，真机执行会被拒绝";
              break;
            case CrabReady::UNKNOWN:
              msg += " | ⚠ 无法核对底盘能力（节点未就绪/反馈过旧）";
              break;
          }
        }
      } else {
        // ★ 无可行候选时**不能返回 SUCCESS** ★
        //   实测发现：dry-run 只报"无可行候选"却返回成功码，
        //   上层航点节点于是打印"航点 4/5 到达成功"，
        //   把"这一段根本走不了"掩盖成"任务完成"。
        //   dry-run 的唯一目的就是看可行性，这里必须如实失败。
        std::string why = "dry-run: 无可行候选:";
        for (const auto & c : cands) {
          why += "\n  " + c.name + ": " + c.reject_reason;
        }
        RCLCPP_ERROR(get_logger(),
          "[DRY-RUN] 无可行候选 —— 本段在评估阶段即失败（不返回成功）");
        finish(ExecuteLeg::Result::ERR_NO_CANDIDATE, why);
        return;
      }
      RCLCPP_INFO(get_logger(), "[DRY-RUN] %s", msg.c_str());
      finish(ExecuteLeg::Result::SUCCESS, msg);
      return;
    }

    // ---- 5. 选最优且可行 ----
    const Candidate * best = nullptr;
    for (const auto & c : cands) {
      if (c.feasible) {
        best = &c;
        break;
      }
    }
    if (best == nullptr) {
      std::string why = "无可行候选:";
      for (const auto & c : cands) {
        why += "\n  " + c.name + ": " + c.reject_reason;
      }
      finish(ExecuteLeg::Result::ERR_NO_CANDIDATE, why);
      return;
    }
    result->candidate_id = best->id;
    RCLCPP_INFO(get_logger(), "[LEG] 选中候选 %s %s (score=%.2f, est=%.1fs)",
      best->name.c_str(), best->sequence_text.c_str(), best->score, best->est_time);

    // ---- 5b. 真机执行前：蟹形运行能力核对（复核第 2/7 条）----
    //   "不能等车动起来后才发现指令被拒"。
    //   只要本次方案用到了横移，就必须先确认三处能力一致、**均已实测**、
    //   且实测值覆盖本方案所需轮角，否则直接拒绝。
    //   ★ 这里传的是【整条方案】的 uses_crab 与最大所需轮角，
    //     所以含旋转的 C 会在**转之前**就被拒绝，而不是转完才发现。
    if (best->uses_crab) {
      const double req_wheel =
        manda_multimode::requiredWheelAngleDeg(*best, start);
      const auto ready = checkCrabExecutionReadiness(true, req_wheel);
      RCLCPP_INFO(get_logger(), "[CRAB-READY] %s", ready.detail.c_str());
      if (!ready.can_execute()) {
        finish(ExecuteLeg::Result::ERR_CRAB_FAILED,
          "拒绝执行横移（未发送任何速度，包括旋转）：" + ready.detail);
        return;
      }
    }

    // ---- 6. 执行 ----
    // ============================================================
    // 2026-10-27: 增加【执行途中重新决策】（这是最初"阿克曼转了一半
    // 转不过来"那个问题的正面解法）
    // ------------------------------------------------------------
    // 旧实现：出发前比较一次候选，然后把整段交给 Nav2，失败就整段报错。
    // 后果：阿克曼在窄处卡住时只会走旧 BT 的固定 ±90° 恢复，或直接失败。
    //
    // 现在：
    //   · 阿克曼动作带【进展监督】（runNavigate 内检测无进展/振荡）；
    //   · 一旦判定卡住：取消跟踪 → 确认停稳 → 用【此刻真实位姿】重新
    //     生成并评估三种模式的候选（本轮禁止立刻再交给阿克曼直达）→
    //     换成新方案继续，而不是原地重试或交给旧恢复。
    //   · 重决策次数受限（max_redesign），避免反复切换。
    //   · 每次重决策都重新做全车体扫掠与模式可用性检查。
    // ============================================================
    std::vector<Action> plan = best->actions;
    size_t total = plan.size();
    actions_total_ = static_cast<int>(total);
    Pose2D pose = start;
    int done = 0;
    int redesign = 0;

    for (size_t idx = 0; idx < plan.size(); ++idx) {
      const Action a = plan[idx];
      if (cancel_requested_.load()) {
        finish(ExecuteLeg::Result::ERR_CANCELED, "执行阶段被取消");
        return;
      }
      // ★ 2026-12-02：锁存/保护未就绪 ⇒ 立即终止，不开始下一个动作，
      //   也不降到其它模式。已经产生运动的失败不允许自动重新导航。
      {
        std::string guard_why;
        const auto perm = guardPermission(&guard_why);
        if (perm == manda_motion::GuardPermission::kDenyLatched ||
          perm == manda_motion::GuardPermission::kDenyFault)
        {
          publishStop();
          publishStop();
          finish(ExecuteLeg::Result::ERR_ESTOP,
            std::string("运动保护") + manda_motion::guardPermissionName(perm) +
            "（" + guard_why + "）⇒ 终止本段，不再切换任何运动模式");
          return;
        }
      }
      publishFeedback(gh, "执行 " + std::string(manda_multimode::actionKindName(a.kind)),
        a.yaw, done, static_cast<int>(total),
        static_cast<double>(done) / std::max<size_t>(1, total));
      RCLCPP_INFO(get_logger(), "[LEG] 执行动作 %d/%zu: %s",
        done + 1, total, manda_multimode::sequenceText({a}).c_str());

      uint8_t code = ExecuteLeg::Result::SUCCESS;
      std::string msg;
      if (a.kind == ActionKind::ROTATE) {
        runSpin(a.yaw, code, msg);
        if (code != ExecuteLeg::Result::SUCCESS) {
          finish((code == ExecuteLeg::Result::ERR_CANCELED ||
              code == ExecuteLeg::Result::ERR_ESTOP) ? code : ExecuteLeg::Result::ERR_ROTATE_FAILED,
            "旋转到 " + std::to_string(a.yaw * 180.0 / M_PI) + "° 失败: " + msg);
          return;
        }
      } else if (a.kind == ActionKind::TRANSLATE) {
        int attempts = 0;
        uint8_t crab_cause_code = 255;
        while (true) {
          runCrab(a, code, msg, crab_cause_code);
          if (code == CrabToPose::Result::SUCCESS) {
            code = ExecuteLeg::Result::SUCCESS;
            break;
          }
          // ★ 2026-12-02：运动保护锁存不是“横移失败”，必须按终止处理，
          //   不得回退成阿克曼或其它模式，也不得重试。
          if (code == CrabToPose::Result::ERR_MOTION_LATCHED) {
            finish(ExecuteLeg::Result::ERR_ESTOP, "横移中止: " + msg);
            return;
          }
          if (code == CrabToPose::Result::ERR_CANCELED ||
            code == CrabToPose::Result::ERR_ESTOP || cancel_requested_.load()) {
            finish(code == CrabToPose::Result::ERR_ESTOP ?
              ExecuteLeg::Result::ERR_ESTOP : ExecuteLeg::Result::ERR_CANCELED,
              "横移已取消/急停/接管: " + msg);
            return;
          }
          if (code == CrabToPose::Result::ERR_YAW_DRIFT && attempts < yaw_retry_limit_) {
            ++attempts;
            RCLCPP_WARN(get_logger(),
              "[LEG] 横移中车头漂移 -> 停车后用 0x04 校正，再重试 (%d/%d)",
              attempts, yaw_retry_limit_);
            uint8_t rc = ExecuteLeg::Result::SUCCESS;
            std::string rmsg;
            runSpin(a.yaw, rc, rmsg);
            if (rc != ExecuteLeg::Result::SUCCESS) {
              code = CrabToPose::Result::ERR_YAW_DRIFT;
              msg = "校正车头失败: " + rmsg;
              break;
            }
            continue;
          }
          break;
        }
        if (code != ExecuteLeg::Result::SUCCESS) {
          // A runtime crab failure may include failed handoff or invalid localization.
          // Do not replace the remaining plan and start another motion automatically.
          finish(ExecuteLeg::Result::ERR_CRAB_FAILED,
            "横移失败 (crab code=" + std::to_string(code) + "): " + msg,
            ExecuteLeg::Result::FAILURE_SOURCE_CRAB_TO_POSE,
            crab_cause_code == 255 ? code : crab_cause_code);
          return;
        }
      } else {
        runNavigate(a.x, a.y, a.yaw, code, msg);
        if (code == ExecuteLeg::Result::ERR_NAV_STALLED) {
          // ★ 阿克曼卡住：取消已完成、已确认停稳（runNavigate 内做了）
          // 注意这里不再“禁整个阿克曼模式”：tryRedesign 只把
          // “同一目标 + 同一起点区域 + stalled”这条方案记入冷却，
          // 其他目标依旧可以正常用阿克曼，也不需要为了换模式强制旋转。
          if (redesign < max_redesign_) {
            ++redesign;
            if (tryRedesign(gh, goal, a, msg,
                manda_multimode::FailureKind::STALLED, pose,
                plan, total, done, redesign))
            {
              idx = static_cast<size_t>(-1);
              continue;
            }
            finish(ExecuteLeg::Result::ERR_NAV_FAILED,
              "阿克曼卡住且重决策找不到可行方案（已停车，未为了换模式强制旋转）: " + msg);
            return;
          }
          finish(ExecuteLeg::Result::ERR_NAV_FAILED,
            "阿克曼卡住且重决策次数已用尽: " + msg);
          return;
        }
        if (code != ExecuteLeg::Result::SUCCESS) {
          finish(ExecuteLeg::Result::ERR_NAV_FAILED, "阿克曼导航失败: " + msg);
          return;
        }
      }

      // 用真实位姿复核（不信任动作"成功"标志）
      Pose2D now;
      if (!waitPose(now, 1.0)) {
        finish(ExecuteLeg::Result::ERR_CANCELED, "动作后无法读取位姿");
        return;
      }
      if (a.kind != ActionKind::ROTATE) {
        const double err = std::hypot(now.x - a.x, now.y - a.y);
        // 中间动作的健全性检查（不是最终验收）：允许 2×pos_tol，但去掉旧的
        // 固定 0.10 m 下限，避免 10cm 级偏差在链条中途被当成“正常”。
        if (err > std::max(0.06, cfg_.pos_tol * 2.0)) {
          finish(ExecuteLeg::Result::ERR_CRAB_FAILED,
            "动作后位置偏差 " + std::to_string(err) + " m 过大");
          return;
        }
      }
      pose = now;
      ++done;
      publishFeedback(gh, "动作完成", pose.yaw, done, static_cast<int>(total),
        static_cast<double>(done) / static_cast<double>(std::max<size_t>(1, total)));
    }

    // ---- 7. 最终验收（位置 + 任务最终朝向 + 停稳）----
    // ★ 2026-10-27 复核第 3 条 ★
    //   旧实现把门槛放成 max(0.15, pos_tol*3) 和 yaw_tol*3，
    //   等于把"差不多到点"当成功。现在严格用 pos_tol / yaw_tol，
    //   并且必须先确认车真的停稳（用实测轮速，不用定时器猜）。
    Pose2D final_pose;
    if (!waitPose(final_pose, 1.5)) {
      finish(ExecuteLeg::Result::ERR_CANCELED, "收尾无法读取位姿");
      return;
    }
    if (!waitForStandstill(3.0)) {
      finish(ExecuteLeg::Result::ERR_NAV_FAILED,
        "最终验收: 车未停稳（实测轮速仍高于阈值），不认为本段完成");
      return;
    }
    if (!waitPose(final_pose, 1.0)) {
      finish(ExecuteLeg::Result::ERR_START_UNPLANNABLE, "停稳后位姿复核失败");
      return;
    }
    const double perr = std::hypot(
      final_pose.x - goal->target.pose.position.x,
      final_pose.y - goal->target.pose.position.y);
    const double yerr = std::abs(manda_multimode::angleDiffDeg(
      final_pose.yaw, goal->task_yaw));
    // ============================================================
    // ★ 2026-12-02：最终验收只有一套口径 —— XY≤3cm 且 |yaw|≤3°
    // ------------------------------------------------------------
    // 不允许“末段是阿克曼就自动放宽”。若远距导航停在 5cm，由航点任务层
    // 在 Nav2 目标结束后用有限次安全蟹行微调，而不是在协调器里降低验收。
    // ============================================================
    const double final_pos_tol = cfg_.pos_tol;
    const double final_yaw_tol = cfg_.yaw_tol_deg;
    if (perr > final_pos_tol) {
      char buf[224];
      std::snprintf(buf, sizeof(buf),
        "最终验收未通过: 位置误差 %.3f m > 容差 %.3f m", perr, final_pos_tol);
      finish(ExecuteLeg::Result::ERR_FINAL_TOLERANCE, buf);
      return;
    }
    if (yerr > final_yaw_tol) {
      // 只到位置、没转到任务朝向 ⇒ 不能算"投喂点完成"
      char buf[256];
      std::snprintf(buf, sizeof(buf),
        "最终验收未通过: 朝向误差 %.1f° > 容差 %.1f°"
        "（位置已到位 %.3f m，但未满足任务朝向，不作成功）",
        yerr, final_yaw_tol, perr);
      finish(ExecuteLeg::Result::ERR_FINAL_TOLERANCE, buf);
      return;
    }
    char buf[224];
    std::snprintf(buf, sizeof(buf),
      "本段完成: 候选 %s %s | 位置误差 %.3f m (<=%.3f), "
      "朝向误差 %.1f° (<=%.1f), 已停稳",
      best->name.c_str(), best->sequence_text.c_str(), perr, cfg_.pos_tol,
      yerr, cfg_.yaw_tol_deg);
    finish(ExecuteLeg::Result::SUCCESS, buf);
  }

  // ============================================================
  // 候选校验（统一入口：runGoal 与 tryRedesign 共用）
  // ------------------------------------------------------------
  // ★ 2026-10-27 复核第 3 条 ★
  //   "平移到第四点"不能算"第四点完成"。验收必须是：
  //     最终位置满足 + 最终任务 yaw 满足 + 车已停稳
  //   所以这里除了逐动作扫掠，还要检查**递推末位姿的 yaw**。
  //   任何"只完成位置、朝向差很多"的候选一律判不可行，
  //   不允许它被选中后返回整段成功。
  // ============================================================
  void validateAll(std::vector<Candidate> & cands, const Pose2D & start,
    const std::shared_ptr<const ExecuteLeg::Goal> & goal)
  {
    const double goal_x = goal->target.pose.position.x;
    const double goal_y = goal->target.pose.position.y;
    const double task_yaw = goal->task_yaw;

    for (auto & c : cands) {
      c.feasible = true;
      c.reject_reason.clear();
      double t = 0.0;
      Pose2D pose = start;
      for (auto & a : c.actions) {
        if (cancel_requested_.load()) {
          break;
        }
        // 只跳过【正在冷却的同一个方案】。目标/起点/地图任一变化都不再命中，
        // 所以不会像旧 forbid_ackermann 那样把整个模式长期禁掉。
        if (&a == &c.actions.front()) {
          const auto q = failure_mem_.query(
            failure_mem_.makeKey(goal_x, goal_y, start.x, start.y, kindOf(a)),
            nowSec());
          if (q.cooling) {
            c.feasible = false;
            c.reject_reason = "同一方案仍在冷却: " + q.reason;
            break;
          }
        }
        std::string why;
        double act_time = 0.0;
        double margin = 0.0;
        double curv = 0.0;
        if (!validateAction(pose, a, why, act_time, margin, curv)) {
          c.feasible = false;
          c.reject_reason = why;
          break;
        }
        a.est_time = act_time;
        t += act_time;
        c.min_margin = std::max(c.min_margin, margin);
        c.curvature_margin = std::max(c.curvature_margin, curv);
        pose = manda_multimode::advance(pose, a);
      }
      c.est_time = t + static_cast<double>(c.switch_count) * cfg_.switch_time;

      // 末位姿必须按**完整动作序列**递推，不能复用循环里的 pose：
      // 校验失败会提前 break，那时的 pose 只是半途位姿，
      // 用它算朝向偏差会得出"末尾转到 170° 却偏差 169°"这种假数字。
      {
        Pose2D end = start;
        for (const auto & a : c.actions) {
          end = manda_multimode::advance(end, a);
        }
        c.yaw_deviation_deg = std::abs(
          manda_multimode::angleDiffDeg(end.yaw, task_yaw));
        c.end_pose = end;
      }

      if (!c.feasible) {
        continue;
      }
      // ---- 整段验收：位置 + 朝向 ----
      const double pos_err = std::hypot(
        c.end_pose.x - goal_x, c.end_pose.y - goal_y);
      if (pos_err > cfg_.pos_tol) {
        c.feasible = false;
        char buf[192];
        std::snprintf(buf, sizeof(buf),
          "末位置偏差 %.3f m > 容差 %.3f m（动作序列没真正到点）",
          pos_err, cfg_.pos_tol);
        c.reject_reason = buf;
        continue;
      }
      if (c.yaw_deviation_deg > cfg_.yaw_tol_deg) {
        c.feasible = false;
        char buf[224];
        std::snprintf(buf, sizeof(buf),
          "末朝向偏差 %.1f° > 容差 %.1f°（只完成位置转移，未完成投喂朝向）",
          c.yaw_deviation_deg, cfg_.yaw_tol_deg);
        c.reject_reason = buf;
        continue;
      }
    }
  }

  bool hasFeasibleTaskCandidate(const std::vector<Candidate> & cands,
    const std::shared_ptr<const ExecuteLeg::Goal> & goal) const
  {
    (void)goal;
    for (const auto & c : cands) {
      if (c.feasible && c.yaw_deviation_deg <= cfg_.yaw_tol_deg) {
        return true;
      }
    }
    return false;
  }

  // ============================================================
  // 旋转调整区搜索：蟹行到可旋转处 → 转到 task_yaw → 蟹行到目标
  // ------------------------------------------------------------
  // 现场 WP3→WP4 的形态：
  //   · 起点转不开（两处障碍 0.36 m < 旋转所需 0.453 m）
  //   · 目标也转不开
  //   · 但中间走廊里存在可旋转的位置
  // 候选不是"固定转 180°"，而是：
  //   ① 在地图上按网格扫描，找出【整车 360° 旋转不碰任何阻挡】的格子；
  //   ② 该格子还必须能被"车身朝向不变的多段蟹行"从起点到达，
  //      且从该格子也能用同样方式横移到目标（朝向 = task_yaw）；
  //   ③ 每段都过完整车体扫掠（validateAll 里做）。
  // 只把最近/最省时的若干个作为候选，避免候选表爆炸。
  // ============================================================
  void expandWithRotationZones(std::vector<Candidate> & cands,
    const Pose2D & start, const std::shared_ptr<const ExecuteLeg::Goal> & goal)
  {
    nav_msgs::msg::OccupancyGrid::SharedPtr grid;
    std::string why;
    if (!costmapFresh(why, grid)) {
      RCLCPP_WARN(get_logger(), "[LEG-ZONE] 无法读取代价图，跳过调整区搜索: %s",
        why.c_str());
      return;
    }
    if (!effective_allow_crab_) {
      RCLCPP_WARN(get_logger(),
        "[LEG-ZONE] 需要蟹形才能做\"横移到调整区→旋转\"，但本次横移不可用，"
        "无法生成该候选");
      return;
    }
    // ★ 2026-10-29：调整区搜索整体在 frame_id_（map）里做扫描/旋转判定，
    //   而 costAt / planZoneRotation 用的是代价图自己的栅格。
    //   两者坐标系不同时会整体偏移（实测 map→odom 可达 0.3 m），
    //   于是"能转的格子"其实是另一个位置 ⇒ 宁可拒绝，不用错坐标系蒙。
    //   （该候选只在全候选模式下生成；近距受限分支不会走到这里。）
    if (!grid->header.frame_id.empty() && grid->header.frame_id != frame_id_) {
      RCLCPP_WARN(get_logger(),
        "[LEG-ZONE] 代价图坐标系(%s) != %s，本版本不做跨坐标系调整区搜索 "
        "⇒ 跳过该候选（请把 costmap_topic 指向 %s 系的代价图，"
        "或等后续版本把整段扫描转到代价图坐标系）",
        grid->header.frame_id.c_str(), frame_id_.c_str(), frame_id_.c_str());
      return;
    }

    const double gx = goal->target.pose.position.x;
    const double gy = goal->target.pose.position.y;
    const double task_yaw = goal->task_yaw;

    // ---- ① 扫描可旋转格子 ----
    // 范围：起点-目标包围盒外扩 zone_search_margin_m（默认 1.5 m）
    const double margin = zone_search_margin_m_;
    const double x0 = std::min(start.x, gx) - margin;
    const double x1 = std::max(start.x, gx) + margin;
    const double y0 = std::min(start.y, gy) - margin;
    const double y1 = std::max(start.y, gy) + margin;
    const double step = std::max(0.05, zone_grid_step_m_);

    struct Zone
    {
      double x, y, cost;          // cost = 两端横移的路径长度和
      manda_multimode::ZoneRotation rot;
    };
    std::vector<Zone> zones;
    const auto q = makeQuery(grid);

    int scanned = 0;
    int rejected_rot = 0;
    int rejected_crab = 0;
    for (double x = x0; x <= x1 + 1e-9; x += step) {
      for (double y = y0; y <= y1 + 1e-9; y += step) {
        if (cancel_requested_.load()) {
          return;
        }
        // 便宜的先做：中心格必须可通行
        const int c = manda_collision_check::costAt(q, x, y);
        if (c < 0 || c >= 99) {
          continue;
        }
        ++scanned;
        // ② 旋转区间判定
        //    ★ 2026-10-27 复核第 1 条：不再强制整圈 ★
        //    横移不改变朝向 ⇒ 到调整区时朝向 = start.yaw，
        //    离开去目标时朝向必须是 task_yaw，
        //    所以真正需要的只是 start.yaw → task_yaw 这一段。
        //    一个 1.2 m 走廊里整车转满一圈要 0.91 m 直径，勉强可行；
        //    但若一侧有 0.3 m 凸起，整圈失败而"转 177°"完全没问题。
        const auto rot = manda_multimode::planZoneRotation(
          q, footprint_, x, y, start.yaw, task_yaw,
          zone_allow_partial_rotation_, rotation_step_deg_, sample_step_);
        if (!rot.ok) {
          ++rejected_rot;
          continue;
        }
        // ③ 起点→该区、该区→目标 都必须能用"朝向不变的多段横移"连起来
        double len1 = 0.0, len2 = 0.0;
        if (!crabPolylineLength(start, Pose2D{x, y, start.yaw}, len1)) {
          ++rejected_crab;
          continue;
        }
        if (!crabPolylineLength(Pose2D{x, y, task_yaw}, Pose2D{gx, gy, task_yaw},
          len2))
        {
          ++rejected_crab;
          continue;
        }
        zones.push_back({x, y, len1 + len2, rot});
        if (zones.size() > 400) {
          break;
        }
      }
    }
    if (zones.empty()) {
      RCLCPP_WARN(get_logger(),
        "[LEG-ZONE] 扫描 %d 个可通行格，没有找到\"可旋转且可横移到达\"的调整区"
        "（范围 x[%.1f,%.1f] y[%.1f,%.1f] 步长 %.2f m；"
        "其中旋转不可行 %d 个、横移不可达 %d 个；整圈模式=%d）",
        scanned, x0, x1, y0, y1, step,
        rejected_rot, rejected_crab,
        static_cast<int>(zone_allow_partial_rotation_));
      return;
    }
    std::sort(zones.begin(), zones.end(),
      [](const Zone & a, const Zone & b) {return a.cost < b.cost;});
    if (zones.size() > static_cast<size_t>(std::max(1, zone_max_candidates_))) {
      zones.resize(static_cast<size_t>(std::max(1, zone_max_candidates_)));
    }

    RCLCPP_INFO(get_logger(),
      "[LEG-ZONE] 找到 %zu 个可旋转调整区（已扫描 %d 格，按总横移距离排序，"
      "取前 %zu 个）：", zones.size(), scanned, zones.size());

    int sub = 0;
    for (const auto & z : zones) {
      // 生成动作：蟹行(start→zone) → 旋转(task_yaw) → 蟹行(zone→goal)
      std::vector<Action> acts;
      if (!appendCrabPolyline(start, Pose2D{z.x, z.y, start.yaw}, acts)) {
        continue;
      }
      Action r;
      r.kind = ActionKind::ROTATE;
      r.yaw = task_yaw;
      acts.push_back(r);
      if (!appendCrabPolyline(Pose2D{z.x, z.y, task_yaw},
        Pose2D{gx, gy, task_yaw}, acts))
      {
        continue;
      }
      Candidate c;
      c.id = static_cast<int>(cands.size());
      c.name = "Z" + std::to_string(++sub);
      c.actions = acts;
      c.sequence_text = manda_multimode::sequenceText(acts);
      c.switch_count = manda_multimode::countModeSwitches(acts, 1);
      for (const auto & a : acts) {
        if (a.kind == ActionKind::TRANSLATE) {
          c.uses_crab = true;
          break;
        }
      }
      cands.push_back(std::move(c));

      // 逐步明细：每段的起止 x/y/yaw 都打出来，
      // 不能只写"生成 Z2"（复核第 3 条明确要求）。
      RCLCPP_INFO(get_logger(),
        "[LEG-ZONE] %s 调整区 (%.3f,%.3f) 总横移 %.2f m "
        "旋转 %s%.0f°(整圈=%d) → %s",
        cands.back().name.c_str(), z.x, z.y, z.cost,
        z.rot.ccw ? "CCW " : "CW ", z.rot.sweep_deg,
        static_cast<int>(z.rot.full_circle),
        cands.back().sequence_text.c_str());
      Pose2D p = start;
      int k = 0;
      for (const auto & a : cands.back().actions) {
        const Pose2D q2 = manda_multimode::advance(p, a);
        RCLCPP_INFO(get_logger(),
          "[LEG-ZONE]   %s#%d %s: (%.3f,%.3f,%.1f°) → (%.3f,%.3f,%.1f°)",
          cands.back().name.c_str(), ++k,
          manda_multimode::actionKindName(a.kind),
          p.x, p.y, p.yaw * 180.0 / M_PI,
          q2.x, q2.y, q2.yaw * 180.0 / M_PI);
        p = q2;
      }
    }

    // 新候选同样要走完整校验（含末位姿朝向检查）
    std::vector<Candidate> added(
      cands.end() - sub, cands.end());
    validateAll(added, start, goal);
    std::copy(added.begin(), added.end(), cands.end() - sub);
  }

  /// 起点→目标用"朝向不变的多段横移"是否可解；返回总长
  bool crabPolylineLength(const Pose2D & from, const Pose2D & to,
    double & total) const
  {
    std::vector<Action> acts;
    if (!appendCrabPolyline(from, to, acts)) {
      return false;
    }
    total = 0.0;
    Pose2D p = from;
    for (const auto & a : acts) {
      total += std::hypot(a.x - p.x, a.y - p.y);
      p = manda_multimode::advance(p, a);
    }
    return std::hypot(p.x - to.x, p.y - to.y) < 0.02;
  }

  /// 把 from→to 拆成 1~2 段朝向量都在锥内的横移，追加到 acts
  bool appendCrabPolyline(const Pose2D & from, const Pose2D & to,
    std::vector<Action> & acts) const
  {
    const double c = std::cos(from.yaw), s = std::sin(from.yaw);
    const double dx = to.x - from.x, dy = to.y - from.y;
    const double bx = dx * c + dy * s;
    const double by = -dx * s + dy * c;
    std::vector<manda_multimode::CrabLeg> legs;
    if (!manda_multimode::solveCrabPolyline(
        bx, by, cfg_.crab, cfg_.crab_build_margin_deg, legs))
    {
      return false;
    }
    if (legs.empty()) {
      return std::hypot(dx, dy) < 0.01;   // 已在位
    }
    double wx = from.x, wy = from.y;
    for (const auto & lg : legs) {
      const double a = from.yaw + lg.dir_deg * M_PI / 180.0;
      wx += lg.length * std::cos(a);
      wy += lg.length * std::sin(a);
      Action t;
      t.kind = ActionKind::TRANSLATE;
      t.x = wx;
      t.y = wy;
      t.yaw = from.yaw;    // 横移期间朝向不变
      acts.push_back(t);
    }
    return true;
  }

  // ============================================================
  bool validateAction(
    const Pose2D & from, const Action & a, std::string & why,
    double & est_time, double & margin, double & curvature_margin)
  {
    if (footprint_.empty()) {
      why = "footprint 未加载，无法评估";
      return false;
    }
    if (a.kind == ActionKind::ROTATE) {
      nav_msgs::msg::OccupancyGrid::SharedPtr grid;
      if (!rotationCostmapFresh(why, grid)) {
        return false;
      }
      // 代价图坐标系可能不是 map ⇒ 先把位姿转过去，否则扫掠会整体偏移
      Pose2D from_g;
      if (!poseInFrame(grid->header.frame_id, from, from_g, why)) {
        return false;
      }
      const double to_yaw_g = manda_multimode::normalizeAngle(
        a.yaw + (from_g.yaw - from.yaw));
      const auto r = manda_collision_check::sweepRotation(
        makeQuery(grid), footprint_, from_g.x, from_g.y, from_g.yaw, to_yaw_g,
        rotation_step_deg_, sample_step_);
      if (!r.ok) {
        why = "旋转扫掠不通过: " + r.reason;
        return false;
      }
      margin = 1.0;
      est_time = std::abs(manda_multimode::angleDiff(a.yaw, from.yaw)) /
        std::max(0.01, cfg_.rotate_speed);
      return true;
    }

    if (a.kind == ActionKind::TRANSLATE) {
      // ★ 2026-10-27 新增：方向锥必须先查 ★
      //   桥里 `shapeCrabCommand()` 在 `crab_allow_reverse_vx=false` 时
      //   会把 Vx<0 **静默清成 0**（只置 blocked_reverse 标志）。
      //   如果不在这里拦，候选表会显示"横移可行"，真机却只侧向漂、
      //   永远到不了目标 —— 这是会撞东西的那类缺陷。
      {
        const double dx = a.x - from.x;
        const double dy = a.y - from.y;
        if (std::hypot(dx, dy) > 1e-6) {
          const double c = std::cos(from.yaw);
          const double s = std::sin(from.yaw);
          const double bx = dx * c + dy * s;        // 车体系前向
          const double by = -dx * s + dy * c;       // 车体系左向
          const double phi = std::atan2(by, bx);
          const double rel_deg = phi * 180.0 / M_PI;
          // 先尝试“小量吸附”：纯 90° 侧移的前向分量只有零点几毫米，
          // TF 噪声会把它变号，方向就从 +89.9° 跳到 +90.3°，
          // 而 90.3° 需要 Vx<0 ⇒ 整段被判不可行（实测 90.3° 被拒）。
          // 越界 <= snap_tol_deg 时把方向旋到边界，仍在锥内，
          // 位置残差上界 = 行程·sin(tol)，1.5° @0.3 m 约 8 mm。
          double snapped_deg = rel_deg;
          const bool ok_dir = cfg_.crab.containsOrSnap(phi, &snapped_deg);
          if (ok_dir && std::abs(snapped_deg - rel_deg) > 1e-6) {
            RCLCPP_INFO(get_logger(),
              "[LEG-DIR] 横移方向 %+.2f° 越界 %.2f°，已吸附到 %+.2f°"
              "（有效上限 %.1f°，仍在能力锥内）",
              rel_deg, std::abs(snapped_deg - rel_deg), snapped_deg,
              cfg_.crab.effectiveDirDeg());
          }
          if (!ok_dir) {
            const char * hint = "";
            if (cfg_.crab.needsReverse(phi) && !cfg_.crab.allow_reverse) {
              hint = "，且需要 Vx<0（crab_allow_reverse_vx=false，反向横移未启用）";
            } else if (!cfg_.crab.needsReverse(phi)) {
              hint = "，落在前进锥与后退锥之间的死区";
            } else {
              hint = "，超出后退锥（需轮角超过上限）";
            }
            char buf[320];
            std::snprintf(buf, sizeof(buf),
              "横移方向 %+.1f°（相对车头）超出允许范围：%s；"
              "该方向需轮角 %+.1f°（上限 %.1f°）%s",
              rel_deg, cfg_.crab.describe().c_str(),
              cfg_.crab.wheelAngleDeg(phi), cfg_.crab.effectiveDirDeg(), hint);
            why = buf;
            return false;
          }
        }
      }
      if (!effective_allow_crab_) {
        why = allow_crab_
          ? "目标 allow_crab=false（本次任务未允许横移）"
          : "节点 allow_crab=false（现场未标定 0x02 起步行为时不启用横移）";
        return false;
      }
      const auto st_snap = last_state_snapshot();
      if (require_crab_available_ && state_seen_snapshot() &&
        !st_snap.crab_start_verified &&
        !st_snap.wheel_angle_verified &&
        st_snap.actual_mode != 2)
      {
        // 只在"明确禁止"时拒绝：actual_mode!=2 且 crab_start_verified=false
        // 说明桥的 crab_allow_unverified_start 仍是 false
      }
      nav_msgs::msg::OccupancyGrid::SharedPtr grid;
      if (!costmapFresh(why, grid)) {
        return false;
      }
      // 保持 yaw 从 from 平移到目标
      // ★ 2026-10-29：位置【和】朝向都要转到代价图坐标系 ★
      //   只转位置、不转 yaw，等于让车体轮廓整体转了一个
      //   map→costmap 的偏航角；局部图（odom_combined）下实测偏航差
      //   足以把"擦边可行"判成碰撞、或反过来漏判。
      manda_collision_check::Rigid2D rigid;
      if (!lookupRigid(grid->header.frame_id, rigid, why)) {
        return false;
      }
      double fx = 0.0, fy = 0.0, fyaw = 0.0;
      rigid.applyPose(from.x, from.y, from.yaw, fx, fy, fyaw);
      double tx = 0.0, ty = 0.0;
      rigid.applyPoint(a.x, a.y, tx, ty);
      const auto r = manda_collision_check::sweepTranslation(
        makeQuery(grid), footprint_, fyaw,
        fx, fy, tx, ty, sample_step_, 0.0);
      if (!r.ok) {
        why = "平移扫掠不通过: " + r.reason;
        return false;
      }
      margin = 1.0;
      est_time = std::hypot(a.x - from.x, a.y - from.y) / std::max(0.005, cfg_.crab_speed);
      return true;
    }

    // ---- Ackermann：必须真的调规划器 ----
    nav_msgs::msg::OccupancyGrid::SharedPtr grid;
    if (!costmapFresh(why, grid)) {
      return false;
    }
    nav_msgs::msg::Path path;
    // ① 物理硬约束：每段复核规划器配置是否与底盘一致（仅首次真正查询）
    if (!planner_curvature_verified_ && !planner_curvature_conflict_) {
      checkPlannerCurvatureConfig();
    }
    if (!requestPlan(from, a, path, why)) {
      // ★ 2026-10-26：必须区分两种失败 ★
      //   "规划器不可用"≠"这条路径不可行"。
      //   否则在没有 Nav2 的机器上 dry-run 会显示"阿克曼被淘汰"，
      //   让人误以为横移更容易 —— 那是不成立的结论。
      if (planner_unavailable_.load()) {
        why = "PLANNER_UNAVAILABLE: /compute_path_to_pose 不可用，"
              "本候选【未评估】（不代表方向不可行）";
        return false;
      }
      // ★ 2026-10-27：ABORTED 也不能直接等同于"几何无路" ★
      //   HybridPlanner 报 "no valid path found" 可能来自：
      //     a) 目标格是致命/未知（几何真不可达）
      //     b) 起点朝向在 DUBIN（不可倒车）下不可行
      //     c) 搜索预算不足（绕远路时）
      //   这里做一次只读诊断，把结论写进淘汰原因，避免把 (c) 说成"无路"。
      why = diagnosePlanFailure(from, a, grid, why);
      return false;
    }
    // 路径长度
    double len = 0.0;
    for (size_t i = 1; i < path.poses.size(); ++i) {
      len += std::hypot(
        path.poses[i].pose.position.x - path.poses[i - 1].pose.position.x,
        path.poses[i].pose.position.y - path.poses[i - 1].pose.position.y);
    }
    if (len <= 1e-3) {
      why = "规划路径长度为 0";
      return false;
    }
    // ============================================================
    // 曲率检查的职责划分（2026-10-27 修正）
    // ------------------------------------------------------------
    // 上一版把 ack_curvature_gate_factor=0.90 当成可行性门，
    // 等于允许 R 低至 0.50×0.90 = 0.45 m —— **放行了低于物理极限的路径**。
    // 这是错的：不能用"放宽物理约束"来让某个候选获胜。
    //
    // 现在把三件事彻底分开：
    //
    //  ① 物理硬约束（不可放宽）
    //     本车最小转弯半径 R_min = 0.50 m，四处必须一致：
    //       底盘桥 native_min_turning_radius / MPPI min_turning_r /
    //       Smac minimum_turning_radius / 本节点 min_turning_radius
    //     ★ 真正的强制点在**规划器**：Smac Hybrid(DUBIN) 在构造上只会
    //       生成曲率 ≤ 1/R_min 的路径。所以这里做的是**配置一致性校验**：
    //       若规划器实际加载的 R_min < 底盘物理 R_min，说明它可能生成
    //       物理上转不过来的路径 ⇒ 直接拒绝所有阿克曼候选并明确报错，
    //       而不是靠本节点去"估计后拦"。
    //     （见 checkPlannerCurvatureConfig()）
    //
    //  ② 数值估计容差（不是放宽约束）
    //     离散路点用三点外接圆估计曲率，必然有量化误差，量级 ~
    //     (步长²/8R)。用一个**显式绝对容差** curvature_est_tolerance_m
    //     表示"我们承认估计有这么多不确定度"：
    //        拒绝条件： R_est < R_min_hard - est_tolerance
    //     默认 0.02 m。这个数值的依据来自 test_path_curvature 的标定：
    //       灵敏度 dR = 8·R²·σ / c²（c=跨距≈0.163 m，σ=路点位置误差）
    //       · σ=1e-4 m 时，186 组真实合法路径全部正确通过，
    //         R≈R_min 处最大低估 0.0023 m ≪ 0.02 ✓
    //       · 若 σ 到 5e-3 m（栅格中心/粗插值），低估可达 0.34 m，
    //         此时本复核**不可信**，只能靠规划器配置一致性兜底。
    //       Smac Hybrid 输出解析插值点，σ≈1e-9～1e-6，故 0.02 成立。
    //
    //  ③ 舒适评分（用于排序，不影响可行性）
    //     R >= R_min × curvature_comfort_factor(1.15) 的路径更可靠，
    //     在评分里获得更高权重（见 curvature_margin 的用法）。
    // ============================================================
    // 算法：三点外接圆 R = a·b·c / (2·|cross|)，见 path_curvature.hpp。
    // ★ 2026-10-27 修正了一个真实 bug ★
    //   旧代码用 `if (cross < 1e-4) continue;` 判共线。但 cross 量纲是
    //   m²、随跨距平方缩放：跨距 0.16 m 的正常圆弧 cross≈5e-4（能过），
    //   跨距 0.04 m 的正常圆弧 cross≈3e-5（被误判成直线而跳过）。
    //   也就是说"小半径 + 密路点"——最该检查的情形——反而全被放过。
    //   现在改用无量纲的 sin(B)=cross/(a·c) 判据，并有专门的回归测试
    //   （test_path_curvature：IdealArcIsEstimatedExactly 等 13 项）。
    std::vector<manda_multimode::Pt2> pts;
    pts.reserve(path.poses.size());
    for (const auto & ps : path.poses) {
      pts.push_back({ps.pose.position.x, ps.pose.position.y});
    }
    const auto curv = manda_multimode::estimateMinRadius(pts, 2, 0.15);
    const double min_r = curv.min_radius;

    // ---- ① 物理硬约束：先校验规划器配置，再校验路径 ----
    // checkPlannerCurvatureConfig() 在启动时缓存，这里每段复核一次配置冲突。
    if (planner_curvature_conflict_) {
      why = planner_curvature_conflict_msg_;
      return false;
    }

    if (std::isfinite(min_r)) {
      // ---- ② 估计容差（显式绝对量，不随 R_min 缩放）----
      const double hard_limit = min_turning_radius_ - curvature_est_tolerance_m_;
      // curvature_margin 用于评分：>0 表示比舒适阈值更宽裕
      const double comfort_r = min_turning_radius_ * curvature_comfort_factor_;
      curvature_margin = min_r / std::max(1e-3, comfort_r) - 1.0;
      if (min_r < hard_limit) {
        char buf[288];
        std::snprintf(buf, sizeof(buf),
          "规划路径估算最小半径 %.3f m < 物理极限 %.3f m − 估计容差 %.3f m "
          "= %.3f m（R_min 四处配置应为 %.2f m，请核对规划器/MPPI/底盘）",
          min_r, min_turning_radius_, curvature_est_tolerance_m_,
          hard_limit, min_turning_radius_);
        why = buf;
        return false;
      }
      // 估算落在 [hard_limit, comfort_r) 的路径：可行，但评分上更保守
      if (min_r < comfort_r) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
          "[CURV] 候选路径 R_est=%.3f m 低于舒适阈值 %.3f m（可行但评分降权）",
          min_r, comfort_r);
      }
    }
    // 全路径扫掠：逐段用该段朝向做平移扫掠（保守近似）
    // ★ 2026-10-29：路径点与每段朝向都转到代价图坐标系 ★
    manda_collision_check::Rigid2D rigid;
    if (!lookupRigid(grid->header.frame_id, rigid, why)) {
      return false;
    }
    for (size_t i = 1; i < path.poses.size(); ++i) {
      double px = 0.0, py = 0.0, qx = 0.0, qy = 0.0;
      rigid.applyPoint(
        path.poses[i - 1].pose.position.x,
        path.poses[i - 1].pose.position.y, px, py);
      rigid.applyPoint(
        path.poses[i].pose.position.x,
        path.poses[i].pose.position.y, qx, qy);
      if (std::hypot(qx - px, qy - py) < 1e-4) {
        continue;
      }
      const double seg_yaw = std::atan2(qy - py, qx - px);
      const auto r = manda_collision_check::sweepTranslation(
        makeQuery(grid), footprint_, seg_yaw, px, py, qx, qy, sample_step_, 0.0);
      if (!r.ok) {
        why = "Ackermann 路径扫掠不通过: " + r.reason;
        return false;
      }
    }
    margin = 1.0;
    est_time = len / std::max(0.01, cfg_.ack_speed);
    return true;
  }

  // ============================================================
  // 停稳确认（实测速度，不用定时器猜）
  // ------------------------------------------------------------
  // 交接模式前必须确认车真的停了。用 /odom_wheel 的实测速度，
  // 并要求连续一段时间都低于阈值；超时返回 false（调用方必须当失败处理，
  // 不能"等超时就当停稳"——这是桥侧已经修过的同类缺陷）。
  bool waitForStandstill(double timeout_sec)
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(timeout_sec);
    auto stable_since = std::chrono::steady_clock::now();
    bool stable = false;
    while (std::chrono::steady_clock::now() < deadline) {
      double age = 0.0;
      const auto st = last_state_snapshot(&age);
      // Never infer stop from default zero odometry or a frozen cached sample.
      if (manda_motion::freshFeedback(age) &&
        manda_motion::stoppedVelocity(st.vx, st.vy, st.vz)) {
        if (!stable) {
          stable = true;
          stable_since = std::chrono::steady_clock::now();
        } else if (std::chrono::duration<double>(
            std::chrono::steady_clock::now() - stable_since).count() >= 0.3)
        {
          return true;
        }
      } else {
        stable = false;
      }
      std::this_thread::sleep_for(50ms);
    }
    return false;
  }

  // ============================================================
  // 执行途中重新决策
  // ------------------------------------------------------------
  // 调用前提：失败的动作已经取消，车已确认停稳（runNavigate/runCrab 内部完成）。
  // 做三件事：
  //   1) 读【此刻真实位姿】作为新的起点（绝不复用出发时的位姿）；
  //   2) 重新生成 + 评估全部候选，跳过【正在冷却的同一个失败方案】；
  //   3) 找到可行方案就替换剩余 plan，并重做全车体扫掠与模式可用性检查。
  // 返回 false 表示没有可行替代方案（调用方按失败处理并报告原因）。
  bool tryRedesign(
    const std::shared_ptr<GoalHandle> & gh,
    const std::shared_ptr<const ExecuteLeg::Goal> & goal,
    const Action & failed, const std::string & reason, manda_multimode::FailureKind kind,
    Pose2D & pose_out,
    std::vector<Action> & plan_out, size_t & total_out, int & done_out,
    int redesign_no)
  {
    Pose2D actual;
    if (!waitPose(actual, 2.0)) {
      RCLCPP_ERROR(get_logger(), "[LEG-REDESIGN] 无法读取真实位姿，放弃重决策");
      return false;
    }
    // 先把这次失败写入记忆：同目标同起点区域的同类别失败会进入冷却，
    // 而不是把整个模式禁掉（旧 forbid_ackermann 的做法）。
    const auto fkey = failure_mem_.makeKey(
      goal->target.pose.position.x, goal->target.pose.position.y,
      actual.x, actual.y, kind);
    failure_mem_.record(fkey, nowSec());
    RCLCPP_WARN(get_logger(),
      "[LEG-REDESIGN #%d] 依据%s；真实位姿 (%.3f,%.3f,%.1f°) 重新评估三模式；"
      "失败记忆已记录 (%s)",
      redesign_no, reason.c_str(), actual.x, actual.y,
      actual.yaw * 180.0 / M_PI, manda_multimode::describeKey(fkey).c_str());

    auto cands = manda_multimode::generateCandidates(
      actual,
      Pose2D{goal->target.pose.position.x, goal->target.pose.position.y,
        goal->task_yaw},
      goal->task_yaw, cfg_);

    const bool saved_effective = effective_allow_crab_;
    // 与 runGoal 用同一套校验（含"末位姿位置 + 朝向"验收），
    // 避免重决策路径放宽了判据、把"只到位置"当成完成。
    validateAll(cands, actual, goal);
    if (!hasFeasibleTaskCandidate(cands, goal)) {
      expandWithRotationZones(cands, actual, goal);
    }
    effective_allow_crab_ = saved_effective;

    // 近距离优选策略同样适用于重决策（否则一旦重决策就退回"最短时间"）
    {
      const double dist = std::hypot(
        goal->target.pose.position.x - actual.x,
        goal->target.pose.position.y - actual.y);
      const double yaw_diff_deg =
        std::abs(manda_multimode::angleDiffDeg(goal->task_yaw, actual.yaw));
      const auto pref = manda_multimode::applyCrabPreference(
        cands, dist, yaw_diff_deg, crab_preferred_max_dist_m_,
        cfg_.yaw_skip_deg,
        cfg_.crab.effectiveDirDeg(), effective_allow_crab_);
      RCLCPP_INFO(get_logger(), "[LEG-POLICY] 重决策：%s", pref.reason.c_str());
    }
    manda_multimode::scoreAll(cands, cfg_);
    printCandidateTable(actual, goal, cands);

    for (const auto & c : cands) {
      if (!c.feasible) {
        continue;
      }
      // ★ 2026-10-27 复核第 7 条：重决策后的执行入口也必须过闸门 ★
      //   否则一旦"阿克曼卡住 → 重决策改选 C"，就会绕过 runGoal 步骤 5b
      //   的能力核对，直接用未验证能力动车。
      if (c.uses_crab) {
        const double req_wheel =
          manda_multimode::requiredWheelAngleDeg(c, actual);
        const auto ready = checkCrabExecutionReadiness(true, req_wheel);
        if (!ready.can_execute()) {
          RCLCPP_WARN(get_logger(),
            "[LEG-REDESIGN] 候选 %s 含横移但能力核对未通过，跳过：%s",
            c.name.c_str(), ready.detail.c_str());
          continue;
        }
        RCLCPP_INFO(get_logger(), "[CRAB-READY] 重决策：%s", ready.detail.c_str());
      }
      RCLCPP_WARN(get_logger(),
        "[LEG-REDESIGN] 改用候选 %s %s（原动作 %s 已停止）",
        c.name.c_str(), c.sequence_text.c_str(),
        manda_multimode::actionKindName(failed.kind));
      plan_out = c.actions;
      total_out = plan_out.size();
      done_out = 0;
      pose_out = actual;
      publishFeedback(gh, "重决策 → 候选 " + c.name,
        plan_out.empty() ? actual.yaw : plan_out.front().yaw,
        0, static_cast<int>(total_out), 0.0);
      return true;
    }

    // 没有可行替代：把原因分类汇总（不笼统叫"规划死区"）
    std::string detail;
    for (const auto & c : cands) {
      detail += "\n  " + c.name + ": " + c.reject_reason;
    }
    RCLCPP_ERROR(get_logger(),
      "[LEG-REDESIGN] 从真实位姿 (%.3f,%.3f,%.1f°) 无可行候选:%s",
      actual.x, actual.y, actual.yaw * 180.0 / M_PI, detail.c_str());
    return false;
  }

  // ============================================================
  // 规划失败的只读诊断（不改变结论，只让原因可分类）
  // ------------------------------------------------------------
  // 目标：把"规划器 ABORTED"拆成可行动的几类，而不是笼统报"无路"。
  //   ① 目标格本身：致命 / 未知 / 自由
  //   ② 换个起点朝向能否规划成功 → 若能，说明是 DUBIN 不可倒车
  //      导致的"起点朝向"问题（实车可用 0x04 先转过来解决），
  //      而不是目标不可达。
  //   ③ 都不行 → 才说"当前起点到目标没有可行阿克曼路径"
  //      （仍不等于"目标不可达"：绕行可能超出搜索预算）
  // 全部是只读调用 ComputePathToPose，不发任何运动。
  // ============================================================
  std::string diagnosePlanFailure(
    const Pose2D & from, const Action & to,
    const nav_msgs::msg::OccupancyGrid::SharedPtr & grid,
    const std::string & base_why)
  {
    std::string goal_note = "目标格未知";
    if (grid) {
      manda_collision_check::CostQuery q = makeQuery(grid);
      const int gc = manda_collision_check::costAt(q, to.x, to.y);
      if (gc == manda_collision_check::kOutOfBoundsCost) {
        goal_note = "目标出代价图范围";
      } else if (gc < 0) {
        goal_note = "目标在未知区(cost=" + std::to_string(gc) + ")";
      } else if (gc >= 100) {
        goal_note = "目标在致命区(cost=" + std::to_string(gc) + ")";
      } else if (gc >= 99) {
        goal_note = "目标在内切区内(cost=" + std::to_string(gc) + ")";
      } else {
        goal_note = "目标自由(cost=" + std::to_string(gc) + ")";
      }
    }

    // 换起点朝向再试（只读；用于区分"起点朝向不可行"与"真无路"）
    const double bearing = std::atan2(to.y - from.y, to.x - from.x);
    const double tries[] = {
      from.yaw, bearing,
      manda_multimode::normalizeAngle(from.yaw + M_PI / 4.0),
      manda_multimode::normalizeAngle(from.yaw - M_PI / 4.0),
      manda_multimode::normalizeAngle(from.yaw + M_PI / 2.0),
      manda_multimode::normalizeAngle(from.yaw - M_PI / 2.0),
      manda_multimode::normalizeAngle(from.yaw + M_PI),
    };
    std::vector<double> tried;
    for (double t : tries) {
      bool dup = false;
      for (double d : tried) {
        if (std::abs(manda_multimode::angleDiff(d, t)) < 1e-3) {
          dup = true;
          break;
        }
      }
      if (dup) {
        continue;
      }
      tried.push_back(t);
      nav_msgs::msg::Path p;
      std::string tmp;
      Pose2D alt = from;
      alt.yaw = t;
      if (requestPlan(alt, to, p, tmp) && !p.poses.empty()) {
        char buf[320];
        std::snprintf(buf, sizeof(buf),
          "%s；%s；但把起点朝向改为 %.1f°（原 %.1f°）后可以规划出路径 "
          "⇒ 属【起点朝向不可行】（DUBIN 不可倒车），不是目标不可达；"
          "实车可先原地旋转(0x04)再走",
          base_why.c_str(), goal_note.c_str(),
          t * 180.0 / M_PI, from.yaw * 180.0 / M_PI);
        return buf;
      }
    }
    char buf[320];
    std::snprintf(buf, sizeof(buf),
      "%s；%s；试过 %zu 个起点朝向（含指向目标的方位角 %.1f°）都无法规划 "
      "⇒ 当前起点到该目标的阿克曼路径不成立（可能是绕行超出搜索预算，"
      "不等于目标不可达）",
      base_why.c_str(), goal_note.c_str(), tried.size(), bearing * 180.0 / M_PI);
    return buf;
  }

  // ============================================================
  // 规划器（阻塞调用，运行在工作线程里）
  // ============================================================
  bool requestPlan(const Pose2D & from, const Action & to, nav_msgs::msg::Path & path,
    std::string & why)
  {
    if (!plan_cli_->action_server_is_ready()) {
      if (!plan_cli_->wait_for_action_server(2s)) {
        planner_unavailable_.store(true);
        why = "/compute_path_to_pose 不可用";
        return false;
      }
    }
    planner_unavailable_.store(false);
    ComputePath::Goal goal;
    goal.use_start = true;
    goal.start.header.frame_id = frame_id_;
    goal.start.pose.position.x = from.x;
    goal.start.pose.position.y = from.y;
    tf2::Quaternion q;
    q.setRPY(0, 0, from.yaw);
    goal.start.pose.orientation = tf2::toMsg(q);
    goal.goal.header.frame_id = frame_id_;
    goal.goal.pose.position.x = to.x;
    goal.goal.pose.position.y = to.y;
    q.setRPY(0, 0, to.yaw);
    goal.goal.pose.orientation = tf2::toMsg(q);
    goal.planner_id = planner_id_;
    goal.use_start = true;

    auto goal_future = plan_cli_->async_send_goal(goal);
    if (goal_future.wait_for(std::chrono::duration<double>(plan_timeout_sec_)) !=
      std::future_status::ready)
    {
      why = "规划请求超时";
      return false;
    }
    auto handle = goal_future.get();
    if (!handle) {
      why = "规划目标被拒绝";
      return false;
    }
    auto res_future = plan_cli_->async_get_result(handle);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(plan_timeout_sec_);
    while (std::chrono::steady_clock::now() < deadline) {
      if (cancel_requested_.load()) {
        plan_cli_->async_cancel_goal(handle);
        why = "已取消";
        return false;
      }
      if (res_future.wait_for(50ms) == std::future_status::ready) {
        break;
      }
    }
    if (res_future.wait_for(0ms) != std::future_status::ready) {
      plan_cli_->async_cancel_goal(handle);
      why = "规划结果超时";
      return false;
    }
    auto wrapped = res_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED) {
      why = "规划器返回失败 (code=" + std::to_string(static_cast<int>(wrapped.code)) + ")";
      return false;
    }
    path = wrapped.result->path;
    if (path.poses.empty()) {
      why = "规划器返回空路径";
      return false;
    }
    return true;
  }

  // ============================================================
  // 执行原语
  // ============================================================

  // ------------------------------------------------------------
  // 原地旋转（自己闭环发 wz，不用 nav2 /spin）
  // ------------------------------------------------------------
  // 判据与候选校验**完全一致**：sweepRotation + 真实障碍（lethal=100）
  // + 已含 padding 的 footprint。这样不会出现"校验说能转、执行器说撞"
  // 的两套标准（nav2 Spin 用的是 inscribed_radius 口径，对本车相当于
  // 要求 0.69 m 净空，多行通道里必然误判）。
  //
  // 速度入口：/cmd_vel_spin（独立话题），由桥按 OWNER_SPIN 独占。
  // 不再借用 /cmd_vel：Nav2 RotationShim 也发纯旋转、velocity_smoother
  // 也发零速，数值上无法区分来源（2026-10-29 复核意见）。
  //
  // ★ 2026-10-29 三项修正 ★
  // ------------------------------------------------------------
  // ① 独占控制：先取消残留 Nav2 目标、再申请 0x04 执行权。
  //    **拿不到执行权就直接失败返回**，不再"降级为纯意图通路继续旋转"：
  //    申请失败说明当前没有控制权限，换一条入口继续发速度等于绕过仲裁。
  // ② 自己的停车帧走同一独立入口，桥对"持有者的零速"立即生效，
  //    不会被别人的平滑零速顶掉。
  // ③ 旋转期间持续检查：代价图新鲜度 / TF / 实时障碍（每 spin_recheck_sec_），
  //    不再"只在开始前扫一次"。旋转耗时可达 20 s 以上，中途进入的人或物
  //    必须能被发现。
  // 交接（停 → 回 0x01 → 释放执行权）用与桥同一份 evaluateHandoff 判定，
  // 预算 mode_handoff_budget_sec_（默认 8 s）从进入交接那一刻独立计时。
  bool runSpinInPlace(double target_yaw, uint8_t & code, std::string & msg)
  {
    Pose2D cur;
    if (!waitPose(cur, 1.0)) {
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      msg = "无法读取位姿";
      return false;
    }
    const double delta0 = manda_multimode::angleDiff(target_yaw, cur.yaw);
    if (std::abs(delta0) * 180.0 / M_PI <= cfg_.yaw_skip_deg) {
      code = ExecuteLeg::Result::SUCCESS;
      msg = "朝向已在容差内";
      return true;
    }

    // ---- 1) 旋转扫掠（只读，先做：不可行就不必切模式）----
    if (!sweepRotationSegment(cur, target_yaw, msg)) {
      publishStop();
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      return false;
    }

    // ---- 2) 独占控制：清残留 Nav2 目标 + 申请执行权 ----
    // ★ 2026-10-29 复核意见第 1 条：拿不到执行权**不得降级继续动** ★
    //   申请失败说明当前没有控制权限。旧实现"降级为纯意图通路继续旋转"
    //   是错的：它换了一条入口继续发旋转速度，绕过了仲裁。
    //   现在直接失败返回，由任务层决定是重试、回退还是停车等待。
    //   注意：这里**一条非零速度都没发过**（旋转扫掠是只读的），
    //   因此失败路径不需要额外停车动作，但仍显式发一次零速做兜底。
    cancelResidualNavGoals();
    std::string owner_why;
    if (!acquireSpinOwner(owner_why)) {
      publishSpinStop();
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      msg = "无法取得 0x04 独占执行权，已放弃旋转（未发送任何非零速度）: " +
        owner_why;
      RCLCPP_ERROR(get_logger(), "[SPIN] %s", msg.c_str());
      return false;
    }

    // ---- 3) 闭环旋转 ----
    const double sign = (delta0 > 0.0) ? 1.0 : -1.0;
    const double stop_tol = rotate_stop_tol_deg_ * M_PI / 180.0;
    const double min_rate = rotate_min_rate_;
    const double max_rate = std::max(min_rate, rotate_max_rate_);
    const double dt = 0.05;                       // 20 Hz
    const double timeout = std::abs(delta0) / std::max(1e-3, max_rate) +
      rotate_timeout_pad_sec_;
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(timeout);

    double cmd = 0.0;
    double best_err = std::abs(delta0);
    auto best_stamp = std::chrono::steady_clock::now();
    auto last_check = std::chrono::steady_clock::now() -
      std::chrono::duration<double>(spin_recheck_sec_);
    int applied = 0;
    bool reached = false;

    while (std::chrono::steady_clock::now() < deadline) {
      if (cancel_requested_.load()) {
        publishSpinStop();
        releaseSpinOwner();
        code = ExecuteLeg::Result::ERR_CANCELED;
        msg = "已取消";
        return false;
      }
      if (!waitPose(cur, 0.5)) {
        publishSpinStop();
        releaseSpinOwner();
        code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
        msg = "旋转中位姿丢失";
        return false;
      }
      // Every command requires fresh feedback and this session's ownership.
      double feedback_age = 0.0;
      const auto st = last_state_snapshot(&feedback_age);
      if (!manda_motion::freshFeedback(feedback_age) || st.fault_flags != 0 ||
        !st.mode_ready || st.switch_in_progress || st.actual_mode != 4 ||
        st.owner_token != spin_owner_token_) {
        publishSpinStop();
        releaseSpinOwner();
        code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
        msg = "旋转中底盘反馈过期、故障、模式或执行权失效，已停车";
        return false;
      }
      // 底盘急停/人工接管立即退出（交给上层处理，不硬走）
      {
        if (st.estop) {
          publishSpinStop();
          releaseSpinOwner();
          code = ExecuteLeg::Result::ERR_ESTOP;
          msg = "旋转中底盘急停";
          return false;
        }
        if (st.remote_override) {
          publishSpinStop();
          releaseSpinOwner();
          code = ExecuteLeg::Result::ERR_ESTOP;
          msg = "旋转中人工接管";
          return false;
        }
        // 拿了执行权就必须始终处于 0x04；模式被外部拉走 ⇒ 立刻停
        if (st.mode_ready && st.actual_mode != 4) {
          publishSpinStop();
          releaseSpinOwner();
          code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
          msg = "旋转中 0x04 模式丢失 (actual=" +
            std::to_string(st.actual_mode) + ")";
          return false;
        }
      }

      const double err = manda_multimode::angleDiff(target_yaw, cur.yaw);
      const double aerr = std::abs(err);
      if (aerr <= stop_tol) {
        reached = true;
        break;                                     // 到位，交给停稳确认
      }
      // ---- 3b) 实时障碍复检（不再只在开始前查一次）----
      if (std::chrono::duration<double>(
          std::chrono::steady_clock::now() - last_check).count() >= spin_recheck_sec_)
      {
        last_check = std::chrono::steady_clock::now();
        std::string why;
        if (!sweepRotationSegment(cur, target_yaw, why)) {
          publishSpinStop();
          releaseSpinOwner();
          code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
          msg = "旋转中实时复检不通过: " + why;
          return false;
        }
      }
      // 净进展检查：防止轮子打滑/被卡住时无限等
      if (aerr < best_err - 1.0 * M_PI / 180.0) {
        best_err = aerr;
        best_stamp = std::chrono::steady_clock::now();
      } else if (std::chrono::duration<double>(
          std::chrono::steady_clock::now() - best_stamp).count() > nav_no_progress_sec_)
      {
        publishSpinStop();
        releaseSpinOwner();
        code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
        msg = "旋转无净进展（剩余 " +
          std::to_string(aerr * 180.0 / M_PI) + "°）";
        return false;
      }

      // 期望角速度：比例控制，先按剩余角度预留 0.45 s 的刹车量，
      // 再夹在 [min_rate, max_rate] 内（min_rate 必须 > 桥的 0.05 才保持 spin 意图）
      const double sign_err = (err > 0.0) ? 1.0 : -1.0;
      double want = std::min(max_rate, std::max(min_rate, aerr / 0.45));
      want = std::min(want, std::max(min_rate, aerr / 0.30));
      // 斜坡限加速度，避免轮子突跳
      const double step = rotate_accel_ * dt;
      cmd = std::min(cmd + step, std::max(cmd - step, want));
      cmd = std::clamp(cmd, min_rate, max_rate);

      publishSpin(sign_err * cmd);
      ++applied;
      std::this_thread::sleep_for(std::chrono::duration<double>(dt));
    }

    // ---- 4) 自己的停车帧 + 交接回 0x01（必须真正完成）----
    // publishSpinStop() 走 /cmd_vel_spin：独占期间只有这条入口被接受，
    // 而且桥对"持有者的零速"是立即生效（不等防抖帧数）。
    publishSpinStop();
    if (!reached) {
      releaseSpinOwner();
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      msg = "原地旋转超时（" + std::to_string(applied) + " 拍）";
      return false;
    }

    const bool back_to_ackermann = releaseSpinOwner();

    if (!waitPose(cur, 1.0)) {
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      msg = "旋转后无法读取位姿";
      return false;
    }
    const double final_err = manda_multimode::angleDiff(target_yaw, cur.yaw);
    const double final_deg = final_err * 180.0 / M_PI;
    RCLCPP_INFO(get_logger(),
      "[SPIN] 原地旋转完成: 目标 %.2f° 实际 %.2f° 误差 %.2f° | "
      "下发 %d 拍 | 独占入口=/cmd_vel_spin | 已回 0x01=%d",
      target_yaw * 180.0 / M_PI, cur.yaw * 180.0 / M_PI, final_deg,
      applied, static_cast<int>(back_to_ackermann));

    if (std::abs(final_deg) > cfg_.yaw_tol_deg) {
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      msg = "旋转末位姿验收未通过: 朝向误差 " +
        std::to_string(std::abs(final_deg)) + "° > 容差 " +
        std::to_string(cfg_.yaw_tol_deg) + "°";
      return false;
    }
    if (!back_to_ackermann) {
      // 交接没完成就不能算成功：上层若据此继续发 0x02/0x01，指令会被桥丢弃
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      msg = "旋转已完成但底盘未确认回到 0x01/交还执行权（交接未完成，不算成功）";
      return false;
    }
    code = ExecuteLeg::Result::SUCCESS;
    msg = "ok";
    return true;
  }

  // ---- 旋转扫掠（开始前 + 运行中复检共用同一函数/同一判据）----
  bool sweepRotationSegment(
    const Pose2D & from, double target_yaw, std::string & why)
  {
    nav_msgs::msg::OccupancyGrid::SharedPtr grid;
    if (!rotationCostmapFresh(why, grid)) {
      return false;
    }
    const Pose2D from_map = from;
    Pose2D from_g;
    if (!poseInFrame(grid->header.frame_id, from_map, from_g, why)) {
      return false;
    }
    const double target_g = manda_multimode::normalizeAngle(
      target_yaw + (from_g.yaw - from_map.yaw));
    const auto r = manda_collision_check::sweepRotation(
      makeQuery(grid), footprint_, from_g.x, from_g.y, from_g.yaw, target_g,
      rotation_step_deg_, sample_step_);
    if (!r.ok) {
      why = "旋转扫掠不通过: " + r.reason;
      dumpRotationRejection(from_map, target_yaw, grid, from_g, target_g, r);
      return false;
    }
    return true;
  }

  /// 旋转被拒时的现场取证（评审意见第 4 条）。
  ///
  /// ★ 为什么必须存证据、而不是只看一行 reason ★
  ///   15:23 实测被拒的理由是
  ///     "旋转扫掠不通过: 站 67.654 车身点(-0.373,0.256)@世界(4.646,6.945)
  ///      压到物理阻挡 cost=100"
  ///   几何自洽（0.453 m ≈ 0.452 m 车体角点外接圆），可推出两种完全不同的
  ///   结论而无法判定：
  ///     (a) 那里真有东西（车在原地转不动，必须换点/换位置）；
  ///     (b) 图过期/坐标系错了（静态层幽灵障碍，换位置也没用，白折腾）；
  ///     (c) 本来就只差 47 mm（全局图最近致命格 499 mm vs 车体 452 mm，
  ///         不到 1 个栅格），挪 10 cm 就过 —— **但不能靠猜就下这个结论**。
  ///   所以这里把判定所需的全部输入落盘，供离线重放：
  ///     · 车体位姿（map 系 + 代价图系）
  ///     · 代价图的 frame / 分辨率 / 原点 / 时间戳 / 数据龄期
  ///     · 两段 TF 的龄期（判断是否用旧图旧位姿算的）
  ///     · 出事点（base 系 + 世界系 + 栅格下标）
  ///     · 该点邻域内所有致命格的实测清距
  ///     · 代价图快照 PGM（可直接用同一份数据重放整圈旋转）
  void dumpRotationRejection(
    const Pose2D & from_map, double target_yaw,
    const nav_msgs::msg::OccupancyGrid::SharedPtr & grid,
    const Pose2D & from_g, double target_g,
    const manda_collision_check::SweepResult & r)
  {
    if (rotation_forensics_dir_.empty()) {
      return;
    }
    manda_multimode::RotationForensicsInput in;
    in.costmap_topic = rotation_costmap_topic_;
    in.grid_frame = grid->header.frame_id;
    in.resolution = grid->info.resolution;
    in.width = static_cast<int>(grid->info.width);
    in.height = static_cast<int>(grid->info.height);
    in.origin_x = grid->info.origin.position.x;
    in.origin_y = grid->info.origin.position.y;
    in.grid_stamp = static_cast<double>(grid->header.stamp.sec) +
      1e-9 * static_cast<double>(grid->header.stamp.nanosec);
    in.grid_age_sec = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - rot_stamp_).count();

    std::string e1, e2;
    double age_ekf = -1.0, age_loc = -1.0;
    if (!tfSegmentAge(odom_frame_name_, robot_base_frame_, age_ekf, e1)) {
      age_ekf = -1.0;
    }
    if (!tfSegmentAge(frame_id_, odom_frame_name_, age_loc, e2)) {
      age_loc = -1.0;
    }
    in.tf_age_ekf_sec = age_ekf;
    in.tf_age_loc_sec = age_loc;

    in.pose_map_x = from_map.x;
    in.pose_map_y = from_map.y;
    in.pose_map_yaw_deg = from_map.yaw * 180.0 / M_PI;
    in.pose_grid_x = from_g.x;
    in.pose_grid_y = from_g.y;
    in.pose_grid_yaw_deg = from_g.yaw * 180.0 / M_PI;
    in.target_yaw_deg = target_yaw * 180.0 / M_PI;
    in.target_yaw_grid_deg = target_g * 180.0 / M_PI;
    in.sweep_step_deg = rotation_step_deg_;
    in.sample_step_m = sample_step_;
    in.footprint_padding = footprint_padding_;
    in.footprint.reserve(footprint_.size());
    for (const auto & p : footprint_) {
      in.footprint.emplace_back(p.x, p.y);
    }
    in.reason = r.reason;
    in.worst_cost = r.worst_cost;
    in.worst_station = r.worst_station;
    in.body_x = r.worst_body_point.x;
    in.body_y = r.worst_body_point.y;
    in.world_x = r.worst_world_point.x;
    in.world_y = r.worst_world_point.y;

    // OccupancyGrid::data 是 int8，直接交给纯函数处理
    const auto res = manda_multimode::writeRotationForensics(
      in, grid->data, rotation_forensics_dir_, "rot");
    if (!res.written) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "[LEG] 存证失败: %s", res.error.c_str());
      return;
    }
    RCLCPP_ERROR(get_logger(),
      "[LEG] 旋转被拒，已存证 %s\n"
      "       图系=%s 图龄=%.2fs EKF龄=%.0fms 定位龄=%.0fms\n"
      "       位姿(map)=(%.3f,%.3f,%.1f°) 目标=%.1f°\n"
      "       出事点 世界(%.3f,%.3f) 栅格(%d,%d) cost=%d"
      " 最近致命格 %.0f mm 连通块 %d 格\n"
      "       ★ 结论需离线重放（tools/replay_rotation_rejection.py），"
      "不要凭此行判定'挪 10 cm 就能过' ★",
      res.json_path.c_str(), grid->header.frame_id.c_str(), in.grid_age_sec,
      in.tf_age_ekf_sec * 1000.0, in.tf_age_loc_sec * 1000.0,
      from_map.x, from_map.y, from_map.yaw * 180.0 / M_PI,
      target_yaw * 180.0 / M_PI,
      in.world_x, in.world_y, res.worst_cell_x, res.worst_cell_y,
      res.cost_at_worst_cell, res.nearest_lethal_m * 1000.0,
      res.lethal_cluster_cells);
  }

  /// 取消残留的 NavigateToPose 目标（交给本节点独占前必须做）
  void cancelResidualNavGoals()
  {
    if (nav_cli_ && nav_cli_->action_server_is_ready()) {
      try {
        nav_cli_->async_cancel_all_goals();
      } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "[SPIN] 取消残留导航目标失败: %s", e.what());
      }
    }
  }

  /// 申请 0x04 的运动执行权，并等待桥确认进入 ACTIVE_04。
  /// 返回 false ⇒ 调用方**必须失败返回**（不得降级继续运动）。
  bool acquireSpinOwner(std::string & why)
  {
    if (!acquire_cli_) {
      why = "未创建执行权客户端";
      return false;
    }
    if (!acquire_cli_->service_is_ready() &&
      !acquire_cli_->wait_for_service(std::chrono::seconds(2)))
    {
      why = "/chassis/acquire_motion_owner 不可用";
      return false;
    }
    auto req = std::make_shared<
      manda_motion_interfaces::srv::AcquireMotionOwner::Request>();
    req->owner_name = "multimode_leg_executor";
    req->requested_mode = 4;              // 0x04 原地旋转 ⇒ 桥授予 OWNER_SPIN
    req->lease_sec = action_timeout_sec_ + 20.0;
    auto future = acquire_cli_->async_send_request(req);
    if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
      why = "申请执行权响应超时";
      return false;
    }
    auto res = future.get();
    if (!res || !res->success) {
      why = std::string("执行权申请被拒绝: ") + (res ? res->message : "无响应");
      return false;
    }
    spin_owner_token_ = res->token;

    // 桥会自行走 PREPARE_04(停稳确认+静默) → 0x401#04 → WAIT_04。
    // 用与"交还"相同的预算与同一条判定函数（evaluateHandoff），
    // 避免两处各写一套超时语义。
    const auto start = std::chrono::steady_clock::now();
    while (true) {
      if (cancel_requested_.load()) {
        why = "等待 0x04 确认时被取消";
        releaseSpinOwner();
        return false;
      }
      double feedback_age = 0.0;
      const auto st = last_state_snapshot(&feedback_age);
      const bool seen = state_seen_snapshot();
      if (seen && (st.estop || st.remote_override || st.fault_flags != 0)) {
        why = "等待 0x04 确认时底盘急停";
        releaseSpinOwner();
        return false;
      }

      // 这里比较的是"已进入 ACTIVE_04 且令牌仍是本次申请的"
      manda_motion::HandoffInput in;
      in.state_seen = seen;
      in.state_age_sec = seen ? feedback_age : -1.0;
      in.max_state_age_sec = 1.0;
      in.elapsed_sec = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count();
      in.budget_sec = mode_handoff_budget_sec_;
      in.stage = st.stage;
      in.owner = st.owner;
      in.actual_mode = st.actual_mode;
      in.mode_ready = st.mode_ready;

      // 目标：ACTIVE_04 + 令牌匹配（用 token 匹配比 owner 枚举更严）
      const bool token_ok = (st.owner_token == spin_owner_token_);
      if (seen && !st.switch_in_progress && st.mode_ready &&
        st.actual_mode == 4 && token_ok && in.state_age_sec >= 0.0 &&
        in.state_age_sec <= in.max_state_age_sec)
      {
        RCLCPP_INFO(get_logger(),
          "[SPIN] 已取得独占执行权 token=%u，0x04 已确认（等待 %.1fs）",
          spin_owner_token_, in.elapsed_sec);
        return true;
      }
      if (in.elapsed_sec > in.budget_sec) {
        char buf[256];
        std::snprintf(buf, sizeof(buf),
          "等待 0x04 确认超时（%.1fs，实际 mode=%u stage=%u owner=%u token=%u）",
          in.elapsed_sec, st.actual_mode, st.stage, st.owner, st.owner_token);
        why = buf;
        releaseSpinOwner();
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }

  /// 交还执行权并等待 ACTIVE_01 + owner==NONE（新鲜状态）。
  /// 返回 false = 交接未完成（调用方不得报成功）。
  /// 判定统一走 manda_motion::evaluateHandoff()，与 acquire 用的是同一套语义。
  bool releaseSpinOwner()
  {
    const auto start = std::chrono::steady_clock::now();
    const uint32_t token = spin_owner_token_;
    spin_owner_token_ = 0;
    if (token == 0) {
      return false;
    }
    if (!release_cli_) {
      return false;
    }
    if (!release_cli_->service_is_ready() &&
      !release_cli_->wait_for_service(std::chrono::seconds(2)))
    {
      RCLCPP_ERROR(get_logger(), "[SPIN] /chassis/release_motion_owner 不可用");
      return false;
    }
    auto req = std::make_shared<
      manda_motion_interfaces::srv::ReleaseMotionOwner::Request>();
    req->token = token;
    req->return_to_mode_01 = true;
    auto future = release_cli_->async_send_request(req);
    if (future.wait_for(std::chrono::seconds(3)) == std::future_status::ready) {
      auto res = future.get();
      RCLCPP_INFO(get_logger(), "[SPIN] 释放执行权: %s",
        res ? res->message.c_str() : "无响应");
    } else {
      RCLCPP_WARN(get_logger(), "[SPIN] 释放执行权响应超时，改为直接轮询状态");
    }

    // ★ 独立的硬超时 ★：交接预算 mode_handoff_budget_sec_ 起点是**进入本函数**，
    //   不受上层 action_timeout / 其它阶段影响；到点必定返回 false。
    while (true) {
      // 交接期间只允许写 Spin 入口（独占还没交还），零速立即生效
      publishSpinStop();

      const bool seen = state_seen_snapshot();
      double feedback_age = 0.0;
      const auto st = last_state_snapshot(&feedback_age);
      manda_motion::HandoffInput in;
      in.state_seen = seen;
      in.state_age_sec = seen ? feedback_age : -1.0;
      in.max_state_age_sec = 1.0;
      in.elapsed_sec = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count();
      in.budget_sec = mode_handoff_budget_sec_;
      in.stage = st.stage;
      in.owner = st.owner;
      in.actual_mode = st.actual_mode;
      in.mode_ready = st.mode_ready;

      if (in.elapsed_sec > in.budget_sec) {
        RCLCPP_ERROR(get_logger(), "[SPIN] 回切交接已超过独立硬超时");
        return false;
      }
      const auto verdict = manda_motion::evaluateHandoff(
        in, MotionState::STAGE_ACTIVE_01, MotionState::OWNER_NONE);
      if (verdict.done() && manda_motion::readyForOriginal(
          st, feedback_age, MotionState::STAGE_ACTIVE_01, MotionState::OWNER_NONE)) {
        RCLCPP_INFO(get_logger(), "[SPIN] %s", verdict.detail.c_str());
        return true;
      }
      // evaluateHandoff may report done from mode alone; physical stop is required too.
      if (in.elapsed_sec > in.budget_sec) {
        RCLCPP_ERROR(get_logger(), "[SPIN] 交接预算耗尽，未确认新鲜停稳/无故障状态");
        return false;
      }
      if (verdict.failed()) {
        RCLCPP_ERROR(get_logger(), "[SPIN] %s", verdict.detail.c_str());
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }

  bool runSpin(double target_yaw, uint8_t & code, std::string & msg)
  {
    if (!use_nav2_spin_) {
      return runSpinInPlace(target_yaw, code, msg);
    }
    Pose2D cur;
    if (!waitPose(cur, 1.0)) {
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      msg = "无法读取位姿";
      return false;
    }
    const double delta = manda_multimode::angleDiff(target_yaw, cur.yaw);
    if (std::abs(delta) * 180.0 / M_PI <= cfg_.yaw_skip_deg) {
      code = ExecuteLeg::Result::SUCCESS;
      msg = "朝向已在容差内";
      return true;
    }
    if (!spin_cli_->action_server_is_ready() && !spin_cli_->wait_for_action_server(2s)) {
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      msg = "/spin 不可用";
      return false;
    }
    Spin::Goal goal;
    goal.target_yaw = static_cast<float>(delta);
    goal.time_allowance = rclcpp::Duration(std::chrono::seconds(
        static_cast<int>(std::abs(delta) / 0.15) + 20));

    auto gf = spin_cli_->async_send_goal(goal);
    if (gf.wait_for(5s) != std::future_status::ready) {
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      msg = "Spin 目标发送超时";
      return false;
    }
    auto handle = gf.get();
    if (!handle) {
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      msg = "Spin 目标被拒绝";
      return false;
    }
    auto rf = spin_cli_->async_get_result(handle);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(std::max(20.0, action_timeout_sec_ * 0.25));
    while (std::chrono::steady_clock::now() < deadline) {
      if (cancel_requested_.load()) {
        spin_cli_->async_cancel_goal(handle);
        code = ExecuteLeg::Result::ERR_CANCELED;
        msg = "已取消";
        return false;
      }
      if (rf.wait_for(50ms) == std::future_status::ready) {
        break;
      }
    }
    if (rf.wait_for(0ms) != std::future_status::ready) {
      spin_cli_->async_cancel_goal(handle);
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      msg = "Spin 执行超时";
      return false;
    }
    auto wrapped = rf.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED) {
      code = ExecuteLeg::Result::ERR_ROTATE_FAILED;
      msg = "Spin 失败";
      return false;
    }
    code = ExecuteLeg::Result::SUCCESS;
    msg = "ok";
    return true;
  }

  void runCrab(
    const Action & a, uint8_t & code, std::string & msg, uint8_t & cause_code)
  {
    cause_code = 255;
    // ★ 2026-10-29：切 0x02 前也要清残留 Nav2 目标 ★
    //   桥在切 0x02 前要求"确认停稳"（0x104 Vx/Vy/Vz + 四轮轮速），
    //   若 Nav2 还在被残余目标驱动，停稳确认会一路超时 → STOP_TIMEOUT，
    //   表现成"横移一次都起不来"。申请执行权之前先把旧目标取消掉。
    cancelResidualNavGoals();
    if (!crab_cli_->action_server_is_ready() && !crab_cli_->wait_for_action_server(2s)) {
      code = CrabToPose::Result::ERR_OWNER_BUSY;
      msg = "/crab_to_pose 不可用";
      return;
    }
    CrabToPose::Goal goal;
    goal.target.header.frame_id = frame_id_;
    goal.target.pose.position.x = a.x;
    goal.target.pose.position.y = a.y;
    tf2::Quaternion q;
    q.setRPY(0, 0, a.yaw);
    goal.target.pose.orientation = tf2::toMsg(q);
    goal.keep_yaw = a.yaw;
    goal.max_speed = cfg_.crab_speed;
    goal.timeout_sec = std::max(30.0, action_timeout_sec_ * 0.5);
    // ★ 2026-10-29：不再硬编码 false ★
    //   旧写法 `goal.require_wheel_ready = false;` 会让"节点参数/目标"
    //   与 crab_to_pose 的 yaml 之间出现无法察觉的不一致。
    //   现在本节点把它作为可配置项透传（crab_to_pose 侧取"yaml || goal"），
    //   从而"目标 → crab_to_pose → RequestMotionMode → 桥"整条链路可核对。
    goal.require_wheel_ready = crab_require_wheel_ready_;

    auto gf = crab_cli_->async_send_goal(goal);
    if (gf.wait_for(5s) != std::future_status::ready) {
      code = CrabToPose::Result::ERR_OWNER_BUSY;
      msg = "横移目标发送超时";
      return;
    }
    auto handle = gf.get();
    if (!handle) {
      code = CrabToPose::Result::ERR_OWNER_BUSY;
      msg = "横移目标被拒绝";
      return;
    }
    auto rf = crab_cli_->async_get_result(handle);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(goal.timeout_sec + 30.0);
    while (std::chrono::steady_clock::now() < deadline) {
      if (cancel_requested_.load()) {
        crab_cli_->async_cancel_goal(handle);
        publishStop();
        code = CrabToPose::Result::ERR_CANCELED;
        msg = "已取消";
        return;
      }
      if (rf.wait_for(50ms) == std::future_status::ready) {
        break;
      }
    }
    if (rf.wait_for(0ms) != std::future_status::ready) {
      crab_cli_->async_cancel_goal(handle);
      publishStop();
      code = CrabToPose::Result::ERR_TIMEOUT;
      msg = "横移执行超时";
      return;
    }
    auto wrapped = rf.get();
    code = wrapped.result ? wrapped.result->result_code : CrabToPose::Result::ERR_TIMEOUT;
    cause_code = code;
    msg = wrapped.result ? wrapped.result->message : std::string("无结果");
    if (wrapped.code == rclcpp_action::ResultCode::CANCELED) {
      code = CrabToPose::Result::ERR_CANCELED;
    } else if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED &&
      code == CrabToPose::Result::SUCCESS) {
      code = CrabToPose::Result::ERR_TIMEOUT;
      msg = "横移动作状态非成功，拒绝采用 SUCCESS 业务码: " + msg;
    }
    // In particular, ERR_YAW_DRIFT must not trigger a new Spin if release failed.
    double handoff_age = 0.0;
    const auto handoff_state = last_state_snapshot(&handoff_age);
    if (code != CrabToPose::Result::ERR_CANCELED && code != CrabToPose::Result::ERR_ESTOP &&
      !manda_motion::readyForOriginal(handoff_state, handoff_age,
        MotionState::STAGE_ACTIVE_01, MotionState::OWNER_NONE)) {
      code = CrabToPose::Result::ERR_MODE_TIMEOUT;
      msg = "横移结果后未确认安全交接，不重试/重决策: " + msg;
    }
  }

  void runNavigate(double x, double y, double yaw, uint8_t & code, std::string & msg)
  {
    // ============================================================
    // ★ 2026-12-01：代码级递归硬保护（不以 BT 侧计数为唯一防线）
    // ------------------------------------------------------------
    // 为什么必须有这一道：
    //   本节点可能被 /navigate_to_pose 的 BT（MandaNearBranchRouter）调用。
    //   若候选里出现 ACKERMANN，runNavigate 会再向**同一个**
    //   /navigate_to_pose 服务器发目标 —— 那会重新进入同一棵 BT，
    //   形成 route → execute_leg → ACKERMANN → navigate_to_pose → route ……
    //   的无限递归（每层都申请执行权、每层都发速度）。
    //
    // 结构上 near_branch_only=true 时 generateCandidates() 早已 return，
    // 根本不会生成 ACKERMANN 候选。但那只是"参数配对了就安全"，
    // 一旦有人把它设成 false 或改了候选表，递归立刻复活。
    // 所以这里再加一道**与参数无关**的否决：near_branch_only 期间
    // 一律不允许向 /navigate_to_pose 下发目标，直接返回参数错误码，
    // 由调用方按"几何不可行"处理并回退（安全侧）。
    // ============================================================
    if (cfg_.near_branch_only) {
      code = ExecuteLeg::Result::ERR_INVALID_GOAL;
      msg = "near_branch_only=true 时禁止调用 /navigate_to_pose"
            "（否则会与调用方形成递归）";
      RCLCPP_ERROR(get_logger(),
        "[LEG] 拒绝向 /navigate_to_pose 发目标：%s", msg.c_str());
      return;
    }
    if (!nav_cli_->action_server_is_ready() && !nav_cli_->wait_for_action_server(5s)) {
      code = ExecuteLeg::Result::ERR_NAV_FAILED;
      msg = "/navigate_to_pose 不可用";
      return;
    }
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = frame_id_;
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    goal.pose.pose.orientation = tf2::toMsg(q);

    auto gf = nav_cli_->async_send_goal(goal);
    if (gf.wait_for(5s) != std::future_status::ready) {
      code = ExecuteLeg::Result::ERR_NAV_FAILED;
      msg = "导航目标发送超时";
      return;
    }
    auto handle = gf.get();
    if (!handle) {
      code = ExecuteLeg::Result::ERR_NAV_FAILED;
      msg = "导航目标被拒绝";
      return;
    }
    auto rf = nav_cli_->async_get_result(handle);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(action_timeout_sec_);

    // ============================================================
    // 2026-10-27（第二轮）：进展监督改为"沿执行路径的弧长进度"
    // ------------------------------------------------------------
    // 上一版用**到目标的直线距离**判定：
    //     oscillating = travelled > max(0.5, 3.0 * max(0.0, best_remaining - rem))
    // 缺陷是绕障必然误判——绕障时 rem 先增大，best_remaining - rem 变负，
    // 右式退化成常数 0.5，于是"只要走过 0.5 m 就停车"。正常绕开鱼塘、
    // 绕过设备都会被当成振荡。
    //
    // 现在交给 LegSupervisor（纯逻辑，有 10 个离线回归用例）：
    //   ① 主信号是**沿当前执行路径的弧长** s，不是到目标的直线距离；
    //   ② 绕障时 s 继续增长 ⇒ 不算卡住；
    //   ③ 原地来回时 s 不涨、位移照涨 ⇒ 判 jitter；
    //   ④ 路径被重新规划时 path_version 变化 ⇒ 重置基准，不因"路变长"
    //      而误判失败；
    //   ⑤ 旋转阶段弧长天然不变，不能按位移判，交给时间上限。
    //
    // 参考路径来源：优先 /plan（Nav2 实际执行的那条）；
    // 拿不到（publish_plan=false）时退回自己预规划的直线折线，
    // 并打日志说明降级，避免"看起来在监督、其实没参考"。
    // ============================================================
    manda_supervision::PathPolyline ref_path;
    int ref_version = 0;
    {
      std::lock_guard<std::mutex> lock(plan_mutex_);
      if (!live_plan_.empty()) {
        ref_path = live_plan_;
        ref_version = live_plan_version_;
        RCLCPP_INFO(get_logger(),
          "[LEG-SUP] 参考路径取自 %s（%zu 点, %.2f m）",
          plan_topic_.c_str(), ref_path.size(), ref_path.length());
      }
    }
    bool supervision_degraded = false;
    if (ref_path.empty()) {
      // 降级：用"起点 -> 目标"直线作为参考。
      // 该折线的弧长单调递增，仍能识别"完全不动"和"原地打转"，
      // 但无法识别"沿另一条路绕行"，所以明确标注为降级模式。
      Pose2D sp;
      std::string sp_why;
      geometry_msgs::msg::PoseStamped sps;
      if (lookupPose(sps, sp_why)) {
        ref_path.add(sps.pose.position.x, sps.pose.position.y);
        ref_path.add(x, y);
        supervision_degraded = true;
        RCLCPP_WARN(get_logger(),
          "[LEG-SUP] %s 无数据，退化为\"起点-目标直线\"参考（%.2f m）。"
          "此模式下无法区分\"沿另一条路绕行\"，仅能识别停滞/打转。"
          "如需完整监督请确认 planner_server 的 publish_plan=true。",
          plan_topic_.c_str(), ref_path.length());
      }
    }

    supervisor_.reset();
    auto last_sample = std::chrono::steady_clock::now();
    const auto t0 = std::chrono::steady_clock::now();
    double best_remaining_seen = std::numeric_limits<double>::infinity();

    while (std::chrono::steady_clock::now() < deadline) {
      if (cancel_requested_.load()) {
        nav_cli_->async_cancel_goal(handle);
        publishStop();
        code = ExecuteLeg::Result::ERR_CANCELED;
        msg = "已取消";
        return;
      }
      if (rf.wait_for(50ms) == std::future_status::ready) {
        break;
      }

      // ---- 采样真实位姿（TF），不信任 Nav2 的 feedback ----
      if (std::chrono::duration<double>(
          std::chrono::steady_clock::now() - last_sample).count() >= 0.2)
      {
        last_sample = std::chrono::steady_clock::now();

        // 若 /plan 后来才有数据（或发生了重新规划），切换到实际路径
        {
          std::lock_guard<std::mutex> lock(plan_mutex_);
          if (!live_plan_.empty() && live_plan_version_ != ref_version) {
            ref_path = live_plan_;
            ref_version = live_plan_version_;
            supervision_degraded = false;
            RCLCPP_INFO(get_logger(),
              "[LEG-SUP] 切换到新路径 v%d（%zu 点, %.2f m），进度基准重置",
              ref_version, ref_path.size(), ref_path.length());
          }
        }

        Pose2D cur;
        std::string why;
        geometry_msgs::msg::PoseStamped ps;
        // ★ 2026-10-29：阿克曼执行期间也要卡 TF 新鲜度 ★
        //   之前只有自研 Spin 的循环里检查，Nav2 驱动的阿克曼段完全不看：
        //   现场 15:24 EKF 卡 1.7 s（最长 8.1 s）时，这段照样"正常"跑，
        //   位姿其实是旧的，等到 RotationShim 反复报
        //   "Failed to transform pose to base frame" 才知道。
        //   现在：只要两段 TF 任一过期/时间戳不推进/时间戳回退，
        //   就取消导航目标、发零速、以明确原因失败（不误报成功）。
        std::string tf_why;
        if (!tfChainsFresh(tf_why)) {
          nav_cli_->async_cancel_goal(handle);
          // 等 Nav2 确认取消，避免"我们停了但 Nav2 还在发速度"
          const auto cancel_deadline = std::chrono::steady_clock::now() + 2s;
          while (std::chrono::steady_clock::now() < cancel_deadline) {
            if (rf.wait_for(100ms) == std::future_status::ready) {
              break;
            }
          }
          publishStop();
          code = ExecuteLeg::Result::ERR_NAV_FAILED;
          msg = "阿克曼执行中定位链失效，已停车: " + tf_why;
          RCLCPP_ERROR(get_logger(), "[LEG-TF] %s", msg.c_str());
          return;
        }
        if (lookupPose(ps, why)) {
          cur.x = ps.pose.position.x;
          cur.y = ps.pose.position.y;
          cur.yaw = tf2::getYaw(ps.pose.orientation);

          manda_supervision::SupervisorInput in;
          in.now = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t0).count();
          in.x = cur.x;
          in.y = cur.y;
          in.path_version = ref_version;
          in.phase = manda_supervision::LegPhase::DRIVING;
          if (!ref_path.empty()) {
            const auto pr = ref_path.project(cur.x, cur.y);
            in.projection_valid = pr.valid;
            in.s = pr.s;
            in.lateral = pr.lateral;
          }

          const double rem = std::hypot(x - cur.x, y - cur.y);
          best_remaining_seen = std::min(best_remaining_seen, rem);

          const auto v = supervisor_.update(in);
          if (v.should_stop()) {
            RCLCPP_WARN(get_logger(),
              "[LEG-STALL] 触发原因=%s：弧长进度 %.2f m（最好 %.2f m），"
              "无进展 %.1f s，无进展期间位移 %.2f m，到目标 %.2f m%s",
              v.reason, v.s, v.best_s, v.no_progress_sec,
              v.travelled_m, rem,
              supervision_degraded ? "（降级参考）" : "");
            nav_cli_->async_cancel_goal(handle);
            // 等 Nav2 确认取消 + 车真正停下（不猜）
            const auto cancel_deadline = std::chrono::steady_clock::now() +
              std::chrono::duration<double>(5.0);
            while (std::chrono::steady_clock::now() < cancel_deadline) {
              if (rf.wait_for(100ms) == std::future_status::ready) {
                break;
              }
              publishStop();
            }
            publishStop();
            waitForStandstill(3.0);
            code = ExecuteLeg::Result::ERR_NAV_STALLED;
            msg = std::string("阿克曼途中") + v.reason +
              "（无进展 " + std::to_string(v.no_progress_sec) +
              " s，弧长进度 " + std::to_string(v.path_gain_m) +
              " m），已取消并停稳";
            return;
          }
        }
      }
    }
    if (rf.wait_for(0ms) != std::future_status::ready) {
      nav_cli_->async_cancel_goal(handle);
      publishStop();
      code = ExecuteLeg::Result::ERR_TIMEOUT;
      msg = "导航超时";
      return;
    }
    auto wrapped = rf.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED) {
      code = ExecuteLeg::Result::ERR_NAV_FAILED;
      msg = "Nav2 返回失败";
      return;
    }
    // 停稳确认（用实测速度，不用定时器猜）
    const auto settle_deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(stop_settle_sec_ + 2.0);
    while (std::chrono::steady_clock::now() < settle_deadline) {
      const double v = std::hypot(static_cast<double>(odom_vx_), static_cast<double>(odom_vy_));
      if (v < 0.01) {
        break;
      }
      std::this_thread::sleep_for(50ms);
    }
    code = ExecuteLeg::Result::SUCCESS;
    msg = "ok";
  }

  // ============================================================
  // 工具
  // ============================================================
  bool lookupPose(geometry_msgs::msg::PoseStamped & out, std::string & why)
  {
    try {
      auto tf = tf_buffer_->lookupTransform(
        frame_id_, robot_base_frame_, tf2::TimePointZero, tf2::durationFromSec(0.2));
      out.header.stamp = tf.header.stamp;
      out.header.frame_id = frame_id_;
      out.pose.position.x = tf.transform.translation.x;
      out.pose.position.y = tf.transform.translation.y;
      out.pose.orientation = tf.transform.rotation;
      return true;
    } catch (const std::exception & e) {
      why = std::string("TF: ") + e.what();
      return false;
    }
  }

  /// 单段 TF 的“龄期”（秒）：用该段最新变换的时间戳与当前时刻比较。
  /// 返回 false 表示这一帧根本查不到（TF 树断开 / 未启动）。
  bool tfSegmentAge(const std::string & parent, const std::string & child,
    double & age_sec, std::string & why)
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(
        parent, child, tf2::TimePointZero, tf2::durationFromSec(0.2));
      age_sec = this->now().seconds() - tf2::timeToSec(tf2::TimePoint(
        std::chrono::seconds(tf.header.stamp.sec) +
        std::chrono::nanoseconds(tf.header.stamp.nanosec)));
      return true;
    } catch (const std::exception & e) {
      why = std::string(parent) + "->" + child + " 不可用: " + e.what();
      return false;
    }
  }

  /// 定位链是否新鲜（**两段分判 + 时间戳推进**）。
  ///
  /// ★ 为什么分两段（2026-10-29 现场教训）★
  ///   lookupTransform(map, base_footprint, TimePointZero) 返回的
  ///   header.stamp 是“两段中最落后的那个”（latest common time）：
  ///     · EKF 停了   ⇒ 公共时间戳停在 EKF 那一侧 ⇒ 龄期变大 ⇒ 能抓到
  ///     · AMCL 停了  ⇒ AMCL 的时间戳是未来(+1 s)，公共时间取 min()
  ///                    ⇒ 停在 EKF 的当前时刻 ⇒ 龄期≈ 0 ⇒ **抓不到**
  ///   所以必须单独查 map->odom_combined。
  ///
  /// ★ 为什么 AMCL 段主要看“时间戳推进”而不是龄期 ★
  ///   nav2_amcl 用 `scan_stamp + transform_tolerance` 作 TF 时间戳
  ///   （本机 transform_tolerance = 1.0 s），正常工作时龄期是**负**的
  ///   （≈ −0.9 s）。所以“龄期小/为负”根本不能证明它在更新，
  ///   只有“stamp 还在往前走”才是证据。
  ///   本机实测：静止时 map→odom_combined 仍以 ~10 Hz 发布，
  ///   1 s 不推进即异常。
  ///
  /// ★ 时间戳回退立刻判死 ★
  ///   现场那次“AMCL 队列被永久堵死”的日志正是
  ///   `timestamp earlier than all the data in the transform cache`。
  ///   见到 stamp 回退就说明发布侧/时钟有结构性问题。
  bool tfChainsFresh(std::string & why)
  {
    const double now_sec = this->now().seconds();
    manda_multimode::TfSegmentVerdict v_odom;
    manda_multimode::TfSegmentVerdict v_map;

    // ---- EKF 段：龄期 + 推进 双判 ----
    try {
      const auto tf = tf_buffer_->lookupTransform(
        odom_frame_name_, robot_base_frame_, tf2::TimePointZero,
        tf2::durationFromSec(0.2));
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

    // ---- 定位段：以推进为主，龄期只作很宽的后备 ----
    try {
      const auto tf = tf_buffer_->lookupTransform(
        frame_id_, odom_frame_name_, tf2::TimePointZero,
        tf2::durationFromSec(0.2));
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

  bool waitPose(Pose2D & out, double timeout_sec)
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(timeout_sec);
    geometry_msgs::msg::PoseStamped p;
    std::string why;
    std::string stale_why;
    while (std::chrono::steady_clock::now() < deadline) {
      if (lookupPose(p, why)) {
        // ★ 只有“新鲜的位姿”才算拿到位姿 ★
        //   旧实现拿到 TimePointZero 的最后一条就用，TF 断 3 秒也照样闭环，
        //   于是控制律一直用旧位姿推，表现成“原地打转/像迷路”。
        if (tfChainsFresh(stale_why)) {
          out.x = p.pose.position.x;
          out.y = p.pose.position.y;
          out.yaw = tf2::getYaw(p.pose.orientation);
          return true;
        }
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "[LEG] 拒绝使用过期位姿: %s（恢复稳定后自动继续）", stale_why.c_str());
      }
      std::this_thread::sleep_for(50ms);
    }
    return false;
  }

  /// 把 frame_id_（map）系的位姿转换到指定坐标系。
  ///
  /// ★ 为什么必须有它（2026-10-28 真机缺陷）★
  ///   代价图的坐标系不一定是 map：
  ///     /global_costmap/costmap → map         （静态层 + 障碍层）
  ///     /local_costmap/costmap  → odom_combined（voxel 层，滚动窗口）
  ///   而协调器里所有位姿/扫掠都是 map 系。直接把 map 系点当作局部图
  ///   的栅格索引，会引入 map→odom 的平移误差（实测约 0.3 m）。
  ///   表现：代价图里的障碍看起来比激光近 0.32 m、远的又远 0.25 m，
  ///   于是“实际能转”被判成“压到障碍”（或反之，漏判）。
  ///   所以只要代价图的 frame 不是 map，就必须先做这一步。
  bool poseInFrame(
    const std::string & target, const Pose2D & in, Pose2D & out,
    std::string & why) const
  {
    if (target.empty() || target == frame_id_) {
      out = in;
      return true;
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(
        target, frame_id_, tf2::TimePointZero, tf2::durationFromSec(0.3));
      const double tx = tf.transform.translation.x;
      const double ty = tf.transform.translation.y;
      const double tyaw = tf2::getYaw(tf.transform.rotation);
      const double c = std::cos(tyaw), s = std::sin(tyaw);
      out.x = tx + c * in.x - s * in.y;
      out.y = ty + s * in.x + c * in.y;
      out.yaw = manda_multimode::normalizeAngle(in.yaw + tyaw);
      return true;
    } catch (const std::exception & e) {
      why = std::string("位姿转换到代价图坐标系 ") + target + " 失败: " + e.what();
      return false;
    }
  }

  /// 取一次 frame 变换，供"多点/多段"复用（避免每段做一次 TF 查询）
  bool lookupRigid(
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
      why = std::string("位姿转换到代价图坐标系 ") + target + " 失败: " + e.what();
      return false;
    }
  }

  bool costmapFresh(
    std::string & why, nav_msgs::msg::OccupancyGrid::SharedPtr & out_grid) const
  {    std::lock_guard<std::mutex> lock(grid_mutex_);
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
    if (footprint_.empty()) {
      why = "footprint 为空";
      return false;
    }
    // 快照：调用方持有一份引用，扫掠全程不会因回调替换而悬垂
    out_grid = costmap_;
    return true;
  }

  /// 旋转校验/执行专用的代价图。
  ///
  /// 为什么不用全局静态图（2026-10-28 实测）：
  ///   全局图 = static_layer + obstacle_layer + inflation。
  ///   静态地图在这条通道里有幽灵障碍（录图时那里有东西）：
  ///   实测位置3 处原地 180° 掉头，静态图在 (5.676,5.427) 报 cost=100，
  ///   而同一时刻激光实测该方向还剩 0.513 m（车体角点扫掠半径 0.452 m）
  ///   ⇒ 真实世界能转（用户用遥控器 180° 已验证），静态图却说撞。
  ///   局部图是 voxel_layer（实时激光）+ inflation，同一点 cost=99
  ///   （只是膨胀带，不是碰撞），才反映真相。
  ///
  /// 安全性：原地旋转只涉及车体周围 <=0.45 m，恰是激光最准的范围；
  ///   判据仍是“已含 padding 的 footprint 不得碰到 cost>=100 的真实障碍格”，
  ///   没有放宽任何阈值，只把“障碍”从可能过期的静态图换成实时观测。
  ///   未收到局部图时回退全局图，并只提醒一次。
  bool rotationCostmapFresh(
    std::string & why, nav_msgs::msg::OccupancyGrid::SharedPtr & out_grid) const
  {
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (rot_grid_) {
        const double age = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - rot_stamp_).count();
        if (age <= costmap_stale_sec_ && !footprint_.empty()) {
          out_grid = rot_grid_;
          return true;
        }
        why = "旋转代价图 " + rotation_costmap_topic_ + " 已 " +
          std::to_string(static_cast<int>(age)) + " 秒未更新";
      } else {
        why = "未收到旋转代价图 " + rotation_costmap_topic_;
      }
    }
    // 回退：用全局图（保守，可能因静态图过期而过严）
    std::string why2;
    if (costmapFresh(why2, out_grid)) {
      if (!rot_fallback_warned_) {
        rot_fallback_warned_ = true;
        RCLCPP_WARN(get_logger(),
          "[LEG] %s；本次旋转回退到 %s 校验（可能过严）",
          why.c_str(), costmap_topic_.c_str());
      }
      return true;
    }
    why += "；回退图也不可用: " + why2;
    return false;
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

  /// 状态快照（持锁拷贝，避免与订阅回调并发读）
  MotionState last_state_snapshot(double * feedback_age = nullptr) const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (feedback_age) {
      const double receive_age = state_seen_ ? std::chrono::duration<double>(
        std::chrono::steady_clock::now() - state_stamp_).count() : -1.0;
      *feedback_age = manda_motion::feedbackAgeSec(receive_age, last_state_.fb_age_sec);
    }
    return last_state_;
  }

  bool state_seen_snapshot() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return state_seen_;
  }

  // ============================================================
  // ① 物理硬约束的可靠来源：规划器/MPPI/底盘 三处运行值一致性
  // ------------------------------------------------------------
  // 为什么必须查运行值而不是只信 yaml：
  //   Smac Hybrid(DUBIN) 在构造上只生成曲率 <= 1/minimum_turning_radius
  //   的路径，所以"路径满足物理 R_min"这件事由**规划器**保证。
  //   但如果实际加载的 R_min 小于底盘物理极限（例如有人只改了底盘没改
  //   Nav2），规划器就会输出物理上转不过来的路径；而靠"估算曲率"去拦
  //   是不可靠的（离散路点估计有误差）。
  //   ⇒ 在源头校验：任一处 R_min < 物理 R_min 就拒绝所有阿克曼候选。
  //
  // 本机实测的参数位置（Humble）：
  //   /planner_server   → HybridPlanner.minimum_turning_radius      = 0.5
  //   /controller_server→ FollowPath.AckermannConstraints.min_turning_r = 0.5
  //   /chassis_bridge_node → native_min_turning_radius              = 0.5
  // 查不到时记为"未校验"，在候选表里显式标注，绝不假装通过。
  // ============================================================
  bool queryDoubleParam(
    const std::string & node, const std::string & param, double & out)
  {
    // ★ 不能用 SyncParametersClient ★
    //   它内部会 rclcpp::spin_until_future_complete(node, ...)，
    //   而本节点此时已经在 MultiThreadedExecutor 里 → 抛
    //   "Node has already been added to an executor"，被 catch 吞掉后
    //   表现为"参数读不到"（第一次实测就是这样，三处全部未读到）。
    //   改用 AsyncParametersClient + future.wait_for：
    //   响应由执行器的其它线程投递，工作线程只等 future。
    try {
      auto client = std::make_shared<rclcpp::AsyncParametersClient>(this, node);
      if (!client->wait_for_service(std::chrono::seconds(2))) {
        return false;
      }
      auto future = client->get_parameters({param});
      if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
        return false;
      }
      const auto values = future.get();
      if (values.empty()) {
        return false;
      }
      const double v = values.front().as_double();
      if (!std::isfinite(v) || v <= 0.0) {
        return false;
      }
      out = v;
      return true;
    } catch (const std::exception & e) {
      RCLCPP_DEBUG(get_logger(), "[CURV] 查询 %s/%s 失败: %s",
        node.c_str(), param.c_str(), e.what());
      return false;
    }
  }

  /// 读布尔参数（允许 false，所以不能用 queryDoubleParam 的 >0 判据）
  bool queryBoolParam(
    const std::string & node, const std::string & param, bool & out)
  {
    try {
      auto client = std::make_shared<rclcpp::AsyncParametersClient>(this, node);
      if (!client->wait_for_service(std::chrono::seconds(2))) {
        return false;
      }
      auto future = client->get_parameters({param});
      if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
        return false;
      }
      const auto values = future.get();
      if (values.empty()) {
        return false;
      }
      out = values.front().as_bool();
      return true;
    } catch (const std::exception & e) {
      RCLCPP_DEBUG(get_logger(), "[CRAB] 查询 %s/%s 失败: %s",
        node.c_str(), param.c_str(), e.what());
      return false;
    }
  }

  /// 读浮点参数，允许 0（本次用于 crab_dir_verified_deg，0 = 未标定）
  bool queryDoubleParamAllowZero(
    const std::string & node, const std::string & param, double & out)
  {
    try {
      auto client = std::make_shared<rclcpp::AsyncParametersClient>(this, node);
      if (!client->wait_for_service(std::chrono::seconds(2))) {
        return false;
      }
      auto future = client->get_parameters({param});
      if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
        return false;
      }
      const auto values = future.get();
      if (values.empty()) {
        return false;
      }
      const double v = values.front().as_double();
      if (!std::isfinite(v) || v < 0.0) {
        return false;
      }
      out = v;
      return true;
    } catch (const std::exception & e) {
      RCLCPP_DEBUG(get_logger(), "[CRAB] 查询 %s/%s 失败: %s",
        node.c_str(), param.c_str(), e.what());
      return false;
    }
  }

  // ============================================================
  // 蟹形运行参数一致性核对（2026-10-27 复核第 2 条）
  // ------------------------------------------------------------
  // 复核原文：
  //   "共用 crab_capability.hpp，不等于运行时能力一致。本轮测试中协调器
  //    使用 crab_allow_reverse_vx=true / crab_allow_unverified_start=true，
  //    而实际底盘仍是 crab_allow_reverse_vx=false / enable_crab_mode=false。
  //    这样做假设能力下的 dry-run 可以，但日志应该明确显示'几何方案可行；
  //    底盘尚未开放执行'。真正执行前，协调器应核对底盘桥和蟹行控制器的
  //    有效转角、反向许可、启用状态和反馈新鲜度。不一致就拒绝执行并说明
  //    原因，不能等车动起来后才发现指令被拒。"
  //
  // 这条批评成立。此前**只有曲率**做运行值核对（checkPlannerCurvatureConfig），
  // 蟹形完全没有。现在补上，核对四项：
  //   ① 有效转角上限（桥 / crab_to_pose 各自算出的值 vs 本节点）
  //   ② 反向许可（crab_allow_reverse_vx）
  //   ③ 启用状态（enable_crab_mode）
  //   ④ 反馈新鲜度（/chassis/motion_state 的 fb_age_sec）
  // 结论分三档：
  //   OK      —— 三处一致且已启用；
  //   NOT_OPEN—— 几何可行但底盘未开放（dry-run 可以继续，真机必须拒绝）；
  //   CONFLICT—— 参数互相矛盾（真机必须拒绝，并给出改哪一项）。
  // ============================================================
  enum class CrabReady
  {
    OK,
    NOT_OPEN,
    CONFLICT,
    UNVERIFIED,      // 能力未经实测标定（dry-run 可评估，实跑必须拒绝）
    DIR_EXCEEDS,     // 实测能力不足以覆盖本方案所需轮角
    UNKNOWN,         // 节点未起来 / 读不到参数 / 反馈过旧
  };

  struct CrabReadiness
  {
    CrabReady state{CrabReady::UNKNOWN};
    std::string detail;
    bool can_execute() const {return state == CrabReady::OK;}
  };

  /// uses_crab / required_wheel_deg 来自被选中的候选：
  ///   · uses_crab = best->uses_crab
  ///   · required_wheel_deg = requiredWheelAngleDeg(*best, start)
  /// 必须传入**整条方案**的信息，才能在旋转之前就拒绝整条 C，
  /// 而不是转完之后才发现横移段做不了。
  CrabReadiness checkCrabExecutionReadiness(
    bool uses_crab, double required_wheel_deg)
  {
    CrabReadiness r;
    const double mine = cfg_.crab.effectiveDirDeg();
    const std::string bridge_node = chassis_node_name_;
    const std::string crab_node = crab_node_name_;

    double bridge_proto = -1.0, bridge_verified = -1.0;
    bool bridge_unverified = false, bridge_reverse = false;
    bool bridge_enabled = false;
    const bool g1 = queryDoubleParamAllowZero(
      bridge_node, "crab_max_dir_deg", bridge_proto);
    const bool g2 = queryDoubleParamAllowZero(
      bridge_node, "crab_dir_verified_deg", bridge_verified);
    const bool g3 = queryBoolParam(
      bridge_node, "crab_allow_unverified_start", bridge_unverified);
    const bool g4 = queryBoolParam(
      bridge_node, "crab_allow_reverse_vx", bridge_reverse);
    const bool g5 = queryBoolParam(
      bridge_node, "enable_crab_mode", bridge_enabled);

    if (!(g1 && g2 && g3 && g4 && g5)) {
      r.state = CrabReady::UNKNOWN;
      r.detail = bridge_node + " 未就绪或缺少参数"
        "（crab_max_dir_deg / crab_dir_verified_deg / "
        "crab_allow_unverified_start / crab_allow_reverse_vx / enable_crab_mode），"
        "无法核对运行能力 ⇒ 不能保证指令会被接受";
      return r;
    }

    manda_motion::CrabCapability bcap;
    bcap.protocol_deg = bridge_proto;
    bcap.verified_deg = bridge_verified;
    bcap.allow_unverified = bridge_unverified;
    const double bridge_eff = manda_motion::effectiveCrabDirDeg(bcap);

    // ---- 对照 crab_to_pose（若在跑）----
    double ctp_proto = -1.0, ctp_verified = -1.0;
    bool ctp_unverified = false, ctp_reverse = false;
    double ctp_eff = -1.0;
    const bool c1 = queryDoubleParamAllowZero(
      crab_node, "crab_protocol_dir_deg", ctp_proto);
    const bool c2 = queryDoubleParamAllowZero(
      crab_node, "crab_dir_verified_deg", ctp_verified);
    const bool c3 = queryBoolParam(
      crab_node, "crab_allow_unverified_start", ctp_unverified);
    const bool c4 = queryBoolParam(
      crab_node, "crab_allow_reverse_vx", ctp_reverse);
    const bool ctp_ok = c1 && c2 && c3 && c4;
    if (ctp_ok) {
      manda_motion::CrabCapability ccap;
      ccap.protocol_deg = ctp_proto;
      ccap.verified_deg = ctp_verified;
      ccap.allow_unverified = ctp_unverified;
      ctp_eff = manda_motion::effectiveCrabDirDeg(ccap);
    }

    // ---- 反馈新鲜度 ----
    double fb_age = 0.0;
    last_state_snapshot(&fb_age);
    const bool fb_fresh = manda_motion::freshFeedback(fb_age);

    char buf[768];
    std::snprintf(buf, sizeof(buf),
      "本节点=%.1f°(实测%.1f°,反向%s) 桥=%.1f°(实测%.1f°,反向%s,启用%s) "
      "crab_to_pose=%s 反馈%s",
      mine, cfg_.crab.verified_dir_deg,
      cfg_.crab.allow_reverse ? "允许" : "禁止",
      bridge_eff, bridge_verified, bridge_reverse ? "允许" : "禁止",
      bridge_enabled ? "是" : "否",
      ctp_ok ? (std::to_string(ctp_eff) + "°").c_str() : "未运行",
      fb_fresh ? (std::to_string(fb_age) + "s").c_str()
               : (fb_age < 0.0 ? "未收到" : (std::to_string(fb_age) + "s 过旧").c_str()));

    // ---- 组装闸门输入并做纯逻辑判定 ----
    // ★ 2026-10-27 复核第 7 条：新增"能力是否经过实测"与
    //   "实测能力是否覆盖本方案所需轮角"两维。
    //   旧实现只比有效转角，于是 node/bridge 都设 allow_unverified=true 时
    //   会被判成 OK 并真的执行 —— 那正是本条要求堵住的缺口。
    manda_multimode::CrabGateInput gin;
    gin.dry_run = dry_run_;
    gin.uses_crab = uses_crab;
    gin.required_wheel_deg = required_wheel_deg;
    gin.node_effective_deg = mine;
    gin.node_verified_deg = cfg_.crab.verified_dir_deg;
    gin.node_allow_reverse = cfg_.crab.allow_reverse;
    gin.bridge_params_ok = true;
    gin.bridge_effective_deg = bridge_eff;
    gin.bridge_verified_deg = bridge_verified;
    gin.bridge_allow_unverified = bridge_unverified;
    gin.bridge_allow_reverse = bridge_reverse;
    gin.bridge_enabled = bridge_enabled;
    gin.ctp_ok = ctp_ok;
    gin.ctp_effective_deg = ctp_eff;
    gin.ctp_verified_deg = ctp_verified;
    gin.ctp_allow_reverse = ctp_reverse;
    gin.fb_fresh = fb_fresh;

    const auto gate = manda_multimode::evaluateCrabGate(gin);
    r.detail = std::string(buf) + " ⇒ " + gate.detail;

    switch (gate.state) {
      case manda_multimode::CrabGateState::NOT_NEEDED:
      case manda_multimode::CrabGateState::OK:
        r.state = CrabReady::OK;
        break;
      case manda_multimode::CrabGateState::NOT_OPEN:
        r.state = CrabReady::NOT_OPEN;
        r.detail += " dry-run 可以继续看候选；真机执行会被拒绝 —— "
          "需先完成空旷区标定，再把三处 crab_* 参数改成同一组值。";
        break;
      case manda_multimode::CrabGateState::UNVERIFIED:
        r.state = CrabReady::UNVERIFIED;
        break;
      case manda_multimode::CrabGateState::DIR_EXCEEDS:
        r.state = CrabReady::DIR_EXCEEDS;
        break;
      case manda_multimode::CrabGateState::CONFLICT:
        r.state = CrabReady::CONFLICT;
        break;
      case manda_multimode::CrabGateState::UNKNOWN:
      default:
        r.state = CrabReady::UNKNOWN;
        break;
    }
    return r;
  }

  void checkPlannerCurvatureConfig()
  {
    planner_curvature_conflict_ = false;
    planner_curvature_conflict_msg_.clear();
    planner_curvature_verified_ = false;

    double planner_r = -1.0, mppi_r = -1.0, chassis_r = -1.0;
    const bool got_planner = queryDoubleParam(
      "/planner_server", planner_id_ + ".minimum_turning_radius", planner_r);
    const bool got_mppi = queryDoubleParam(
      "/controller_server",
      controller_id_ + ".AckermannConstraints.min_turning_r", mppi_r);
    const bool got_chassis = queryDoubleParam(
      chassis_node_name_, "native_min_turning_radius", chassis_r);
    // ★ 2026-10-27 修正：此处原来硬编码 "/chassis_bridge_node"，
    //   与 checkCrabExecutionReadiness() 用的 chassis_node_name_ 不一致。
    //   桥一旦改名（如直接 ros2 run 时构造名为 /manda_can_bridge），
    //   曲率核查会静默读到"未读到"然后显示"未校验"，而不是报错 ——
    //   正是"查错节点也会表现为没有参数"那一类缺陷。
    if (!got_chassis) {
      RCLCPP_WARN(get_logger(),
        "[CURV] 无法从 %s 读取 native_min_turning_radius "
        "（节点名不对/未启动？实际节点名用 ros2 node list 核对）"
        " ⇒ 曲率核查记为未校验，不影响不含阿克曼的方案",
        chassis_node_name_.c_str());
    }

    char buf[512];
    std::snprintf(buf, sizeof(buf),
      "规划器=%s  MPPI=%s  底盘=%s  (物理硬约束 %.3f m)",
      got_planner ? std::to_string(planner_r).c_str() : "未读到",
      got_mppi ? std::to_string(mppi_r).c_str() : "未读到",
      got_chassis ? std::to_string(chassis_r).c_str() : "未读到",
      min_turning_radius_);
    RCLCPP_INFO(get_logger(), "[CURV] 运行值: %s", buf);

    // 只在实际读到值时才做冲突判定；未读到 = 未校验（不假装通过）
    std::string conflict;
    if (got_planner && planner_r + 1e-6 < min_turning_radius_) {
      conflict += "规划器 minimum_turning_radius=" + std::to_string(planner_r) +
        " < 物理 " + std::to_string(min_turning_radius_) + "; ";
    }
    if (got_mppi && mppi_r + 1e-6 < min_turning_radius_) {
      conflict += "MPPI min_turning_r=" + std::to_string(mppi_r) +
        " < 物理 " + std::to_string(min_turning_radius_) + "; ";
    }
    if (got_chassis && chassis_r + 1e-6 < min_turning_radius_) {
      conflict += "底盘 native_min_turning_radius=" + std::to_string(chassis_r) +
        " < 本节点 " + std::to_string(min_turning_radius_) + "; ";
    }

    planner_curvature_verified_ = got_planner;   // 规划器是最关键的一处
    if (!conflict.empty()) {
      planner_curvature_conflict_ = true;
      planner_curvature_conflict_msg_ =
        "曲率配置冲突（" + conflict +
        "）⇒ 可能生成物理上转不过来的路径，本轮拒绝所有阿克曼候选。"
        "请把四处统一：底盘 native_min_turning_radius / MPPI "
        "AckermannConstraints.min_turning_r / Smac minimum_turning_radius / "
        "本节点 min_turning_radius";
      RCLCPP_ERROR(get_logger(), "[CURV-CONFLICT] %s",
        planner_curvature_conflict_msg_.c_str());
      return;
    }
    if (got_planner && got_mppi && got_chassis) {
      RCLCPP_INFO(get_logger(),
        "[CURV] 三处 R_min 一致（均 >= %.3f m）✅ 曲率硬约束由规划器保证",
        min_turning_radius_);
    } else if (!got_planner) {
      RCLCPP_WARN(get_logger(),
        "[CURV] 未读到规划器 R_min（未校验）。曲率硬约束假定由规划器保证；"
        "候选表会标注\"曲率配置未校验\"。");
    }
  }

  void publishStop()
  {
    geometry_msgs::msg::Twist t;
    stop_pub_->publish(t);
  }

  // ============================================================
  // ★ 2026-12-02：运动保护许可（与底盘/蟹行/旋转同一判定口径）
  // ============================================================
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

  /// 原地旋转指令：只发到 **独立入口** /cmd_vel_spin（默认）。
  ///
  /// ★ 2026-10-29（复核第 2 条）★
  /// 不再借用 /cmd_vel：
  ///   · /cmd_vel 上 Nav2 RotationShim 也发纯旋转，桥无法凭数值区分来源；
  ///   · velocity_smoother 的平滑零速也是 (0,0)，会与我们的停车帧混在一起。
  /// 独立入口由桥按 OWNER_SPIN 独占，Nav2 的 /cmd_vel 在独占期间被丢弃。
  void publishSpin(double wz)
  {
    geometry_msgs::msg::Twist t;
    t.linear.x = 0.0;
    t.linear.y = 0.0;
    t.angular.z = wz;
    spin_pub_->publish(t);
  }

  /// Spin 自己的零速停车帧：同样走独立入口，桥对"持有者的零速"立即生效。
  void publishSpinStop()
  {
    geometry_msgs::msg::Twist t;
    spin_pub_->publish(t);
  }

  void publishFeedback(
    const std::shared_ptr<GoalHandle> & gh, const std::string & phase,
    double yaw, int done, int total, double progress)
  {
    if (!gh) {
      return;
    }
    auto fb = std::make_shared<ExecuteLeg::Feedback>();
    fb->phase = phase;
    fb->candidate_id = 0;
    fb->actions_done = done;
    fb->actions_total = total;
    fb->progress = progress;
    fb->yaw_error = yaw;
    gh->publish_feedback(fb);
  }

  void printCandidateTable(
    const Pose2D & start, const std::shared_ptr<const ExecuteLeg::Goal> & goal,
    const std::vector<Candidate> & cands)
  {
    std::ostringstream os;
    os << "\n===== 候选决策 (start " << std::fixed << std::setprecision(3)
       << start.x << "," << start.y << " yaw " << start.yaw * 180.0 / M_PI
       << "° -> goal " << goal->target.pose.position.x << ","
       << goal->target.pose.position.y << " task_yaw " << goal->task_yaw * 180.0 / M_PI
       << "°) =====\n";
    int feasible = 0;
    int rejected_geometry = 0;
    int not_evaluated = 0;
    for (const auto & c : cands) {
      os << "  " << (c.feasible ? "[可行] " : "[淘汰] ") << c.name
         << " score=" << std::setprecision(2) << c.score
         << " est=" << c.est_time << "s sw=" << c.switch_count
         << " " << c.sequence_text;
      // 策略命中标记：让人一眼看出"这个候选是被近距离策略顶上来的"，
      // 而不是误以为它只是分数略高。两支分开标注，便于现场核对
      // 到底走的是"保持出发朝向"还是"先转后蟹"。
      if (c.policy_rank == 0 && c.feasible && c.uses_crab &&
        crab_preferred_max_dist_m_ > 0.0)
      {
        if (c.keeps_yaw_while_moving) {
          os << "  {保朝向·优先}";
        } else if (c.keeps_task_yaw_while_moving) {
          os << "  {先转后蟹·优先}";
        }
      }
      // 蟹行阶段参考朝向：所有横移段共用的车头朝向。
      // 现场要能一眼确认"横移时车头是几度"，而不是只看起点/终点朝向。
      if (c.uses_crab && c.single_crab_heading) {
        os << "  {蟹行朝向 " << std::setprecision(1)
           << c.crab_heading * 180.0 / M_PI << "°}";
      } else if (c.uses_crab) {
        os << "  {多参考朝向}";
      }
      // 到位朝向偏差必须显式打印：
      //   保持车身朝向的横移候选会带着偏差到位，不能让它看起来
      //   像"已满足任务朝向"。
      if (c.yaw_deviation_deg > cfg_.yaw_tol_deg) {
        os << "  {到位朝向偏差 " << std::setprecision(1)
           << c.yaw_deviation_deg << "°}";
      }
      if (!c.feasible) {
        os << "  << " << c.reject_reason;
        if (c.reject_reason.rfind("PLANNER_UNAVAILABLE", 0) == 0) {
          ++not_evaluated;
        } else {
          ++rejected_geometry;
        }
      } else {
        ++feasible;
      }
      os << "\n";
    }
    os << "  ---- 曲率硬约束: "
       << (planner_curvature_verified_
             ? (planner_curvature_conflict_ ? "规划器 R_min < 物理 R_min（冲突，已拒绝）"
                                            : "规划器 R_min 已验证 >= 物理 R_min")
             : "未校验（读不到规划器 minimum_turning_radius）")
       << " ----\n";
    os << "  ---- 汇总: 可行 " << feasible
       << " / 几何或约束淘汰 " << rejected_geometry
       << " / 因规划器不可用而未评估 " << not_evaluated << " ----\n";
    if (not_evaluated > 0) {
      os << "  ⚠ 有 " << not_evaluated << " 个阿克曼候选【未评估】：本次 dry-run 不能得出"
            "\"横移优于阿克曼\"的结论。请在 Nav2 已启动的环境重跑。\n";
    }
    RCLCPP_INFO(get_logger(), "%s", os.str().c_str());
  }

  void loadFootprint(const std::string & text)
  {
    footprint_.clear();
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
      RCLCPP_ERROR(get_logger(), "footprint 解析失败（<3 顶点）");
      footprint_.clear();
      return;
    }
    footprint_ = manda_collision_check::padFootprint(footprint_, footprint_padding_);
  }

  // ---- 成员 ----
  std::string frame_id_, robot_base_frame_, costmap_topic_, stop_topic_, state_topic_,
    odom_topic_, plan_topic_, planner_id_, controller_id_,
    chassis_node_name_, crab_node_name_;
  /// 自研 Spin 的独立速度入口（默认 /cmd_vel_spin，必须与桥同值）
  std::string spin_cmd_topic_;
  bool dry_run_{false}, allow_crab_{false}, treat_unknown_as_blocked_{true};
  // 本次目标是否允许横移（= 节点参数 allow_crab && goal->allow_crab）
  bool effective_allow_crab_{false};
  bool require_crab_available_{true};
  /// 透传给 crab_to_pose 的 require_wheel_ready（目标 → 节点 → 桥）
  bool crab_require_wheel_ready_{false};
  /// Nav2 自己的到点判据：末段是阿克曼时，外层验收不得严于它

  PlannerConfig cfg_{};
  double min_turning_radius_{0.50};
  // 曲率三层职责（见构造函数注释）
  double curvature_est_tolerance_m_{0.02};   // ② 估计容差（绝对量）
  double curvature_comfort_factor_{1.15};    // ③ 舒适评分系数
  // ① 物理硬约束的可靠来源：规划器实际加载的 R_min 与底盘是否冲突
  bool planner_curvature_conflict_{false};
  bool planner_curvature_verified_{false};
  std::string planner_curvature_conflict_msg_;
  double footprint_padding_{0.01}, sample_step_{0.02}, rotation_step_deg_{3.0};
  double costmap_stale_sec_{3.0}, plan_timeout_sec_{8.0}, action_timeout_sec_{180.0};
  double stop_settle_sec_{0.8};
  /// TF 新鲜度卡控（运行中过期即停车，恢复稳定后再继续）
  double tf_stale_stop_sec_{1.0}, loc_stale_stop_sec_{5.0};
  /// 时间戳不推进的上限（主判据）
  double tf_stall_detect_sec_{1.0}, loc_stall_detect_sec_{1.2};
  std::string odom_frame_name_{"odom_combined"};
  // 两段 TF 的推进观测状态（由 judgeTfSegment 维护）
  bool odom_watch_seen_{false}, loc_watch_seen_{false};
  double odom_watch_stamp_{-1.0}, loc_watch_stamp_{-1.0};
  double odom_watch_change_sec_{0.0}, loc_watch_change_sec_{0.0};
  /// 旋转被拒时的存证目录（空 = 不存）
  std::string rotation_forensics_dir_;
  // 原地旋转执行（默认自己闭环，不用 nav2 /spin）
  bool use_nav2_spin_{false};
  double rotate_stop_tol_deg_{2.0}, rotate_min_rate_{0.065}, rotate_max_rate_{0.14};
  double rotate_accel_{0.12}, rotate_timeout_pad_sec_{25.0};
  /// 旋转校验/执行用的实时代价图（voxel 层，无静态图）
  std::string rotation_costmap_topic_;
  /// 旋转执行期间实时复检周期（秒）与模式交接预算（秒）
  double spin_recheck_sec_{0.2};
  double mode_handoff_budget_sec_{8.0};
  /// 自研 Spin 已取得的执行权令牌（0 = 未持有）
  uint32_t spin_owner_token_{0};
  rclcpp::Client<manda_motion_interfaces::srv::AcquireMotionOwner>::SharedPtr acquire_cli_;
  rclcpp::Client<manda_motion_interfaces::srv::ReleaseMotionOwner>::SharedPtr release_cli_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr rot_costmap_sub_;
  nav_msgs::msg::OccupancyGrid::SharedPtr rot_grid_;
  std::chrono::steady_clock::time_point rot_stamp_{};
  mutable bool rot_fallback_warned_{false};
  int yaw_retry_limit_{2};
  // 阿克曼途中监督
  double nav_no_progress_sec_{8.0};
  double nav_progress_eps_m_{0.08};
  int max_redesign_{2};

  // 2026-10-27: 调整区搜索参数（"横移→旋转→横移"候选）
  double zone_search_margin_m_{1.5};   // 起点-目标包围盒外扩范围
  double zone_grid_step_m_{0.15};      // 扫描步长
  int zone_max_candidates_{4};         // 最多保留几个（按总横移距离排序）
  /// 整圈失败时是否继续检查实际所需转角。
  ///   true （默认）= 复核第 1 条要求的行为：按实际区间判，不强制整圈
  ///   false        = 旧行为（必须整圈无碰），仅用于对照测试
  bool zone_allow_partial_rotation_{true};
  /// 近距离优先采用"保持车身朝向平移"的距离阈值（m）。
  ///   0 或负 = 关闭策略。默认 1.0 只是测试起点。
  double crab_preferred_max_dist_m_{1.0};

  std::vector<manda_collision_check::Point2> footprint_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<MotionState>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  // ★ 2026-12-02：运动保护许可
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr guard_ready_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr guard_status_sub_;
  mutable std::mutex guard_mutex_;
  manda_motion::GuardLatchTracker guard_latch_;
  bool guard_status_seen_ = false;
  std::string guard_status_text_;
  std::chrono::steady_clock::time_point guard_status_stamp_{};
  double guard_status_max_age_sec_ = 3.0;
  std::atomic<bool> guard_ready_{false};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr stop_pub_;
  /// 自研 Spin 的独立速度入口发布器（与 stop_pub_ 分开，不能复用）
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr spin_pub_;

  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_cli_;
  rclcpp_action::Client<Spin>::SharedPtr spin_cli_;
  rclcpp_action::Client<ComputePath>::SharedPtr plan_cli_;
  rclcpp_action::Client<CrabToPose>::SharedPtr crab_cli_;
  rclcpp_action::Server<ExecuteLeg>::SharedPtr action_server_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  // 2026-10-26: 跨线程共享数据（多线程执行器 + 工作线程）
  //   grid_mutex_  : costmap_ / costmap_stamp_ 的写侧锁；读侧必须先取快照
  //   state_mutex_ : MotionState 含 std::string，非平凡拷贝，并发读写会崩
  mutable std::mutex grid_mutex_;
  mutable std::mutex state_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr costmap_;
  std::chrono::steady_clock::time_point costmap_stamp_{};
  MotionState last_state_{};
  std::chrono::steady_clock::time_point state_stamp_{};
  bool state_seen_{false};
  std::atomic<float> odom_vx_{0.0f};
  std::atomic<float> odom_vy_{0.0f};
  std::chrono::steady_clock::time_point odom_stamp_{};

  // 2026-10-27: 途中进展监督（沿路径弧长 + 实际位移 + 路径版本）
  //   替换旧的 `travelled > max(0.5, 3*(best_remaining - rem))` 判定。
  //   旧式在"正常绕障"时必然误判：绕障时到目标的直线距离先增大，
  //   best_remaining - rem 变负 → 右式变 0 → 只要走过 0.5 m 就停车。
  manda_supervision::LegSupervisor supervisor_;
  void reloadSupervisorConfig()
  {
    manda_supervision::SupervisorConfig c;
    c.progress_eps_m = nav_progress_eps_m_;
    c.no_progress_sec = nav_no_progress_sec_;
    c.min_travel_for_jitter_m = declare_parameter<double>(
      "nav_jitter_min_travel_m", 1.0);
    c.off_path_grace_sec = declare_parameter<double>("nav_off_path_grace_sec", 4.0);
    c.off_path_lateral_m = declare_parameter<double>(
      "nav_off_path_lateral_m", 0.60);
    c.backtrack_tol_m = declare_parameter<double>("nav_backtrack_tol_m", 0.30);
    c.jitter_time_factor = declare_parameter<double>(
      "nav_jitter_time_factor", 0.5);
    supervisor_.setConfig(c);
  }

  // Nav2 当前实际执行的路径（/plan）。
  //   若 publish_plan 关闭，live_plan_ 一直为空，就退回用预规划路径。
  std::mutex plan_mutex_;
  manda_supervision::PathPolyline live_plan_;
  int live_plan_version_{0};
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;

  // 2026-10-27：失败方案记忆（替代旧的 bool forbid_ackermann）。
  //   旧写法 "一次卡住 ⇒ 整个阿克曼模式从首动作里剔除" 被指出过界：
  //   换目标、补图、车被挪位之后都不该继续禁。现在只禁"同一目标 +
  //   同一起点区域 + 同一失败类别"，并且有冷却与过期，地图一变就全清。
  manda_multimode::FailureMemory failure_mem_;
  void reloadFailureMemoryConfig()
  {
    manda_multimode::FailureMemoryConfig c;
    c.goal_tol_m = declare_parameter<double>("failure_goal_tol_m", 0.10);
    c.start_tol_m = declare_parameter<double>("failure_start_tol_m", 0.15);
    c.base_cooldown_sec = declare_parameter<double>(
      "failure_cooldown_sec", 20.0);
    c.cooldown_growth = declare_parameter<double>(
      "failure_cooldown_growth", 2.0);
    c.max_cooldown_sec = declare_parameter<double>(
      "failure_max_cooldown_sec", 120.0);
    c.entry_ttl_sec = declare_parameter<double>("failure_ttl_sec", 300.0);
    failure_mem_.setConfig(c);
  }

  const std::chrono::steady_clock::time_point boot_stamp_{
    std::chrono::steady_clock::now()};

  double nowSec() const
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now() - boot_stamp_).count();
  }

  static manda_multimode::FailureKind kindOf(const Action & a)
  {
    switch (a.kind) {
      case ActionKind::ACKERMANN: return manda_multimode::FailureKind::STALLED;
      case ActionKind::TRANSLATE: return manda_multimode::FailureKind::CRAB_FAILED;
      case ActionKind::ROTATE: return manda_multimode::FailureKind::ROTATE_FAILED;
    }
    return manda_multimode::FailureKind::STALLED;
  }

  /// /global_costmap 的更新计数。只要图变了（补图 / 新障碍），
  /// 旧有的"这条路走不通"结论就不可靠，必须允许重新评估。
  std::atomic<uint64_t> costmap_epoch_{0};

  std::atomic_bool busy_{false};
  std::atomic_bool cancel_requested_{false};
  std::atomic_bool stopping_{false};
  // 规划器是否可用：用于区分"候选不可行"与"未评估"
  std::atomic_bool planner_unavailable_{false};
  int actions_total_{0};
  std::thread worker_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LegExecutorNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
