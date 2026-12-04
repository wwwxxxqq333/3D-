// ============================================================
// json_nav_action_publisher.cpp — JSON 航点导航器
//
// 读取 JSON 航点文件，逐个通过 Nav2 的 NavigateToPose 动作导航到点，
// 并用 TF 校验实际到点精度（距离 + 朝向角误差），可选到点精修。
//
// 用法：
//   ros2 run waypoint_action_publisher json_waypoint_navigator \
//     --ros-args -p waypoints_file:=/abs/path/current_position.json
//
// JSON 支持两种格式（二选一）：
//   1) {"waypoints": [{"name":"a", "x":1.0, "y":2.0, "yaw":0.0,
//                      "wait_time":3.0, "enable_refine":true,
//                      "rotate_in_place":false, "approach_yaw":0.0}, ...]}
//   2) {"position":  [{"x":1.0, "y":2.0, "z":0.0, "yaw":0.0, ...}, ...]}
//      （position 也可以是单个对象，兼容旧格式）
//
// 窄通道掉头航点设置 rotate_in_place=true 和 approach_yaw：
// 先以 approach_yaw 到达目标位置，再原地旋转到 yaw。
//
// ============================================================
// 2026-10-23 离站对齐改造
// ------------------------------------------------------------
// 三个角度的语义（互不替代）：
//   approach_yaw   : 进入该航点时采用的朝向（怎么开进来）
//   yaw            : 完成该航点任务要求的最终朝向（任务本身要求）
//   departure_yaw  : 完成任务后、前往下一航点前的出发朝向（怎么开出去）
//
// 为什么必须有 departure_yaw 这一层：
//   旧逻辑里车停稳后的朝向恒等于 yaw。想改"离开时的朝向"只能改 yaw，
//   但 yaw 往往是任务本身要求的作业朝向，不能随便动。
//
// 两种获取离站朝向的方式：
//   1) 人工指定：JSON 里写 "departure_yaw": <弧度>  （可选覆盖）
//   2) 自动评估（默认）：对一组候选朝向逐个用 ComputePathToPose 试算
//      （use_start=true，只改规划请求里的起点朝向，不动实车），
//      同时检查「完整旋转扫掠空间」+「转过去后的路径初始曲率」，
//      取路径最短者。换航点顺序后无需重新填写角度。
//
// 旋转执行链路：
//   2026-10-23 前 rotateToYaw() 直接向 /cmd_vel 发角速度，只有角度和
//   位置漂移检查，**没有任何碰撞检查**（旋转扫掠会撞墙也照转）。
//   现改为调用 Nav2 的 Spin 动作：
//     · Spin 内部逐拍用 footprintCostAtPose 做 simulate_ahead_time 的
//       向前预测碰撞，碰撞即 stopRobot() 并返回 FAILED；
//     · 旋转完成由 behavior_server 依据 TF 实际转角判定；
//     · 保留本地的位置漂移检查与最终朝向复核。
//   额外再补一层【整段转角前置扫掠预检】（rotationSweepSafe()），
//   因为 Spin 自带的只是有限时间的预测，覆盖不到整段 107°。
// ============================================================

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <map>
// 2026-10-26: 任务层多模式协调器（0x01/0x02/0x04 组合）
//   默认【不启用】：multimode_enable=false 时本节点行为与改造前完全一致。
#include "manda_motion_interfaces/action/execute_leg.hpp"
// 2026-10-28: 近距离分支入口判定（纯函数，可单测）
//   距离与朝向差都用实时值现算，不写死航点对、不写死 180°。
#include "waypoint_action_publisher/near_branch.hpp"
// ★ 2026-12-02: 末端“位置阶段 / 朝向阶段”纯逻辑（可单元测试）
//   最终验收统一为 XY≤3cm、|yaw|≤3°；取消/故障不得切换运动模式。
#include "waypoint_action_publisher/terminal_precision.hpp"
// ★ 2026-12-03: 末端蟹行失败归类 / 临时 TF 断流重试（纯逻辑，可单测）
//   现场 13:53：EKF 停发 TF 1.012 s ⇒ 蟹行停车，残差仅 0.016 m（已达标）。
#include "waypoint_action_publisher/terminal_retry.hpp"
// ★ 2026-12-02: 启动门 / 发送前复核的纯逻辑（可单元测试，见 test_startup_gate）
#include "waypoint_action_publisher/startup_gate.hpp"
#include "waypoint_action_publisher/near_result_safety.hpp"
// ★ 2026-02-02: 末端位置微调用“安全蟹行”接口（执行权/模式切换由它自己的闭环完成）
#include "manda_motion_interfaces/action/crab_to_pose.hpp"
// ★ 2026-12-02：运动保护许可的唯一判定口径（与底盘/蟹行/旋转同一份）
#include "manda_motion_interfaces/motion_permission.hpp"
#include "manda_motion_interfaces/msg/motion_state.hpp"
#include "manda_motion_interfaces/runtime_safety.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

#include <nlohmann/json.hpp>

// 2026-10-26: 车体扫掠检查统一到 manda_collision_check
// ------------------------------------------------------------
// 修掉两个真 BUG：
//   ① 旧 rotationSweepSafe 读的是 /global_costmap/costmap（已翻译的 0~100），
//      却用 253 判定 —— `cost >= 253` 恒为 false，预检从未生效；
//   ② 旧实现只查 footprint 的 4 个顶点/四条边，车体内部压障碍检不出来。
// 新库同时处理：边 + 内部采样、origin 旋转、未知/越界策略、平移/旋转扫掠。
#include "manda_collision_check/sweep_check.hpp"

#include <atomic>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <future>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

// 默认 waypoints_file 指向包源码目录下的 waypoints/current_position.json
// （由 CMakeLists 注入 WP_DEFAULT_WAYPOINTS_DIR，可在构建时覆盖）。
// 实际使用建议用参数指向你自己的航点文件。

// ★ 2026-12-01：事件驱动等待原语（在 wait_set 上阻塞，收到消息立即返回）
#include "rclcpp/wait_for_message.hpp"

#include "tf2/utils.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using json = nlohmann::json;
using namespace std::chrono_literals;
// 末端两阶段纯逻辑的枚举/结构在本文件中直接使用（其余 waypoint_nav 类型
// 仍保持显式限定，便于区分任务层与工具函数）。
using namespace waypoint_nav;  // NOLINT(build/namespaces)

// ★ 2026-12-03：terminal_retry.hpp 为了不依赖生成头，重复声明了 CrabToPose
//   的几个结果码。这里做编译期核对 —— action 定义一改就立刻报错。
static_assert(waypoint_nav::kCrabSuccess == 0,
  "CrabToPose.Result.SUCCESS 不是 0，请同步 terminal_retry.hpp");
static_assert(waypoint_nav::kCrabErrNoTf == 2,
  "CrabToPose.Result.ERR_NO_TF 不是 2，请同步 terminal_retry.hpp");
static_assert(waypoint_nav::kCrabErrCollision == 4,
  "CrabToPose.Result.ERR_COLLISION 不是 4，请同步 terminal_retry.hpp");
static_assert(waypoint_nav::kCrabErrNoProgress == 11,
  "CrabToPose.Result.ERR_NO_PROGRESS 不是 11，请同步 terminal_retry.hpp");
static_assert(waypoint_nav::kCrabErrCanceled == 13,
  "CrabToPose.Result.ERR_CANCELED 不是 13，请同步 terminal_retry.hpp");
static_assert(waypoint_nav::kCrabErrEstop == 14,
  "CrabToPose.Result.ERR_ESTOP 不是 14，请同步 terminal_retry.hpp");
static_assert(waypoint_nav::kCrabErrMotionLatched == 15,
  "CrabToPose.Result.ERR_MOTION_LATCHED 不是 15，请同步 terminal_retry.hpp");

class JsonWaypointNavigator : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using Spin = nav2_msgs::action::Spin;
  using GoalHandleSpin = rclcpp_action::ClientGoalHandle<Spin>;
  using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
  using GoalHandlePlan = rclcpp_action::ClientGoalHandle<ComputePathToPose>;
  using ExecuteLeg = manda_motion_interfaces::action::ExecuteLeg;
  using GoalHandleLeg = rclcpp_action::ClientGoalHandle<ExecuteLeg>;
  using CrabToPose = manda_motion_interfaces::action::CrabToPose;
  using GoalHandleCrab = rclcpp_action::ClientGoalHandle<CrabToPose>;

  // ============================================================
  // 数据类型（定义在类开头，供所有成员函数的签名使用）
  // ------------------------------------------------------------
  // 之前它们定义在私有区靠后的位置，只要成员函数的**参数类型**用到
  // 就会编译失败 —— 参数类型不处于 complete-class context。
  // ============================================================

  // 2026-10-26: 窄门定义。x/y = 门中心（建议填【激光实测】的通道中心），
  // yaw = 通行方向（门法向），0 表示沿 map +x 方向穿过。
  struct Gate
  {
    std::string name;
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
  };

  struct Waypoint
  {
    std::string name;
    geometry_msgs::msg::PoseStamped pose;
    double wait_time = 3.0;
    bool enable_refine = false;   // 该点是否允许到点精修
    bool rotate_in_place = false;
    double approach_yaw = 0.0;
    // 2026-10-23: 离站朝向（可选人工覆盖）。
    //   缺省时由 evaluateDepartureHeading() 自动评估；
    //   绝对不能默认为 0，否则会被误解为"离站朝 +x"。
    bool has_departure_yaw = false;
    double departure_yaw = 0.0;
  };

  explicit JsonWaypointNavigator(const std::string & node_name = "json_waypoint_navigator")
  : Node(node_name)
  {
    // ---- 航点文件与坐标系 ----
    waypoints_file_ = this->declare_parameter<std::string>("waypoints_file", "");
    if (waypoints_file_.empty()) {
      waypoints_file_ = defaultWaypointsFile();
    }

    frame_id_ = this->declare_parameter<std::string>("frame_id", "map");

    // 注意：本工程基座坐标系是 base_footprint（URDF / AMCL / Nav2 全部使用），
    // 不是 base_link。若更换机器人请用参数覆盖。
    robot_base_frame_ = this->declare_parameter<std::string>("robot_base_frame", "base_footprint");

    // ---- 流程控制 ----
    wait_between_points_ = this->declare_parameter<bool>("wait_between_points", true);

    // ---- 定位就绪门控 ----
    // pose_memory 的 /pose_memory/ready 只是状态信号，不会拦截 Nav2 目标。
    // 因此任务入口必须自己等待该信号，并且在每个航点出发前再次确认实时有效，
    // 避免在 AMCL 尚未恢复初始位姿或定位已过期时发送 NavigateToPose。
    wait_for_pose_memory_ = this->declare_parameter<bool>("wait_for_pose_memory", true);
    pose_memory_ready_topic_ = this->declare_parameter<std::string>(
      "pose_memory_ready_topic", "/pose_memory/ready");
    pose_memory_ready_timeout_sec_ = this->declare_parameter<double>(
      "pose_memory_ready_timeout_sec", 90.0);
    pose_memory_ready_stale_sec_ = this->declare_parameter<double>(
      "pose_memory_ready_stale_sec", 3.0);
    require_motion_guard_ready_ = this->declare_parameter<bool>(
      "require_motion_guard_ready", true);
    motion_guard_ready_topic_ = this->declare_parameter<std::string>(
      "motion_guard_ready_topic", "/motion_guard/ready");
    motion_guard_ready_timeout_sec_ = this->declare_parameter<double>(
      "motion_guard_ready_timeout_sec", 90.0);
    motion_guard_ready_stale_sec_ = this->declare_parameter<double>(
      "motion_guard_ready_stale_sec", 3.0);
    // ★ 2026-12-01：motion_guard 的失败原因（/motion_guard/status，String）。
    //   用途：等待 /motion_guard/ready 期间把真实原因打出来，并对
    //   "底盘 CAN 断流"这类短时间不可能自愈的硬故障提前失败，
    //   避免白等 motion_guard_ready_timeout_sec_（默认 90 s）后
    //   给出一句"请确认 enable_motion_guard=true"的误导提示。
    motion_guard_status_topic_ = this->declare_parameter<std::string>(
      "motion_guard_status_topic", "/motion_guard/status");
    // ★ 2026-12-01：默认 0 = 一旦 motion_guard 报告硬故障（底盘 CAN/轮速断流）
    //   就**立即**失败。这类故障不可能靠等待自愈，等 15 s 或 90 s 纯属空耗。
    //   需要"给一点恢复时间"时把它调大即可，无需改代码。
    motion_guard_hard_fault_abort_sec_ = this->declare_parameter<double>(
      "motion_guard_hard_fault_abort_sec", 0.0);

    // ---- 到点判定阈值 ----
    // ★ 2026-12-02：最终验收统一为 XY≤3cm、|yaw|≤3° ★
    // ------------------------------------------------------------
    // 本轮策略（与任务书一致）：
    //   · 阿克曼只负责把 XY 收敛到 ≤3cm，到达后立即停车；
    //   · 最终朝向由已有安全原地旋转模块完成，不允许阿克曼绕行修正；
    //   · 旋转后重新核验 XY+yaw，必要时仅做有限次安全蟹行微调；
    //   · 旧的 5cm/10cm/0.60rad 不得再作为最终验收。
    //
    // 仍兼容 launch 显式传参，但**只允许收紧、不允许放宽**：
    // 传 0.10/0.60 时会在启动日志里告警并钳制到 3cm/3°。
    // 这样现场误用旧参数不会悄悄削弱最终判断。
    position_tolerance_m_ = this->declare_parameter<double>(
      "position_tolerance_m", waypoint_nav::kTerminalXyToleranceM);
    yaw_tolerance_rad_ = this->declare_parameter<double>(
      "yaw_tolerance_rad", waypoint_nav::kTerminalYawToleranceRad);
    if (position_tolerance_m_ > waypoint_nav::kTerminalXyToleranceM) {
      RCLCPP_WARN(get_logger(),
        "position_tolerance_m=%.3f 宽于最终验收 3cm ⇒ 已钳制为 %.3f m",
        position_tolerance_m_, waypoint_nav::kTerminalXyToleranceM);
      position_tolerance_m_ = waypoint_nav::kTerminalXyToleranceM;
    }
    if (position_tolerance_m_ <= 0.0) {
      RCLCPP_WARN(get_logger(),
        "position_tolerance_m=%.3f <= 0 ⇒ 使用最终验收 3cm", position_tolerance_m_);
      position_tolerance_m_ = waypoint_nav::kTerminalXyToleranceM;
    }
    if (yaw_tolerance_rad_ > waypoint_nav::kTerminalYawToleranceRad) {
      RCLCPP_WARN(get_logger(),
        "yaw_tolerance_rad=%.4f (%.1f°) 宽于最终验收 3° ⇒ 已钳制为 %.5f rad",
        yaw_tolerance_rad_, yaw_tolerance_rad_ * 180.0 / M_PI,
        waypoint_nav::kTerminalYawToleranceRad);
      yaw_tolerance_rad_ = waypoint_nav::kTerminalYawToleranceRad;
    }
    if (yaw_tolerance_rad_ <= 0.0) {
      RCLCPP_WARN(get_logger(),
        "yaw_tolerance_rad=%.4f <= 0 ⇒ 使用最终验收 3°", yaw_tolerance_rad_);
      yaw_tolerance_rad_ = waypoint_nav::kTerminalYawToleranceRad;
    }

    // ---- 到点精修 ----
    // ★ 2026-12-03：这些参数**不再触发任何 NavigateToPose 重发**。
    //   旧的“位置精修”分支已删除（见 navigateToPose 内的删除说明）：
    //   剩余几厘米时 DUBIN(R_min=0.5) 必然规划失败，恢复动作会把车开走。
    //   参数保留只为兼容既有 launch/yaml，读取后仅用于日志与“提醒”。
    enable_pose_refine_ = this->declare_parameter<bool>("enable_pose_refine", true);
    refine_max_attempts_ = this->declare_parameter<int>("refine_max_attempts", 2);
    refine_timeout_sec_ = this->declare_parameter<int>("refine_timeout_sec", 30);
    refine_settle_time_sec_ = this->declare_parameter<double>("refine_settle_time_sec", 0.5);
    // 只用于日志：说明“为什么这个尺度不能再用阿克曼规划”。
    // 与 MPPI/Smac 的实际参数无关（规划器自己的 min_turning_radius 才是生效值）。
    min_turning_radius_hint_ = this->declare_parameter<double>(
      "terminal_ackermann_min_turn_radius", 0.50);

    // ---- 窄通道分段旋转 ----
    rotate_topic_ = this->declare_parameter<std::string>("rotate_topic", "/cmd_vel");
    // 2026-10-19: 0.08 -> 0.12 rad/s。
    //   原因: 大角度掉头(如 90~100°)在 0.08 rad/s 下需要 20~22 秒,
    //   而旋转期间只有开环控制, AMCL 位置估计漂移很容易超过
    //   max_spin_position_drift_m -> 判失败。0.12 rad/s 可把时间压到 13~15 秒,
    //   同时 0.12 < 底盘 max_spin_angular_vel(0.20), 不会超出桥的限幅。
    //   50ms 循环下每帧 0.006 rad(0.34°), 远小于 spin_yaw_tolerance(0.035 rad)。
    spin_speed_rad_s_ = this->declare_parameter<double>("spin_speed_rad_s", 0.12);
    spin_timeout_sec_ = this->declare_parameter<double>("spin_timeout_sec", 60.0);
    spin_yaw_tolerance_rad_ = this->declare_parameter<double>(
      "spin_yaw_tolerance_rad", 0.035);
    // ★ 2026-10-23 新增：旋转【完成后】的朝向验收容差。
    //   与 spin_yaw_tolerance_rad(0.035) 的用途区分开：
    //     spin_yaw_tolerance_rad        : 判断“是否还需要转”（进入旋转前）
    //     spin_verify_yaw_tolerance_rad : 判断“转完了是否达标”（旋转后）
    //   为何后者必须宽很多：底盘自旋收尾有物理过冲 ——
    //     behavior_server 停止后，底盘桥要等 watchdog_timeout(0.5s) 才发停车帧，
    //     0.2 rad/s × 0.5s ≈ 6.3°，现场实测 149° 旋转过冲 9.2°(0.161 rad)。
    //   若仍用 0.035 rad(2°) 判定，每次都会误报“旋转失败”。
    // ★ 2026-12-02：该参数不再作为最终验收上限（最终由 yaw_tolerance_rad_=3°
    //   统一把关）。保留它只为“旋转收尾过冲”的日志参考，默认与最终验收同值，
    //   避免旧的 0.25 rad(14°) 被误读成允许的最终误差。
    spin_verify_yaw_tolerance_rad_ = this->declare_parameter<double>(
      "spin_verify_yaw_tolerance_rad", waypoint_nav::kTerminalYawToleranceRad);
    if (spin_verify_yaw_tolerance_rad_ > waypoint_nav::kTerminalYawToleranceRad) {
      RCLCPP_WARN(get_logger(),
        "spin_verify_yaw_tolerance_rad=%.4f 宽于最终 3° ⇒ 已钳制为 %.5f",
        spin_verify_yaw_tolerance_rad_, waypoint_nav::kTerminalYawToleranceRad);
      spin_verify_yaw_tolerance_rad_ = waypoint_nav::kTerminalYawToleranceRad;
    }
    // 2026-10-19: 0.08 -> 0.12。旋转期间的位置漂移是安全网,
    //   最终精度仍由末端统一验收 position_tolerance_m(3cm) 把关。
    // ★ 2026-10-23 重新定位该参数的含义 ★
    //   原来的 0.12 被当成【中断阈值】——Spin 到 68° 时漂移 0.120m 就
    //   cancel，车卡在半截朝向，后续既不能规划也不能阿克曼 → 反而更危险。
    //   现改为两层：
    //     max_spin_position_drift_m_  0.12 → 0.25  软阈值，只告警
    //     spin_abort_drift_m_         无   → 0.50  硬上限，旋转完才判失败
    //   依据：0x04 自旋时四轮全横，轮子侧滑是物理必然；而旋转期间
    //     AMCL 的 map→odom 在两次激光更新之间冻结，map→base 基本等于
    //     轮速递推 ⇒ 漂移主要是里程计累积误差。实测 0.047/0.085/0.120。
    max_spin_position_drift_m_ = this->declare_parameter<double>(
      "max_spin_position_drift_m", 0.25);
    spin_abort_drift_m_ = this->declare_parameter<double>(
      "spin_abort_drift_m", 0.50);

    // ---- 末端两阶段精修 ----
    // ★ 2026-12-02：位置阶段（安全蟹行）与朝向阶段（安全旋转）分开执行。
    //   次数必须有限：位置微调默认 2 次（旋转前/后各一次），朝向旋转默认 1 次，
    //   防止小角度反复修正造成振荡。
    terminal_max_position_adjustments_ = this->declare_parameter<int>(
      "terminal_max_position_adjustments", 2);
    terminal_max_yaw_adjustments_ = this->declare_parameter<int>(
      "terminal_max_yaw_adjustments", 1);
    terminal_crab_timeout_sec_ = this->declare_parameter<double>(
      "terminal_crab_timeout_sec", 45.0);
    terminal_handoff_timeout_sec_ = this->declare_parameter<double>(
      "terminal_handoff_timeout_sec", 8.0);
    // ★ 2026-12-02：Nav2 在最后几厘米 ABORT（例如 progress checker 误判）时，
    //   只要真实 XY 已进入本包络、且停稳/交接完成，仍允许末端两阶段接管。
    //   这不是放宽最终验收：最终仍必须 XY≤3cm 且 |yaw|≤3°；它只避免
    //   “车已停在目标旁、Nav2 先报失败”导致安全蟹行/旋转完全没机会执行。
    terminal_takeover_max_xy_m_ = this->declare_parameter<double>(
      "terminal_takeover_max_xy_m", 0.06);
    if (terminal_takeover_max_xy_m_ < position_tolerance_m_) {
      terminal_takeover_max_xy_m_ = position_tolerance_m_;
    }

    // ============================================================
    // ★ 2026-12-03：临时 TF 断流的同航点重试
    // ------------------------------------------------------------
    // 现场 13:53（航点 2/4）：EKF 停发 TF 1.012 s，crab_to_pose 按
    // tf_stale_stop_sec=1.0 **正确地**停车，此时残差只有 0.016 m。
    // 旧实现直接判失败 → 4 航点任务终止。
    //
    // 现在（不延长任何运动超时、不改 tf_stale_stop_sec）：
    //   · 停车后先等 TF 恢复（有界），再复测位姿；
    //   · 若已满足最终验收（3cm/3°）⇒ 直接完成航点，不再动；
    //   · 否则在同一航点内有限次重试蟹行（默认 1 次）；
    //   · 锁存 / 急停 / 接管 / 取消 / 真实定位跳变 一律终止，绝不重试。
    // ============================================================
    terminal_crab_retry_max_ = this->declare_parameter<int>(
      "terminal_crab_retry_max", 1);
    terminal_tf_recover_sec_ = this->declare_parameter<double>(
      "terminal_tf_recover_sec", 6.0);
    terminal_tf_fresh_sec_ = this->declare_parameter<double>(
      "terminal_tf_fresh_sec", 0.5);
    if (terminal_crab_retry_max_ < 0) {
      terminal_crab_retry_max_ = 0;
    }
    if (terminal_tf_recover_sec_ < 0.5) {
      terminal_tf_recover_sec_ = 0.5;
    }
    if (terminal_tf_fresh_sec_ < 0.1) {
      terminal_tf_fresh_sec_ = 0.1;
    }
    if (terminal_tf_fresh_sec_ > terminal_tf_recover_sec_) {
      terminal_tf_fresh_sec_ = terminal_tf_recover_sec_;
    }
    RCLCPP_INFO(get_logger(),
      "[末端重试] 临时TF断流: 同航点重试 %d 次 | 等恢复 %.1f s | "
      "TF 新鲜阈值 %.2f s（tf_stale_stop_sec 不变，仍立即停车）",
      terminal_crab_retry_max_, terminal_tf_recover_sec_, terminal_tf_fresh_sec_);

    // ============================================================
    // ★ 2026-12-04：途中 NavigateToPose ABORTED 的同航点有限重试
    // ------------------------------------------------------------
    // 现场 13:57:02（航点 2/4）：Nav2 以 ABORTED 结束（非取消、非急停、
    // 非动作不确定），航点器判为「原因不明」直接终止整个任务。
    // 2026-12-04 只读取证结论：该 ABORTED 由点云链路的**临时**投递断档
    // 引起（1.1 s 级，秒级自行恢复），当时车仍停在路径上。
    //
    // 现仅补「已明确恢复才重试」的有界分支，**不放宽任何验收**：
    //   · 只重试 ABORTED，且必须 !external_cancel / !action_uncertain /
    //     !fault_stop / !terminal_stop / !near_takeover；
    //   · 取消 / 急停 / 保护锁存 / 动作不确定 ⇒ 一律不重试；
    //   · 重试前要求 motion_guard 就绪 + 位姿链连续新鲜 0.3 s；
    //   · **不跳过航点**，始终重发同一航点的同一目标；
    //   · 成功后仍走原有末端两阶段与 3 cm/3° 验收。
    // 默认 1 次（可用 nav_abort_retry_max:=0 关闭，回到旧行为）。
    // ============================================================
    nav_abort_retry_max_ = this->declare_parameter<int>(
      "nav_abort_retry_max", 1);
    nav_abort_retry_wait_sec_ = this->declare_parameter<double>(
      "nav_abort_retry_wait_sec", 6.0);
    if (nav_abort_retry_max_ < 0) {
      nav_abort_retry_max_ = 0;
    }
    if (nav_abort_retry_wait_sec_ < terminal_tf_recover_sec_) {
      nav_abort_retry_wait_sec_ = terminal_tf_recover_sec_;
    }
    RCLCPP_INFO(get_logger(),
      "[途中重试] Nav2 ABORTED（非取消/非急停）: 同航点重试 %d 次 | "
      "等链路恢复 %.1f s | 要求 motion_guard 就绪 + TF 新鲜 %.2f s",
      nav_abort_retry_max_, nav_abort_retry_wait_sec_, terminal_tf_fresh_sec_);

    if (terminal_max_position_adjustments_ < 0) {
      terminal_max_position_adjustments_ = 0;
    }
    if (terminal_max_yaw_adjustments_ < 0) {
      terminal_max_yaw_adjustments_ = 0;
    }

    // ============================================================
    // ★ 2026-12-02：导航过程中的 1 m 近距接管
    // ------------------------------------------------------------
    // 现场 14:29 事故：Nav2 已把车开到目标 3~5 cm 内，只剩约 4° 朝向；
    // MPPI 只能发 vx≈0.005 / wz≈0.009 的小圆弧去补 yaw，
    // 而底盘桥 min_moving_speed=0.005 会把这一帧整帧归零
    // （[ACKERMANN-STOP]），车连续 8 s 位移 0.007 m ⇒ Failed to make progress。
    //
    // 旧末端改造只在 **XY≤3 cm** 时才主动取消 Nav2，这个阈值此时永远到不了：
    // 位置已达标、朝向未达标，阿克曼又无法原地转 ⇒ 死锁在 progress checker 里。
    // 因此新增：只要进入近距包络（默认 1 m），并对下列任一“阿克曼已无法完成”
    // 的特征成立，就提前取消 Nav2，交给已有的近距离链路
    // （/execute_leg：先转到 task_yaw，再保持朝向蟹行）以及执行权交接模块。
    //
    // 三个触发条件（都必须先确认 dist ≤ near_crab_max_dist_m）：
    //   ① XY ≤ position_tolerance（3 cm）：原有的末端接管（任何 yaw）；
    //   ② XY ≤ near_takeover_xy_ready_m 且 |yaw| > 3°，
    //      且指令已低于底盘下限：位置已基本到位，只剩朝向 ——
    //      阿克曼只能发亚下限圆弧（会被桥归零），再往前开只会把位置带偏；
    //   ③ 实测指令 |vx| 低于底盘 min_moving_speed 且底盘实测速度≈0，
    //      持续 ≥ near_takeover_stall_sec：桥已经把命令归零，真卡住了。
    //
    // 不满足这些条件时**不接管**：远距/中距的阿克曼跟踪仍然完整保留。
    // 最终验收仍是 XY≤3 cm 且 |yaw|≤3°，接管本身不放宽任何阈值。
    // ============================================================
    near_takeover_while_navigating_ = this->declare_parameter<bool>(
      "near_takeover_while_navigating", true);
    near_takeover_stall_sec_ = this->declare_parameter<double>(
      "near_takeover_stall_sec", 1.0);
    // 略高于底盘桥 min_moving_speed(0.005)：桥判 "< 0.005 归零"，
    // 这里用 0.006 覆盖“贴着下限”的指令，避免刚好卡在边界。
    near_takeover_min_speed_mps_ = this->declare_parameter<double>(
      "near_takeover_min_speed_mps", 0.006);
    near_takeover_xy_ready_m_ = this->declare_parameter<double>(
      "near_takeover_xy_ready_m", 0.10);
    if (near_takeover_stall_sec_ < 0.2) {
      near_takeover_stall_sec_ = 0.2;
    }
    if (near_takeover_xy_ready_m_ < position_tolerance_m_) {
      near_takeover_xy_ready_m_ = position_tolerance_m_;
    }

    // ---- 超时 ----
    nav_server_wait_sec_ = this->declare_parameter<int>("nav_server_wait_sec", 30);
    nav_timeout_sec_ = this->declare_parameter<int>("nav_timeout_sec", 180);
    goal_response_timeout_sec_ = this->declare_parameter<int>("goal_response_timeout_sec", 10);
    // 发目标前等导航栈变为 active 的总预算。
    // 断流保护 PAUSE 后需要人工 RESUME，它不会自己变 active，
    // 所以这里给足时间做“等 + 明确报错”，而不是 3 秒就放弃整个任务。
    nav_active_wait_sec_ = this->declare_parameter<int>("nav_active_wait_sec", 90);

    // ---- 2026-10-23: 离站对齐 ----
    enable_departure_align_ = this->declare_parameter<bool>("enable_departure_align", true);
    // 离站朝向与当前朝向差小于此值时不再旋转（避免无谓的模式切换）
    departure_angle_threshold_rad_ = this->declare_parameter<double>(
      "departure_angle_threshold_rad", 0.20);            // ~11.5°
    // 候选转角（正数，正负两个方向都试）
    departure_candidate_deg_ = this->declare_parameter<std::string>(
      "departure_candidate_deg", "0,30,60,90,120,150,180");
    // 与底盘 native_min_turning_radius / Smac minimum_turning_radius /
    // MPPI AckerMannConstraints.min_turning_r 三处保持一致的 0.50m
    min_turning_radius_ = this->declare_parameter<double>("min_turning_radius", 0.50);
    // 只检查路径起始这么多米内的曲率（太长的段对起步没意义）
    curvature_check_distance_m_ = this->declare_parameter<double>(
      "curvature_check_distance_m", 1.5);
    // ★ 曲率【安全下限】乘数：要求 R >= R_min * 本值。
    //   必须 >= 1.0，否则会允许比底盘极限还紧的路径（历史 bug：曾写成 0.90）
    curvature_safety_factor_ = this->declare_parameter<double>(
      "curvature_safety_factor", 1.15);      // => 0.50 * 1.15 = 0.575 m
    // ★ 曲率【舒适区】乘数：R >= R_min * 本值的候选优先选用。
    //   现场 3→4 实测: R=0.57 的候选虽然过安全下限，但跟踪很勉强；
    //   R=1.38 的候选路径只长 0.15m，明显更可靠。
    curvature_comfort_factor_ = this->declare_parameter<double>(
      "curvature_comfort_factor", 2.0);     // => 1.0 m
    planner_id_ = this->declare_parameter<std::string>("planner_id", "HybridPlanner");
    departure_plan_timeout_sec_ = this->declare_parameter<double>(
      "departure_plan_timeout_sec", 8.0);

    // ---- 2026-10-23: 旋转前置扫掠预检 ----
    // footprint 与 param_manda.yaml 的 local/global_costmap 保持一致:
    //   Manda 车体真实尺寸 0.73m x 0.50m
    footprint_str_ = this->declare_parameter<std::string>(
      "footprint", "[ [-0.365, -0.25], [-0.365, 0.25], [0.365, 0.25], [0.365, -0.25] ]");
    rotation_sweep_enabled_ = this->declare_parameter<bool>(
      "rotation_sweep_enabled", true);
    rotation_sweep_step_deg_ = this->declare_parameter<double>(
      "rotation_sweep_step_deg", 3.0);
    // ★ 2026-10-26 修：量纲错误（这是本次事故的重要帮凶）★
    //   /global_costmap/costmap 发布的是【已翻译】的 0~100，不是内部 0~255：
    //     costmap_2d_publisher.cpp: cost_translation_table_
    //       254(LETHAL)   -> 100
    //       253(INSCRIBED) -> 99
    //       255(UNKNOWN)  -> -1
    //       其余 1~252    -> 1 + 97*(c-1)/251
    //   旧默认值 253 与该量纲不匹配 ⇒ `cost >= 253` 恒为 false，
    //   即【旋转扫掠预检从未拦住过任何障碍格】。
    //   实证：2026-10-26 15:xx 在只有 0.75 m 的门洞里仍打印
    //     "旋转空间预检通过: 扫掠 150° 全程无致命区"，随后 behavior_server
    //     以 Collision Ahead 立刻中止 —— 两者矛盾，根因就是这里。
    //
    //   为什么取 100(LETHAL) 而不是 99(INSCRIBED)：
    //     本节点的扫掠是拿【车体轮廓上的点】去查代价格。
    //     而 INSCRIBED(253/99) 的含义是"车心在此处会碰撞"，
    //     它是向内膨胀了 inscribed_radius(0.26 m) 的带子。
    //     若用 99 判轮廓点，等于要求车体边界离障碍 0.26 m，
    //     即 0.52 m 宽的车需要 1.04 m 通道 —— 过度保守，门口直接全灭。
    //     所以轮廓点用 100（真接触）；"离墙多远"由 measureGatePassage()
    //     直接量几何自由宽度 + gate_min_margin_m 显式保证。
    rotation_blocked_cost_ = this->declare_parameter<int>("rotation_blocked_cost", 100);
    // 未知区域不能当空地：数据失效时判"无法确认"而拒绝旋转
    treat_unknown_as_blocked_ = this->declare_parameter<bool>(
      "treat_unknown_as_blocked", true);
    costmap_topic_ = this->declare_parameter<std::string>(
      "costmap_topic", "/global_costmap/costmap");
    // 代价图无更新超时（秒）：过期则拒绝基于它做安全判断
    costmap_stale_sec_ = this->declare_parameter<double>("costmap_stale_sec", 5.0);
    // 旋转可行性专用的实时代价图（voxel 层，5 Hz）；
    // 见构造里 rot_costmap_sub_ 处的完整说明。
    rotation_costmap_topic_ = this->declare_parameter<std::string>(
      "rotation_costmap_topic", "/local_costmap/costmap");
    // 旋转扫掠失败后的重试等待（秒）。0 = 不重试。
    rotate_sweep_retry_wait_sec_ =
      this->declare_parameter<double>("rotate_sweep_retry_wait_sec", 0.8);

    // ============================================================
    // 2026-10-26 新增：窄门(Gate)穿越
    // ------------------------------------------------------------
    // 现场问题（16:08 bag 实测，见 /memories 记录）：
    //   通道真实净宽 0.85 m、中心 t=-0.025；地图记录 0.70 m、中心 0.00。
    //   R=0.50 m 的 Dubins 必须在【进门前】就起弧（x=4.89 时朝向已 +5.5°），
    //   于是穿门时朝向已达 +14°~+24°、车心偏北 0.10 m，
    //   车体左边缘到北门框只剩 0.05 m（代价图上只有 2 mm），实车必然蹭上。
    //   nav2 本身不会拦：footprint_collision_checker.cpp::lineCost 对
    //   车体轮廓点【只拒 LETHAL(254)，对 INSCRIBED(253) 一律放行】——
    //   即 nav2 对车体没有任何"最小净空"要求，只要不压格就算合法。
    //
    // 解法：把"过门"升级为一次独立的组合动作，不再让规划器自由选线：
    //   ① 用车体外沿从门中心沿切向左右扫 -> 量出代价图里真正的自由半宽
    //      -> 取中点作为横向目标（这一步就是"不再偏左 12.5 cm"的关键）
    //   ② 停到门外 d_pre 处（车头与门框之间留 gap），原地转到门的法向
    //   ③ 沿法向直行到门后 d_post 处（车尾越过门框 + gap），全程保持法向
    //   ④ 逐站用车体轮廓（含四条边）扫掠，任何一站压到内切/致命格即停车报告
    //   ⑤ 之后才继续前往真实航点，让转弯发生在门后的开阔区
    // JSON 里通过可选的 "gates" 数组声明；缺失时本功能自动关闭（向后兼容）。
    // ============================================================
    gate_transit_enable_ = this->declare_parameter<bool>("gate_transit_enable", true);
    // ★ 2026-10-26 现场要求（第四轮）：删掉「到门口再对正」★
    //   用户原话：“把到门口再对正给删除了，直接就按路径规划出去。”
    //   false（默认）= 直行模式：不停车、不原地转正，Nav2 直接从当前位置
    //                   规划到真实航点，车按那条曲线开出去，出门后的转弯
    //                   自然接在后面；过门模块只做不拦车的体检与告警。
    //   true          = 旧的对正模式：门前点停稳 → 必要时 Spin 到穿门朝向 →
    //                   沿直线穿门 → 车尾清空补挪。
    //   为什么直行模式现在可行：离站对齐会优先选门法向（gate_prefer_tol_deg），
    //   全局膨胀已改 0.45 让规划线居中，实测门口 y 只偏 1~3 cm，
    //   而车体斜穿 0.70 m 地图门洞只允许 ≤17.9°（0.50cosθ+0.73sinθ）。
    //   反过来“摆正再直行”会浪费掉出门后转弯所需的纵向空间（东墙 x=6.90）。
    gate_align_enable_ = this->declare_parameter<bool>("gate_align_enable", false);
    // 通道单侧最小余量：min(左自由半宽, 右自由半宽) - 车体半宽 必须 >= 此值
    gate_min_margin_m_ = this->declare_parameter<double>("gate_min_margin_m", 0.05);
    // 门匹配半径：把 nav2 规划路径上离门心最近的点距 ≤ 此值，视为"本段要穿这道门"
    gate_match_radius_m_ = this->declare_parameter<double>("gate_match_radius_m", 0.50);
    // nav2 的 footprint_padding（默认 0.01）：车体外扩后才是 nav2 实际检查的轮廓
    footprint_padding_ = this->declare_parameter<double>("footprint_padding", 0.01);
    // 门前停车点：车头（或车尾）与门框内表面之间的距离
    gate_pre_gap_m_ = this->declare_parameter<double>("gate_pre_gap_m", 0.25);
    // 门前点向后搜索范围：默认位置若不能全向旋转，就继续向后退
    gate_pre_search_m_ = this->declare_parameter<double>("gate_pre_search_m", 0.60);
    // 门后停车点：车尾越过门框内表面之后再留多少
    // ★ 2026-10-26 现场修：0.20 -> 0.10 ★
    //   实测（真实代价图 + 车体轮廓逐点扫掠）：
    //     d_post=0.795 & 穿门角0°  ⇒ 出门后车头扫到 x=6.88，而东墙在 x=6.90
    //     ⇒ 余量只有 2 cm，MPPI 根本转不过去
    //   减小 d_post 让转弯尽早开始：d_post=0.635 时车头只到 x=6.82
    gate_post_gap_m_ = this->declare_parameter<double>("gate_post_gap_m", 0.10);
    gate_post_extra_m_ = this->declare_parameter<double>("gate_post_extra_m", 0.06);
    // ★ 2026-10-26 新增：穿门预转角（这是本轮最关键的一步）★
    //   现场反馈：“到门口摆正然后只前进，出去之后切阿克曼拐弯角度不够、拐不过去”
    //   实测（代价图 + 车体轮廓）：
    //     出门后要从 0° 左转到 85.9°（去 WP3），R=0.5：
    //       穿门角 0°  , d_post=0.795 → 车头扫到 x=6.88，东墙 6.90  ⇒ 余量 -0.02 ✗
    //       穿门角 0°  , d_post=0.585 → 车头扫到 x=6.77           ⇒ 余量 +0.13
    //       穿门角 15° , d_post=0.635 → 车头扫到 x=6.67           ⇒ 余量 +0.23
    //       穿门角 25° , d_post=0.635 → 车头扫到 x=6.55           ⇒ 余量 +0.35 ✓
    //       穿门角 30° → 扫掠在 s=0.14 m 就压格（通道不够）        ✗
    //   ⇒ 自动搜索“向目标侧、尽量大、且扫掠通过”的穿门角，最大 25°
    gate_exit_bias_max_deg_ = this->declare_parameter<double>("gate_exit_bias_max_deg", 25.0);
    // 门框厚度（沿法向），用于计算车尾必须越过的距离
    gate_frame_thickness_m_ = this->declare_parameter<double>(
      "gate_frame_thickness_m", 0.20);
    // 对准完成后允许的横向偏差（超过就重新对准一次，再超就停车报告）
    gate_lateral_tolerance_m_ = this->declare_parameter<double>(
      "gate_lateral_tolerance_m", 0.06);
    // ★ 2026-10-26 现场要求：不强制精确对正 ★
    //   与门法向的夹角小于此值就不再 Spin，直接按阿克曼带角度穿门。
    //   为什么可以带角度：车体在门平面的投影宽 = 0.52|cosθ| + 0.75|sinθ|
    //     θ=0°  -> 0.52 m  (通道 0.763 m，余量 0.24)
    //     θ=12° -> 0.65 m  (余量 0.11)
    //     θ=20° -> 0.74 m  (余量 0.02 ← 已经很险)
    //   所以默认 12°：省掉一次 0x04 自旋与模式切换，同时仍留 11 cm 余量。
    //   想彻底不 Spin 可设 -p gate_align_tolerance_deg:=90
    gate_align_tolerance_deg_ = this->declare_parameter<double>(
      "gate_align_tolerance_deg", 12.0);
    // 下一段要穿门时，离站旋转优先选与门法向偏差在这之内的候选
    gate_prefer_tol_deg_ = this->declare_parameter<double>("gate_prefer_tol_deg", 20.0);
    // 可选的横向偏置（正=向门切向正方向挪）。现场若发现总是偏同一侧，
    // 用它可以小幅修正建图误差，不必重做地图。默认 0 = 完全按实测居中。
    gate_lateral_bias_m_ = this->declare_parameter<double>("gate_lateral_bias_m", 0.0);
    // 沿切向扫描门框的最大距离
    gate_scan_max_m_ = this->declare_parameter<double>("gate_scan_max_m", 1.20);

    // ---- 2026-10-23: 空跑验证模式 ----
    // true 时只做「离站朝向评估 + 旋转扫掠预检」，绝不发送 NavigateToPose
    // 或 Spin，也不发布任何速度指令。用于在不移动实车的前提下验证决策逻辑。
    dry_run_ = this->declare_parameter<bool>("dry_run", false);

    // ============================================================
    // 2026-10-26: 多模式任务层接入（默认关闭）
    // ------------------------------------------------------------
    // true 时每个"当前真实位姿 → 航点"的段落交给多模式协调器
    // （manda_multimode_navigation）执行：它会比较 阿克曼直达 /
    // 保持朝向平移 / 先转再平移 / 旋转-平移-旋转，并按整车扫掠、
    // 曲率、时间、切换次数选择。
    // 开启后本节点【不再重复】做离站对齐与过门对正，避免双重旋转。
    // ============================================================
    multimode_enable_ = this->declare_parameter<bool>("multimode_enable", false);
    multimode_allow_crab_ = this->declare_parameter<bool>("multimode_allow_crab", false);
    multimode_action_name_ = this->declare_parameter<std::string>(
      "multimode_action_name", "execute_leg");
    multimode_timeout_sec_ = this->declare_parameter<double>(
      "multimode_timeout_sec", 240.0);
    // 多模式预演提升为整条任务的只读预演；远距 Nav2 分支也不得运动。
    multimode_dry_run_ = this->declare_parameter<bool>("multimode_dry_run", true);
    if (multimode_enable_ && multimode_dry_run_) {
      dry_run_ = true;  // Task-wide: FAR_ORIGINAL must not send real Nav2/Spin goals.
    }
    motion_state_topic_ = this->declare_parameter<std::string>(
      "chassis_state_topic", "/chassis/motion_state");

    // ============================================================
    // 2026-10-28: 近距离自动蟹行（受限入口分流）
    // ------------------------------------------------------------
    // 与 multimode_enable 的关系：
    //   multimode_enable 控制【是否启动协调器 + 是否打开近距离分流】；
    //   near_crab_enable 是本节点内的细开关（不重启协调器也能关掉分流）；
    //   两者同时为 true 才会在近距离段进入蟹行执行链。
    //
    // 分流规则（与 near_branch.hpp 一致）：
    //   距离 > near_crab_max_dist_m                 ⇒ 原流程（一步都不多做）
    //   距离 <= 阈值 且 |Δyaw| <= near_crab_yaw_tol_deg ⇒ 保持当前朝向蟹行
    //   距离 <= 阈值 且 |Δyaw| >  near_crab_yaw_tol_deg ⇒ 先转到任务朝向再蟹行
    //
    // ⚠ 分流发生在 ensureStartPlannable / 过门匹配 / 离站对齐【之前】：
    //   满足条件的近距离段不会被"规划器不可用"或"起点不可规划"拦住。
    // ============================================================
    near_crab_enable_ = this->declare_parameter<bool>("near_crab_enable", true);
    // ============================================================
    // ★ 2026-12-01：禁止"JSON 与 BT 对同一段重复近距分流"
    // ------------------------------------------------------------
    // 本节点在每段开头已经做过一次近距离判定（runNearLeg）。若该段几何
    // 不可行并安全回退到原导航，它会用 /navigate_to_pose 发目标；
    // 而默认 BT 最外层也有 MandaNearBranchRouter(mode=route)，会再判一次、
    // 再调一次 /execute_leg —— 同一段被接管两次。
    // 修法：回退时通过 NavigateToPose.goal.behavior_tree 指定航点 BT 变体
    // （由 tools/gen_bt_no_near_route.py 生成）：不重复 route，也先尝试当前
    // 位姿的正常路径；只有导航失败后才进入已有的安全旋转恢复。
    // 留空 = 不指定（用 nav2 默认），即保持旧行为。
    no_near_route_bt_xml_ = this->declare_parameter<std::string>(
      "no_near_route_bt_xml", "");
    if (near_crab_enable_ && multimode_enable_ && no_near_route_bt_xml_.empty()) {
      RCLCPP_WARN(get_logger(),
        "[近距离] no_near_route_bt_xml 为空 ⇒ 回退原导航时无法抑制 BT 的"
        "二次分流。请设置该参数指向 navigate_no_near_route.xml "
        "（生成：python3 tools/gen_bt_no_near_route.py）");
    }
    near_crab_max_dist_m_ = this->declare_parameter<double>(
      "near_crab_max_dist_m", 1.0);
    near_crab_yaw_tol_deg_ = this->declare_parameter<double>(
      "near_crab_yaw_tol_deg", waypoint_nav::kTerminalYawToleranceDeg);
    if (near_crab_yaw_tol_deg_ > waypoint_nav::kTerminalYawToleranceDeg) {
      RCLCPP_WARN(get_logger(),
        "near_crab_yaw_tol_deg=%.2f 宽于最终 3° ⇒ 已钳制为 %.2f°",
        near_crab_yaw_tol_deg_, waypoint_nav::kTerminalYawToleranceDeg);
      near_crab_yaw_tol_deg_ = waypoint_nav::kTerminalYawToleranceDeg;
    }
    // 位置容差：进入即认为位置已到位，只处理朝向（不产生位移）。
    // ★ 2026-12-02：与最终验收统一为 3cm；旧值 5cm 会让“位置已到、只转朝向”
    //   的判断提前 2cm 放行，进而掩盖最终 XY 超差。
    near_crab_pos_tol_m_ = this->declare_parameter<double>(
      "near_crab_pos_tol_m", waypoint_nav::kTerminalXyToleranceM);
    if (near_crab_pos_tol_m_ > waypoint_nav::kTerminalXyToleranceM) {
      RCLCPP_WARN(get_logger(),
        "near_crab_pos_tol_m=%.3f 宽于最终 3cm ⇒ 已钳制为 %.3f m",
        near_crab_pos_tol_m_, waypoint_nav::kTerminalXyToleranceM);
      near_crab_pos_tol_m_ = waypoint_nav::kTerminalXyToleranceM;
    }
    if (near_crab_max_dist_m_ <= 0.0) {
      RCLCPP_WARN(get_logger(),
        "near_crab_max_dist_m=%.3f <= 0 ⇒ 近距离蟹行分支实际关闭"
        "（所有段都走原导航流程）", near_crab_max_dist_m_);
    }
    if (near_crab_pos_tol_m_ < 0.0 || near_crab_pos_tol_m_ > near_crab_max_dist_m_) {
      RCLCPP_WARN(get_logger(),
        "near_crab_pos_tol_m=%.3f 不合理（应在 [0, %.3f]）⇒ 已钳制",
        near_crab_pos_tol_m_, near_crab_max_dist_m_);
      near_crab_pos_tol_m_ = std::min(
        std::max(0.0, near_crab_pos_tol_m_), near_crab_max_dist_m_);
    }
    if (near_takeover_xy_ready_m_ > near_crab_max_dist_m_) {
      RCLCPP_WARN(get_logger(),
        "near_takeover_xy_ready_m=%.3f 超出近距包络 %.3f m ⇒ 已钳制",
        near_takeover_xy_ready_m_, near_crab_max_dist_m_);
      near_takeover_xy_ready_m_ = near_crab_max_dist_m_;
    }
    if (near_takeover_while_navigating_ &&
      (!near_crab_enable_ || !multimode_enable_))
    {
      RCLCPP_WARN(get_logger(),
        "导航中近距接管已请求，但 near_crab_enable=%d / multimode_enable=%d "
        "⇒ 实际不会接管（只保留 XY≤%.3f m 的末端停止）",
        static_cast<int>(near_crab_enable_), static_cast<int>(multimode_enable_),
        position_tolerance_m_);
    }
    RCLCPP_INFO(get_logger(),
      "[近距接管] 导航中接管=%d | 包络=%.3f m | XY已到位仅差朝向=%.3f m | "
      "亚下限 vx<%.4f m/s 且实测停 %.1f s | 触发后仍按 XY≤%.3f m、|yaw|≤%.2f° 验收",
      static_cast<int>(near_takeover_while_navigating_),
      near_crab_max_dist_m_, near_takeover_xy_ready_m_,
      near_takeover_min_speed_mps_, near_takeover_stall_sec_,
      position_tolerance_m_, yaw_tolerance_rad_ * 180.0 / M_PI);
    RCLCPP_INFO(get_logger(),
      "[近距离] 分流配置: enable=%d (与 multimode_enable=%d 同时为 true 才生效) "
      "距离阈值=%.3f m 朝向容差=%.2f° 位置容差=%.3f m",
      static_cast<int>(near_crab_enable_), static_cast<int>(multimode_enable_),
      near_crab_max_dist_m_, near_crab_yaw_tol_deg_, near_crab_pos_tol_m_);
    if (multimode_enable_) {
      multimode_client_ = rclcpp_action::create_client<
        manda_motion_interfaces::action::ExecuteLeg>(this, multimode_action_name_);
      // ★ 2026-12-02：末端位置微调直接使用安全蟹行动作（它自带执行权申请、
      //   0x02 模式确认、停车与交还）。只在本节点确认 Nav2 目标已取消、
      //   底盘停稳、owner=NONE 之后才会发送，绝不在导航途中抢占。
      crab_client_ = rclcpp_action::create_client<
        manda_motion_interfaces::action::CrabToPose>(this, "crab_to_pose");
      RCLCPP_INFO(get_logger(),
        "多模式任务层已启用: action=%s allow_crab=%d dry_run=%d"
        "（离站对齐/过门对正不再重复执行）",
        multimode_action_name_.c_str(),
        static_cast<int>(multimode_allow_crab_),
        static_cast<int>(multimode_dry_run_));
      if (multimode_dry_run_) {
        RCLCPP_INFO(get_logger(),
          "[多模式] dry-run=true：整条任务只读预演，不发送 NavigateToPose/Spin/ExecuteLeg");
      }
    }

    // ---- 导航/旋转/规划 动作客户端 ----
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    spin_client_ = rclcpp_action::create_client<Spin>(this, "spin");
    // 2026-10-26：清代价图服务（起点落入 INSCRIBED 时先自救一次）
    global_clear_client_ = create_client<nav2_msgs::srv::ClearEntireCostmap>(
      "/global_costmap/clear_entirely_global_costmap");
    local_clear_client_ = create_client<nav2_msgs::srv::ClearEntireCostmap>(
      "/local_costmap/clear_entirely_local_costmap");
    planner_client_ = rclcpp_action::create_client<ComputePathToPose>(
      this, "compute_path_to_pose");
    rotate_pub_ = create_publisher<geometry_msgs::msg::Twist>(rotate_topic_, 10);

    // 全局代价图：与 map_server 的 /map 一样是 TRANSIENT_LOCAL，
    // 晚订阅也能立刻拿到最近一帧。
    costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic_,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr message) {
        costmap_ = message;
        costmap_stamp_ns_.store(
          std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
      });
    motion_guard_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      motion_guard_ready_topic_,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr message) {
        motion_guard_ready_.store(message->data);
        last_motion_guard_ready_ns_.store(
          std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
      });
    // ★ 2026-12-01：失败原因。有了它就能把"为什么没就绪"直接打给现场，
    //   并在硬故障（底盘 CAN 断流）时提前退出，而不是干等 90 s。
    motion_guard_status_sub_ = create_subscription<std_msgs::msg::String>(
      motion_guard_status_topic_,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](const std_msgs::msg::String::SharedPtr message) {
        std::lock_guard<std::mutex> lock(motion_guard_status_mutex_);
        motion_guard_status_ = message->data;
        motion_guard_status_stamp_ns_.store(
          std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
      });
    // 供 awaitGateEvent() 阻塞等待用（no-op 回调：只用于取消息，不参与业务）
    gate_status_sub_ = create_subscription<std_msgs::msg::String>(
      motion_guard_status_topic_,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [](const std_msgs::msg::String::SharedPtr) {});

    // ★ 2026-10-28 新增：旋转可行性专用的实时代价图 ★
    // ------------------------------------------------------------
    // 真机缺陷（本次完整路线第 1 个航点）：
    //   到达 position_1 后，离站对齐评估 12 个离站朝向，其中 10 个被判
    //   “旋转扫掠: 压到物理阻挡 cost=100（世界 (0.629,2.296)）”。
    //   但 1 分钟后复核：那一点在**静态地图 cost=0**、全局代价图 cost=55，
    //   原始激光最近障碍 0.843 m（车体角点扫掠半径 0.452 m）⇒ 完全能转。
    //   原因：全局代价图发布频率只有 1 Hz，且带 obstacle_layer 的
    //   瞬时标记；刚到达/刚旋转完的那一帧可能含即将被清除的标记，
    //   而离站对齐只用**一帧**判定 ⇒ 整个任务被一次过期数据否决。
    //   同今天在 leg_executor / crab_to_pose 修的是同一类缺陷。
    // 修法：旋转可行性改用实时局部图（voxel 层，5 Hz，滚动窗口）：
    //   · 阈值不变（仍然只有 cost>=rotation_blocked_cost 算阻挡）；
    //   · 坐标先用 TF 转到该图自己 frame（局部图通常是 odom_combined）；
    //   · 局部图不可用时回退全局图（保守）；
    //   · 仍然失败则等一帧再试一次（连续两帧都判阻挡才真拒绝）。
    rot_costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      rotation_costmap_topic_,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr message) {
        rot_costmap_ = message;
        rot_costmap_stamp_ns_.store(
          std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
      });

    // ---- 2026-10-23: 停稳判定用的物理速度反馈 ----
    // 判定"车真的停了"必须用实测速度，不能只看 TF yaw 是否变化
    // （可能重复读到同一帧旧 TF 而误判停稳）。
    // chassis_bridge 直接发布 /odom_wheel（实测轮速，约 47Hz），
    // 比经 EKF 的 /odom_combined 更接近物理。
    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/odom_wheel");
    // 2026-10-23: 底盘模式状态话题（由 chassis_bridge 以 10Hz 发布）
    //   data[0]=模式字(1=0x01 阿克曼, 4=0x04 自旋)
    //   data[1]=motion_state 编码(3=ACTIVE_01, 6=ACTIVE_04)
    //   data[2]=estop  data[3]=1 表示 0x01 已确认且 ACTIVE_01
    chassis_mode_topic_ = this->declare_parameter<std::string>(
      "chassis_mode_topic", "/chassis/motion_mode");
    require_mode_feedback_ = this->declare_parameter<bool>(
      "require_mode_feedback", true);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(rclcpp::KeepLast(10)),
      [this](const nav_msgs::msg::Odometry::SharedPtr message) {
        odom_vx_ = message->twist.twist.linear.x;
        odom_wz_ = message->twist.twist.angular.z;
        const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
        odom_stamp_ns_.store(now_ns);
        // ★ 2026-12-01：「实际运动」埋点：底盘真的动了（不是指令发了）
        if (timing_active_.load() && t_first_motion_ns_.load() == 0 &&
          (std::abs(message->twist.twist.linear.x) > 0.01 ||
           std::abs(message->twist.twist.angular.z) > 0.03))
        {
          t_first_motion_ns_.store(now_ns);
        }
      });

    // ---- 2026-10-23: 证据采集 —— 观测 /cmd_vel 上是否收到零速 ----    // 底盘桥退出 0x04 需要【连续 spin_exit_confirm_frames(=2) 帧】零速；
    // 若只收到 1 帧或 0 帧，就只能等 watchdog_timeout(0.5s) 强制收尾，
    // 期间车会继续按原角速度多转 0.2*0.5≈6°，这是实测旋转过冲的来源。
    cmdvel_obs_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      rotate_topic_, rclcpp::QoS(rclcpp::KeepLast(20)),
      [this](const geometry_msgs::msg::Twist::SharedPtr message) {
        const bool is_zero =
          std::abs(message->linear.x) < 1e-6 && std::abs(message->angular.z) < 1e-6;
        if (is_zero) {
          ++zero_cmdvel_count_;
        }
        // ★ 2026-12-02：记录实际下发到 /cmd_vel 的速度（经 velocity_smoother）。
        //   用途：判定“MPPI 只发得出亚底盘下限的小圆弧”这一卡死特征。
        //   注意这是**指令**，不是实测；是否真的卡住还要看 odom 实测速度。
        cmd_vx_ = message->linear.x;
        cmd_wz_ = message->angular.z;
        const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
        cmdvel_stamp_ns_.store(now_ns);
        // ★ 2026-12-01：「首次有效速度输出」埋点（非零指令）
        if (timing_active_.load() && t_first_cmd_ns_.load() == 0 && !is_zero) {
          t_first_cmd_ns_.store(now_ns);
        }
      });

    // ---- 2026-10-23: 底盘模式反馈 ----
    // 布局（由 chassis_bridge 定义）：
    //   [0]=模式字(1=0x01, 4=0x04) [1]=motion_state 编码
    //   [2]=estop                  [3]=1 表示 0x01 已确认且 ACTIVE_01
    mode_sub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
      chassis_mode_topic_, rclcpp::QoS(rclcpp::KeepLast(10)),
      [this](const std_msgs::msg::Int32MultiArray::SharedPtr message) {
        if (message->data.size() < 4) {
          return;
        }
        mode_word_.store(message->data[0]);
        mode_state_code_.store(message->data[1]);
        mode_ready_.store(message->data[3]);
        mode_stamp_ns_.store(
          std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
      });

    motion_state_sub_ = create_subscription<manda_motion_interfaces::msg::MotionState>(
      motion_state_topic_, rclcpp::QoS(rclcpp::KeepLast(10)),
      [this](const manda_motion_interfaces::msg::MotionState::SharedPtr message) {
        std::lock_guard<std::mutex> lock(motion_state_mutex_);
        motion_state_ = *message;
        motion_state_stamp_ = std::chrono::steady_clock::now();
        motion_state_seen_ = true;
      });

    // ---- 定位就绪状态 ----
    // 与 pose_memory 的发布端一致：reliable + transient_local，晚启动也能收到
    // 最近一次状态。消息以 10Hz 持续发布，因此可据此判断定位是否仍然有效。
    pose_memory_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      pose_memory_ready_topic_,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr message) {
        pose_memory_ready_.store(message->data);
        last_pose_memory_ready_ns_.store(
          std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
      });

    // ---- TF ----
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    if (!loadWaypoints()) {
      RCLCPP_ERROR(get_logger(), "加载航点失败，节点退出");
      return;
    }

    // footprint 解析失败不阻断启动（只在需要旋转时才会用到），
    // 但会记录错误，后续 rotationSweepSafe() 会因 footprint 为空而拒绝旋转。
    if (!parseFootprint()) {
      RCLCPP_ERROR(get_logger(),
        "footprint 解析失败：离站/到点旋转将因『无法确认扫掠安全』而被拒绝。"
        "请检查 footprint 参数格式 [[x,y], ...]");
    }

    load_ok_ = true;

    RCLCPP_INFO(get_logger(), "JSON 航点导航器已启动");
    RCLCPP_INFO(get_logger(), "航点文件: %s", waypoints_file_.c_str());
    RCLCPP_INFO(get_logger(), "已加载 %zu 个航点", waypoints_.size());
    RCLCPP_INFO(get_logger(), "全局坐标系: %s, 基座坐标系: %s",
      frame_id_.c_str(), robot_base_frame_.c_str());
    RCLCPP_INFO(get_logger(), "航点间等待: %s", wait_between_points_ ? "启用" : "禁用");
    RCLCPP_INFO(get_logger(),
      "定位就绪门控: %s, 话题=%s, 等待上限=%.1f 秒, 状态有效期=%.1f 秒",
      wait_for_pose_memory_ ? "启用" : "禁用",
      pose_memory_ready_topic_.c_str(),
      pose_memory_ready_timeout_sec_, pose_memory_ready_stale_sec_);
    RCLCPP_INFO(get_logger(),
      "运动保护就绪门控: %s, 话题=%s, 等待上限=%.1f 秒, 状态有效期=%.1f 秒",
      require_motion_guard_ready_ ? "启用" : "禁用",
      motion_guard_ready_topic_.c_str(),
      motion_guard_ready_timeout_sec_, motion_guard_ready_stale_sec_);
    RCLCPP_INFO(get_logger(), "到点判定阈值: 距离<=%.3f m, 角度<=%.3f rad",
      position_tolerance_m_, yaw_tolerance_rad_);
    // ★ 2026-12-03：旧的“位置精修（重发 NavigateToPose）”已删除。
    //   现场 15:18 证明它会把车开出 3 m 并画 R=0.56 m 圆弧。
    //   enable_pose_refine / refine_max_attempts / refine_timeout_sec
    //   仅为兼容旧 launch 保留，不再产生任何导航目标。
    RCLCPP_INFO(get_logger(),
      "[末端策略] 进入末端接管后**锁定本航点**：位置/姿态只由安全旋转 + 安全蟹行完成，"
      "不再发送任何 NavigateToPose 目标（旧的“位置精修”已删除，"
      "enable_pose_refine=%d / refine_max_attempts=%d / refine_timeout_sec=%d 仅作兼容保留）",
      static_cast<int>(enable_pose_refine_), refine_max_attempts_,
      refine_timeout_sec_);
    RCLCPP_INFO(get_logger(),
      "[末端策略] yaw 优先：|yaw|>%.2f° ⇒ 先安全原地旋转；旋转后停稳复测 XY，"
      "XY>%.3f m ⇒ 安全蟹行补偿；两者达标 ⇒ 完成航点（蟹行 %d 次 / 旋转 %d 次上限）",
      yaw_tolerance_rad_ * 180.0 / M_PI, position_tolerance_m_,
      terminal_max_position_adjustments_, terminal_max_yaw_adjustments_);
  }

  bool isReady() const {return load_ok_;}

  /// 依次执行全部航点，全部成功返回 true
  bool runNavigation()
  {
    if (dry_run_) {
      return runDryRun();
    }

    // ★ 2026-12-01：三个启动条件**并发**评估（旧实现是串行，最坏 300 s）。
    //   硬故障（底盘 CAN / 轮速断流）立即返回并给出原因。
    if (!waitForStartupGates()) {
      RCLCPP_ERROR(get_logger(), "启动门未通过，未发送任何导航目标");
      return false;
    }

    RCLCPP_INFO(get_logger(), "开始执行航点导航...");

    for (size_t i = 0; i < waypoints_.size(); ++i) {
      // ★ 2026-12-03：新航点 ⇒ 解除上一条航点的末端锁。
      //   上一条航点末端阶段会把 terminal_phase_locked_ 置位（禁止再发
      //   NavigateToPose）。本航点的“过门穿越 / 离站对齐”仍属于远距导航，
      //   必须在锁之前执行，所以复位点放在循环最开头（而不是只在
      //   navigateToPose 里），否则过门用的 navigateToPoseLenient 会被拒。
      terminal_phase_locked_ = false;
      // ★ 2026-12-02：先查锁存（会立刻失败），再等定位。
      //   锁存时传感器可能已恢复 OK，继续等只会白耗预算。
      if (guardLatched()) {
        RCLCPP_ERROR(get_logger(),
          "运动保护已锁存，航点 %zu 终止。原因: %s。"
          "需现场重启导航栈（锁存不自动恢复）",
          i + 1, motionGuardStatus().c_str());
        return false;
      }
      // 不能只凭启动时收到一次 ready=true 就永久放行：pose_memory 在定位
      // 过期、TF 异常或 AMCL 未激活时会转为 false。
      if (!waitForLocalization()) {
        RCLCPP_ERROR(get_logger(), "航点 %zu 出发前定位未就绪，终止后续航点", i + 1);
        return false;
      }

      const auto & wp = waypoints_[i];
      timingBegin(i + 1, waypoints_.size(), wp.name);
      const double target_yaw = quaternionToYaw(wp.pose.pose.orientation);
      const auto waypoint_start_time = now();
      const double progress =
        (static_cast<double>(i + 1) / static_cast<double>(waypoints_.size())) * 100.0;

      // ============================================================
      // 统一调用顺序 —— 第 ① 步：近距离模块（必须先于任何阿克曼检查）
      // ------------------------------------------------------------
      // 这里用的是【每一段开头】的同一入口，与航点编号无关：
      //   距离 > 阈值        ⇒ NOT_APPLICABLE，原流程一步都不多做
      //   近距离 + 条件满足   ⇒ 由协调器执行（保持朝向 / 先转后蟹 / 仅转向）
      //   空间或能力不满足    ⇒ REJECTED，明确打印原因后回退原流程
      //   取消 / 急停 / 接管  ⇒ CANCELED，停车并终止本条任务，不重新导航
      // ============================================================
      const auto near_outcome = runNearLeg(wp, target_yaw, i + 1, waypoints_.size());
      t_near_done_ns_.store(steadyNowNs());
      if (near_outcome == waypoint_nav::NearLegOutcome::SUCCESS) {
        const double elapsed = (now() - waypoint_start_time).seconds();
        timingEnd(i + 1, waypoints_.size(), wp.name);
        RCLCPP_INFO(get_logger(),
          "航点 %zu/%zu (%s) 到达成功（近距离分支），耗时 %.2f 秒",
          i + 1, waypoints_.size(), wp.name.c_str(), elapsed);
        // ★ 2026-10-28 真机缺陷修正 ★
        //   旧写法这里直接 continue，**跳过了段末的离站对齐**。
        //   实测后果：position_1 由近距离蟹行完成后，车头仍为 91°，
        //   下一段 position_1→position_2 距离 3.57 m（走原导航），
        //   Nav2 从该朝向规划不出 Dubins 路径 ⇒ 直接 ABORTED，
        //   而实际上把车头转到任意其他候选朝向都能规划（已逐个验证 6/7 可行）。
        //   现在两条路径（近距离成功 / 原导航成功）都在段末统一做一次离站判定。
        if (!handleSegmentEndDepartureAlign(i)) {
          return false;
        }
        // ★ 2026-12-01：固定 sleep ⇒ 条件等待（已停稳就不白等）
        if (i + 1 < waypoints_.size() && wait_between_points_ && wp.wait_time > 0.0) {
          waitBetweenWaypoints(wp.wait_time);
        }
        continue;
      }
      if (!waypoint_nav::mayFallBackToOriginal(near_outcome)) {
        // CANCELED and execution FAILED are terminal; only pre-execution rejection may fall back.
        RCLCPP_ERROR(get_logger(),
          "航点 %zu/%zu (%s) 近距离分支结果为「%s」⇒ 终止后续航点，"
          "不回退原流程（取消/急停/人工接管期间不重新导航）",
          i + 1, waypoints_.size(), wp.name.c_str(),
          waypoint_nav::nearLegOutcomeName(near_outcome));
        return false;
      }
      // ★ 2026-12-01：本段是否已经由 JSON 做过近距离分流（且判定为不适用）
      //   只有这种情况才需要在 BT 侧抑制一次 route，避免同一段被接管两次。
      bool near_already_routed = false;
      if (near_outcome != waypoint_nav::NearLegOutcome::NOT_APPLICABLE) {
        // A rejected candidate is recoverable only after a verified safe handoff.
        if (!waitForNearFallbackReady(wp.pose)) {
          RCLCPP_ERROR(get_logger(), "近距离拒绝后未满足安全交接条件，终止任务");
          return false;
        }
        near_already_routed = true;
        RCLCPP_WARN(get_logger(),
          "航点 %zu/%zu (%s) 近距离分支「%s」⇒ 执行完整原导航流程",
          i + 1, waypoints_.size(), wp.name.c_str(),
          waypoint_nav::nearLegOutcomeName(near_outcome));
      } else if (near_crab_enable_ && multimode_enable_) {
        // NOT_APPLICABLE 也是"JSON 已经判过一次"，只是结论是"不接管"
        //（距离 > 1m 或已在 3cm 容差内）。同样不需要 BT 再判。
        near_already_routed = true;
      }

      // 2026-10-26：出发前先确认“起点本身能规划”
      // （否则 Smac 会反复报 Starting point in lethal space，
      //   BT 会白刷 60 秒 Spin+Wait，日志里很难看出是起点问题）
      {
        char tag[64];
        std::snprintf(tag, sizeof(tag), "航点 %zu/%zu 出发前", i + 1, waypoints_.size());
        if (!ensureStartPlannable(tag)) {
          return false;
        }
        t_plan_done_ns_.store(steadyNowNs());
      }

      auto navigation_pose = wp.pose;
      if (wp.rotate_in_place) {
        navigation_pose.pose.orientation = eulerToQuaternion(0.0, 0.0, wp.approach_yaw);
        RCLCPP_INFO(get_logger(),
          "航点 %s 启用分段旋转: 先按进入 yaw=%.3f 到达，再原地旋转到目标 yaw=%.3f",
          wp.name.c_str(), wp.approach_yaw, target_yaw);
      }

      // ============================================================
      // 2026-10-26 窄门穿越（在做任何普通导航之前）
      // ------------------------------------------------------------
      // 两种模式，由 gate_align_enable 切换：
      //   false（默认·直行模式）：只体检不拦车。Nav2 直接从当前位置规划到
      //     本航点，车按那条曲线开出去，出门后的转弯自然接在后面。
      //   true（对正模式）：门外停稳 → 必要时原地转正 → 沿直线穿门 →
      //     车尾清空补挪，然后再前往真实航点。
      // ============================================================
      if (gate_transit_enable_ && !gates_.empty()) {
        double cur_d = 0.0, cur_e = 0.0, cur_es = 0.0;
        geometry_msgs::msg::PoseStamped self;
        if (getPoseError(self, cur_d, cur_e, cur_es)) {
          for (const auto & gt : gates_) {
            double min_d = 0.0;
            if (!legPassesGate(gt, last_cur_x_, last_cur_y_, last_cur_yaw_,
                navigation_pose.pose.position.x, navigation_pose.pose.position.y,
                quaternionToYaw(navigation_pose.pose.orientation), min_d))
            {
              continue;
            }
            RCLCPP_INFO(get_logger(),
              "[过门] 航点 %zu/%zu (%s) 的路径经过门[%s]（路径最近点离门心 %.3f m）",
              i + 1, waypoints_.size(), wp.name.c_str(), gt.name.c_str(), min_d);
            if (!gate_align_enable_) {
              // 直行模式：只报告，不让停车、不让转正
              checkGateLegDirect(gt, wp, i + 1, waypoints_.size());
            } else {
              if (!transitGate(gt, wp, i + 1, waypoints_.size())) {
                RCLCPP_ERROR(get_logger(),
                  "[过门] 航点 %zu/%zu (%s) 过门失败，停车终止后续航点",
                  i + 1, waypoints_.size(), wp.name.c_str());
                publishStop();
                return false;
              }
              // 过门后位置已变，重新量一次给下一条日志用
              (void)getPoseError(self, cur_d, cur_e, cur_es);
            }
            break;
          }
        } else {
          RCLCPP_WARN(get_logger(),
            "[过门] 无法读取当前位姿，跳过门匹配（本次直接走普通导航）");
        }
      }

      RCLCPP_INFO(get_logger(),
        "[%.0f%%] 开始导航到航点 %zu/%zu: %s | 位置(x=%.3f, y=%.3f, z=%.3f), "
        "导航 yaw=%.3f, 最终 yaw=%.3f | enable_refine=%s",
        progress, i + 1, waypoints_.size(), wp.name.c_str(),
        wp.pose.pose.position.x, wp.pose.pose.position.y, wp.pose.pose.position.z,
        quaternionToYaw(navigation_pose.pose.orientation),
        target_yaw, wp.enable_refine ? "true" : "false");

      // ★ 2026-12-02：导航位姿只负责位置；最终任务朝向由 navigateToPose
      //   内部的末端两阶段完成（XY≤3cm 停阿克曼 → 安全旋转 → 复检/蟹行）。
      //   rotate_in_place 的 approach_yaw 仍作为导航位姿，但不再在这里
      //   单独发 Spin、也不再使用旧的 0.25 rad(14°) 最终验收。
      if (!navigateToPose(
          navigation_pose, wp.pose, wp.name, i + 1, waypoints_.size(),
          wp.enable_refine,
          near_already_routed ? no_near_route_bt_xml_ : std::string())) {
        RCLCPP_ERROR(get_logger(), "航点 %zu/%zu (%s) 导航/末端验收失败，终止后续航点",
          i + 1, waypoints_.size(), wp.name.c_str());
        return false;
      }

      const double elapsed_sec = (now() - waypoint_start_time).seconds();
      timingEnd(i + 1, waypoints_.size(), wp.name);
      RCLCPP_INFO(get_logger(), "航点 %zu/%zu (%s) 到达成功，耗时 %.2f 秒",
        i + 1, waypoints_.size(), wp.name.c_str(), elapsed_sec);

      // ============================================================
      // 2026-10-23 新增：离站对齐（仅在还有下一个航点时执行）
      // ------------------------------------------------------------
      // 目的：在还有空间的地方先转到「下一段可行通行的方向」，
      //       避免开出通道后才发现阿克曼转不过来。
      // 顺序严格为：任务完成 → 离站朝向决策 → 扫掠预检 → Spin → 停稳复核。
      // 失败一律停车报告，不回退到裸发角速度，也不自动换方向反复试。
      //
      // 2026-10-28: 全部逻辑已抽到 runDepartureAlignFor()，
      //   本处只保留【让位判定】+ 调用，使调用顺序在代码结构上也可核对。
      // ============================================================
      if (i + 1 < waypoints_.size() && enable_departure_align_) {
        if (!handleSegmentEndDepartureAlign(i)) {
          return false;
        }
      }

      if (i + 1 < waypoints_.size() && wait_between_points_ && wp.wait_time > 0.0) {
        waitBetweenWaypoints(wp.wait_time);
      }
    }

    RCLCPP_INFO(get_logger(), "所有航点导航完成！");
    return true;
  }

  // ============================================================
  // ★ 2026-12-01：航点间等待 ⇒ 条件等待（已停稳就不白等）
  // ------------------------------------------------------------
  // 旧写法：`sleep_for(wp.wait_time)`（默认 3 s），无论车是否已经停稳、
  //   定位是否已经稳定。每个航点多 3 s，4 个航点就是 12 s 纯空转。
  // 新写法：只要满足安全条件就立即放行；否则最多等 wp.wait_time：
  //   ① 里程计新鲜（数据有效）
  //   ② 实测 |vx| / |wz| 低于阈值
  //   ③ 底盘已回 0x01（require_mode_feedback_ 时）
  // 安全边界不变：
  // 反而更严 —— 旧写法睡完就走，不保证已停；现在是"停稳才走"。
  void waitBetweenWaypoints(double budget_sec)
  {
    const auto t0 = std::chrono::steady_clock::now();
    const auto deadline = t0 + std::chrono::duration<double>(budget_sec);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      std::string why;
      const bool odom_ok = odomFresh(why);
      const bool quiet = odom_ok &&
        std::abs(odom_vx_.load()) < 0.01 && std::abs(odom_wz_.load()) < 0.02;
      const bool mode_ok = !require_mode_feedback_ ||
        (mode_ready_.load() == 1);
      if (quiet && mode_ok) {
        const double waited = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - t0).count();
        RCLCPP_INFO(get_logger(),
          "航点间等待提前结束（%.2f / %.1f 秒）：已停稳且底盘处于 0x01",
          waited, budget_sec);
        return;
      }
      awaitGateEvent(std::chrono::milliseconds(100));
    }
    RCLCPP_INFO(get_logger(), "航点间等待达到上限 %.1f 秒，继续下一航点", budget_sec);
  }

private:
  // ============================================================
  // 段末处理：离站对齐（两条到达路径共用）
  // ------------------------------------------------------------
  // 为什么必须抽成函数（2026-10-28 真机缺陷）：
  //   原来这段逻辑只写在"原导航成功"那条路径的末尾。
  //   而"近距离分支成功"那条路径会直接 continue 进入下一段，
  //   于是段末的离站对齐被整段跳过。
  //   实测后果：position_1 由蟹行完成后车头仍为 91°，
  //   下一段 3.57 m 走原导航，Nav2 从该朝向规划不出 Dubins 路径 ⇒ ABORTED。
  //   抽成函数后，两条路径都走同一份判定，顺序不会因分支而不同。
  //
  // 返回：true = 可以继续下一段；false = 已停车，应终止本条任务。
  // ============================================================
  bool handleSegmentEndDepartureAlign(size_t i)
  {
    if (i + 1 >= waypoints_.size() || !enable_departure_align_) {
      return true;
    }
    const auto & wp = waypoints_[i];
    const auto & next_wp = waypoints_[i + 1];

    // 纯计算判定下一段是否由近距离模块接管，绝不调用规划器。
    bool next_pose_ok = false;
    const auto next_dec = decideNearLegFor(next_wp.pose, &next_pose_ok);
    if (!next_pose_ok || !std::isfinite(next_dec.dist_m) || next_dec.dist_m < 0.0 ||
      !std::isfinite(next_dec.yaw_diff_deg)) {
      publishStop();
      RCLCPP_ERROR(get_logger(), "[离站对齐] 下一段位姿无效，停止任务");
      return false;
    }
    if (!waypoint_nav::departureAlignMayRun(next_dec)) {
      RCLCPP_INFO(get_logger(),
        "[离站对齐] 跳过：下一段 %s 由近距离模块接管（%s，%s）"
        "⇒ 不用阿克曼提前检查下一目标，决定权交给下一轮近距离入口",
        next_wp.name.c_str(),
        waypoint_nav::nearBranchName(next_dec.branch),
        next_dec.reason.c_str());
      if (wp.has_departure_yaw) {
        RCLCPP_WARN(get_logger(),
          "[离站对齐] 航点 %s 的 departure_yaw=%.1f° 本次不生效："
          "近距离模块会按下一段的任务朝向自行完成旋转与平移",
          wp.name.c_str(), wp.departure_yaw * 180.0 / M_PI);
      }
      return true;
    }
    return runDepartureAlignFor(wp, next_wp, next_dec);
  }

  // ============================================================
  // 原有离站对齐（2026-10-23 / 10-26 的逻辑，2026-10-28 原样抽出）
  // ------------------------------------------------------------
  // 只做"离站朝向决策 → 扫掠预检 → Spin → 停稳复核 → 通行验证"。
  // 是否应该执行它，由调用方（runNavigation）用纯计算先行判定，
  // 因此这里不需要再理解"近距离模块"的任何概念。
  //
  // 返回值：true = 通过（或本就不需要转）；false = 已停车并应终止任务。
  // ============================================================
  bool runDepartureAlignFor(
    const Waypoint & wp, const Waypoint & next_wp,
    const waypoint_nav::NearBranchDecision & next_dec)
  {
    (void)next_dec;   // 决策已由调用方打印，这里只执行

    const double goal_x = next_wp.pose.pose.position.x;
    const double goal_y = next_wp.pose.pose.position.y;
    const double goal_yaw = quaternionToYaw(next_wp.pose.pose.orientation);

    // ============================================================
    // 2026-10-26: 若下一段要穿门，离站旋转不跳过，
    //             而是【优先选接近门法向】的离站朝向
    // ------------------------------------------------------------
    // ★ 曾经写错过：当时是"下一段要穿门就 skip 离站旋转"。
    //   后果（真规划器验证）：WP2 停在 (0.183,-1.223) 朝向 −96.8°，
    //   若保持朝向直接去门前点，ComputePathToPose 直接 ABORTED ——
    //   因为 DUBIN 不能倒车，车头朝南时转不东来。
    //   实测：起点朝 −95° 失败，−68°/−46°/−23°/0°/+23° 都能规划。
    //   ⇒ 必须先离站旋转，但要把车头转到"接近门法向"那个候选上。
    // ============================================================
    bool next_leg_has_gate = false;
    double gate_prefer_yaw = 0.0;
    if (gate_transit_enable_ && !gates_.empty()) {
      for (const auto & gt : gates_) {
        double min_d = 0.0;
        if (legPassesGate(gt,
            wp.pose.pose.position.x, wp.pose.pose.position.y,
            quaternionToYaw(wp.pose.pose.orientation),
            goal_x, goal_y, goal_yaw, min_d))
        {
          next_leg_has_gate = true;
          gate_prefer_yaw = gt.yaw;
          RCLCPP_INFO(get_logger(),
            "[离站对齐] 下一段路径经过门[%s]（最近点 %.3f m，法向 %.1f°）"
            "→ 离站朝向优先选接近门法向的候选",
            gt.name.c_str(), min_d, gt.yaw * 180.0 / M_PI);
          break;
        }
      }
    }

    double depart_yaw = 0.0;
    std::string why;
    bool decided = false;

    if (wp.has_departure_yaw) {
      depart_yaw = wp.departure_yaw;
      why = "JSON 中 departure_yaw 人工指定";
      decided = true;
      RCLCPP_INFO(get_logger(),
        "[离站对齐] 航点 %s 使用人工指定的 departure_yaw=%.3f (%.1f°)",
        wp.name.c_str(), depart_yaw, depart_yaw * 180.0 / M_PI);
    } else {
      decided = evaluateDepartureHeading(goal_x, goal_y, goal_yaw, depart_yaw, why,
        gate_prefer_yaw, next_leg_has_gate);
    }

    if (!decided) {
      RCLCPP_ERROR(get_logger(),
        "[离站对齐] 航点 %s 无法确定可行的离站朝向: %s。"
        "按方案要求停车报告，不盲目旋转。",
        wp.name.c_str(), why.c_str());
      publishStop();
      return false;
    }
    RCLCPP_INFO(get_logger(), "[离站对齐] 航点 %s → %s: %s",
      wp.name.c_str(), next_wp.name.c_str(), why.c_str());

    // 与当前朝向比较，决定是否真的要转
    double e_dist = 0.0, e_yaw = 0.0, e_signed = 0.0;
    geometry_msgs::msg::PoseStamped dummy;
    if (!getPoseError(dummy, e_dist, e_yaw, e_signed)) {
      RCLCPP_ERROR(get_logger(), "[离站对齐] 无法读取当前位姿，终止");
      return false;
    }
    const double delta = normalizeAngle(depart_yaw - last_cur_yaw_);
    if (std::abs(delta) <= departure_angle_threshold_rad_) {
      RCLCPP_INFO(get_logger(),
        "[离站对齐] 当前朝向与离站朝向仅差 %.1f° (<= %.1f°)，跳过旋转",
        delta * 180.0 / M_PI, departure_angle_threshold_rad_ * 180.0 / M_PI);
    } else {
      RCLCPP_INFO(get_logger(),
        "[离站对齐] 需要旋转 %.1f° (%s)", delta * 180.0 / M_PI,
        delta > 0 ? "逆时针" : "顺时针");
      if (!rotateToYaw(depart_yaw, "离站对齐")) {
        RCLCPP_ERROR(get_logger(),
          "[离站对齐] 航点 %s 离站旋转失败（可能旋转空间不足），"
          "停车报告，不自动换方向重试，也不回退到裸发角速度。",
          wp.name.c_str());
        publishStop();
        return false;
      }
      // ============================================================
      // 2026-10-23 修：删掉这里的 isPositionReached 硬门控
      // ------------------------------------------------------------
      // 原来这里是：
      //   if (!isPositionReached(makePose(..., depart_yaw),
      //                          position_tolerance_m_,
      //                          spin_verify_yaw_tolerance_rad_)) return false;
      // 后果（2026-10-23 现场）：2→3 离站旋转下发 59.2°、实际转 74.4°、
      //   过冲 15.2°(0.265 rad)，而门槛是 0.25 rad(14.3°) —— 只超 1.3°
      //   就把整个任务判失败退出。
      // 为什么必须删：
      //   ① 过冲是本车系统性的（AMCL yaw 滞后导致），15~21° 属正常范围，
      //      用它当硬性失败条件 = 正常行为被判故障；
      //   ② 与 rotateToYaw() 的新策略矛盾（那里已明确"容差只告警"）；
      //   ③ 它是冗余的 —— 紧接着的 validatePathFromCurrentPose() 才是
      //      真正的安全门：从【实际位姿】重新规划 + 曲率 >= R_min*1.15，
      //      能走才放行。这正好满足"不能只靠容差放行"的要求，
      //      而且不会把正常过冲误判成失败。
      // ============================================================
      double vr_dist = 0.0, vr_yaw = 0.0, vr_signed = 0.0;
      if (getPoseError(makePose(last_cur_x_, last_cur_y_, depart_yaw),
          vr_dist, vr_yaw, vr_signed))
      {
        RCLCPP_INFO(get_logger(),
          "[离站对齐] 旋转后实际朝向 %.1f°（目标 %.1f°，残差 %.1f°）；"
          "残差是否可接受由随后的重新规划验证裁决",
          last_cur_yaw_ * 180.0 / M_PI, depart_yaw * 180.0 / M_PI,
          vr_yaw * 180.0 / M_PI);
      }
      RCLCPP_INFO(get_logger(),
        "[离站对齐] 旋转完成，当前朝向 %.1f°", last_cur_yaw_ * 180.0 / M_PI);
    }

    // ============================================================
    // 2026-10-23：旋转后的通行验证（不论是否真的转过都要做）
    // ------------------------------------------------------------
    // 用户要求：不能因为"误差小于容差"就允许前进。
    // 离站角存在残差时，必须从【停稳后的实际位姿】重新规划，
    // 确认起始路径可被阿克曼跟踪，才允许发下一段导航目标。
    // ============================================================
    std::string val_reason;
    double val_len = 0.0, val_rmin = 0.0;
    if (!validatePathFromCurrentPose(goal_x, goal_y, goal_yaw,
        val_reason, val_len, val_rmin))
    {
      publishStop();
      RCLCPP_ERROR(get_logger(),
        "[离站对齐] 航点 %s 旋转后无法继续前往 %s: %s。停车终止。",
        wp.name.c_str(), next_wp.name.c_str(), val_reason.c_str());
      return false;
    }
    RCLCPP_INFO(get_logger(), "[离站对齐] 通行验证通过: %s", val_reason.c_str());
    return true;
  }

  std::vector<Gate> gates_;

  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  // ---- 发目标前的导航栈状态门控 ----
  // `wait_for_action_server()` 只能证明 DDS 里存在 navigate_to_pose 端点，
  // 不能证明 bt_navigator 处于 active。实测两种假就绪：
  //   ① 导航栈被断流保护 PAUSE/SHUTDOWN 后 action server 仍在（返回 REJECT）
  //   ② DDS 残留上次进程的幽灵端点（根本无人应答）
  // 2026-11-30 现场事故：watchdog 误判 → SHUTDOWN → lifecycle_manager 段错误
  //   → 7 个节点全停在 finalized[4]，而航点器仍然"以为就绪"发目标，
  //   拿到 REJECT 后 3 秒就放弃，把一次可恢复的栈未就绪放大成整个任务失败。
  //
  // 现在分两级确认：
  //   · 主判据：/lifecycle_manager_navigation/is_active（std_srvs/Trigger），
  //     一次调用就知道"7 个节点是否全部 active"，nav2 官方语义，最省事。
  //   · 失败时：逐个 /<node>/get_state 打印真实状态，供现场照单排查
  //     （尤其要能区分 finalized[4]，那种情况 RESUME 无效，必须重启）。
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr nav_is_active_client_;
  std::map<std::string, rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr>
    lifecycle_clients_;

  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr lifecycleClient(
    const std::string & name)
  {
    auto & cli = lifecycle_clients_[name];
    if (!cli) {
      cli = this->create_client<lifecycle_msgs::srv::GetState>("/" + name + "/get_state");
    }
    return cli;
  }

  /// 问 lifecycle manager：整栈是否 active。
  /// 返回 false 表示**查询本身失败**（服务不存在/超时），不代表节点不 active。
  bool queryNavStackActive(bool & active, std::string & detail)
  {
    if (!nav_is_active_client_) {
      nav_is_active_client_ = this->create_client<std_srvs::srv::Trigger>(
        "/lifecycle_manager_navigation/is_active");
    }
    auto cli = nav_is_active_client_;
    if (!cli->service_is_ready() &&
      !cli->wait_for_service(std::chrono::milliseconds(800)))
    {
      detail = "is_active 服务未发现（导航栈没起？）";
      return false;
    }
    auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
    auto fut = cli->async_send_request(req);
    if (rclcpp::spin_until_future_complete(shared_from_this(), fut,
      std::chrono::milliseconds(2000)) != rclcpp::FutureReturnCode::SUCCESS)
    {
      detail = "is_active 查询超时";
      return false;
    }
    // ★ 只取一次：对同一个 future 调两次 get() 会抛
    //   std::future_error: No associated state（本次已踩过）
    auto res = fut.get();
    active = res->success;
    detail = res->message;
    return true;
  }

  /// 查单个节点的 lifecycle 状态；返回 false 表示查询失败（可能节点不存在）
  bool queryLifecycleState(const std::string & name, uint8_t & id, std::string & label)
  {
    auto cli = lifecycleClient(name);
    if (!cli->service_is_ready()) {
      // 给 DDS 发现一点时间，但不能无限等
      if (!cli->wait_for_service(std::chrono::milliseconds(500))) {
        label = "未发现";
        return false;
      }
    }
    auto req = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
    auto fut = cli->async_send_request(req);
    if (rclcpp::spin_until_future_complete(shared_from_this(), fut,
      std::chrono::milliseconds(1500)) != rclcpp::FutureReturnCode::SUCCESS)
    {
      label = "查询超时";
      return false;
    }
    auto res = fut.get();          // ★ 只取一次
    id = res->current_state.id;
    label = res->current_state.label;
    return true;
  }

  /// 等到导航栈整体 active。budget_sec 为总预算秒。
  bool waitForNavStackActive(int budget_sec)
  {
    const int budget = std::max(1, budget_sec);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::seconds(budget);
    bool first = true;
    std::string last_detail;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      bool active = false;
      std::string detail;
      if (queryNavStackActive(active, detail) && active) {
        RCLCPP_INFO(get_logger(), "导航栈已 active（%s），可以发目标",
          detail.empty() ? "lifecycle_manager is_active=true" : detail.c_str());
        return true;
      }
      last_detail = detail;
      if (first) {
        first = false;
        RCLCPP_WARN(get_logger(),
          "导航栈尚未 active（%s）—— 等待最多 %d 秒，其间不发送任何目标",
          detail.c_str(), budget);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    // 超时：把每个节点的真实状态打出来，现场可直接照单排查
    RCLCPP_ERROR(get_logger(), "导航栈在 %d 秒内未变为 active（最后状态：%s）",
      budget, last_detail.c_str());
    for (const auto & n : nav_required_nodes()) {
      uint8_t id = 0;
      std::string label;
      const bool got = queryLifecycleState(n, id, label);
      RCLCPP_ERROR(get_logger(), "  /%-20s %s%s", n.c_str(),
        got ? label.c_str() : "查询失败",
        (got && id == 4) ? "  ← finalized[4]：RESUME 无效，必须重启导航栈" : "");
    }
    return false;
  }

  /// 失败诊断时要逐个报状态的节点
  static const std::vector<std::string> & nav_required_nodes()
  {
    static const std::vector<std::string> kNodes = {
      "bt_navigator", "controller_server", "planner_server", "velocity_smoother"};
    return kNodes;
  }
  int nav_active_wait_sec_ = 90;
  rclcpp_action::Client<Spin>::SharedPtr spin_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr global_clear_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr local_clear_client_;
  rclcpp_action::Client<ComputePathToPose>::SharedPtr planner_client_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr rotate_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr rot_costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdvel_obs_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr mode_sub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  std::vector<Waypoint> waypoints_;
  std::string waypoints_file_;
  std::string frame_id_;
  std::string robot_base_frame_;
  bool wait_between_points_ = true;
  double position_tolerance_m_ = waypoint_nav::kTerminalXyToleranceM;
  double yaw_tolerance_rad_ = waypoint_nav::kTerminalYawToleranceRad;
  bool enable_pose_refine_ = true;
  int refine_max_attempts_ = 2;
  int refine_timeout_sec_ = 30;
  double refine_settle_time_sec_ = 0.5;
  int nav_server_wait_sec_ = 30;
  int nav_timeout_sec_ = 180;
  int goal_response_timeout_sec_ = 10;
  std::string rotate_topic_;
  double spin_speed_rad_s_ = 0.12;
  double spin_timeout_sec_ = 60.0;
  double spin_yaw_tolerance_rad_ = 0.035;
  double spin_verify_yaw_tolerance_rad_ = waypoint_nav::kTerminalYawToleranceRad;
  double spin_abort_drift_m_ = 0.50;
  double max_spin_position_drift_m_ = 0.12;
  bool wait_for_pose_memory_ = true;
  std::string pose_memory_ready_topic_ = "/pose_memory/ready";
  double pose_memory_ready_timeout_sec_ = 90.0;
  double pose_memory_ready_stale_sec_ = 3.0;
  bool require_motion_guard_ready_ = true;
  std::string motion_guard_ready_topic_ = "/motion_guard/ready";
  double motion_guard_ready_timeout_sec_ = 90.0;
  double motion_guard_ready_stale_sec_ = 3.0;
  std::string motion_guard_status_topic_ = "/motion_guard/status";
  double motion_guard_hard_fault_abort_sec_ = 15.0;
  std::mutex motion_guard_status_mutex_;
  std::string motion_guard_status_ = "（尚未收到 /motion_guard/status）";
  std::atomic<int64_t> motion_guard_status_stamp_ns_{0};

  // ---- 2026-10-23: 离站对齐 ----
  bool enable_departure_align_ = true;
  double departure_angle_threshold_rad_ = 0.20;
  std::string departure_candidate_deg_ = "0,30,60,90,120,150,180";  double min_turning_radius_ = 0.50;
  double curvature_check_distance_m_ = 1.5;
  double curvature_safety_factor_ = 1.15;
  double curvature_comfort_factor_ = 2.0;
  std::string planner_id_ = "HybridPlanner";
  double departure_plan_timeout_sec_ = 8.0;

  // ---- 2026-10-23: 旋转前置扫掠预检 ----
  std::string footprint_str_;
  std::vector<geometry_msgs::msg::Point> footprint_;
  bool rotation_sweep_enabled_ = true;
  double rotation_sweep_step_deg_ = 3.0;
  // 注意：/global_costmap/costmap 发布值为 0~100（254->100, 253->99, UNKNOWN->-1）。
  // 对【车体轮廓点】用 100(LETHAL=真接触)；若用 99(INSCRIBED) 会把
  // 0.26 m 膨胀带当成障碍，过度保守。
  int rotation_blocked_cost_ = 100;
  bool treat_unknown_as_blocked_ = true;
  std::string costmap_topic_ = "/global_costmap/costmap";
  double costmap_stale_sec_ = 5.0;
  bool dry_run_ = false;

  // ---- 2026-10-26: 多模式任务层（默认关闭） ----
  bool multimode_enable_ = false;
  bool multimode_allow_crab_ = false;
  bool near_crab_enable_ = true;
  /// 不含近距离分流的 BT 变体路径；回退原导航时用它，避免 BT 二次接管
  std::string no_near_route_bt_xml_;
  double near_crab_max_dist_m_ = 1.0;
  double near_crab_yaw_tol_deg_ = 3.0;
  double near_crab_pos_tol_m_ = waypoint_nav::kTerminalXyToleranceM;
  bool multimode_dry_run_ = true;
  std::string multimode_action_name_ = "execute_leg";
  double multimode_timeout_sec_ = 240.0;
  rclcpp_action::Client<manda_motion_interfaces::action::ExecuteLeg>::SharedPtr
    multimode_client_;
  // ★ 2026-12-02：末端位置微调（安全蟹行）
  rclcpp_action::Client<manda_motion_interfaces::action::CrabToPose>::SharedPtr
    crab_client_;
  int terminal_max_position_adjustments_ = 2;
  int terminal_max_yaw_adjustments_ = 1;
  double terminal_crab_timeout_sec_ = 45.0;
  double terminal_handoff_timeout_sec_ = 8.0;
  double terminal_takeover_max_xy_m_ = 0.06;
  /// 只用于日志：说明几厘米量级不能用阿克曼（DUBIN R_min）收敛
  double min_turning_radius_hint_ = 0.50;
  // ============================================================
  // ★ 2026-12-03：末端阶段硬锁
  // ------------------------------------------------------------
  // 一旦本航点进入末端接管（XY≤3cm 主动取消 / 1m 包络接管 / ABORT 后接管），
  // 该航点的位置与姿态只允许由「安全原地旋转 + 安全蟹行」完成。
  // 任何再次调用 sendNavGoalAndWait 的路径都会被硬拦截并返回失败 ——
  // 这是“到点后绝不允许阿克曼绕圈”的最后一道保险（不是靠参数约束）。
  // 每个航点开始时复位（见 navigateToPose / runNearBranch 入口）。
  // ============================================================
  bool terminal_phase_locked_ = false;
  // ★ 2026-12-03：临时 TF 断流的同航点重试（不改 tf_stale_stop_sec）
  int terminal_crab_retry_max_ = 1;
  // ★ 2026-12-04：途中 NavigateToPose ABORTED 的同航点有限重试
  //   （仅当非取消/非急停/非动作不确定，且链路已明确恢复）
  int nav_abort_retry_max_ = 1;
  double nav_abort_retry_wait_sec_ = 6.0;
  double terminal_tf_recover_sec_ = 6.0;
  double terminal_tf_fresh_sec_ = 0.5;
  // ★ 2026-12-02：导航过程中的近距接管（1 m 包络）
  bool near_takeover_while_navigating_ = true;
  double near_takeover_stall_sec_ = 1.0;
  double near_takeover_min_speed_mps_ = 0.006;
  double near_takeover_xy_ready_m_ = 0.10;

  using MotionState = manda_motion_interfaces::msg::MotionState;
  std::string motion_state_topic_;
  rclcpp::Subscription<MotionState>::SharedPtr motion_state_sub_;
  std::mutex motion_state_mutex_;
  MotionState motion_state_{};
  std::chrono::steady_clock::time_point motion_state_stamp_{};
  bool motion_state_seen_{false};

  // ---- 2026-10-26: 窄门穿越 ----
  bool gate_transit_enable_ = true;
  bool gate_align_enable_ = false;
  double gate_min_margin_m_ = 0.05;
  double gate_match_radius_m_ = 0.50;
  double footprint_padding_ = 0.01;
  double gate_pre_gap_m_ = 0.25;
  double gate_pre_search_m_ = 0.60;
  double gate_post_gap_m_ = 0.10;
  double gate_post_extra_m_ = 0.06;
  double gate_exit_bias_max_deg_ = 25.0;
  double gate_frame_thickness_m_ = 0.20;
  double gate_lateral_tolerance_m_ = 0.06;
  double gate_align_tolerance_deg_ = 12.0;
  double gate_prefer_tol_deg_ = 20.0;
  double gate_lateral_bias_m_ = 0.0;
  double gate_scan_max_m_ = 1.20;
  std::shared_ptr<nav_msgs::msg::OccupancyGrid> costmap_;
  std::atomic<int64_t> costmap_stamp_ns_{0};
  // 旋转可行性专用的实时代价图（局部 voxel 层，5 Hz）
  std::shared_ptr<nav_msgs::msg::OccupancyGrid> rot_costmap_;
  std::atomic<int64_t> rot_costmap_stamp_ns_{0};
  std::string rotation_costmap_topic_ = "/local_costmap/costmap";
  double rotate_sweep_retry_wait_sec_ = 0.8;
  // ---- 2026-10-23: 停稳判定 / 证据采集 ----
  std::string odom_topic_ = "/odom_wheel";
  std::atomic<double> odom_vx_{0.0};
  std::atomic<double> odom_wz_{0.0};
  std::atomic<int64_t> odom_stamp_ns_{0};
  // ---- 2026-10-23: 底盘模式反馈 ----
  std::string chassis_mode_topic_ = "/chassis/motion_mode";
  bool require_mode_feedback_ = true;
  std::atomic<int> mode_word_{0};          // 0x01 / 0x04 / ...
  std::atomic<int> mode_state_code_{-1};   // 3=ACTIVE_01, 6=ACTIVE_04
  std::atomic<int> mode_ready_{0};         // 1 = 0x01 已确认且 ACTIVE_01
  std::atomic<int64_t> mode_stamp_ns_{0};
  std::atomic<int64_t> cmdvel_stamp_ns_{0};
  std::atomic<int> zero_cmdvel_count_{0};
  // ★ 2026-12-02：/cmd_vel 上的实际指令（MPPI 经 velocity_smoother 后）
  std::atomic<double> cmd_vx_{0.0};
  std::atomic<double> cmd_wz_{0.0};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pose_memory_ready_sub_;
  std::atomic<bool> pose_memory_ready_{false};
  std::atomic<int64_t> last_pose_memory_ready_ns_{0};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr motion_guard_ready_sub_;
  std::atomic<bool> motion_guard_ready_{false};
  std::atomic<int64_t> last_motion_guard_ready_ns_{0};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr motion_guard_status_sub_;
  bool load_ok_ = false;

  // ============================================================
  // ★ 2026-12-01：门控事件订阅 + 航点耗时埋点
  // ------------------------------------------------------------
  // gate_status_sub_ 只用于「等一条消息」——它有自己的 no-op 回调，
  // 与 motion_guard_status_sub_ 是两个独立的 DDS reader，不会互相抢消息。
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gate_status_sub_;

  // 每个航点的关键时间戳（steady_clock 纳秒；0 = 尚未到达该阶段）
  std::atomic<int64_t> t_begin_ns_{0};          // 开始处理本航点
  std::atomic<int64_t> t_near_done_ns_{0};      // 近距分流决策完成
  std::atomic<int64_t> t_plan_done_ns_{0};      // 出发前规划预检完成
  std::atomic<int64_t> t_goal_sent_ns_{0};      // 已发出 NavigateToPose
  std::atomic<int64_t> t_goal_accepted_ns_{0};  // Nav2 接受目标
  std::atomic<int64_t> t_first_cmd_ns_{0};      // 首次非零 /cmd_vel
  std::atomic<int64_t> t_first_motion_ns_{0};   // /odom_wheel 首次实测位移
  std::atomic<bool> timing_active_{false};

  // ------------------------------------------------------------
  // 工具函数
  // ------------------------------------------------------------

  /// 未指定 waypoints_file 时的默认路径（由 CMake 注入）
  static std::string defaultWaypointsFile()
  {
#ifdef WP_DEFAULT_WAYPOINTS_DIR
    return std::string(WP_DEFAULT_WAYPOINTS_DIR) + "/current_position.json";
#else
    return "current_position.json";
#endif
  }

  static double normalizeAngle(double angle)
  {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  void publishStop()
  {
    geometry_msgs::msg::Twist stop;
    rotate_pub_->publish(stop);
  }

  /// 持续发布零速 duration 秒（默认 20Hz）。
  /// ------------------------------------------------------------
  /// 为什么必须"持续发"而不是"发一帧"：
  ///   底盘桥 manda_can_bridge.cpp 退出 0x04 的判据是
  ///     spin_exit_counter_ >= spin_exit_confirm_frames_ (=2, 见 manda_param.yaml)
  ///   即需要【连续 2 帧】|vx|<=spin_vx_epsilon 且 |wz|<spin_wz_enter。
  ///   只发 1 帧 → 计数只到 1 → 不会触发 [SPIN] 旋转结束，
  ///   只能等 watchdog_timeout(0.5s) 走 [SPIN-SAFETY] 强制收尾，
  ///   期间车继续按原角速度转 0.2*0.5≈6°（实测过冲 9.2° 的主因）。
  ///   参考对比：BT 里 nav2 自带的 Spin 之后，controller/velocity_smoother
  ///   会持续发零速，所以那条路径能干净退出、过冲小。
  void publishStopFor(double duration_sec = 0.6)
  {
    geometry_msgs::msg::Twist stop;
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(duration_sec);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      rotate_pub_->publish(stop);
      std::this_thread::sleep_for(20ms);
    }
  }

  // ============================================================
  // 2026-10-23：等待底盘回到 0x01 阿克曼（模式反馈门控）
  // ------------------------------------------------------------
  // 用户要求：“确认物理停稳后再切回阿克曼，并等待新鲜的 0x01 模式反馈。
  //           仅看到模式已恢复，也不能替代速度确认。”
  // ⇒ 本函数与 waitUntilStopped() 互补，两者都必须在旋转收尾时通过：
  //     waitUntilStopped : 物理停稳（实测轮速）
  //     waitForAckermann : 模式确认（底盘话题 0x01 且 ACTIVE_01）
  // 若底盘未提供该话题（旧固件/未重编），require_mode_feedback=false 时跳过。
  // ============================================================
  bool waitForAckermann(double max_wait_sec = 5.0)
  {
    if (!require_mode_feedback_) {
      RCLCPP_DEBUG(get_logger(),
        "require_mode_feedback=false，跳过 0x01 模式确认");
      return true;
    }

    const auto t0 = std::chrono::steady_clock::now();
    const auto deadline = t0 + std::chrono::duration<double>(max_wait_sec);
    bool saw_topic = false;

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      publishStop();      // 保持零速，促使底盘完成 0x04 -> 0x01 时序
      std::this_thread::sleep_for(20ms);
      rclcpp::spin_some(get_node_base_interface());

      const int64_t stamp = mode_stamp_ns_.load();
      if (stamp == 0) {
        continue;
      }
      saw_topic = true;
      const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      const double age = static_cast<double>(now_ns - stamp) / 1e9;
      if (age > 1.0) {
        continue;   // 反馈过期，视为未确认
      }

      if (mode_ready_.load() == 1) {
        const double waited = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - t0).count();
        RCLCPP_INFO(get_logger(),
          "已确认底盘回到 0x01 阿克曼（ACTIVE_01，%.2f 秒）", waited);
        return true;
      }
    }

    if (!saw_topic) {
      RCLCPP_ERROR(get_logger(),
        "未收到底盘模式反馈话题 %s —— 无法确认已恢复 0x01。"
        "若底盘固件/代码未更新，可用 -p require_mode_feedback:=false 降级"
        "（此时仅依靠实测速度门控）。",
        chassis_mode_topic_.c_str());
    } else {
      RCLCPP_ERROR(get_logger(),
        "%.1f 秒内未等到 0x01/ACTIVE_01（当前模式字=0x%02X, state=%d），停车终止",
        max_wait_sec, mode_word_.load(), mode_state_code_.load());
    }
    return false;
  }

  /// 里程计反馈是否新鲜（用于判定"数据有效"）
  bool odomFresh(std::string & reason) const
  {
    const int64_t stamp = odom_stamp_ns_.load();
    if (stamp == 0) {
      reason = "未收到 " + odom_topic_ + "（无法判定停稳）";
      return false;
    }
    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    const double age = static_cast<double>(now_ns - stamp) / 1e9;
    if (age > 1.0) {
      reason = odom_topic_ + " 已 " + std::to_string(age) + " 秒未更新";
      return false;
    }
    return true;
  }

  // ============================================================
  // 2026-10-23：真正的"停稳"判定
  // ------------------------------------------------------------
  // 旧实现只用「0.3 秒内 TF yaw 变化 < 0.012 rad」，有两个漏洞：
  //   · 0.012/0.3 = 0.04 rad/s = 2.3°/s，慢速旋转会被误判为停；
  //   · 若反复读到同一帧旧 TF，yaw 完全不变 → 假"停稳"。
  // 现改为同时满足：
  //   ① 里程计反馈新鲜（数据有效）
  //   ② 实测 |vx| 与 |wz| 持续低于阈值（用物理速度，不用角度差分推断）
  //   ③ 位置与朝向在观察窗口内也保持稳定
  //   ④ 超时 / 反馈失效 → 返回 false（调用方必须停车终止，不得继续）
  // ============================================================
  bool waitUntilStopped(double max_wait_sec = 5.0,
    double window_sec = 0.40,
    double v_eps = 0.01,      // m/s
    double w_eps = 0.02)      // rad/s  (≈1.1°/s)
  {
    const auto t0 = std::chrono::steady_clock::now();
    const auto deadline = t0 + std::chrono::duration<double>(max_wait_sec);
    auto quiet_since = t0;      // 连续安静起点
    bool quiet = false;
    double ref_x = last_cur_x_;
    double ref_y = last_cur_y_;
    double ref_yaw = last_cur_yaw_;
    const auto dummy = makePose(0.0, 0.0, 0.0);

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      // 主动补发零速：既保证底盘干净退出 0x04，也避免我们不发包时
      // 底盘走 watchdog 分支带来的额外旋转。
      publishStop();
      std::this_thread::sleep_for(20ms);
      rclcpp::spin_some(get_node_base_interface());

      std::string why;
      if (!odomFresh(why)) {
        RCLCPP_WARN(get_logger(), "停稳判定：%s", why.c_str());
        return false;
      }

      const double vx = std::abs(odom_vx_.load());
      const double wz = std::abs(odom_wz_.load());
      const bool now_quiet = (vx < v_eps) && (wz < w_eps);

      // 同时看位姿是否也在动（双保险，避免 odom 反馈本身异常）
      double d = 0.0, e = 0.0, es = 0.0;
      bool pose_moving = false;
      if (getPoseError(dummy, d, e, es)) {
        const double dx = std::hypot(last_cur_x_ - ref_x, last_cur_y_ - ref_y);
        const double dyaw = std::abs(normalizeAngle(last_cur_yaw_ - ref_yaw));
        pose_moving = (dx > 0.01) || (dyaw > 0.02);
        ref_x = last_cur_x_;
        ref_y = last_cur_y_;
        ref_yaw = last_cur_yaw_;
      }

      const bool all_quiet = now_quiet && !pose_moving;
      const auto now_t = std::chrono::steady_clock::now();
      if (all_quiet) {
        if (!quiet) {
          quiet = true;
          quiet_since = now_t;
        } else if (std::chrono::duration<double>(now_t - quiet_since).count() >= window_sec) {
          const double waited = std::chrono::duration<double>(now_t - t0).count();
          RCLCPP_INFO(get_logger(),
            "已确认停稳（%.2f 秒）：|vx|=%.4f m/s, |wz|=%.4f rad/s 连续 %.1f 秒低于阈值",
            waited, vx, wz, window_sec);
          return true;
        }
      } else {
        quiet = false;
      }
    }

    RCLCPP_ERROR(get_logger(),
      "停稳判定超时（%.1f 秒）：仍检测到运动或反馈失效 —— 按失败处理，不继续下发目标",
      max_wait_sec);
    return false;
  }

  // ============================================================
  // 2026-10-23：旋转后的"能否继续走"验证
  // ------------------------------------------------------------
  // 用户要求：不能只因为"误差小于容差"就允许前进。
  // 离站角有残差时，必须【从停稳后的实际位姿】重新规划，确认
  // 起始路径可被阿克曼跟踪，才能发下一段导航目标。
  // ============================================================
  bool validatePathFromCurrentPose(double gx, double gy, double gyaw,
    std::string & reason, double & out_length, double & out_rmin)
  {
    double d = 0.0, e = 0.0, es = 0.0;
    const auto dummy = makePose(0.0, 0.0, 0.0);
    if (!getPoseError(dummy, d, e, es)) {
      reason = "无法读取当前位姿";
      return false;
    }

    nav_msgs::msg::Path path;
    if (!planFromPose(last_cur_x_, last_cur_y_, last_cur_yaw_, gx, gy, gyaw, path)) {
      reason = "从实际位姿规划失败（几何上无可行路径）";
      return false;
    }

    out_length = pathLength(path);
    out_rmin = minCurvatureRadius(path, curvature_check_distance_m_);
    const double rmin_safe = min_turning_radius_ * curvature_safety_factor_;
    if (out_rmin < rmin_safe) {
      reason = "从实际位姿规划的起始段最小曲率半径 " + std::to_string(out_rmin) +
        " < 安全下限 " + std::to_string(rmin_safe) + "（阿克曼跟不了）";
      return false;
    }

    char buf[256];
    std::snprintf(buf, sizeof(buf),
      "从实际位姿(%.2f, %.2f, %.1f°)可通行：路径 %.2f m，前 %.1fm 最小R %.2f m",
      last_cur_x_, last_cur_y_, last_cur_yaw_ * 180.0 / M_PI,
      out_length, curvature_check_distance_m_, out_rmin);
    reason = buf;
    return true;
  }

  // ============================================================
  // 2026-10-23 新增：代价图查询 / 旋转前置扫掠预检
  // ============================================================

  /// 读取指定世界坐标的代价。
  ///   返回 -2 : 超出地图范围（无法确认）
  ///   返回 -1 : 地图内但单元格未知（nav2 的 NO_INFORMATION）
  ///   返回 >=0: 实际代价
  /// 必须区分这两种情况：未知格在 nav2 里是 -1，和"越界"语义不同，
  /// 混在一起会让日志把"未知区域"误报成"超出地图"。
  int costAt(double wx, double wy) const
  {
    manda_collision_check::CostQuery q;
    q.grid = costmap_.get();
    q.lethal_threshold = rotation_blocked_cost_;
    q.treat_unknown_as_blocked = treat_unknown_as_blocked_;
    return manda_collision_check::costAt(q, wx, wy);
  }

  /// footprint（nav_msgs 点列表）→ 扫掠库的点列表
  std::vector<manda_collision_check::Point2> footprintPoints(double padding = 0.0) const
  {
    std::vector<manda_collision_check::Point2> out;
    out.reserve(footprint_.size());
    for (const auto & p : footprint_) {
      out.push_back(manda_collision_check::Point2{p.x, p.y});
    }
    return manda_collision_check::padFootprint(out, padding);
  }

  /// 统一构造代价查询（带阈值/未知策略/全量编码约定）
  manda_collision_check::CostQuery makeCostQuery() const
  {
    return makeCostQueryOn(costmap_);
  }

  /// 同上，但指定代价图（旋转判定用实时代价图时需要）
  manda_collision_check::CostQuery makeCostQueryOn(
    const nav_msgs::msg::OccupancyGrid::SharedPtr & grid) const
  {
    manda_collision_check::CostQuery q;
    q.grid = grid.get();
    q.lethal_threshold = rotation_blocked_cost_;
    q.inscribed_threshold = std::max(0, rotation_blocked_cost_ - 1);
    q.treat_unknown_as_blocked = treat_unknown_as_blocked_;
    q.treat_out_of_bounds_as_blocked = true;
    return q;
  }

  /// 取旋转判定用的代价图：优先实时局部图，否则回退全局图。
  bool rotationCostmapUsable(
    std::string & reason, nav_msgs::msg::OccupancyGrid::SharedPtr & out) const
  {
    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    const int64_t stamp = rot_costmap_stamp_ns_.load();
    if (rot_costmap_ && stamp != 0) {
      const double age = static_cast<double>(now_ns - stamp) / 1e9;
      if (age <= costmap_stale_sec_) {
        out = rot_costmap_;
        return true;
      }
    }
    // 回退：全局图（保守：可能含 1 Hz 快照的瞬时标记）
    std::string why2;
    if (costmapUsable(why2)) {
      out = costmap_;
      return true;
    }
    reason = "旋转代价图 " + rotation_costmap_topic_ + " 不可用；" + why2;
    return false;
  }

  /// 把 map 系位姿转换到代价图自身坐标系。
  /// 局部代价图的 global_frame 是 odom_combined，直接拿 map 系点索引会整体偏移。
  bool poseInFrame(
    const std::string & target, double in_x, double in_y, double in_yaw,
    double & out_x, double & out_y, double & out_yaw, std::string & why) const
  {
    if (target.empty() || target == frame_id_) {
      out_x = in_x; out_y = in_y; out_yaw = in_yaw;
      return true;
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(
        target, frame_id_, tf2::TimePointZero, tf2::durationFromSec(0.3));
      const double tx = tf.transform.translation.x;
      const double ty = tf.transform.translation.y;
      const double tyaw = tf2::getYaw(tf.transform.rotation);
      const double c = std::cos(tyaw), s = std::sin(tyaw);
      out_x = tx + c * in_x - s * in_y;
      out_y = ty + s * in_x + c * in_y;
      out_yaw = normalizeAngle(in_yaw + tyaw);
      return true;
    } catch (const std::exception & e) {
      why = std::string("位姿转换到 ") + target + " 失败: " + e.what();
      return false;
    }
  }

  /// 代价图是否可用（收到过、且未过期）
  bool costmapUsable(std::string & reason) const
  {
    if (!costmap_) {
      reason = "未收到代价图 " + costmap_topic_ + "（nav2 未激活？）";
      return false;
    }
    const int64_t stamp = costmap_stamp_ns_.load();
    if (stamp == 0) {
      reason = "代价图时间戳缺失";
      return false;
    }
    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    const double age = static_cast<double>(now_ns - stamp) / 1e9;
    if (age > costmap_stale_sec_) {
      reason = "代价图已 " + std::to_string(static_cast<int>(age)) + " 秒未更新";
      return false;
    }
    if (footprint_.empty()) {
      reason = "footprint 为空（参数解析失败？）";
      return false;
    }
    return true;
  }

  /// 解析 footprint 参数（JSON 数组格式: [[x,y], ...]）
  bool parseFootprint()
  {
    footprint_.clear();
    try {
      const json arr = json::parse(footprint_str_);
      if (!arr.is_array()) {
        RCLCPP_ERROR(get_logger(), "footprint 必须是 [[x,y], ...] 数组");
        return false;
      }
      for (const auto & item : arr) {
        if (!item.is_array() || item.size() < 2) {
          RCLCPP_ERROR(get_logger(), "footprint 元素格式错误，应为 [x, y]");
          return false;
        }
        geometry_msgs::msg::Point p;
        p.x = item[0].get<double>();
        p.y = item[1].get<double>();
        p.z = 0.0;
        footprint_.push_back(p);
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "解析 footprint 失败: %s", e.what());
      return false;
    }
    if (footprint_.size() < 3) {
      RCLCPP_ERROR(get_logger(), "footprint 至少需要 3 个顶点");
      return false;
    }
    RCLCPP_INFO(get_logger(), "footprint: %zu 个顶点, 参数已加载", footprint_.size());
    return true;
  }

  // ============================================================
  // 2026-10-26 新增：车体轮廓采样 / 窄门测量 / 直行走廊扫掠
  // ============================================================

  /// 沿 footprint 的【四条边】均匀采样（不是只查 4 个顶点）。
  /// 旧实现只查顶点，长边中段撞上去也检不出来。
  std::vector<geometry_msgs::msg::Point> footprintOutline(double step = 0.02) const
  {
    std::vector<geometry_msgs::msg::Point> out;
    if (footprint_.size() < 3) {
      return out;
    }
    std::vector<manda_collision_check::Point2> poly;
    poly.reserve(footprint_.size());
    for (const auto & p : footprint_) {
      poly.push_back(manda_collision_check::Point2{p.x, p.y});
    }
    for (const auto & q : manda_collision_check::polygonOutline(poly, step)) {
      geometry_msgs::msg::Point p;
      p.x = q.x;
      p.y = q.y;
      p.z = 0.0;
      out.push_back(p);
    }
    return out;
  }

  /// 车体在 base 系下的半长/半宽（含 footprint_padding，与 nav2 保持一致）
  void bodyHalfExtents(double & half_len, double & half_wid) const
  {
    half_len = 0.0;
    half_wid = 0.0;
    for (const auto & p : footprint_) {
      half_len = std::max(half_len, std::abs(p.x));
      half_wid = std::max(half_wid, std::abs(p.y));
    }
    if (half_len <= 1e-6) {
      half_len = 0.365;
    }
    if (half_wid <= 1e-6) {
      half_wid = 0.250;
    }
    half_len += std::max(0.0, footprint_padding_);
    half_wid += std::max(0.0, footprint_padding_);
  }

  /// 从门中心沿切向正/负两方向扫描到第一个阻挡格，返回"物理自由半宽"。
  /// 返回值 = 中心到"第一个阻挡采样点"的距离（采样步长用 resolution/4，
  /// 误差 ≤ 半格）。⚠ 这里【不能】再减半格：第一个阻挡采样点本身已接近
  /// 格边界，减半格会把门框内移 2.5 cm，导致通道被误测量窄。
  bool measureGatePassage(const Gate & g, double & out_pos, double & out_neg,
    std::string & why)
  {
    std::string tmp;
    if (!costmapUsable(tmp)) {
      why = tmp;
      return false;
    }
    const double res = costmap_->info.resolution;
    const double step = std::max(0.005, res * 0.25);
    const double c = std::cos(g.yaw), s = std::sin(g.yaw);
    const double tx = -s, ty = c;   // 切向单位向量

    auto scan_one = [&](double sign, double & out) -> bool {
        double d = 0.0;
        while (d < gate_scan_max_m_) {
          d += step;
          const double wx = g.x + sign * d * tx;
          const double wy = g.y + sign * d * ty;
          const int cost = costAt(wx, wy);
          if (cost == -2) {
            why = "沿门切向扫描超出代价图范围（无法确认）";
            return false;
          }
          if (cost == -1) {
            if (treat_unknown_as_blocked_) {
              out = d;
              return true;
            }
            continue;
          }
          if (cost >= rotation_blocked_cost_) {
            out = d;
            return true;
          }
        }
        why = "沿门切向 " + std::to_string(static_cast<int>(gate_scan_max_m_)) +
          " m 内没找到门框（门坐标填错了？）";
        return false;
      };

    if (!scan_one(+1.0, out_pos)) {
      return false;
    }
    if (!scan_one(-1.0, out_neg)) {
      return false;
    }
    return true;
  }

  /// 判断导航路径是否真的从这道门穿过。
  /// ------------------------------------------------------------
  /// 为什么不能用"起点/终点的连线是否穿过门平面"：
  ///   WP2(0.18,-1.22) → WP3(6.08,4.22) 的【直线】在 x=5.335 处 y≈+3.53，
  ///   离门心 3.5 m —— 直线根本没经过门，但实际路径必须从门里过。
  /// 所以改用 nav2 自己规划一条，看看路径上有没有点离门心足够近。
  ///
  /// ★ 2026-10-26 修：必须用多个起点朝向去试 ★
  ///   原来只用"当前实际朝向"调 planFromPose。但 DUBIN 不能倒车，
  ///   起点朝南（WP2 停稳时 -96°）时规划器直接 ABORTED（实测，
  ///   尤其在 inflation_radius 提到 0.45 之后），于是本函数返回 false，
  ///   **导致"本段要过门"完全检测不到，过门模块根本不触发**。
  ///   而"这段路要不要过门"是纯几何属性，与起点朝向无关；
  ///   只要有一个朝向能规划出路径，结论就成立。
  ///   ⇒ 依次用 实际朝向 / 门法向 / 0° / 目标方位角 去试，任一成功即可。
  bool legPassesGate(const Gate & g, double sx, double sy, double syaw,
    double gx, double gy, double gyaw, double & out_min_dist)
  {
    const double to_goal = std::atan2(gy - sy, gx - sx);
    const double tries[] = {syaw, g.yaw, 0.0, to_goal, normalizeAngle(syaw + M_PI / 2.0)};
    std::vector<double> done;
    for (double t : tries) {
      bool dup = false;
      for (double d : done) {
        if (std::abs(normalizeAngle(d - t)) < 1e-3) {
          dup = true;
          break;
        }
      }
      if (dup) {
        continue;
      }
      done.push_back(t);

      nav_msgs::msg::Path path;
      if (!planFromPose(sx, sy, t, gx, gy, gyaw, path)) {
        continue;   // 该起始朝向不可行，换一个
      }
      double best = std::numeric_limits<double>::infinity();
      for (const auto & ps : path.poses) {
        best = std::min(best, std::hypot(ps.pose.position.x - g.x,
          ps.pose.position.y - g.y));
      }
      out_min_dist = best;
      if (std::abs(normalizeAngle(t - syaw)) > 1e-3) {
        RCLCPP_INFO(get_logger(),
          "[过门] 门匹配改用起始朝向 %.1f° 规划（实际朝向 %.1f° 不可行）",
          t * 180.0 / M_PI, syaw * 180.0 / M_PI);
      }
      return best <= gate_match_radius_m_;
    }
    out_min_dist = std::numeric_limits<double>::infinity();
    RCLCPP_WARN(get_logger(),
      "[过门] 门匹配失败：试过 %zu 个起始朝向都无法规划出路径",
      done.size());
    return false;
  }

  /// 判断从 (fx,fy) 到 (tx,ty) 的直线是否穿过门 g。
  /// 输出穿越点的切向偏移（用于日志）。
  bool legCrossesGate(const Gate & g, double fx, double fy, double tx, double ty,
    double & out_offset, double & out_frac) const
  {
    const double c = std::cos(g.yaw), s = std::sin(g.yaw);
    auto proj_s = [&](double x, double y) {return (x - g.x) * c + (y - g.y) * s;};
    auto proj_t = [&](double x, double y) {return -(x - g.x) * s + (y - g.y) * c;};
    const double s0 = proj_s(fx, fy);
    const double s1 = proj_s(tx, ty);
    if ((s0 > 0.0) == (s1 > 0.0)) {
      return false;   // 同侧，不穿门
    }
    const double denom = s0 - s1;
    if (std::abs(denom) < 1e-9) {
      return false;
    }
    const double frac = s0 / denom;
    if (frac < 0.0 || frac > 1.0) {
      return false;
    }
    out_offset = proj_t(fx + (tx - fx) * frac, fy + (ty - fy) * frac);
    out_frac = frac;
    return true;
  }

  /// 沿给定方向做"直行走廊"扫掠：车心从 (ox,oy) 出发，沿 yaw 前进 s∈[s0,s1]，
  /// 每一站都用车体轮廓（含四条边）检查代价格。任何一站压到不可通行格则失败。
  bool corridorSweepSafe(double ox, double oy, double yaw, double s0, double s1,
    std::string & reason)
  {
    if (!rotation_sweep_enabled_) {
      reason = "扫掠预检已禁用（参数 rotation_sweep_enabled=false）";
      return true;
    }
    std::string tmp;
    if (!costmapUsable(tmp)) {
      reason = tmp;
      return false;
    }
    if (footprint_.empty()) {
      reason = "footprint 为空，无法确认扫掠安全";
      return false;
    }
    if (s1 < s0) {
      std::swap(s0, s1);
    }
    const double c = std::cos(yaw), s = std::sin(yaw);
    const auto r = manda_collision_check::sweepTranslation(
      makeCostQuery(), footprintPoints(), yaw,
      ox + s0 * c, oy + s0 * s, ox + s1 * c, oy + s1 * s, 0.02, 0.0);
    reason = r.reason;
    return r.ok;
  }

  /// 带横向容差的走廊扫掠：除中心线外，还检查 ±tol 两条平行线。
  /// ------------------------------------------------------------
  /// 为什么必须加这一层（2026-10-26 现场事故）：
  ///   25° 预转角时，规划线在北框处**只剩 3 mm** 余量；
  ///   实车到位后横向偏了 4.3 cm（仍在 gate_lateral_tolerance_m=0.06 允许内），
  ///   前左角立刻压到北框 (5.379, 0.350) → 判失败退出。
  ///   数学上：车体北伸 = 0.375·sinθ + 0.26·cosθ，
  ///          门洞北侧可用 = 0.413 − 0.031 = 0.382 m
  ///     θ=0°  北伸 0.260 → 余量 0.122（扣 6cm 横偏后 0.062）✓
  ///     θ=10° 北伸 0.321 → 余量 0.061（扣 6cm 后 0.001）✓ 临界
  ///     θ=15° 北伸 0.348 → 余量 0.034（扣 6cm 后 −0.026）✗
  ///     θ=25° 北伸 0.394 → 余量 **−0.012**（本来就压格）✗
  ///   ⇒ 规划阶段就要把"允许的横偏"算进去，否则规划出来的线
  ///     只要车一偏就必然失败。
  bool corridorSweepSafeBand(double ox, double oy, double yaw, double s0, double s1,
    double tol, std::string & reason)
  {
    const double nx = -std::sin(yaw), ny = std::cos(yaw);   // 左法向
    const double offs[3] = {0.0, +tol, -tol};
    std::string center_note;
    for (int i = 0; i < 3; ++i) {
      std::string r;
      if (corridorSweepSafe(ox + offs[i] * nx, oy + offs[i] * ny, yaw, s0, s1, r)) {
        if (i == 0) {
          center_note = r;
        }
        continue;
      }
      char buf[320];
      std::snprintf(buf, sizeof(buf), "横向偏移 %+.3f m 时不可行 → %s",
        offs[i], r.c_str());
      reason = buf;
      return false;
    }
    char buf[320];
    std::snprintf(buf, sizeof(buf),
      "含 ±%.0f cm 横偏的三条平行线均无阻挡（中心线: %s）",
      tol * 100.0, center_note.c_str());
    reason = buf;
    return true;
  }

  /// 检查车体从 from_yaw 转到 to_yaw 的【整段扫掠】是否安全。
  /// 用固定位置 (x,y)、按 footprint 轮廓逐角度步进检查代价。
  /// 返回 false 时 reason 说明卡在哪一步。
  bool rotationSweepSafe(double x, double y, double from_yaw, double to_yaw,
    std::string & reason)
  {
    if (!rotation_sweep_enabled_) {
      reason = "扫掠预检已禁用（参数 rotation_sweep_enabled=false）";
      return true;
    }
    if (footprint_.empty()) {
      reason = "footprint 为空，无法确认旋转扫掠安全";
      return false;
    }

    // 最多尝试 2 次：第 1 次失败后等一帧再试。
    // 理由：单帧代价图可能含"即将被清除"的瞬时标记（实测见构造处说明），
    // 连续两帧都判阻挡才认定为真实阻挡 —— 这不是放宽阈值，
    // 而是避免用一份过期数据否决整个任务。
    const int attempts = (rotate_sweep_retry_wait_sec_ > 0.0) ? 2 : 1;
    std::string last;
    for (int k = 0; k < attempts; ++k) {
      if (k > 0) {
        std::this_thread::sleep_for(
          std::chrono::duration<double>(rotate_sweep_retry_wait_sec_));
      }
      std::string why;
      nav_msgs::msg::OccupancyGrid::SharedPtr grid;
      if (!rotationCostmapUsable(why, grid)) {
        last = why;
        continue;
      }
      double gx = x, gy = y, gyaw = from_yaw, gto = to_yaw;
      if (!poseInFrame(grid->header.frame_id, x, y, from_yaw,
          gx, gy, gyaw, why))
      {
        last = why;
        continue;
      }
      // 目标朝向用同一个平移量换算，保持相对转角不变
      gto = normalizeAngle(to_yaw + (gyaw - from_yaw));
      const auto r = manda_collision_check::sweepRotation(
        makeCostQueryOn(grid), footprintPoints(), gx, gy, gyaw, gto,
        rotation_sweep_step_deg_, 0.02);
      if (r.ok) {
        if (k > 0) {
          RCLCPP_WARN(get_logger(),
            "[旋转扫掠] 第 1 次判定阻挡，等 %.2fs 后重试通过: %s",
            rotate_sweep_retry_wait_sec_, r.reason.c_str());
        }
        reason = r.reason;
        return true;
      }
      last = r.reason;
      if (k + 1 < attempts) {
        RCLCPP_WARN(get_logger(),
          "[旋转扫掠] 第 1 次判定阻挡（数据可能过期），将重试: %s",
          last.c_str());
      }
    }
    reason = last;
    RCLCPP_ERROR(get_logger(),
      "[旋转扫掠] 不可行: %s (车心 %.3f,%.3f, %.1f°→%.1f°)",
      reason.c_str(), x, y, from_yaw * 180.0 / M_PI, to_yaw * 180.0 / M_PI);
    return false;
  }

  // ============================================================
  // 2026-10-23 新增：用 Nav2 Spin 动作执行原地旋转
  // ============================================================

  /// 旋转到地图绝对朝向 target_yaw。
  /// Spin 的 target_yaw 是【相对转角】，必须换算，不能把绝对角直接下发。
  /// stage 仅用于日志区分（到点旋转 / 离站对齐）。
  bool rotateToYaw(double target_yaw, const char * stage = "到点旋转")
  {
    // ★ 2026-12-01：原来是 publishStop() 只发 1 帧 + 固定 sleep 200 ms。
    //   桥退出 0x04 需要**连续 2 帧**零速，只发 1 帧等于没发；而固定的
    //   200 ms 又保证不了起见。改成持续发布 200 ms（20 Hz ≈ 4 帧）：
    //   时长不变，但确实把零速送达，避免后续再靠 watchdog 强制收尾。
    publishStopFor(0.2);

    double yaw_error = 0.0;
    double signed_yaw_error = 0.0;
    double distance = 0.0;
    geometry_msgs::msg::PoseStamped current_target;
    if (!getPoseError(current_target, distance, yaw_error, signed_yaw_error)) {
      RCLCPP_ERROR(get_logger(), "[%s] 原地旋转前无法读取机器人 TF", stage);
      return false;
    }

    const double start_x = last_cur_x_;
    const double start_y = last_cur_y_;
    const double cur_yaw = last_cur_yaw_;
    // 绝对朝向 -> 相对转角
    const double delta = normalizeAngle(target_yaw - cur_yaw);

    RCLCPP_INFO(get_logger(),
      "[%s] 当前 yaw=%.3f (%.1f°), 目标 yaw=%.3f (%.1f°), 相对转角=%+.3f (%+.1f°)",
      stage, cur_yaw, cur_yaw * 180.0 / M_PI,
      target_yaw, target_yaw * 180.0 / M_PI,
      delta, delta * 180.0 / M_PI);

    if (std::abs(delta) <= spin_yaw_tolerance_rad_) {
      RCLCPP_INFO(get_logger(), "[%s] 朝向已在容差内 (%.3f <= %.3f)，无需旋转",
        stage, std::abs(delta), spin_yaw_tolerance_rad_);
      return true;
    }

    // ---- 前置：整段旋转扫掠预检 ----
    std::string sweep_reason;
    if (!rotationSweepSafe(start_x, start_y, cur_yaw, target_yaw, sweep_reason)) {
      publishStop();
      RCLCPP_ERROR(get_logger(), "[%s] 旋转空间预检未通过，拒绝旋转: %s",
        stage, sweep_reason.c_str());
      return false;
    }
    RCLCPP_INFO(get_logger(), "[%s] 旋转空间预检通过: %s", stage, sweep_reason.c_str());

    // ---- 通过 Spin 动作执行（Spin 自带在线碰撞预测） ----
    if (!spin_client_->wait_for_action_server(std::chrono::seconds(nav_server_wait_sec_))) {
      publishStop();
      RCLCPP_ERROR(get_logger(), "[%s] /spin 动作服务器不可用（behavior_server 未激活？）",
        stage);
      return false;
    }

    Spin::Goal goal;
    goal.target_yaw = static_cast<float>(delta);
    // time_allowance 按角度估算：按 0.08 rad/s 这个保守下限，再留 12 秒
    // 覆盖加减速与模式切换。上限 90 秒防止瞬时卡死时无限等。
    const double allowance = std::min(
      90.0, std::max(20.0, std::abs(delta) / 0.08 + 12.0));
    goal.time_allowance = rclcpp::Duration::from_seconds(allowance);
    RCLCPP_INFO(get_logger(), "[%s] 发送 Spin: target_yaw=%+.3f rad, time_allowance=%.1f s",
      stage, goal.target_yaw, allowance);

    auto send_future = spin_client_->async_send_goal(goal);
    if (rclcpp::spin_until_future_complete(
        shared_from_this(), send_future,
        std::chrono::seconds(goal_response_timeout_sec_)) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      publishStop();
      RCLCPP_ERROR(get_logger(), "[%s] Spin 目标发送失败（%.1f 秒内无响应）",
        stage, static_cast<double>(goal_response_timeout_sec_));
      return false;
    }
    auto goal_handle = send_future.get();
    if (!goal_handle) {
      publishStop();
      RCLCPP_ERROR(get_logger(), "[%s] Spin 目标被拒绝（behavior_server 忙？）", stage);
      return false;
    }

    // 等结果期间【只监视、不中止】位置漂移
    // ------------------------------------------------------------
    // ★ 2026-10-23 现场事故（必须记住）：中途取消旋转是最糟的选择 ★
    //   当时 max_spin_position_drift_m_=0.12，Spin 到 5.95 秒（约 68°，
    //   目标 149°）时漂移 0.120m 触发 cancel：
    //     [ERROR] 旋转位置漂移 0.120 m 超过上限 0.120 m，已取消旋转
    //   结果车停在 68° —— 既不是原朝向(88.8°)也不是目标朝向(-121.8°)，
    //   后续规划无解、阿克曼也走不了 → 用户看到"转 45° 就死掉了"。
    //
    //   为什么漂移是正常的：
    //     0x04 自旋时 4 个轮子都横过来驱动，轮子侧滑是物理必然，
    //     而旋转期间 AMCL 的 map→odom 在两次激光更新之间是冻结的，
    //     map→base 基本等于轮速递推 ⇒ 漂移主要是【里程计累积误差】，
    //     不代表车真的平移了 12cm。实测三次：0.047 / 0.085 / 0.120（波动大）。
    //
    //   为什么不该中止：
    //     · Spin 内部每周期做 footprint 碰撞预测，真撞了它会自己 FAILED
    //     · 旋转前已通过整段扫掠预检（本例"扫掠 149° 全程无致命区"）
    //     · 完成到目标朝向才是【定义良好的状态】，才能继续验证/规划
    //   现改为：只记录最大漂移并告警，让旋转完整结束；转完再统一裁决。
    // ============================================================
    double max_drift_seen = 0.0;
    bool drift_warned = false;
    auto result_future = spin_client_->async_get_result(goal_handle);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(std::max(allowance + 10.0, spin_timeout_sec_));
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (result_future.wait_for(100ms) == std::future_status::ready) {
        break;
      }
      rclcpp::spin_some(get_node_base_interface());
      double e_dist = 0.0, e_yaw = 0.0, e_signed = 0.0;
      if (getPoseError(current_target, e_dist, e_yaw, e_signed)) {
        const double drift = std::hypot(last_cur_x_ - start_x, last_cur_y_ - start_y);
        max_drift_seen = std::max(max_drift_seen, drift);
        if (!drift_warned && drift > max_spin_position_drift_m_) {
          drift_warned = true;
          RCLCPP_WARN(get_logger(),
            "[%s] 旋转中位置漂移已达 %.3f m（参考阈值 %.3f m）。"
            "自旋时轮子侧滑导致里程计累积误差属正常，继续完成旋转；"
            "若真撞到障碍物，Spin 自身的碰撞预测会自行中止。",
            stage, drift, max_spin_position_drift_m_);
        }
      }
    }

    if (result_future.wait_for(0ms) != std::future_status::ready) {
      publishStop();
      (void)spin_client_->async_cancel_goal(goal_handle);
      RCLCPP_ERROR(get_logger(), "[%s] 等待 Spin 结果超时", stage);
      return false;
    }

    const auto wrapped = result_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED) {
      // 失败也必须显式停车，不能让车停在上一条速度指令上
      publishStopFor(0.6);
      RCLCPP_ERROR(get_logger(),
        "[%s] Spin 未成功 (code=%s)。常见原因: 旋转预测碰撞 / 超过 time_allowance。"
        " 详细原因见 behavior_server 日志中的 Collision Ahead / spin failed。",
        stage, resultCodeToString(wrapped.code));
      return false;
    }

    // ============================================================
    // 2026-10-23：旋转收尾 —— 显式停车 + 物理停稳 + 残差修正
    // ------------------------------------------------------------
    // Spin 返回 SUCCEEDED 只代表"角度达标"，不代表车已经停下：
    //   底盘桥退出 0x04 需要连续 2 帧零速（spin_exit_confirm_frames），
    //   若后续无人发零速，就只能等 watchdog(0.5s)，期间继续转 ≈6°。
    // 所以这里主动持续发零速，再按【实测轮速】确认停稳。
    // ============================================================
    publishStopFor(0.6);

    const int zeros_before = zero_cmdvel_count_.load();
    RCLCPP_INFO(get_logger(),
      "[%s] 已发显式零速 0.6s（/cmd_vel 累计收到零速帧 %d）",
      stage, zeros_before);

    std::string stop_why;
    if (!waitUntilStopped(5.0, 0.40, 0.01, 0.02)) {
      publishStopFor(0.3);
      RCLCPP_ERROR(get_logger(),
        "[%s] 旋转后未能在 5 秒内确认停稳 —— 停车终止，不继续下发导航目标", stage);
      return false;
    }

    // ---- 模式确认：物理停稳之后还要看到新鲜的 0x01/ACTIVE_01 ----
    if (!waitForAckermann(5.0)) {
      publishStopFor(0.3);
      RCLCPP_ERROR(get_logger(),
        "[%s] 旋转后未确认底盘恢复 0x01 阿克曼 —— 停车终止", stage);
      return false;
    }

    // ============================================================
    // 复核：只测量 + 告警，【不做小角度反复修正】
    // ------------------------------------------------------------
    // ★ 2026-10-23 现场事故（必须记住，别再加回循环修正）★
    //   曾实现"误差>2° 就再 Spin 一次修正，最多 2 次"，实测日志：
    //     8914.81 SPIN_INTENT wz=-0.2000   ← 反向修正 -20°
    //     8919.08 SPIN_INTENT wz=+0.2000   ← 又反向修正 +14°
    //   车在到点后原地来回晃三次，用户直接看到"反复反向旋转"。
    //   根因：
    //     ① 过冲是系统性的、且随角度非比例。主旋转 149° 实测转了 170°
    //        （过冲 20.7°）；小角度修正 -20° 实际转了 26°（过冲 5°，但相对误差 125%）
    //        ⇒ 小角度修正的相对误差更大，"修正"必然让误差变大。
    //     ② 过冲来源是 AMCL 的 yaw 滞后：behavior_server 用 TF yaw 累加判角，
    //        而 AMCL 只在 update_min_a(0.10rad=5.7°) 满足时才做激光匹配，
    //        两次之间 map→odom 冻结、yaw 靠轮速递推，与真实角度有偏差。
    //     ③ 触发门槛用了 spin_yaw_tolerance_rad(0.035rad=2°)，物理上不可能达到，
    //        于是每次都会触发修正 → 必然振荡。
    //   正确做法：
    //     · 旋转后只测量并记录过冲（用于将来标定 vz_scale_mode_04）
    //     · 方向正确性用 spin_verify_yaw_tolerance_rad 粗筛，超了只 WARN
    //     · 真正的安全门是调用方的 validatePathFromCurrentPose()：
    //       从【实际位姿】重新规划 + 曲率校验，能走才放行。
    //       这满足"不能只靠容差放行"，而且不制造振荡。
    // ============================================================
    const auto verify_target = makePose(start_x, start_y, target_yaw);
    double f_dist = 0.0, f_yaw = 0.0, f_signed = 0.0;
    if (!getPoseError(verify_target, f_dist, f_yaw, f_signed)) {
      RCLCPP_ERROR(get_logger(), "[%s] 最终复核无法读取 TF", stage);
      return false;
    }

    const double final_drift = std::hypot(last_cur_x_ - start_x, last_cur_y_ - start_y);
    // 旋转【完成后】才裁决位置漂移（不再中途取消）：
    //   软阈值 max_spin_position_drift_m_ → 只告警（正常自旋侧滑导致）
    //   硬阈值 spin_abort_drift_m_        → 判失败（真的跑偏了，可能是碰撞/打滑）
    // 为什么不按软阈值判失败：实测 0.047/0.085/0.120 波动很大，
    //   而 0x04 自旋的轮子侧滑必然产生里程计累积误差；
    //   真正的安全由「扫掠预检 + Spin 碰撞预测 + 转后路径验证」三层保证。
    if (final_drift > spin_abort_drift_m_) {
      publishStopFor(0.3);
      RCLCPP_ERROR(get_logger(),
        "[%s] 旋转后位置漂移 %.3f m 超过硬上限 %.3f m，"
        "疑似旋转中发生碰撞或严重打滑，停车终止",
        stage, final_drift, spin_abort_drift_m_);
      return false;
    }
    if (final_drift > max_spin_position_drift_m_) {
      RCLCPP_WARN(get_logger(),
        "[%s] 旋转后位置漂移 %.3f m（参考阈值 %.3f m，硬上限 %.3f m）。"
        "自旋侧滑导致的里程计漂移属正常范围，将由重新规划验证裁决。",
        stage, final_drift, max_spin_position_drift_m_, spin_abort_drift_m_);
    }

    // 过冲记录（供 vz_scale_mode_04 标定）
    //   实际转角与下发音都取 normalizeAngle(-pi,pi]，
    //   因此过冲 = shortest(实际 - 下发)，可直接判断正/负向偏。
    const double actual_rotated = normalizeAngle(last_cur_yaw_ - cur_yaw);
    const double overshoot = normalizeAngle(actual_rotated - delta);
    RCLCPP_INFO(get_logger(),
      "[%s] 旋转测量: 下发 %+.1f°, 实际 %+.1f°, 过冲 %+.1f° (%.3f rad); "
      "最终朝向 %.1f° (与目标差 %.1f°), 位置漂移 %.3f m",
      stage, delta * 180.0 / M_PI, actual_rotated * 180.0 / M_PI,
      overshoot * 180.0 / M_PI, overshoot,
      last_cur_yaw_ * 180.0 / M_PI, f_yaw * 180.0 / M_PI, final_drift);

    if (f_yaw > spin_verify_yaw_tolerance_rad_) {
      // 注意：这里【不 return false】。
      // 朝向偏差是否可接受，由调用方 validatePathFromCurrentPose()
      // 用「从实际位姿能否规划出可跟踪路径」来最终裁决。
      RCLCPP_WARN(get_logger(),
        "[%s] 朝向残差 %.1f° 超过参考阈值 %.1f°（过冲 %.1f°，疑似 AMCL yaw 滞后）。"
        "不做小角度反复修正（会振荡），交由重新规划验证决定是否继续。",
        stage, f_yaw * 180.0 / M_PI,
        spin_verify_yaw_tolerance_rad_ * 180.0 / M_PI,
        overshoot * 180.0 / M_PI);
    } else {
      RCLCPP_INFO(get_logger(),
        "[%s] 旋转收尾完成: 朝向误差 %.1f°, 位置漂移 %.3f m",
        stage, f_yaw * 180.0 / M_PI, final_drift);
    }
    return true;
  }

  // ============================================================
  // 2026-10-26 新增：窄门穿越执行器
  // ------------------------------------------------------------
  // 过门点的价值在于「横向对齐 + 前后留出余量」，纵向误差 10~20 cm 无害。
  // 因此这里用【宽松版】导航：只要 Nav2 返回 SUCCEEDED 就算到位，
  // 不做到点精修、也不做严格的 TF 二次验收（那会把正常的长距离滑行判成失败）。
  // 真正的严格门控在 transitGate() 里：横向偏差 + 直行走廊扫掠 + 车尾清空。
  // ============================================================
  bool navigateToPoseLenient(const geometry_msgs::msg::PoseStamped & pose,
    const std::string & tag, size_t idx, size_t total)
  {
    // 过门点是中间点，不是航点最终验收；不启用 XY≤3cm 的末端接管。
    const auto attempt = sendNavGoalAndWait(
      pose, tag, idx, total, nav_timeout_sec_, "", /*terminal_stop_at_xy=*/false);
    if (attempt.code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_ERROR(get_logger(), "[过门] %s 导航失败: %s",
        tag.c_str(), resultCodeToString(attempt.code));
      return false;
    }
    if (refine_settle_time_sec_ > 0.0) {
      std::this_thread::sleep_for(std::chrono::duration<double>(refine_settle_time_sec_));
    }
    double d = 0.0, ey = 0.0, es = 0.0;
    geometry_msgs::msg::PoseStamped dummy;
    if (getPoseError(dummy, d, ey, es)) {
      RCLCPP_INFO(get_logger(),
        "[过门] %s 到位: (%.3f, %.3f, %.1f°)，距目标 %.3f m / %.1f°",
        tag.c_str(), last_cur_x_, last_cur_y_, last_cur_yaw_ * 180.0 / M_PI,
        std::hypot(pose.pose.position.x - last_cur_x_,
        pose.pose.position.y - last_cur_y_), ey * 180.0 / M_PI);
    }
    return true;
  }

  /// 全向旋转安全：把车体轮廓转满 360°，任何角度都不压阻挡格。
  /// 用于"门外对准点"的准入条件 —— 那个点必须能原地转到任意朝向，
  /// 否则过门前的转正就可能中途卡死。
  bool fullRotationSafe(double x, double y, std::string & reason)
  {
    if (!rotation_sweep_enabled_) {
      reason = "扫掠预检已禁用（参数 rotation_sweep_enabled=false）";
      return true;
    }
    std::string tmp;
    if (!costmapUsable(tmp)) {
      reason = tmp;
      return false;
    }
    const auto pts = footprintOutline(0.02);
    const double step = 5.0 * M_PI / 180.0;
    for (double a = 0.0; a < 2.0 * M_PI; a += step) {
      const double c = std::cos(a), sn = std::sin(a);
      for (const auto & p : pts) {
        const double wx = x + p.x * c - p.y * sn;
        const double wy = y + p.x * sn + p.y * c;
        const int cost = costAt(wx, wy);
        if (cost == -2) {
          reason = "全向旋转扫掠超出代价图范围（无法确认）";
          return false;
        }
        if (cost == -1) {
          if (treat_unknown_as_blocked_) {
            reason = "全向旋转时车身压到未知区域";
            return false;
          }
          continue;
        }
        if (cost >= rotation_blocked_cost_) {
          char buf[160];
          std::snprintf(buf, sizeof(buf),
            "全向旋转在 %.0f° 时车身压到不可通行格 cost=%d", a * 180.0 / M_PI, cost);
          reason = buf;
          return false;
        }
      }
    }
    reason = "360° 全向旋转无阻挡";
    return true;
  }

  /// 过门几何规划结果（对称内外扩 + 穿门朝向）
  struct GatePlan
  {
    double pos_free = 0.0, neg_free = 0.0;   // 门中心向左/右的自由半宽
    double off = 0.0;                        // 居中所需的横向偏移
    double cx = 0.0, cy = 0.0;               // 对准线经过点
    double half_len = 0.0, half_wid = 0.0;
    double d_pre = 0.0, d_post = 0.0;
    double pre_x = 0.0, pre_y = 0.0;
    double post_x = 0.0, post_y = 0.0;
    // 2026-10-26: 实际穿门朝向 = 门法向 + 预转角。
    //   偏转的目的：让车出门时车头已经指向下一段要去的方向，
    //   这样出门后不必在窄走廊里做 86° 的大转弯。
    double trav_yaw = 0.0;
    double trav_bias_deg = 0.0;
    std::string rot_note;    // 门前点全向旋转的检查结果
    std::string note;        // 走廊的检查结果
  };

  /// 在「能扫掠通过」的前提下，自动选穿门朝向。
  /// ------------------------------------------------------------
  /// 思路（对应现场要求“摆正之后不要只前进，要有角度出去”）：
  ///   ① 偏转方向固定为“朝下一航点那一侧”
  ///   ② 从 gate_exit_bias_max_deg 开始向 0 递减，第一个同时满足
  ///      「门前点可全向旋转 + 整段走廊扫掠不压格 + 出门后能规划到目标」
  ///      的角度就采用
  ///   ③ 全都不过就退回 0°（纯沿门法向）
  /// 为什么优先取最大角：角度越大，出门后需要再转的角度越小，
  /// 在窄走廊里留给 MPPI 的转弯空间越大。
  bool chooseTraverseYaw(const Gate & g, GatePlan & p, double goal_x, double goal_y,
    double goal_yaw, std::string & why)
  {
    const double to_goal = std::atan2(goal_y - g.y, goal_x - g.x);
    const double side = (normalizeAngle(to_goal - g.yaw) >= 0.0) ? 1.0 : -1.0;

    struct Cand { double bias; double trav; };
    std::vector<Cand> cands;
    for (double b = gate_exit_bias_max_deg_; b > 0.01; b -= 2.5) {
      cands.push_back({b, normalizeAngle(g.yaw + side * b * M_PI / 180.0)});
    }
    cands.push_back({0.0, g.yaw});

    std::string last_why = "未尝试";
    for (const auto & cd : cands) {
      const double c2 = std::cos(cd.trav), s2 = std::sin(cd.trav);
      const double px = p.cx - p.d_pre * c2;
      const double py = p.cy - p.d_pre * s2;
      std::string r;
      if (!fullRotationSafe(px, py, r)) {
        last_why = "门前点不可全向旋转: " + r;
        continue;
      }
      // ★ 用带 ±横偏容差的走廊校验 ★
      //   只用中心线会选出"账面过得去、实车一偏就压格"的角度
      //   （实测 25° 时北框只剩 3 mm，实车偏 4.3 cm 就直接失败）
      if (!corridorSweepSafeBand(px, py, cd.trav, 0.0, p.d_pre + p.d_post,
          gate_lateral_tolerance_m_, r))
      {
        last_why = "穿门扫掠不通过: " + r;
        continue;
      }
      // 出门后必须还能规划到目标，否则偏转没意义
      const double qx = p.cx + p.d_post * c2;
      const double qy = p.cy + p.d_post * s2;
      nav_msgs::msg::Path chk;
      if (!planFromPose(qx, qy, cd.trav, goal_x, goal_y, goal_yaw, chk)) {
        last_why = "出门后规划失败（偏转太大，转不回来）";
        continue;
      }
      p.trav_yaw = cd.trav;
      p.trav_bias_deg = cd.bias * side;
      p.pre_x = px;
      p.pre_y = py;
      p.post_x = qx;
      p.post_y = qy;
      p.rot_note = r;
      p.note = r;
      char buf[224];
      std::snprintf(buf, sizeof(buf),
        "穿门预转角 %+.1f°（朝目标侧 %.0f°）；出门后剩余需转 %.1f°",
        p.trav_bias_deg, to_goal * 180.0 / M_PI,
        std::abs(normalizeAngle(to_goal - cd.trav)) * 180.0 / M_PI);
      why = buf;
      return true;
    }
    why = "所有预转角都不可行（最后原因: " + last_why + "）";
    return false;
  }

  /// 计算一次完整的过门方案（纯几何 + 代价图，不动车）。
  /// ① 实测通道 -> ② 居中 -> ③ 选穿门朝向（带预转角，向目标侧）
  /// -> ④ 门前点/门后点 -> ⑤ 门前点全向旋转 + 整段走廊扫掠
  bool computeGatePlan(const Gate & g, double goal_x, double goal_y, double goal_yaw,
    GatePlan & p, std::string & why)
  {
    if (!measureGatePassage(g, p.pos_free, p.neg_free, why)) {
      return false;
    }
    bodyHalfExtents(p.half_len, p.half_wid);
    const double passage = p.pos_free + p.neg_free;
    const double need_w = 2.0 * p.half_wid + 2.0 * gate_min_margin_m_;
    const double margin = std::min(p.pos_free, p.neg_free) - p.half_wid;
    RCLCPP_INFO(get_logger(),
      "[过门] %s 通道(代价图实测): 正向 %.3f m + 反向 %.3f m = %.3f m；"
      "车体宽 %.3f m ⇒ 单侧最小余量 %.3f m（要求 >= %.3f m）",
      g.name.c_str(), p.pos_free, p.neg_free, passage, 2.0 * p.half_wid, margin,
      gate_min_margin_m_);
    if (passage < need_w || margin < gate_min_margin_m_) {
      char buf[256];
      std::snprintf(buf, sizeof(buf),
        "%s 通道太窄: 需要 %.3f m（车体 %.3f + 两侧各 %.3f），"
        "代价图只有 %.3f m，缺 %.3f m。按方案要求停车报告，不盲目尝试。",
        g.name.c_str(), need_w, 2.0 * p.half_wid, gate_min_margin_m_, passage,
        need_w - passage);
      why = buf;
      return false;
    }

    // 居中：把车心放到通道中点（这一步才是"不再偏左 12.5 cm"的关键）
    p.off = 0.5 * (p.pos_free - p.neg_free) + gate_lateral_bias_m_;
    const double c = std::cos(g.yaw), s = std::sin(g.yaw);
    const double tx = -s, ty = c;
    p.cx = g.x + p.off * tx;
    p.cy = g.y + p.off * ty;
    const double d_min = p.half_len + 0.5 * gate_frame_thickness_m_ + gate_pre_gap_m_;
    // 门后点：车尾必须越过门框（half_len + 框厚/2 + post_gap），
    // 再加上 Nav2 到点容差余量，避免"差 8cm 就判失败"。
    p.d_post = p.half_len + 0.5 * gate_frame_thickness_m_ +
      gate_post_gap_m_ + gate_post_extra_m_;

    // 门前点基准距离：车头与门框内表面留 gate_pre_gap_m
    p.d_pre = d_min;
    p.pre_x = p.cx - d_min * c;
    p.pre_y = p.cy - d_min * s;
    p.trav_yaw = g.yaw;
    p.trav_bias_deg = 0.0;

    // ★ 2026-10-26：先定「穿门朝向」，再校验门前点与整段扫掠 ★
    //   之前是先定门前点（沿门法向），再单独校验；现在因为要带预转角，
    //   门前点位置会随穿门朝向一起变化，所以合并到 chooseTraverseYaw() 里。
    if (!chooseTraverseYaw(g, p, goal_x, goal_y, goal_yaw, why)) {
      RCLCPP_WARN(get_logger(),
        "[过门] %s 无法确定穿门朝向: %s —— 退回沿门法向 %.1f° 直行",
        g.name.c_str(), why.c_str(), g.yaw * 180.0 / M_PI);
      p.trav_yaw = g.yaw;
      p.trav_bias_deg = 0.0;
      p.pre_x = p.cx - d_min * c;
      p.pre_y = p.cy - d_min * s;
      p.post_x = p.cx + p.d_post * c;
      p.post_y = p.cy + p.d_post * s;
      std::string r;
      if (fullRotationSafe(p.pre_x, p.pre_y, r)) {
        p.rot_note = r;
      } else {
        p.rot_note = "（未通过）" + r;
      }
      if (corridorSweepSafe(p.pre_x, p.pre_y, g.yaw, 0.0, p.d_pre + p.d_post, r)) {
        p.note = r;
      } else {
        p.note = "（未通过）" + r;
      }
    }

    RCLCPP_INFO(get_logger(),
      "[过门] %s 计划: 通道横移 %+.3f m ⇒ 对准线过 (%.3f, %.3f)，门法向 %.1f°",
      g.name.c_str(), p.off, p.cx, p.cy, g.yaw * 180.0 / M_PI);
    RCLCPP_INFO(get_logger(),
      "[过门]   穿门朝向 %.1f°（相对法向 %+.1f°），门前点 (%.3f, %.3f) 距门心 %.3f m，"
      "门后点 (%.3f, %.3f) 距门心 %.3f m",
      p.trav_yaw * 180.0 / M_PI, p.trav_bias_deg,
      p.pre_x, p.pre_y, p.d_pre, p.post_x, p.post_y, p.d_post);
    RCLCPP_INFO(get_logger(), "[过门]   门前点准入: %s", p.rot_note.c_str());
    RCLCPP_INFO(get_logger(), "[过门]   穿门走廊: %s", p.note.c_str());
    return true;
  }

  // ============================================================
  // 2026-10-26 第四轮现场要求：删掉「到门口再对正」，直接按规划路径开过去
  // ------------------------------------------------------------
  //  用户原话：“把到门口再对正给删除了，直接就按路径规划出去。”
  //  即不再执行「停车 → 原地转到门法向 → 沿直线穿门 → 车尾补挪」，
  //  而是让 Nav2 从当前位置一次性规划到真实航点，车沿那条曲线穿门、
  //  出门后继续按曲线转弯 —— 转弯从门洞里就开始，不会等出门才开始。
  //
  //  本函数只做【不拦车的体检】，任何异常都只打 WARN：
  //    ① 门几何：通道净宽、横向中心、单侧余量
  //    ② 实际规划路径穿门处的横向偏差（相对实测通道中心）
  //    ③ 门附近区域内，车体轮廓点（含四条边）碰到的最高代价值
  //  这样既能立刻看出"规划线是否又贴到门框"，又不会因为 2 cm 的
  //  保守余量把一次本来能过的穿越判死（上一轮就是这么失败的）。
  // ============================================================
  void checkGateLegDirect(const Gate & g, const Waypoint & wp, size_t idx, size_t total)
  {
    const double gx = wp.pose.pose.position.x;
    const double gy = wp.pose.pose.position.y;
    const double gyaw = quaternionToYaw(wp.pose.pose.orientation);
    const double c = std::cos(g.yaw), s = std::sin(g.yaw);

    double half_len = 0.0, half_wid = 0.0;
    bodyHalfExtents(half_len, half_wid);

    // ---- ① 门几何体检 ----
    double pos_free = 0.0, neg_free = 0.0, center = 0.0;
    std::string why;
    if (measureGatePassage(g, pos_free, neg_free, why)) {
      const double width = pos_free + neg_free;
      center = 0.5 * (pos_free - neg_free);
      const double margin = 0.5 * width - half_wid;
      RCLCPP_INFO(get_logger(),
        "[过门·直行] 航点 %zu/%zu (%s) 经过门[%s]: 通道 %.3f m（+%.3f/-%.3f），"
        "实测中心 %+.3f，车体半宽 %.3f ⇒ 单侧余量 %.3f m",
        idx, total, wp.name.c_str(), g.name.c_str(), width, pos_free, neg_free,
        center, half_wid, margin);
      if (margin < gate_min_margin_m_) {
        RCLCPP_WARN(get_logger(),
          "[过门·直行] 门[%s] 单侧余量 %.3f m 小于阈值 %.3f m —— "
          "直行模式不拦，但请确认门确实开到位（地图上的门洞通常比真实门窄 5~10 cm）",
          g.name.c_str(), margin, gate_min_margin_m_);
      }
    } else {
      RCLCPP_WARN(get_logger(),
        "[过门·直行] 门[%s] 通道量不出来（%s），跳过几何体检",
        g.name.c_str(), why.c_str());
    }

    // ---- ②③ 用真实规划器取路径，再看穿门处 ----
    nav_msgs::msg::Path path;
    if (!planFromPose(last_cur_x_, last_cur_y_, last_cur_yaw_, gx, gy, gyaw, path)) {
      RCLCPP_WARN(get_logger(),
        "[过门·直行] 航点 %zu/%zu 无法用规划器预演本段（DUBIN 朝向受限？）—— "
        "不拦车，交给正式导航自行处理", idx, total);
      return;
    }
    if (path.poses.size() < 2) {
      RCLCPP_WARN(get_logger(), "[过门·直行] 规划器返回空路径，跳过体检");
      return;
    }

    double total_len = 0.0;
    for (size_t k = 1; k < path.poses.size(); ++k) {
      total_len += std::hypot(
        path.poses[k].pose.position.x - path.poses[k - 1].pose.position.x,
        path.poses[k].pose.position.y - path.poses[k - 1].pose.position.y);
    }

    // 门附近区域：沿法向 |lon| <= 半框宽 + 半个框厚 + 0.30
    const double zone = half_len + 0.5 * gate_frame_thickness_m_ + 0.30;
    const auto outline = footprintOutline(0.02);
    double best_abs_lon = 1e9, t_at = 0.0, yaw_at = 0.0;
    int worst_cost = 0;
    int unknown_hits = 0;
    double worst_x = 0.0, worst_y = 0.0;
    bool in_gate = false;

    for (const auto & ps : path.poses) {
      const double px = ps.pose.position.x;
      const double py = ps.pose.position.y;
      const double lon = (px - g.x) * c + (py - g.y) * s;
      if (std::abs(lon) > zone) {
        continue;
      }
      in_gate = true;
      const double lat = -(px - g.x) * s + (py - g.y) * c;
      const double pyaw = quaternionToYaw(ps.pose.orientation);
      if (std::abs(lon) < std::abs(best_abs_lon)) {
        best_abs_lon = lon;
        t_at = lat;
        yaw_at = pyaw;
      }
      for (const auto & lp : outline) {
        const double wx = px + lp.x * std::cos(pyaw) - lp.y * std::sin(pyaw);
        const double wy = py + lp.x * std::sin(pyaw) + lp.y * std::cos(pyaw);
        const int cs = costAt(wx, wy);
        if (cs == -1) {
          ++unknown_hits;      // 车体轮廓超出已知地图：通常是门框边缘/地图缺失
          continue;
        }
        if (cs > worst_cost) {
          worst_cost = cs;
          worst_x = wx;
          worst_y = wy;
        }
      }
    }

    if (!in_gate) {
      RCLCPP_WARN(get_logger(),
        "[过门·直行] 规划路径没有进入门[%s] 附近区域（可能绕路了），跳过穿门体检",
        g.name.c_str());
      return;
    }

    const double dev = t_at - center;
    RCLCPP_INFO(get_logger(),
      "[过门·直行] 规划路径 %.2f m；穿门处 横向 t=%+.3f m（实测中心 %+.3f，偏差 %+.3f）、"
      "朝向 %.1f°（相对法向 %+.1f°）",
      total_len, t_at, center, dev,
      yaw_at * 180.0 / M_PI, normalizeAngle(yaw_at - g.yaw) * 180.0 / M_PI);

    if (worst_cost >= 100) {
      RCLCPP_WARN(get_logger(),
        "[过门·直行] ⚠ 门区内车体轮廓最高 cost=%d（LETHAL）在 (%.3f, %.3f) —— "
        "规划线已经压到门框，实车大概率会蹭。直行模式不拦车，"
        "如需强制模式请加 -p gate_align_enable:=true，"
        "或现场用 -p gate_lateral_bias_m:=%+.3f 平移规划线",
        worst_cost, worst_x, worst_y, -dev);
    } else if (worst_cost >= 99) {
      RCLCPP_WARN(get_logger(),
        "[过门·直行] 门区内车体轮廓最高 cost=%d（INSCRIBED 内切带）—— "
        "车体一半以上进膨胀带但还没压格，注意观察", worst_cost);
    } else {
      RCLCPP_INFO(get_logger(),
        "[过门·直行] 门区内车体轮廓最高 cost=%d ⇒ 规划线不碰门框，直接按此路径开出去",
        worst_cost);
    }
    if (unknown_hits > 0) {
      RCLCPP_WARN(get_logger(),
        "[过门·直行] 门区内有 %d 个车体轮廓点落在未知格上 —— "
        "通常意味着地图该处缺失（门梁/门套没建进去），或定位偏了",
        unknown_hits);
    }
    if (std::abs(dev) > gate_lateral_tolerance_m_) {
      RCLCPP_WARN(get_logger(),
        "[过门·直行] 横向偏差 %+.3f m 超过 %.3f m —— 只是提示，不拦车。"
        "若要拉回中心：-p gate_lateral_bias_m:=%+.3f",
        dev, gate_lateral_tolerance_m_, -dev);
    }
  }

  /// 执行一次完整的过门动作：门外对准 → 原地转正 → 直行穿门 → 车尾清空确认。
  /// 全过程任何一步不满足就停车报告，不盲目尝试。
  /// ⚠ 2026-10-26 起默认【不再使用】：只有 -p gate_align_enable:=true 才会走这里。
  bool transitGate(const Gate & g, const Waypoint & wp, size_t idx, size_t total)
  {
    GatePlan p;
    std::string why;
    const double gx = wp.pose.pose.position.x;
    const double gy = wp.pose.pose.position.y;
    const double gyaw = quaternionToYaw(wp.pose.pose.orientation);
    if (!computeGatePlan(g, gx, gy, gyaw, p, why)) {
      RCLCPP_ERROR(get_logger(), "[过门] %s 方案不可行: %s", g.name.c_str(), why.c_str());
      publishStop();
      return false;
    }
    // c/s 始终是【门法向】的单位向量，用于纵向/横向投影与车尾清空判据；
    // 实际行车方向用 trav_yaw（可能带预转角）。
    const double c = std::cos(g.yaw), s = std::sin(g.yaw);
    const double tc = std::cos(p.trav_yaw), ts = std::sin(p.trav_yaw);
    const double half_len = p.half_len;

    // ============================================================
    // 执行：开到门前点 → 【只在必要时】原地转正 → 带角度穿门
    // ------------------------------------------------------------
    // 2026-10-26 现场要求：不要"非得正对"。只要有横向居中，
    // 带着一定角度按阿克曼开过去就行，不必为了 2° 去 Spin 一次
    // （每次 Spin 都是 0x01→0x04→0x01 三次模式切换，还带 5~10° 过冲）。
    // ============================================================
    const double align_tol = gate_align_tolerance_deg_ * M_PI / 180.0;
    for (int attempt = 1; attempt <= 2; ++attempt) {
      // ------------------------------------------------------------
      // ★ 2026-10-26 修：门前点目标朝向要能"退让" ★
      //   DUBIN 不能倒车，若当前车头与门法向差太多（例如从 WP2 出来时
      //   车头朝南 -96°，而门法向是 0°），直接要求"到门前点且朝 0°"
      //   会算不出可行路径（实测：起点朝 -95° 时 ComputePathToPose 直接
      //   ABORTED；-68°/-46°/-23°/0°/+23° 都正常）。
      //   处理：先按门法向试一次；失败就改成"用当前实际朝向到门前点"，
      //   到位后再原地转正 —— 门前点已通过 fullRotationSafe() 准入，
      //   在那里整圈旋转是安全的。
      // ------------------------------------------------------------
      bool nav_ok = navigateToPoseLenient(makePose(p.pre_x, p.pre_y, p.trav_yaw),
          wp.name + "(门前)", idx, total);
      if (!nav_ok) {
        double cd = 0.0, ce = 0.0, ces = 0.0;
        geometry_msgs::msg::PoseStamped dm;
        const double cur_yaw = getPoseError(dm, cd, ce, ces) ? last_cur_yaw_ : p.trav_yaw;
        RCLCPP_WARN(get_logger(),
          "[过门] 以穿门朝向 %.1f° 作门前点朝向规划失败（DUBIN 转不过来）"
          "→ 改用当前朝向 %.1f° 到门前点，到位后再原地转正",
          p.trav_yaw * 180.0 / M_PI, cur_yaw * 180.0 / M_PI);
        nav_ok = navigateToPoseLenient(makePose(p.pre_x, p.pre_y, cur_yaw),
            wp.name + "(门前·保持朝向)", idx, total);
      }
      if (!nav_ok) {
        return false;
      }

      // 先读一次实际位姿（之前放在旋转之后，导致无法判断"要不要转"）
      double dd = 0.0, ey = 0.0, es = 0.0;
      geometry_msgs::msg::PoseStamped dummy;
      if (!getPoseError(dummy, dd, ey, es)) {
        RCLCPP_ERROR(get_logger(), "[过门] 无法读取门前实际位姿");
        return false;
      }
      const double yaw_dev = std::abs(normalizeAngle(last_cur_yaw_ - p.trav_yaw));
      if (yaw_dev <= align_tol) {
        RCLCPP_INFO(get_logger(),
          "[过门] 与穿门朝向差 %.1f°（允许 %.1f°）→ 不 Spin，直接按阿克曼带角度穿门",
          yaw_dev * 180.0 / M_PI, gate_align_tolerance_deg_);
      } else {
        RCLCPP_INFO(get_logger(),
          "[过门] 与穿门朝向差 %.1f° > 允许 %.1f° → 原地转正一次（目标 %.1f°）",
          yaw_dev * 180.0 / M_PI, gate_align_tolerance_deg_,
          p.trav_yaw * 180.0 / M_PI);
        if (!rotateToYaw(p.trav_yaw, "过门对齐")) {
          RCLCPP_ERROR(get_logger(), "[过门] %s 门前原地转正到穿门朝向失败", g.name.c_str());
          publishStop();
          return false;
        }
        if (!getPoseError(dummy, dd, ey, es)) {
          RCLCPP_ERROR(get_logger(), "[过门] 转正后无法读取位姿");
          return false;
        }
      }

      // 对准检查：相对于「门前点」的位姿偏差（不只看门法向投影，
      // 因为带预转角时门前点本身就偏离了门法向轴线）
      const double d_lon = (last_cur_x_ - p.pre_x) * tc + (last_cur_y_ - p.pre_y) * ts;
      const double d_lat = -(last_cur_x_ - p.pre_x) * ts + (last_cur_y_ - p.pre_y) * tc;
      const double lat = -(last_cur_x_ - g.x) * s + (last_cur_y_ - g.y) * c;
      const double lon = (last_cur_x_ - g.x) * c + (last_cur_y_ - g.y) * s;
      RCLCPP_INFO(get_logger(),
        "[过门] 第 %d 次对准: 实际 (%.3f, %.3f, %.1f°)，距门前点 纵%+.3f/横%+.3f m；"
        "相对门心 法向 s=%.3f m、横向 t=%+.3f m（通道中心 %+.3f）",
        attempt, last_cur_x_, last_cur_y_, last_cur_yaw_ * 180.0 / M_PI,
        d_lon, d_lat, lon, lat, p.off);
      if (std::abs(d_lat) <= gate_lateral_tolerance_m_) {
        // 从【实际位姿】再核一次剩余走廊，避免带着残差硬过。
        // ★ 0.0：因为容差已经在上面的 |d_lat| 检查里用掉了，
        //   这里只需确认"当前这条实际线"本身能走完。
        const double remaining = std::max(0.05, (p.d_post - lon) / std::max(0.3, tc));
        if (!corridorSweepSafe(last_cur_x_, last_cur_y_, p.trav_yaw, 0.0, remaining, why)) {
          if (attempt == 1) {
            // ★ 2026-10-26 修：不再立刻终止 ★
            //   横向偏差在容差内，但实际线扫掠不过（因为规划线余量太小）。
            //   直接终止会浪费一次本来能救回来的机会；
            //   再对准一次（重新开到门前点）通常就能把偏差压到 2~3 cm 内。
            RCLCPP_WARN(get_logger(),
              "[过门] 实际位姿的穿门扫掠不通过（%s）—— 但横向偏差 %.3f m 仍在允许 %.3f m 内，"
              "重新对准一次再试",
              why.c_str(), d_lat, gate_lateral_tolerance_m_);
            continue;
          }
          RCLCPP_ERROR(get_logger(),
            "[过门] 从实际位姿出发的穿门扫掠失败（重试后仍失败）: %s", why.c_str());
          publishStop();
          return false;
        }
        RCLCPP_INFO(get_logger(), "[过门] 实际位姿复核通过: %s", why.c_str());
        break;
      }
      if (attempt == 2) {
        RCLCPP_ERROR(get_logger(),
          "[过门] %s 横向偏差 %.3f m 超过允许 %.3f m（重试后仍超限）—— 停车报告",
          g.name.c_str(), d_lat, gate_lateral_tolerance_m_);
        publishStop();
        return false;
      }
      RCLCPP_WARN(get_logger(), "[过门] 横向偏差超限，重新对准一次");
    }

    // ---- 执行：沿【穿门朝向】直行穿门（带预转角，不是纯法向）----
    if (!navigateToPoseLenient(makePose(p.post_x, p.post_y, p.trav_yaw),
        wp.name + "(穿门)", idx, total))
    {
      return false;
    }

    // ============================================================
    // 复核：车尾必须真的越过门框；不够就【沿法向补挪】，而不是判失败
    // ------------------------------------------------------------
    // 2026-10-26 现场（第一次实车过门）：
    //   穿门其实成功了（横向 t=+0.025 m，朝向 1.4°，比原来偏左 12.5 cm 好得多），
    //   但停在 s=0.587 m ⇒ 车尾 0.212 m，比要求 0.300 m 差 0.088 m，
    //   于是被判定"车尾尚未完全越过门框"→ 整个任务终止。
    // 为什么这是设计缺陷而不是车的问题：
    //   Nav2 的 xy_goal_tolerance=0.08（param_manda.yaml），
    //   即"到达成功"时车心离目标本来就可以差 8 cm；
    //   而我们又把"设计值 d_post"当成硬门限，等于要求必须精确到点。
    // 现改为三层：
    //   ① d_post 目标已额外加 gate_post_extra_m(0.12)，正常误差不会触发；
    //   ② 仍不够时，差多少就往前补挪多少（+12 cm 余量），最多 2 次；
    //   ③ 补挪前先做直行走廊扫掠，前方没空间才停车报告。
    // ============================================================
    const double need_rear = 0.5 * gate_frame_thickness_m_ + gate_post_gap_m_;
    bool rear_ok = false;
    double lon = 0.0, lat = 0.0;
    for (int attempt = 1; attempt <= 3; ++attempt) {
      double dd = 0.0, ey = 0.0, es = 0.0;
      geometry_msgs::msg::PoseStamped dummy;
      if (!getPoseError(dummy, dd, ey, es)) {
        RCLCPP_ERROR(get_logger(), "[过门] 无法读取门后实际位姿");
        return false;
      }
      lon = (last_cur_x_ - g.x) * c + (last_cur_y_ - g.y) * s;
      lat = -(last_cur_x_ - g.x) * s + (last_cur_y_ - g.y) * c;
      const double rear = lon - half_len;
      RCLCPP_INFO(get_logger(),
        "[过门] 门后第 %d 次复核: 车心沿法向 s=%.3f m，车尾 s=%.3f m"
        "（要求 >= %.3f m），横向 t=%+.3f m，朝向 %.1f°",
        attempt, lon, rear, need_rear, lat, last_cur_yaw_ * 180.0 / M_PI);
      if (rear >= need_rear) {
        rear_ok = true;
        break;
      }
      if (attempt == 3) {
        break;
      }
      const double adv = (need_rear - rear) / std::max(0.3, tc) + 0.10;
      if (!corridorSweepSafe(last_cur_x_, last_cur_y_, p.trav_yaw, 0.0, adv + 0.05, why)) {
        RCLCPP_ERROR(get_logger(),
          "[过门] 车尾还差 %.3f m，但继续前移会碰撞（%s）—— "
          "停车报告，不在此处转弯", need_rear - rear, why.c_str());
        publishStop();
        return false;
      }
      RCLCPP_WARN(get_logger(),
        "[过门] 车尾还差 %.3f m（在 Nav2 到点容差范围内）→ 沿穿门朝向 %.1f° 补挪 %.3f m",
        need_rear - rear, p.trav_yaw * 180.0 / M_PI, adv);
      const double nx = last_cur_x_ + adv * tc;
      const double ny = last_cur_y_ + adv * ts;
      if (!navigateToPoseLenient(makePose(nx, ny, p.trav_yaw),
          wp.name + "(补挪)", idx, total))
      {
        return false;
      }
    }
    if (!rear_ok) {
      RCLCPP_ERROR(get_logger(),
        "[过门] 补挪 2 次后车尾仍未越过门框（车尾 s=%.3f m，要求 >= %.3f m，"
        "缺 %.3f m）—— 停车报告，不在此处转弯",
        lon - half_len, need_rear, need_rear - (lon - half_len));
      publishStop();
      return false;
    }
    RCLCPP_INFO(get_logger(),
      "[过门] %s 穿越完成，车尾已清空门框，可以安全转向", g.name.c_str());
    return true;
  }

  // ============================================================
  // 2026-10-23 新增：离站朝向自动评估
  // ============================================================

  /// 用 ComputePathToPose 的 use_start 从「指定位置+指定朝向」规划。
  /// 不移动实车，只让规划器回答"如果车朝这个方向，有没有路"。
  bool planFromPose(double sx, double sy, double syaw,
    double gx, double gy, double gyaw,
    nav_msgs::msg::Path & out_path)
  {
    if (!planner_client_->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_WARN(get_logger(), "compute_path_to_pose 不可用，跳过候选评估");
      return false;
    }

    ComputePathToPose::Goal goal;
    goal.start = makePose(sx, sy, syaw);
    goal.use_start = true;
    goal.goal = makePose(gx, gy, gyaw);
    goal.planner_id = planner_id_;

    auto send_future = planner_client_->async_send_goal(goal);
    if (rclcpp::spin_until_future_complete(
        shared_from_this(), send_future,
        std::chrono::duration<double>(departure_plan_timeout_sec_)) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      return false;
    }
    auto gh = send_future.get();
    if (!gh) {
      return false;
    }

    auto result_future = planner_client_->async_get_result(gh);
    if (rclcpp::spin_until_future_complete(
        shared_from_this(), result_future,
        std::chrono::duration<double>(departure_plan_timeout_sec_)) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      (void)planner_client_->async_cancel_goal(gh);
      return false;
    }
    const auto wrapped = result_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED) {
      return false;
    }
    out_path = wrapped.result->path;
    return !out_path.poses.empty();
  }

  geometry_msgs::msg::PoseStamped makePose(double x, double y, double yaw) const
  {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = frame_id_;
    p.header.stamp = now();
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.position.z = 0.0;
    p.pose.orientation = eulerToQuaternion(0.0, 0.0, yaw);
    return p;
  }

  /// 路径总长
  static double pathLength(const nav_msgs::msg::Path & path)
  {
    double total = 0.0;
    for (size_t i = 1; i < path.poses.size(); ++i) {
      const auto & a = path.poses[i - 1].pose.position;
      const auto & b = path.poses[i].pose.position;
      total += std::hypot(b.x - a.x, b.y - a.y);
    }
    return total;
  }

  /// 路径起始段的最小曲率半径。用前后各 3 个点的切线差分估算。
  /// 返回 std::numeric_limits<double>::infinity() 表示起始段近似直线。
  double minCurvatureRadius(const nav_msgs::msg::Path & path,
    double check_distance) const
  {
    const size_t n = path.poses.size();
    if (n < 7) {
      return std::numeric_limits<double>::infinity();
    }
    std::vector<double> cum(n, 0.0);
    for (size_t i = 1; i < n; ++i) {
      const auto & a = path.poses[i - 1].pose.position;
      const auto & b = path.poses[i].pose.position;
      cum[i] = cum[i - 1] + std::hypot(b.x - a.x, b.y - a.y);
    }

    const auto headingAt = [&](double d) -> double {
        size_t i = 0;
        while (i < n - 1 && cum[i] < d) {
          ++i;
        }
        const size_t lo = (i >= 3) ? i - 3 : 0;
        const size_t hi = std::min(n - 1, i + 3);
        const auto & p1 = path.poses[lo].pose.position;
        const auto & p2 = path.poses[hi].pose.position;
        return std::atan2(p2.y - p1.y, p2.x - p1.x);
      };

    double worst = std::numeric_limits<double>::infinity();
    const double step = 0.20;
    for (double d = step; d < std::min(check_distance, cum[n - 1]); d += step) {
      const double h1 = headingAt(std::max(0.05, d - step * 0.5));
      const double h2 = headingAt(d + step * 0.5);
      const double dh = std::abs(normalizeAngle(h2 - h1));
      if (dh > 1e-6) {
        worst = std::min(worst, step / dh);
      }
    }
    return worst;
  }

  /// 评估离站朝向（起点由调用方显式给定，便于 dry-run 用航点位姿模拟）。
  /// 成功时 out_yaw 为选定的地图绝对朝向。
  /// prefer_yaw / has_prefer：可选“偏好朝向”（= 门法向）。
  ///   本段要穿门时传入，选择策略会优先挑【既可行、又接近门法向】的候选，
  ///   这样车头到达门口时就已基本对着门，不必再额外 Spin 一次。
  bool evaluateDepartureHeadingAt(double cx, double cy, double cyaw,
    double goal_x, double goal_y, double goal_yaw,
    double & out_yaw, std::string & out_reason,
    double prefer_yaw = 0.0, bool has_prefer = false)
  {
    // 解析候选转角列表
    std::vector<double> candidates;
    {
      std::string s = departure_candidate_deg_;
      std::replace(s.begin(), s.end(), ' ', ',');
      std::stringstream ss(s);
      std::string tok;
      while (std::getline(ss, tok, ',')) {
        if (tok.empty()) {
          continue;
        }
        try {
          candidates.push_back(std::stod(tok) * M_PI / 180.0);
        } catch (const std::exception &) {
          // 忽略非法项
        }
      }
    }
    if (candidates.empty()) {
      out_reason = "departure_candidate_deg 解析为空";
      return false;
    }

    // 同时试正负两个方向（0 和 180 只试一次）
    std::vector<double> headings;
    const auto addHeading = [&headings](double h) {
        for (double e : headings) {
          if (std::abs(normalizeAngle(e - h)) < 1e-3) {
            return;   // 去重：避免"当前朝向"被候选 0° 重复加入
          }
        }
        headings.push_back(h);
      };
    addHeading(cyaw);   // 当前朝向本身（可能根本不用转）
    for (double c : candidates) {
      addHeading(normalizeAngle(cyaw + c));
      if (std::abs(c) > 1e-6 && std::abs(std::abs(c) - M_PI) > 1e-6) {
        addHeading(normalizeAngle(cyaw - c));
      }
    }

    struct Option
    {
      double yaw;
      double delta;
      double length;
      double rmin;
      bool needs_spin;
    };
    std::vector<Option> good;
    int planned = 0, fail_plan = 0, fail_curv = 0, fail_sweep = 0;

    RCLCPP_INFO(get_logger(),
      "开始评估离站朝向: 当前位置(%.2f, %.2f, %.1f°), 目标(%.2f, %.2f), 候选 %zu 个",
      cx, cy, cyaw * 180.0 / M_PI, goal_x, goal_y, headings.size());

    // 两级曲率门槛：
    //   safe     = R_min * 1.15  → 低于此值直接淘汰（物理上跟不了）
    //   comfort  = R_min * 2.00  → 达到此值视为"能安稳跟"，优先选用
    const double rmin_safe = min_turning_radius_ * curvature_safety_factor_;
    const double rmin_comfort = min_turning_radius_ * curvature_comfort_factor_;

    for (double h : headings) {
      const double delta = normalizeAngle(h - cyaw);
      const bool needs_spin = std::abs(delta) > departure_angle_threshold_rad_;

      // 1) 如果必须旋转，先查整段扫掠
      if (needs_spin) {
        std::string sweep;
        if (!rotationSweepSafe(cx, cy, cyaw, h, sweep)) {
          ++fail_sweep;
          RCLCPP_INFO(get_logger(),
            "  候选 %+7.1f° (转 %+6.1f°) 淘汰: 旋转空间 %s",
            h * 180.0 / M_PI, delta * 180.0 / M_PI, sweep.c_str());
          continue;
        }
      }

      // 2) 试算规划
      nav_msgs::msg::Path path;
      if (!planFromPose(cx, cy, h, goal_x, goal_y, goal_yaw, path)) {
        ++fail_plan;
        RCLCPP_INFO(get_logger(),
          "  候选 %+7.1f° (转 %+6.1f°) 淘汰: 规划失败",
          h * 180.0 / M_PI, delta * 180.0 / M_PI);
        continue;
      }
      ++planned;

      // 3) 起始段曲率（安全下限）
      const double rmin = minCurvatureRadius(path, curvature_check_distance_m_);
      if (rmin < rmin_safe) {
        ++fail_curv;
        RCLCPP_INFO(get_logger(),
          "  候选 %+7.1f° (转 %+6.1f°) 淘汰: 前 %.1fm 最小曲率半径 %.2f < 安全下限 %.2f",
          h * 180.0 / M_PI, delta * 180.0 / M_PI,
          curvature_check_distance_m_, rmin, rmin_safe);
        continue;
      }

      const double len = pathLength(path);
      RCLCPP_INFO(get_logger(),
        "  候选 %+7.1f° (转 %+6.1f°) 可行: 路径 %.2f m, 前 %.1fm 最小R %.2f m%s",
        h * 180.0 / M_PI, delta * 180.0 / M_PI, len,
        curvature_check_distance_m_, rmin,
        rmin >= rmin_comfort ? " [舒适区]" : " [紧张]");
      good.push_back({h, delta, len, rmin, needs_spin});
    }

    if (good.empty()) {
      out_reason = "无可行离站朝向（规划失败 " + std::to_string(fail_plan) +
        " 个, 曲率超限 " + std::to_string(fail_curv) +
        " 个, 旋转空间不足 " + std::to_string(fail_sweep) + " 个）";
      return false;
    }

    // ---- 选择策略 ----
    // ⓪ 【2026-10-26 新增，最高优先】本段要穿门时，先只保留"离站朝向与门法向
    //    偏差 <= gate_prefer_tol_deg"的可行候选。这样车头离开上一航点时就已经
    //    基本对着门，到门前点不必再 Spin，且路径形状不会被起点朝向带偏。
    //    实测依据：从 WP2 出发，起点朝 0°/-7° 时门口 y=+0.009（居中）；
    //    起点朝 -37° 时门口 y=+0.068；朝 -95° 时直接规划失败。
    // ① 优先只在【舒适区】里挑（曲率 >= 2*R_min），这类路径 MPPI 能安稳跟；
    // ② 长度差 0.5m 以内视为"差不多远"，改用转角更小的（省时间、少一次模式切换）；
    // ③ 舒适区为空才退回全部可行候选，同样规则。
    // 这样避免"为了省 15° 转角去选一条曲率只比极限好 14% 的路径"——
    // 2026-10-23 现场 3→4 就踩过这个坑（R=0.57 vs R=1.38）。
    auto pickFrom = [](std::vector<Option> & pool) -> Option {
        std::sort(pool.begin(), pool.end(), [](const Option & a, const Option & b) {
            if (std::abs(a.length - b.length) > 0.50) {
              return a.length < b.length;
            }
            return std::abs(a.delta) < std::abs(b.delta);
          });
        return pool.front();
      };

    std::vector<Option> prefer;
    if (has_prefer) {
      const double tol = gate_prefer_tol_deg_ * M_PI / 180.0;
      for (const auto & o : good) {
        if (std::abs(normalizeAngle(o.yaw - prefer_yaw)) <= tol) {
          prefer.push_back(o);
        }
      }
      if (!prefer.empty()) {
        RCLCPP_INFO(get_logger(),
          "[离站对齐] 门法向 %.1f° 优先：%zu/%zu 个可行候选在 ±%.0f° 内，"
          "只在其中挑选",
          prefer_yaw * 180.0 / M_PI, prefer.size(), good.size(), gate_prefer_tol_deg_);
        good.swap(prefer);
      } else {
        RCLCPP_WARN(get_logger(),
          "[离站对齐] 门法向 %.1f° ±%.0f° 内没有可行候选（共 %zu 个可行），"
          "退回普通选择策略；过门时可能要多 Spin 一次",
          prefer_yaw * 180.0 / M_PI, gate_prefer_tol_deg_, good.size());
      }
    }

    std::vector<Option> comfort;
    for (const auto & o : good) {
      if (o.rmin >= rmin_comfort) {
        comfort.push_back(o);
      }
    }
    const bool used_comfort = !comfort.empty();
    Option best = used_comfort ? pickFrom(comfort) : pickFrom(good);

    out_yaw = best.yaw;
    char buf[320];
    std::snprintf(buf, sizeof(buf),
      "选中 %+.1f°（转 %+.1f°, %s, %s），路径 %.2f m，前 %.1fm 最小R %.2f m；"
      "候选统计: 规划成功 %d, 曲率淘汰 %d, 空间淘汰 %d, 舒适区 %zu/%zu",
      best.yaw * 180.0 / M_PI, best.delta * 180.0 / M_PI,
      best.needs_spin ? "需旋转" : "无需旋转",
      used_comfort ? "舒适区" : "紧张区(无更优)",
      best.length, curvature_check_distance_m_, best.rmin,
      planned, fail_curv, fail_sweep, comfort.size(), good.size());
    out_reason = buf;
    RCLCPP_INFO(get_logger(), "离站朝向评估结果: %s", out_reason.c_str());
    return true;
  }

  /// 用当前实际位姿作为起点的便捷封装（实车运行时走这个）
  bool evaluateDepartureHeading(double goal_x, double goal_y, double goal_yaw,
    double & out_yaw, std::string & out_reason,
    double prefer_yaw = 0.0, bool has_prefer = false)
  {
    double e_dist = 0.0, e_yaw = 0.0, e_signed = 0.0;
    geometry_msgs::msg::PoseStamped dummy;
    if (!getPoseError(dummy, e_dist, e_yaw, e_signed)) {
      out_reason = "无法读取当前位姿";
      return false;
    }
    return evaluateDepartureHeadingAt(
      last_cur_x_, last_cur_y_, last_cur_yaw_,
      goal_x, goal_y, goal_yaw, out_yaw, out_reason, prefer_yaw, has_prefer);
  }

  // ============================================================
  // 2026-10-23 新增：空跑验证（dry_run）
  // ------------------------------------------------------------
  // 只读：不发 NavigateToPose、不发 Spin、不发布任何速度。
  // 对每一对相邻航点，以「前一个航点的位姿」为起点评估离站决策，
  // 用于在不移动实车的情况下检查地图/代价图/footprint/参数是否自洽。
  // ============================================================
  // 2026-10-28: 通用近距离航段模块（任务层唯一入口）
  // ------------------------------------------------------------
  // 每次准备前往新目标时都调用本函数，输入全部来自【实时数据】：
  //   · 当前实时 TF 位姿（getPoseError 内部读 map->base_footprint）
  //   · 目标位置 + 任务朝向（wp 来自航点文件，不在此处硬编码）
  //   · 距离/朝向阈值（参数化）
  //   · 底盘能力与碰撞检查（由协调器 + 闸门 + 扫掠完成，本层不重复实现）
  //
  // 返回值语义（NearLegOutcome）：
  //   NOT_APPLICABLE —— 距离/朝向不满足 ⇒ 调用方走原导航流程
  //   REJECTED       —— 满足条件但空间/能力拒绝 ⇒ 调用方可回退原流程
  //   SUCCESS        —— 位置 + 最终朝向 + 停稳全部通过
  //   FAILED         —— 执行失败 ⇒ 调用方可回退原流程
  //   CANCELED       —— 取消/急停/接管 ⇒ 调用方必须终止，不得重新导航
  //
  // 职责边界：
  //   任务层（本文件）只做流程选择与验收；
  //   位姿控制由 crab_to_pose 完成；
  //   模式切换与 CAN 帧由底盘桥完成。
  //   本文件不发任何 CAN 帧，也不直接发横移速度。
  // ============================================================
  waypoint_nav::NearBranchDecision decideNearLegFor(
    const geometry_msgs::msg::PoseStamped & target_pose,
    bool * pose_ok_out)
  {
    double dist = 0.0;
    double yaw_err = 0.0;
    double signed_yaw_err = 0.0;
    const bool pose_ok = getPoseError(target_pose, dist, yaw_err, signed_yaw_err);
    if (pose_ok_out) {
      *pose_ok_out = pose_ok;
    }

    waypoint_nav::NearBranchConfig cfg;
    cfg.enabled = near_crab_enable_ && multimode_enable_;
    cfg.max_dist_m = near_crab_max_dist_m_;
    cfg.yaw_tol_deg = near_crab_yaw_tol_deg_;
    cfg.pos_tol_m = near_crab_pos_tol_m_;

    // 朝向差由【实时 yaw】与【任务 yaw】现算并归一化
    return waypoint_nav::decideNearBranch(
      cfg, dist, yaw_err * 180.0 / M_PI, pose_ok);
  }

  /// 统一近距离航段入口。返回结果含义见上方 NearLegOutcome 说明。
  waypoint_nav::NearLegOutcome runNearLeg(
    const Waypoint & wp, double target_yaw, size_t index, size_t total)
  {
    // ★ 2026-12-03：每个航点的近距离链路开始时复位末端锁。
    //   若本链路 REJECTED 而回退到 Nav2，必须允许“远距导航”这段正常工作；
    //   一旦进入末端接管，runWaypointFinalAcceptance 会重新上锁。
    terminal_phase_locked_ = false;
    bool pose_ok = false;
    const auto dec = decideNearLegFor(wp.pose, &pose_ok);

    if (near_crab_enable_ && multimode_enable_ &&
      (!pose_ok || !std::isfinite(dec.dist_m) || dec.dist_m < 0.0 ||
       !std::isfinite(dec.yaw_diff_deg))) {
      RCLCPP_ERROR(get_logger(), "[近距离] 位姿/距离无效，停止任务，不据此回退原导航");
      return waypoint_nav::NearLegOutcome::FAILED;
    }

    switch (dec.branch) {
      case waypoint_nav::NearBranch::DISABLED:
      case waypoint_nav::NearBranch::FAR_ORIGINAL:
        RCLCPP_INFO(get_logger(),
          "[近距离] 航点 %zu/%zu (%s): %s",
          index, total, wp.name.c_str(), dec.reason.c_str());
        return waypoint_nav::NearLegOutcome::NOT_APPLICABLE;
      default:
        break;
    }

    RCLCPP_INFO(get_logger(),
      "[近距离] 航点 %zu/%zu (%s): %s | 分支=%s | 当前(%.3f,%.3f,%.1f°) "
      "task_yaw=%.1f°",
      index, total, wp.name.c_str(), dec.reason.c_str(),
      waypoint_nav::nearBranchName(dec.branch),
      last_cur_x_, last_cur_y_, last_cur_yaw_ * 180.0 / M_PI,
      target_yaw * 180.0 / M_PI);

    if (!multimode_client_) {
      RCLCPP_ERROR(get_logger(),
        "[近距离] 航点 %zu/%zu (%s): 多模式动作客户端未初始化"
        "（multimode_enable=true 但节点未创建客户端）⇒ 回退原导航流程",
        index, total, wp.name.c_str());
      return waypoint_nav::NearLegOutcome::REJECTED;
    }

    const auto leg = executeLegGoal(
      wp.pose, target_yaw, multimode_allow_crab_, wp.name, index, total);
    const auto outcome = leg.outcome;

    if (outcome == waypoint_nav::NearLegOutcome::SUCCESS) {
      // ============================================================
      // ★ 2026-12-02：近距离成功后也必须走统一的末端两阶段验收
      // ------------------------------------------------------------
      // 协调器报成功只代表它自己的动作序列完成；本节点仍要独立确认：
      //   · 底盘已停稳、已回 0x01、owner=NONE（执行权已交还）；
      //   · XY ≤ 3cm、|yaw| ≤ 3°；
      //   · 若旋转后 XY 漂移，只做有限次安全蟹行，不用阿克曼绕行修 yaw。
      // 这样“阿克曼路径”和“蟹行路径”不会出现两套最终验收口径。
      // ============================================================
      if (!chassisAtRestForVerify()) {
        RCLCPP_WARN(get_logger(),
          "[近距离] 航点 %zu/%zu (%s): 协调器报成功，但底盘尚未确认停稳/回 0x01"
          " ⇒ 停止任务（不在运动中做位姿核验）",
          index, total, wp.name.c_str());
        return waypoint_nav::NearLegOutcome::FAILED;
      }
      if (!runWaypointFinalAcceptance(wp.pose, wp.name, index, total)) {
        RCLCPP_WARN(get_logger(),
          "[近距离] 航点 %zu/%zu (%s): 协调器报成功，但末端统一验收未通过"
          "（XY≤%.3f m 且 |yaw|≤%.2f°）"
          " ⇒ 停止任务，不以验收失败自动触发重新导航",
          index, total, wp.name.c_str(),
          position_tolerance_m_, yaw_tolerance_rad_ * 180.0 / M_PI);
        return waypoint_nav::NearLegOutcome::FAILED;
      }
      return waypoint_nav::NearLegOutcome::SUCCESS;
    }

    // ============================================================
    // ★ 2026-12-02：协调器只因“最终容差异常”而失败时，允许一次
    //   末端两阶段补救（仍然只做安全蟹行/安全旋转，绝不回退阿克曼）。
    // ------------------------------------------------------------
    // 典型场景：先旋转到 task_yaw，再蟹行；蟹行收尾把 yaw 带偏 4°，
    // 协调器按 3° 严格验收判 ERR_NAV_FAILED，但车已经停稳并交还执行权。
    // 此时若直接终止，会漏掉任务书要求的“旋转后复检 + 有限次蟹行”。
    // 只有同时满足以下条件才补救：
    //   · 结果码明确是 ERR_FINAL_TOLERANCE，或根因是蟹行 ERR_NO_PROGRESS
    //     且最新实测 XY 已在最终 3cm 内；
    //   · 底盘已停稳且执行权已交还（chassisAtRestForVerify）。
    // 其他失败（碰撞、超时、轮角、未停稳、取消/急停）一律不补救。
    // ============================================================
    if (canRecoverLegFailureAtWaypoint(
        leg, wp.pose, "近距离航段最终容差复核"))
    {
      RCLCPP_WARN(get_logger(),
        "[近距离] 航点 %zu/%zu (%s): 明确的末端容差异常"
        "（code=%u source=%u cause=%u: %s），且已确认停稳/交接 ⇒ "
        "进入公共末端验收",
        index, total, wp.name.c_str(), leg.code, leg.failure_source,
        leg.cause_code, leg.message.c_str());
      if (runWaypointFinalAcceptance(wp.pose, wp.name, index, total)) {
        return waypoint_nav::NearLegOutcome::SUCCESS;
      }
      RCLCPP_ERROR(get_logger(),
        "[近距离] 航点 %zu/%zu (%s): 公共末端验收仍未通过 ⇒ 终止",
        index, total, wp.name.c_str());
      return waypoint_nav::NearLegOutcome::FAILED;
    }

    if (waypoint_nav::outcomeIsTerminal(outcome)) {
      // Cancellation, emergency stop and execution failures terminate this task.
      // 绝不在这种状态下再发导航目标。
      publishStop();
      RCLCPP_ERROR(get_logger(),
        "[近距离] 航点 %zu/%zu (%s): %s ⇒ 停车并终止本条任务，"
        "不触发重新导航",
        index, total, wp.name.c_str(),
        waypoint_nav::nearLegOutcomeName(outcome));
      return outcome;
    }

    // REJECTED only: the caller must verify actual stop and ownership handoff before fallback.
    publishStop();
    RCLCPP_WARN(get_logger(),
      "[近距离] 航点 %zu/%zu (%s): %s"
      "（具体类别见上方 [近距离失败]/[LEG]/[CRAB-READY] 日志）"
      " ⇒ 回退原有导航流程",
      index, total, wp.name.c_str(),
      waypoint_nav::nearLegOutcomeName(outcome));
    return outcome;
  }

  // ============================================================
  // 把协调器返回的错误码/消息归类成现场能直接对号入座的类别
  // ------------------------------------------------------------
  // 只用于日志展示，不改变任何执行语义。
  // 目的：不让"底盘未开放 / 轮角不足 / 旋转受阻 / 平移受阻 / 执行失败"
  //       全部被笼统写成"规划失败" —— 这五类的处理动作完全不同。
  // ============================================================
  static const char * classifyLegFailure(uint8_t code, const std::string & msg)
  {
    using R = manda_motion_interfaces::action::ExecuteLeg::Result;
    const bool has_rot = msg.find("旋转扫掠") != std::string::npos;
    const bool has_tra = msg.find("平移扫掠") != std::string::npos;
    const bool has_cone =
      msg.find("方向锥") != std::string::npos ||
      msg.find("所需轮角") != std::string::npos;
    const bool has_ready =
      msg.find("拒绝执行横移") != std::string::npos ||
      msg.find("未开放") != std::string::npos ||
      msg.find("未标定") != std::string::npos ||
      msg.find("未经实车标定") != std::string::npos;

    switch (code) {
      case R::ERR_INVALID_GOAL:
        return "目标非法";
      case R::ERR_NO_CANDIDATE:
        if (has_cone) {return "轮角能力不足";}
        if (has_rot) {return "起点旋转受阻";}
        if (has_tra) {return "平移路径受阻";}
        return "近距离方案不可行（空间/方向不满足）";
      case R::ERR_CRAB_FAILED:
        if (has_ready) {return "底盘未就绪或蟹形能力未开放";}
        if (has_cone) {return "轮角能力不足";}
        return "横移执行失败";
      case R::ERR_ROTATE_FAILED:
        return "起点旋转执行失败";
      case R::ERR_NAV_FAILED:
        return "导航执行失败";
      case R::ERR_TIMEOUT:
        return "超时";
      case R::ERR_CANCELED:
        return "已取消";
      case R::ERR_ESTOP:
        return "急停/人工接管";
      case R::ERR_START_UNPLANNABLE:
        return "无法读取真实位姿";
      case R::ERR_NAV_STALLED:
        return "阿克曼途中卡住";
      case R::SUCCESS:
        return "成功";
      default:
        return "执行失败";
    }
  }

  // ============================================================
  // 2026-10-26: 交给多模式协调器执行一段
  // ------------------------------------------------------------
  // 只做"提交目标 + 打印反馈/结果"，不在本节点做任何速度或模式决策。
  // 运动执行权由底盘桥仲裁：协调器会用 CrabToPose / Nav2 动作，
  // 本节点不会同时向 /cmd_vel 发布任何东西。
  //
  // 2026-10-28: 返回值从 bool 改为 NearLegOutcome。
  //   只有把"取消/急停"与"执行失败"区分开，任务层才能做到
  //   "取消不得触发重新导航"。
  // ============================================================
  struct LegCallResult
  {
    waypoint_nav::NearLegOutcome outcome{waypoint_nav::NearLegOutcome::FAILED};
    uint8_t code{255};
    uint8_t failure_source{ExecuteLeg::Result::FAILURE_SOURCE_NONE};
    uint8_t cause_code{255};
    std::string message;
  };

  bool canRecoverLegFailureAtWaypoint(
    const LegCallResult & leg,
    const geometry_msgs::msg::PoseStamped & target,
    const char * stage)
  {
    const bool explicit_tolerance =
      leg.outcome == waypoint_nav::NearLegOutcome::FAILED &&
      leg.code == ExecuteLeg::Result::ERR_FINAL_TOLERANCE;
    const bool crab_no_progress =
      leg.outcome == waypoint_nav::NearLegOutcome::FAILED &&
      leg.failure_source == ExecuteLeg::Result::FAILURE_SOURCE_CRAB_TO_POSE &&
      leg.cause_code == CrabToPose::Result::ERR_NO_PROGRESS;
    if (!explicit_tolerance && !crab_no_progress) {
      return false;
    }

    const bool safe_handoff_ready =
      chassisAtRestForVerify() && motionGuardStatusReady();
    if (!safe_handoff_ready) {
      RCLCPP_ERROR(get_logger(),
        "[%s] 容差异常恢复要求 motion_guard 明确 READY，当前状态不满足",
        stage);
      return false;
    }
    bool final_xy_accepted = false;
    if (crab_no_progress) {
      double xy_err = 0.0;
      double yaw_err_deg = 0.0;
      if (!measureFreshTerminalError(target, xy_err, yaw_err_deg, stage)) {
        return false;
      }
      final_xy_accepted = xy_err <= kTerminalXyToleranceM;
    }
    return waypoint_nav::mayRecoverCrabToleranceFailure(
      leg.outcome, leg.code, leg.failure_source, leg.cause_code,
      ExecuteLeg::Result::ERR_FINAL_TOLERANCE,
      ExecuteLeg::Result::FAILURE_SOURCE_CRAB_TO_POSE,
      CrabToPose::Result::ERR_NO_PROGRESS,
      safe_handoff_ready, final_xy_accepted);
  }

  /// 发送一个 /execute_leg 目标（通用入口）。
  /// 既服务普通近距段，也服务末端“仅旋转”阶段（target + task_yaw 可分别指定）。
  LegCallResult executeLegGoal(
    const geometry_msgs::msg::PoseStamped & target,
    double task_yaw,
    bool allow_crab,
    const std::string & tag,
    size_t index,
    size_t total)
  {
    using waypoint_nav::NearLegOutcome;
    LegCallResult out;
    out.outcome = NearLegOutcome::FAILED;

    if (!multimode_client_) {
      RCLCPP_ERROR(get_logger(), "多模式动作客户端未初始化");
      out.outcome = NearLegOutcome::REJECTED;
      out.message = "多模式动作客户端未初始化";
      return out;
    }
    if (!multimode_client_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(get_logger(),
        "多模式协调器动作 %s 不可用（manda_multimode_navigation 未启动？）",
        multimode_action_name_.c_str());
      out.outcome = NearLegOutcome::REJECTED;
      out.message = "多模式协调器动作不可用";
      return out;
    }

    ExecuteLeg::Goal goal;
    goal.target = target;
    goal.target.header.frame_id = frame_id_;
    goal.target.header.stamp = now();
    goal.task_yaw = task_yaw;
    goal.max_speed = 0.0;   // 用协调器默认（参数化）
    goal.timeout_sec = multimode_timeout_sec_;
    goal.allow_crab = allow_crab;

    // 审计日志：把实际下发的目标字段打出来，便于核对
    // "launch 参数 → 航点节点 → 动作目标" 这条链路真的通了。
    RCLCPP_INFO(get_logger(),
      "[多模式:%s] 发送目标 → %s | 航点 %zu/%zu pos(%.3f,%.3f) task_yaw=%.1f° "
      "allow_crab=%d timeout=%.1fs",
      tag.c_str(), multimode_action_name_.c_str(), index, total,
      goal.target.pose.position.x, goal.target.pose.position.y,
      goal.task_yaw * 180.0 / M_PI,
      static_cast<int>(goal.allow_crab),
      goal.timeout_sec);

    auto options = rclcpp_action::Client<ExecuteLeg>::SendGoalOptions();
    options.feedback_callback =
      [this, index, total](auto, const std::shared_ptr<const ExecuteLeg::Feedback> fb) {
        RCLCPP_INFO(get_logger(),
          "[多模式] 航点 %zu/%zu %s 候选#%d 动作 %d/%d 进度 %.0f%% %s",
          index, total, fb->phase.c_str(), fb->candidate_id,
          fb->actions_done, fb->actions_total, fb->progress * 100.0,
          fb->action_sequence.c_str());
      };

    auto goal_future = multimode_client_->async_send_goal(goal, options);
    if (rclcpp::spin_until_future_complete(
        shared_from_this(), goal_future, std::chrono::seconds(goal_response_timeout_sec_)) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      RCLCPP_ERROR(get_logger(), "多模式目标响应超时，提交取消并终止任务，不另发 Nav2");
      // The server may have accepted the goal even if its response was delayed.
      auto cancel = multimode_client_->async_cancel_all_goals();
      rclcpp::spin_until_future_complete(shared_from_this(), cancel, std::chrono::seconds(15));
      out.outcome = NearLegOutcome::FAILED;
      out.message = "多模式目标响应超时";
      return out;
    }
    auto handle = goal_future.get();
    if (!handle) {
      RCLCPP_ERROR(get_logger(), "多模式目标被拒绝");
      out.outcome = NearLegOutcome::REJECTED;
      out.message = "多模式目标被拒绝";
      return out;
    }

    auto result_future = multimode_client_->async_get_result(handle);
    const auto rc = rclcpp::spin_until_future_complete(
      shared_from_this(), result_future,
      std::chrono::seconds(static_cast<int>(multimode_timeout_sec_) + 60));
    if (rc != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "多模式执行超时/中断");
      multimode_client_->async_cancel_goal(handle);
      rclcpp::spin_until_future_complete(
        shared_from_this(), result_future, std::chrono::seconds(15));
      // Allow the independent 8 s mode handoff plus stop/service response time.
      // Execution status/ownership is uncertain: stop this task, never start Nav2.
      out.outcome = NearLegOutcome::FAILED;
      out.message = "多模式执行超时/中断";
      return out;
    }
    const auto wrapped = result_future.get();
    static_assert(ExecuteLeg::Result::SUCCESS == 0 &&
      ExecuteLeg::Result::ERR_CANCELED == 7 && ExecuteLeg::Result::ERR_ESTOP == 8,
      "ExecuteLeg result codes changed; update near_branch classifier");
    out.code = wrapped.result ? wrapped.result->result_code : 255;
    out.failure_source = wrapped.result ?
      wrapped.result->failure_source : ExecuteLeg::Result::FAILURE_SOURCE_NONE;
    out.cause_code = wrapped.result ? wrapped.result->cause_code : 255;
    out.message = wrapped.result ? wrapped.result->message : "无结果，禁止报成功";
    out.outcome = waypoint_nav::classifyExecuteLegResult(
      wrapped.code == rclcpp_action::ResultCode::SUCCEEDED,
      wrapped.code == rclcpp_action::ResultCode::ABORTED,
      wrapped.code == rclcpp_action::ResultCode::CANCELED,
      static_cast<bool>(wrapped.result),
      out.code,
      ExecuteLeg::Result::ERR_NO_CANDIDATE);
    if (out.outcome != NearLegOutcome::SUCCESS) {
      RCLCPP_ERROR(get_logger(),
        "[多模式:%s] 未成功: action_status=%d result=%s code=%u "
        "source=%u cause=%u outcome=%s | %s",
        tag.c_str(), static_cast<int>(wrapped.code),
        wrapped.result ? "存在" : "缺失", out.code,
        out.failure_source, out.cause_code,
        waypoint_nav::nearLegOutcomeName(out.outcome),
        out.message.c_str());
      return out;
    }
    RCLCPP_INFO(get_logger(), "[多模式:%s] 成功: 候选#%d %s",
      tag.c_str(), wrapped.result->candidate_id, out.message.c_str());
    return out;
  }

  waypoint_nav::NearLegOutcome executeLegViaCoordinator(
    const Waypoint & wp, size_t index, size_t total)
  {
    if (wp.rotate_in_place) {
      RCLCPP_INFO(get_logger(),
        "[多模式] 航点 %s 的 rotate_in_place/approach_yaw 由协调器按"
        "「先到位置再转到 task_yaw」统一处理，本节点不再单独发 Spin",
        wp.name.c_str());
    }
    const auto r = executeLegGoal(
      wp.pose, quaternionToYaw(wp.pose.pose.orientation),
      multimode_allow_crab_, wp.name, index, total);
    return r.outcome;
  }

  /// 近距离成功后、做 3cm/3° 核验前的“停稳 + 执行权交还”确认。
  ///
  /// 协调器的 release 语义本身是"主动停车 → 确认停稳 → 显式切回 0x01"，
  /// 但那只保证它自己看到的那一刻；本节点再做一次独立确认，避免
  /// "还在滑行/还持着执行权"时就拿位姿去核验（滑行中的位姿没有意义）。
  bool chassisAtRestForVerify()
  {
    if (!terminalSafetyReady("近距离核验")) {
      return false;
    }
    return waitForTerminalHandoff(3.0, "近距离核验");
  }

  bool terminalSafetyReady(const char * stage)
  {
    const bool latched = guardLatched();
    const bool fault = motionStateFault();
    const bool ready = motionGuardReady();
    if (latched || fault || !ready) {
      RCLCPP_ERROR(get_logger(),
        "[%s] 末端安全条件未满足（guard_latched=%d motion_fault=%d "
        "motion_guard_ready=%d）⇒ 禁止继续",
        stage, static_cast<int>(latched), static_cast<int>(fault),
        static_cast<int>(ready));
      return false;
    }
    return true;
  }

  bool waitForNearFallbackReady(const geometry_msgs::msg::PoseStamped & target)
  {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    auto quiet_since = std::chrono::steady_clock::now();
    bool quiet = false;
    uint32_t initial_seq = 0;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      publishStop();
      rclcpp::spin_some(get_node_base_interface());
      MotionState st;
      double age = std::numeric_limits<double>::infinity();
      {
        std::lock_guard<std::mutex> lock(motion_state_mutex_);
        st = motion_state_;
        if (motion_state_seen_) {
          age = manda_motion::feedbackAgeSec(std::chrono::duration<double>(
            std::chrono::steady_clock::now() - motion_state_stamp_).count(), st.fb_age_sec);
        }
      }
      if (st.estop || st.remote_override || st.fault_flags != 0) {return false;}
      double distance = 0.0, yaw = 0.0, signed_yaw = 0.0;
      const bool pose_ok = (!wait_for_pose_memory_ || localizationReady()) &&
        getPoseError(target, distance, yaw, signed_yaw) &&
        std::isfinite(distance) && std::isfinite(yaw);
      const bool ready = pose_ok && manda_motion::readyForOriginal(
        st, age, MotionState::STAGE_ACTIVE_01, MotionState::OWNER_NONE);
      if (ready) {
        if (!quiet) {
          quiet = true;
          initial_seq = st.fb_seq;
          quiet_since = std::chrono::steady_clock::now();
        } else if (st.fb_seq != initial_seq && std::chrono::duration<double>(
            std::chrono::steady_clock::now() - quiet_since).count() >= 0.3) {
          return true;
        }
      } else {
        quiet = false;
      }
      std::this_thread::sleep_for(50ms);
    }
    return false;
  }

  bool runDryRun()
  {
    RCLCPP_INFO(get_logger(),
      "===== DRY-RUN 模式：只评估，不发送任何导航目标或旋转指令 =====");

    // 等代价图（TRANSIENT_LOCAL，通常立刻就有；给 5 秒余量）
    const auto wait_until = std::chrono::steady_clock::now() + 5s;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < wait_until &&
      !costmap_)
    {
      rclcpp::spin_some(get_node_base_interface());
      std::this_thread::sleep_for(50ms);
    }
    std::string why;
    if (!costmapUsable(why)) {
      RCLCPP_ERROR(get_logger(), "代价图不可用，无法做安全评估: %s", why.c_str());
      return false;
    }
    RCLCPP_INFO(get_logger(), "代价图: %ux%u res=%.3f origin=(%.2f, %.2f)",
      costmap_->info.width, costmap_->info.height, costmap_->info.resolution,
      costmap_->info.origin.position.x, costmap_->info.origin.position.y);

    // ---- 2026-10-26: 门的静态检查与过门计划（不发任何指令）----
    bool gates_ok = true;
    if (gate_transit_enable_ && !gates_.empty()) {
      RCLCPP_INFO(get_logger(), "\n===== 门定义检查（共 %zu 个）=====", gates_.size());
      RCLCPP_INFO(get_logger(), "过门模式: %s",
        gate_align_enable_ ?
        "门前对正+直线穿门（gate_align_enable=true）" :
        "直行：按规划路径开过去，只体检不拦车（gate_align_enable=false，默认）");
      // dry-run 时用"离门最近的那个航点"当作出门后的目标，让预转角有依据
      for (const auto & gt : gates_) {
        double best_d = std::numeric_limits<double>::infinity();
        double gx = gt.x + 1.0, gy = gt.y, gyaw = 0.0;
        for (const auto & w : waypoints_) {
          const double d = std::hypot(w.pose.pose.position.x - gt.x,
              w.pose.pose.position.y - gt.y);
          if (d > 0.3 && d < best_d) {
            best_d = d;
            gx = w.pose.pose.position.x;
            gy = w.pose.pose.position.y;
            gyaw = quaternionToYaw(w.pose.pose.orientation);
          }
        }
        if (!gate_align_enable_) {
          // 直行模式：只报几何，不算门前点/穿门角（那条路已经不用了）
          double pos_free = 0.0, neg_free = 0.0;
          std::string w2;
          double hl = 0.0, hw = 0.0;
          bodyHalfExtents(hl, hw);
          if (!measureGatePassage(gt, pos_free, neg_free, w2)) {
            RCLCPP_ERROR(get_logger(), "  ❌ %s: %s", gt.name.c_str(), w2.c_str());
            gates_ok = false;
            continue;
          }
          const double width = pos_free + neg_free;
          const double center = 0.5 * (pos_free - neg_free);
          const double margin = 0.5 * width - hw;
          RCLCPP_INFO(get_logger(),
            "  ✓ %s: 通道 %.3f m（+%.3f/-%.3f），实测中心 %+.3f，"
            "车体半宽 %.3f ⇒ 单侧余量 %.3f m",
            gt.name.c_str(), width, pos_free, neg_free, center, hw, margin);
          RCLCPP_INFO(get_logger(),
            "    车体斜穿所需净宽 = %.3f|cosθ| + %.3f|sinθ|：θ=0° %.3f / 10° %.3f / "
            "15° %.3f / 20° %.3f / 25° %.3f",
            2 * hw, 2 * hl,
            2 * hw, 2 * hw * std::cos(10 * M_PI / 180) + 2 * hl * std::sin(10 * M_PI / 180),
            2 * hw * std::cos(15 * M_PI / 180) + 2 * hl * std::sin(15 * M_PI / 180),
            2 * hw * std::cos(20 * M_PI / 180) + 2 * hl * std::sin(20 * M_PI / 180),
            2 * hw * std::cos(25 * M_PI / 180) + 2 * hl * std::sin(25 * M_PI / 180));
          if (margin < gate_min_margin_m_) {
            RCLCPP_WARN(get_logger(),
              "    ⚠ 单侧余量 %.3f m < 阈值 %.3f m —— 直行模式不拦，"
              "请确认门确实开到位（地图门洞通常比真实门窄 5~10 cm）",
              margin, gate_min_margin_m_);
          }
          continue;
        }
        GatePlan gp;
        std::string why;
        if (!computeGatePlan(gt, gx, gy, gyaw, gp, why)) {
          RCLCPP_ERROR(get_logger(), "  ❌ %s: %s", gt.name.c_str(), why.c_str());
          gates_ok = false;
          continue;
        }
        RCLCPP_INFO(get_logger(),
          "  ✓ %s: 通道 %.3f m，横移 %+.3f m，穿门朝向 %.1f°（相对法向 %+.1f°）",
          gt.name.c_str(), gp.pos_free + gp.neg_free, gp.off,
          gp.trav_yaw * 180.0 / M_PI, gp.trav_bias_deg);
        RCLCPP_INFO(get_logger(),
          "    门前点 (%.3f, %.3f) / 门后点 (%.3f, %.3f)；出门后目标 (%.2f, %.2f)",
          gp.pre_x, gp.pre_y, gp.post_x, gp.post_y, gx, gy);
        RCLCPP_INFO(get_logger(), "    门前点全向旋转: %s", gp.rot_note.c_str());
        RCLCPP_INFO(get_logger(), "    穿门走廊: %s", gp.note.c_str());
        RCLCPP_INFO(get_logger(), "    预转角判定: %s", why.c_str());
      }
    }

    bool all_ok = true;
    for (size_t i = 0; i + 1 < waypoints_.size(); ++i) {
      const auto & cur = waypoints_[i];
      const auto & next = waypoints_[i + 1];
      const double cx = cur.pose.pose.position.x;
      const double cy = cur.pose.pose.position.y;
      const double cyaw = quaternionToYaw(cur.pose.pose.orientation);

      // 模拟「在航点 i 完成旋转后」的朝向：rotate_in_place 时就是 yaw
      const double start_yaw = cyaw;
      const double gx = next.pose.pose.position.x;
      const double gy = next.pose.pose.position.y;
      const double gyaw = quaternionToYaw(next.pose.pose.orientation);

      RCLCPP_INFO(get_logger(),
        "\n----- 航点 %zu(%s) -> %zu(%s) -----",
        i + 1, cur.name.c_str(), i + 2, next.name.c_str());
      RCLCPP_INFO(get_logger(),
        "起点 (%.2f, %.2f, %.1f°)，目标 (%.2f, %.2f, %.1f°)",
        cx, cy, start_yaw * 180.0 / M_PI, gx, gy, gyaw * 180.0 / M_PI);

      waypoint_nav::NearBranchConfig preview_cfg;
      preview_cfg.enabled = near_crab_enable_ && multimode_enable_;
      preview_cfg.max_dist_m = near_crab_max_dist_m_;
      preview_cfg.yaw_tol_deg = near_crab_yaw_tol_deg_;
      preview_cfg.pos_tol_m = near_crab_pos_tol_m_;
      const auto preview = waypoint_nav::decideNearBranch(preview_cfg,
        std::hypot(gx - cx, gy - cy),
        waypoint_nav::absAngleDiffDeg(gyaw * 180.0 / M_PI, start_yaw * 180.0 / M_PI), true);
      RCLCPP_INFO(get_logger(), "[DRY-NEAR] 分支=%s | %s",
        waypoint_nav::nearBranchName(preview.branch), preview.reason.c_str());
      if (preview.takes_over()) {
        RCLCPP_INFO(get_logger(), "近距段仅预演路由，未验证执行扫掠/能力；不发送 ExecuteLeg");
        continue;
      }
      double dep = 0.0;
      std::string reason;

      // 2026-10-26: 该段要穿门 -> 离站朝向仍然要评估，但优先选接近门法向的
      bool leg_has_gate = false;
      double prefer_yaw = 0.0;
      if (gate_transit_enable_ && !gates_.empty()) {
        for (const auto & gt : gates_) {
          double min_d = 0.0;
          if (legPassesGate(gt, cx, cy, start_yaw, gx, gy, gyaw, min_d)) {
            leg_has_gate = true;
            prefer_yaw = gt.yaw;
            RCLCPP_INFO(get_logger(),
              "[离站对齐] 本段路径经过门[%s]（最近点 %.3f m，法向 %.1f°）"
              "→ 离站朝向优先选接近门法向的候选",
              gt.name.c_str(), min_d, gt.yaw * 180.0 / M_PI);
            break;
          }
        }
      }
      // 注意：这里【不能】continue 跳过。离站旋转是必须的 ——
      // 实测 WP2 朝南(-96.8°) 直接去门前点时 ComputePathToPose 直接 ABORTED
      // （DUBIN 不能倒车），所以要先转到一个规划可行的朝向。

      if (cur.has_departure_yaw) {
        dep = cur.departure_yaw;
        RCLCPP_INFO(get_logger(), "使用人工指定 departure_yaw=%.3f (%.1f°)",
          dep, dep * 180.0 / M_PI);
      } else if (!evaluateDepartureHeadingAt(cx, cy, start_yaw, gx, gy, gyaw, dep, reason,
        prefer_yaw, leg_has_gate))
      {
        RCLCPP_ERROR(get_logger(), "❌ 无可行离站朝向: %s", reason.c_str());
        all_ok = false;
        continue;
      }

      const double delta = normalizeAngle(dep - start_yaw);
      RCLCPP_INFO(get_logger(),
        "→ 结论: 离站朝向 %.1f°，相对当前 %+.1f° (%s)",
        dep * 180.0 / M_PI, delta * 180.0 / M_PI,
        std::abs(delta) <= departure_angle_threshold_rad_ ?
        "无需旋转" : (delta > 0 ? "逆时针旋转" : "顺时针旋转"));
    }

    RCLCPP_INFO(get_logger(), "\n===== DRY-RUN 结束，全部可评估: %s =====",
      all_ok ? "是" : "否（存在无解路段）");
    return all_ok && gates_ok;
  }

  /// 旧的直接发布角速度实现，保留但默认不使用。
  /// 只有在 /spin 不可用且显式打开 spin_fallback_to_velocity 时才会走到。
  bool rotateToYawByVelocity(double target_yaw)
  {
    publishStop();
    std::this_thread::sleep_for(200ms);

    double yaw_error = 0.0;
    double signed_yaw_error = 0.0;
    double distance = 0.0;
    geometry_msgs::msg::PoseStamped current_target;
    if (!getPoseError(current_target, distance, yaw_error, signed_yaw_error)) {
      RCLCPP_ERROR(get_logger(), "原地旋转前无法读取机器人 TF");
      return false;
    }

    const double start_x = last_cur_x_;
    const double start_y = last_cur_y_;
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(spin_timeout_sec_);
    RCLCPP_INFO(get_logger(), "开始原地旋转: 当前 yaw=%.3f, 目标 yaw=%.3f", last_cur_yaw_, target_yaw);

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(get_node_base_interface());
      geometry_msgs::msg::Twist command;
      command.linear.x = 0.0;
      command.linear.y = 0.0;

      geometry_msgs::msg::PoseStamped yaw_target;
      yaw_target.header.frame_id = frame_id_;
      yaw_target.pose.position.x = last_cur_x_;
      yaw_target.pose.position.y = last_cur_y_;
      yaw_target.pose.orientation = eulerToQuaternion(0.0, 0.0, target_yaw);
      if (!getPoseError(yaw_target, distance, yaw_error, signed_yaw_error)) {
        publishStop();
        return false;
      }

      const double drift = std::hypot(last_cur_x_ - start_x, last_cur_y_ - start_y);
      if (drift > max_spin_position_drift_m_) {
        publishStop();
        RCLCPP_ERROR(
          get_logger(), "原地旋转位置漂移 %.3f m 超过上限 %.3f m",
          drift, max_spin_position_drift_m_);
        return false;
      }
      if (yaw_error <= spin_yaw_tolerance_rad_) {
        publishStop();
        RCLCPP_INFO(get_logger(), "原地旋转完成: yaw 误差 %.3f rad, 漂移 %.3f m", yaw_error, drift);
        return true;
      }

      command.angular.z = signed_yaw_error >= 0.0 ? spin_speed_rad_s_ : -spin_speed_rad_s_;
      rotate_pub_->publish(command);
      std::this_thread::sleep_for(50ms);
    }

    publishStop();
    RCLCPP_ERROR(get_logger(), "原地旋转超时 (%.1f s)", spin_timeout_sec_);
    return false;
  }

  double quaternionToYaw(const geometry_msgs::msg::Quaternion & q) const
  {
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  geometry_msgs::msg::Quaternion eulerToQuaternion(double roll, double pitch, double yaw) const
  {
    geometry_msgs::msg::Quaternion q;
    const double cy = std::cos(yaw * 0.5);
    const double sy = std::sin(yaw * 0.5);
    const double cp = std::cos(pitch * 0.5);
    const double sp = std::sin(pitch * 0.5);
    const double cr = std::cos(roll * 0.5);
    const double sr = std::sin(roll * 0.5);

    q.w = cy * cp * cr + sy * sp * sr;
    q.x = cy * cp * sr - sy * sp * cr;
    q.y = sy * cp * sr + cy * sp * cr;
    q.z = sy * cp * cr - cy * sp * sr;
    return q;
  }

  static const char * resultCodeToString(rclcpp_action::ResultCode code)
  {
    switch (code) {
      case rclcpp_action::ResultCode::SUCCEEDED: return "SUCCEEDED";
      case rclcpp_action::ResultCode::ABORTED:   return "ABORTED";
      case rclcpp_action::ResultCode::CANCELED:  return "CANCELED";
      default:                                   return "UNKNOWN";
    }
  }

  // ------------------------------------------------------------
  // 位姿校验
  // ------------------------------------------------------------

  bool getPoseError(const geometry_msgs::msg::PoseStamped & target,
    double & dist, double & yaw_error, double & signed_yaw_error)
  {
    try {
      const auto transform = tf_buffer_->lookupTransform(
        frame_id_, robot_base_frame_, tf2::TimePointZero, tf2::durationFromSec(1.0));

      const double cur_x = transform.transform.translation.x;
      const double cur_y = transform.transform.translation.y;

      const double dx = target.pose.position.x - cur_x;
      const double dy = target.pose.position.y - cur_y;
      dist = std::sqrt(dx * dx + dy * dy);

      const double target_yaw = quaternionToYaw(target.pose.orientation);
      const double current_yaw = tf2::getYaw(transform.transform.rotation);
      signed_yaw_error = normalizeAngle(target_yaw - current_yaw);
      yaw_error = std::abs(signed_yaw_error);

      last_cur_x_ = cur_x;
      last_cur_y_ = cur_y;
      last_cur_yaw_ = current_yaw;
      return true;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "TF 查询 %s -> %s 失败: %s",
        frame_id_.c_str(), robot_base_frame_.c_str(), e.what());
      return false;
    }
  }

  bool isPositionReached(const geometry_msgs::msg::PoseStamped & target,
    double position_threshold, double yaw_threshold)
  {
    double dist = 0.0;
    double yaw_error = 0.0;
    double signed_yaw_error = 0.0;
    if (!getPoseError(target, dist, yaw_error, signed_yaw_error)) {
      return false;
    }

    RCLCPP_INFO(get_logger(),
      "位置姿态验证: 目标(%.3f, %.3f, yaw=%.3f) vs 当前(%.3f, %.3f, yaw=%.3f), 距离=%.3f 米, 角误差=%.3f 弧度",
      target.pose.position.x, target.pose.position.y,
      quaternionToYaw(target.pose.orientation),
      last_cur_x_, last_cur_y_, last_cur_yaw_,
      dist, yaw_error);

    return dist <= position_threshold && yaw_error <= yaw_threshold;
  }

  // ------------------------------------------------------------
  // 航点加载
  // ------------------------------------------------------------

  bool loadWaypoints()
  {
    waypoints_.clear();
    gates_.clear();

    RCLCPP_INFO(get_logger(), "尝试加载航点文件: %s", waypoints_file_.c_str());

    std::ifstream file(waypoints_file_);
    if (!file.is_open()) {
      RCLCPP_ERROR(get_logger(), "无法打开航点文件: %s", waypoints_file_.c_str());
      RCLCPP_ERROR(get_logger(),
        "提示: 可用参数覆盖路径，例如 -p waypoints_file:=/abs/path/current_position.json");
      return false;
    }

    try {
      const json data = json::parse(file);

      const auto fill_from_obj = [this](const json & obj, const std::string & name) {
          Waypoint wp;
          wp.name = name;
          wp.pose.header.frame_id = frame_id_;
          wp.pose.pose.position.x = obj["x"].get<double>();
          wp.pose.pose.position.y = obj["y"].get<double>();
          wp.pose.pose.position.z = obj.value("z", 0.0);
          wp.pose.pose.orientation = eulerToQuaternion(
            obj.value("roll", 0.0), obj.value("pitch", 0.0), obj.value("yaw", 0.0));
          wp.wait_time = obj.value("wait_time", 3.0);
          wp.enable_refine = obj.value("enable_refine", false);
          wp.rotate_in_place = obj.value("rotate_in_place", false);
          if (wp.rotate_in_place) {
            if (!obj.contains("approach_yaw") || !obj["approach_yaw"].is_number()) {
              throw json::type_error::create(
                302, "rotate_in_place=true requires numeric approach_yaw", &obj);
            }
            wp.approach_yaw = obj["approach_yaw"].get<double>();
          }
          // 2026-10-23: departure_yaw 是【可选】人工覆盖。
          //   · 缺失 -> has_departure_yaw=false，由自动评估决定（不能默认 0）
          //   · 出现但非数值 -> 视为配置错误，直接失败（避免静默用错角度）
          if (obj.contains("departure_yaw")) {
            if (!obj["departure_yaw"].is_number()) {
              throw json::type_error::create(
                302, "departure_yaw must be numeric (radians)", &obj);
            }
            wp.has_departure_yaw = true;
            wp.departure_yaw = obj["departure_yaw"].get<double>();
          }
          return wp;
        };

      // 格式 1：{"waypoints": [...]}
      if (data.contains("waypoints") && data["waypoints"].is_array()) {
        size_t index = 0;
        for (const auto & wp_json : data["waypoints"]) {
          if (!wp_json.is_object()) {
            RCLCPP_ERROR(get_logger(), "waypoints[%zu] 不是对象", index);
            return false;
          }
          waypoints_.push_back(fill_from_obj(
            wp_json,
            wp_json.value("name", "waypoint_" + std::to_string(index + 1))));
          ++index;
        }
      }
      // 格式 2：{"position": {...}} 或 {"position": [...]}
      else if (data.contains("position")) {
        if (data["position"].is_object()) {
          waypoints_.push_back(fill_from_obj(data["position"], "position_1"));
        } else if (data["position"].is_array()) {
          size_t index = 0;
          for (const auto & pos : data["position"]) {
            if (!pos.is_object()) {
              RCLCPP_ERROR(get_logger(), "position[%zu] 不是对象", index);
              return false;
            }
            waypoints_.push_back(
              fill_from_obj(pos, "position_" + std::to_string(index + 1)));
            ++index;
          }
        } else {
          RCLCPP_ERROR(get_logger(), "JSON 格式错误: 'position' 必须是对象或数组");
          return false;
        }
      } else {
        RCLCPP_ERROR(get_logger(),
          "JSON 格式错误: 需要 'waypoints' 数组或 'position' 对象/数组");
        return false;
      }

      if (waypoints_.empty()) {
        RCLCPP_ERROR(get_logger(), "未解析到任何可用航点");
        return false;
      }

      // ============================================================
      // 2026-10-26: 可选 gates 数组（窄门定义）
      //   缺失 -> 过门功能自动关闭（向后兼容旧 JSON）
      //   [{"name":"door", "x":5.335, "y":0.0, "yaw":0.0}, ...]
      //     x/y = 门中心（建议填激光实测的通道中心）
      //     yaw = 通行方向（门法向），0 = 沿 map +x 穿过
      // ============================================================
      if (data.contains("gates")) {
        if (!data["gates"].is_array()) {
          RCLCPP_ERROR(get_logger(), "JSON 格式错误: 'gates' 必须是数组");
          return false;
        }
        for (const auto & gj : data["gates"]) {
          if (!gj.is_object()) {
            RCLCPP_ERROR(get_logger(), "gates 元素必须是对象");
            return false;
          }
          Gate gt;
          gt.name = gj.value("name", "gate_" + std::to_string(gates_.size() + 1));
          if (!gj.contains("x") || !gj.contains("y")) {
            RCLCPP_ERROR(get_logger(), "门 %s 缺少 x / y", gt.name.c_str());
            return false;
          }
          gt.x = gj["x"].get<double>();
          gt.y = gj["y"].get<double>();
          gt.yaw = gj.value("yaw", 0.0);
          gates_.push_back(gt);
          RCLCPP_INFO(get_logger(),
            "门定义 %s: 中心 (%.3f, %.3f)，法向 %.1f°",
            gt.name.c_str(), gt.x, gt.y, gt.yaw * 180.0 / M_PI);
        }
        RCLCPP_INFO(get_logger(), "共加载 %zu 个门定义（过门功能: %s，模式: %s）",
          gates_.size(),
          gate_transit_enable_ ? "启用" : "禁用",
          !gate_transit_enable_ ? "—" :
          (gate_align_enable_ ? "门前对正+直线穿门" :
           "直行（按规划路径开过去，只体检不拦车）"));
      } else if (gate_transit_enable_) {
        RCLCPP_INFO(get_logger(),
          "航点文件未声明 gates，过门功能自动关闭（只走普通导航）");
      }

      RCLCPP_INFO(get_logger(), "成功加载 %zu 个航点", waypoints_.size());
      return true;
    } catch (const json::exception & e) {
      RCLCPP_ERROR(get_logger(), "JSON 解析错误: %s", e.what());
      return false;
    }
  }

  // ------------------------------------------------------------
  // 导航
  // ------------------------------------------------------------

  /// 当前是否收到 fresh 且为 true 的 /pose_memory/ready
  bool localizationReady() const
  {
    if (!pose_memory_ready_.load()) {
      return false;
    }
    const int64_t stamp = last_pose_memory_ready_ns_.load();
    if (stamp == 0) {
      return false;
    }
    const int64_t now_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    const double age_sec = static_cast<double>(now_ns - stamp) / 1e9;
    return age_sec >= -0.5 && age_sec <= pose_memory_ready_stale_sec_;
  }

  /// 等待 pose_memory 报告有效定位；禁用门控时保持原有行为
  bool waitForLocalization()
  {
    // ★ 2026-12-01：**不再**在这里串行调用 waitForMotionGuard()。
    //   旧实现：waitForLocalization() 第一行就是 waitForMotionGuard()，
    //   于是启动阶段实际是 90 s（guard）+ 90 s（定位）= 180 s 串行叠加；
    //   而且 motion_guard 一旦明确硬故障，还要先把这 90 s 耗完才轮到定位判定。
    //   现在两件事由 runNavigation() 的统一启动门并发评估（waitForStartupGates）。
    if (!wait_for_pose_memory_) {
      return true;
    }
    if (localizationReady()) {
      return true;
    }

    RCLCPP_INFO(get_logger(),
      "等待定位就绪 (%s=true, 最长 %.1f 秒)...",
      pose_memory_ready_topic_.c_str(), pose_memory_ready_timeout_sec_);

    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(pose_memory_ready_timeout_sec_);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      awaitGateEvent(std::chrono::milliseconds(200));
      if (localizationReady()) {
        RCLCPP_INFO(get_logger(), "定位已就绪，允许发送导航目标");
        return true;
      }
      const std::string fault = hardFaultReason();
      if (!fault.empty()) {
        RCLCPP_ERROR(get_logger(),
          "定位等待期间检测到硬故障，立即中止（不耗尽 %.0f 秒预算）: %s",
          pose_memory_ready_timeout_sec_, fault.c_str());
        return false;
      }
    }

    RCLCPP_ERROR(get_logger(),
      "等待定位就绪超时 (%.1f 秒)，未发送导航目标。"
      "请检查 AMCL、/scan、TF 与 pose_memory 状态。",
      pose_memory_ready_timeout_sec_);
    return false;
  }

  /// 事件驱动等待：阻塞到门控话题有新消息或超时；返回后已消化全部回调。
  /// ------------------------------------------------------------
  /// ★ 2026-12-01：把 `spin_some(); sleep_for(100ms);` 换成在 wait_set 上
  ///   阻塞 —— 消息一到达立即返回，不再无谓地多睡 100 ms；
  ///   进程空闲时也不会空转。
  void awaitGateEvent(std::chrono::milliseconds timeout)
  {
    if (gate_status_sub_) {
      std_msgs::msg::String msg;
      rclcpp::wait_for_message(msg, gate_status_sub_,
        get_node_options().context(), timeout);
    } else {
      std::this_thread::sleep_for(timeout);
    }
    rclcpp::spin_some(get_node_base_interface());
  }

  /// 硬故障：短时间内不可能自愈，必须立刻失败并报原因（0 秒等待）。
  /// ------------------------------------------------------------
  /// ★ 2026-12-01：来自 motion_guard 的 /motion_guard/status。
  ///   "底盘 CAN 接收 / 轮速断流" 需要断电重启底盘或修 PCAN/USB，
  ///   不是等待能解决的；继续等只会把"已确定失败"拖成 15~90 s 空等。
  std::string hardFaultReason()
  {
    const std::string status = motionGuardStatus();
    // ★ 2026-12-02：锁存也算硬故障（人工干预前不会自愈）
    if (status.find("FAULT_LATCHED") != std::string::npos ||
      status.find("底盘 CAN") != std::string::npos ||
      status.find("轮速断流") != std::string::npos)
    {
      return status;
    }
    return std::string();
  }

  /// 运动保护是否已进入**故障锁存**（人工干预前不会自动恢复）。
  /// ------------------------------------------------------------
  /// ★ 2026-12-02：必须与"启动中尚未武装"区分开。
  ///   锁存时传感器可能已恢复 OK，但导航栈已被 PAUSE，
  ///   继续等待毫无意义 —— 必须立刻失败并让现场重启导航。
  bool guardLatched()
  {
    if (!require_motion_guard_ready_) {
      return false;
    }
    const std::string status = motionGuardStatus();
    // 与底盘/蟹行/旋转共用同一份分类（FAULT_LATCHED 前缀）
    return manda_motion::classifyGuardStatusText(status).latched;
  }

  /// motion_guard 报告的失败原因（人类可读）；含"多久之前收到"的说明。
  std::string motionGuardStatus()
  {
    std::string text;
    {
      std::lock_guard<std::mutex> lock(motion_guard_status_mutex_);
      text = motion_guard_status_;
    }
    const int64_t stamp = motion_guard_status_stamp_ns_.load();
    if (stamp == 0) {
      return text + "（此版本 motion_guard 未发布状态，无法给出原因）";
    }
    const int64_t now_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    const double age = static_cast<double>(now_ns - stamp) / 1e9;
    return text + "（" + std::to_string(static_cast<int>(age)) + " 秒前）";
  }

  bool motionGuardReady() const
  {
    if (!require_motion_guard_ready_) {
      return true;
    }
    return motionGuardStatusReady();
  }

  bool motionGuardStatusReady() const
  {
    if (!motion_guard_ready_.load()) {
      return false;
    }
    const int64_t stamp = last_motion_guard_ready_ns_.load();
    if (stamp == 0) {
      return false;
    }
    const int64_t now_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    const double age_sec = static_cast<double>(now_ns - stamp) / 1e9;
    return age_sec >= -0.5 && age_sec <= motion_guard_ready_stale_sec_;
  }

  bool waitForMotionGuard()
  {
    if (!require_motion_guard_ready_) {
      return true;
    }
    if (motionGuardReady()) {
      return true;
    }

    RCLCPP_INFO(get_logger(),
      "等待运动保护完成全链路检查 (%s=true, 最长 %.1f 秒)...",
      motion_guard_ready_topic_.c_str(), motion_guard_ready_timeout_sec_);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(motion_guard_ready_timeout_sec_);
    // ★ 2026-12-01：把 motion_guard 报告的失败原因打出来，并对硬故障提前失败。
    //   旧行为：只等 Bool，超时后提示"请确认 enable_motion_guard=true"。
    //   2026-12-01 现场真实原因是"底盘 CAN 接收断流"，白等 90 s 才失败，
    //   提示还指向了错误方向。
    std::string last_logged;
    auto hard_fault_since = std::chrono::steady_clock::time_point{};
    auto last_progress_log = std::chrono::steady_clock::now();
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      awaitGateEvent(std::chrono::milliseconds(200));
      if (motionGuardReady()) {
        RCLCPP_INFO(get_logger(), "运动保护已武装，允许发送导航目标");
        return true;
      }
      const std::string status = motionGuardStatus();
      if (status != last_logged) {
        RCLCPP_WARN(get_logger(), "运动保护未就绪: %s", status.c_str());
        last_logged = status;
      }
      // ★ 2026-12-01：「底盘 CAN 接收 / 轮速断流」是硬件/链路故障，
      //   等待不可能让它恢复。参数 motion_guard_hard_fault_abort_sec
      //   默认 0 ⇒ **立即**失败并带出原因，不再空等 15 s / 90 s。
      const bool hard_fault =
        status.find("底盘 CAN") != std::string::npos ||
        status.find("轮速断流") != std::string::npos;
      const auto now_tp = std::chrono::steady_clock::now();
      if (hard_fault) {
        if (hard_fault_since == std::chrono::steady_clock::time_point{}) {
          hard_fault_since = now_tp;
        }
        const double held = std::chrono::duration<double>(
          now_tp - hard_fault_since).count();
        if (held >= std::max(0.0, motion_guard_hard_fault_abort_sec_)) {
          RCLCPP_ERROR(get_logger(),
            "运动保护因硬故障无法就绪（已确认 %.1f 秒，预算 %.1f 秒），"
            "立即中止本任务。\n"
            "          原因: %s\n"
            "          处置: 检查底盘 CAN（PCAN-USB 是否被重新枚举 / 底盘供电 / "
            "can0 RX 是否增长），恢复后重启定位与导航。",
            held, motion_guard_hard_fault_abort_sec_, status.c_str());
          return false;
        }
      } else {
        hard_fault_since = std::chrono::steady_clock::time_point{};
      }
      if (std::chrono::duration<double>(
            now_tp - last_progress_log).count() >= 10.0)
      {
        const double elapsed = std::chrono::duration<double>(
          now_tp - deadline).count() + motion_guard_ready_timeout_sec_;
        RCLCPP_INFO(get_logger(),
          "仍在等待运动保护就绪（已 %.0f / %.0f 秒）…",
          elapsed, motion_guard_ready_timeout_sec_);
        last_progress_log = now_tp;
      }
      // 不再额外 sleep：awaitGateEvent() 已在 wait_set 上阻塞到"有新消息或超时"
    }

    RCLCPP_ERROR(get_logger(),
      "等待运动保护就绪超时 (%.1f 秒)，未发送导航目标。"
      "最后原因: %s。"
      "若原因列为空，请确认 wheeltec_nav2.launch.py 已启用 "
      "enable_motion_guard=true，且 %s 持续为 true。",
      motion_guard_ready_timeout_sec_, motionGuardStatus().c_str(),
      motion_guard_ready_topic_.c_str());
    return false;
  }

  // ============================================================
  // ★ 2026-12-01：统一启动门 —— 并发检查，消除串行超时叠加
  // ------------------------------------------------------------
  // 【旧行为（实测白等 90 s 的直接原因）】
  //   runNavigation():
  //     waitForNavServer()        → action server 30 s + lifecycle 90 s
  //     waitForLocalization()     → 内部先 waitForMotionGuard() 90 s，再 90 s
  //   最坏 300 s，且顺序固定：motion_guard 已明确硬故障时仍要先耗完前面的等待。
  //   2026-12-01 19:20 现场：真实原因是"底盘 CAN 接收断流"，
  //   却干等满 90 s 才报"请确认 enable_motion_guard=true"。
  //
  // 【新行为】
  //   · 一个循环里**同时**评估：nav action server / 导航栈 active /
  //     motion_guard ready / 定位 ready。
  //   · 全部满足立刻返回（任一条件不再是阻塞项就不等它）。
  //   · 硬故障（底盘 CAN / 轮速断流）→ 立即返回 false + 具体原因。
  //   · 每 5 s 或"未满足集合变化"时打印一次"还在等什么"。
  //   · 总预算是各项预算的 **最大值**，不是求和 ⇒ 不会串行叠加。
  //   · 所有等待都是事件驱动（awaitGateEvent），没有固定 sleep。
  // ============================================================
  /// 本节点自己的 TF 缓冲里是否已经能查到 map -> base_footprint。
  ///
  /// ★ 2026-12-02（真机缺陷）：**不能**用 /pose_memory/ready 或
  ///   /motion_guard/ready 代替这个检查。它们是 latched 话题，
  ///   而 /tf 是另一组 publisher —— DDS 对每个 publisher 单独发现。
  ///   现场实测（13:01:56 启动，导航栈同时起了 12 个节点、CPU 高）：
  ///     启动门 1.68 s 就放行（仅等过 action server），
  ///     但本节点**还没发现 AMCL 的 /tf publisher**，缓冲区里没有 map 帧：
  ///     `"map" passed to lookupTransform argument target_frame does not exist`
  ///     ⇒ 近距分支直接判“位姿无效”、整个任务终止（exit 1）。
  ///   旧版之所以没这问题，是因为它前面串行的 waitForMotionGuard/
  ///   waitForLocalization 空转了最多 90 s，隐式给了发现时间 ——
  ///   本轮去掉串行等待后，必须把 TF 显式列为启动门的条件。
  bool tfReady()
  {
    if (!tf_buffer_) {
      return false;
    }
    try {
      // 零超时：只查缓冲，不阻塞
      return tf_buffer_->canTransform(frame_id_, robot_base_frame_,
               tf2::TimePointZero, tf2::durationFromSec(0.0));
    } catch (const std::exception &) {
      return false;
    }
  }

  bool waitForStartupGates()
  {
    const auto t_start = std::chrono::steady_clock::now();
    const double budget_sec = std::max(
      {static_cast<double>(std::max(1, nav_server_wait_sec_)),
       static_cast<double>(std::max(1, nav_active_wait_sec_)),
       wait_for_pose_memory_ ? pose_memory_ready_timeout_sec_ : 0.0,
       require_motion_guard_ready_ ? motion_guard_ready_timeout_sec_ : 0.0});
    const auto deadline = t_start + std::chrono::duration<double>(budget_sec);

    bool nav_server_ok = false;
    bool nav_active_ok = false;
    bool tf_ok = false;      // ★ 2026-12-02：本节点 TF 缓冲可用（见 tfReady）
    auto last_lifecycle_query = std::chrono::steady_clock::time_point{};
    std::string last_conditions;
    auto last_print = std::chrono::steady_clock::now();

    RCLCPP_INFO(get_logger(),
      "启动门：并发检查 [导航服务器 / 导航栈 active / 运动保护 / 定位 / TF %s→%s]，"
      "总预算 %.0f 秒（不是各项相加）",
      frame_id_.c_str(), robot_base_frame_.c_str(), budget_sec);

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      // ---- 逐项评估（★ 2026-12-02：全部**每轮重查**，绝不"一次通过永久记 true"）
      //   现场缺陷：旧写法 `if (!tf_ok) { tf_ok = tfReady(); }` 一旦为 true 就
      //   不再检查。若在等待 TF 期间 motion_guard 把导航栈 PAUSE 了，
      //   启动门仍拿着旧的 nav_active_ok=true 放行，随后目标被 inactive 的
      //   Action Server 立刻拒绝（`目标被服务器拒绝`）。
      //   现在每轮都重查：导航栈被暂停、运动保护被锁存、TF 失效，
      //   任何一项变坏都会立刻被看到。
      nav_server_ok = nav_client_->action_server_is_ready();
      if (nav_server_ok) {
        const auto now_tp = std::chrono::steady_clock::now();
        // lifecycle 查询是服务调用（spins 1.5 s），节流到每 2 s 一次
        if (std::chrono::duration<double>(
              now_tp - last_lifecycle_query).count() >= 2.0)
        {
          last_lifecycle_query = now_tp;
          bool active = false;
          std::string detail;
          nav_active_ok = queryNavStackActive(active, detail) && active;
        }
      } else {
        nav_active_ok = false;
      }
      tf_ok = tfReady();
      const bool guard_ok = !require_motion_guard_ready_ || motionGuardReady();
      const bool loc_ok = !wait_for_pose_memory_ || localizationReady();

      // ★ 2026-12-02：判定逻辑抽到纯函数（test_startup_gate.cpp 覆盖竞态）
      waypoint_nav::GateInput gin;
      gin.nav_server_ok = nav_server_ok;
      gin.nav_active_ok = nav_active_ok;
      gin.guard_ready = motionGuardReady();
      gin.guard_latched = guardLatched();
      gin.loc_ok = localizationReady();
      gin.tf_ok = tf_ok;
      gin.require_guard = require_motion_guard_ready_;
      gin.require_loc = wait_for_pose_memory_;
      const auto gate_dec = waypoint_nav::decideStartupGate(gin);

      // ---- 锁存：立刻失败，不再空等预算 ----
      if (gate_dec.action == waypoint_nav::GateAction::Abort) {
        RCLCPP_ERROR(get_logger(),
          "启动门终止本任务（不空等 %.0f 秒）。\n"
          "  原因: %s\n"
          "  运动保护状态: %s\n"
          "  处置: 现场确认安全后重新 `ros2 launch wheeltec_nav2 "
          "wheeltec_nav2.launch.py`（锁存不会自动恢复）",
          budget_sec, gate_dec.reason, motionGuardStatus().c_str());
        return false;
      }

      if (gate_dec.action == waypoint_nav::GateAction::Pass) {
        const double took = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - t_start).count();
        RCLCPP_INFO(get_logger(),
          "启动门全部通过（耗时 %.2f 秒）：导航服务器/导航栈 active/运动保护 "
          "READY/定位/TF %s→%s 就绪",
          took, frame_id_.c_str(), robot_base_frame_.c_str());
        return true;
      }

      // ---- 硬故障：立即失败（不等预算耗尽）----
      const std::string fault = hardFaultReason();
      if (!fault.empty()) {
        const double took = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - t_start).count();
        RCLCPP_ERROR(get_logger(),
          "启动门在 %.2f 秒时检测到硬故障，立即中止（不耗尽 %.0f 秒预算）：\n"
          "  原因: %s\n"
          "  处置: 恢复底盘 CAN（PCAN-USB/底盘供电/can0 RX）后重启定位与导航",
          took, budget_sec, fault.c_str());
        return false;
      }

      // ---- 实时显示"还在等什么"----
      std::string conditions;
      if (!nav_server_ok) { conditions += "导航服务器(action) "; }
      else if (!nav_active_ok) { conditions += "导航栈 lifecycle active "; }
      if (!guard_ok) {
        conditions += "运动保护(" + motionGuardStatus() + ") ";
      }
      if (!loc_ok) {
        conditions += std::string("定位(") + pose_memory_ready_topic_ + "=true) ";
      }
      if (!tf_ok) {
        conditions += std::string("TF(") + frame_id_ + "→" +
          robot_base_frame_ + " 尚未进入本节点缓冲) ";
      }
      const auto now_tp = std::chrono::steady_clock::now();
      if (conditions != last_conditions ||
        std::chrono::duration<double>(now_tp - last_print).count() >= 5.0)
      {
        const double waited = std::chrono::duration<double>(now_tp - t_start).count();
        RCLCPP_INFO(get_logger(), "[启动门 %.1f/%.0f 秒] 仍在等待: %s",
          waited, budget_sec, conditions.c_str());
        last_conditions = conditions;
        last_print = now_tp;
      }

      awaitGateEvent(std::chrono::milliseconds(200));
    }

    RCLCPP_ERROR(get_logger(),
      "启动门超时（%.0f 秒）。未满足: %s。未发送任何导航目标。",
      budget_sec, last_conditions.c_str());
    if (nav_server_ok && !nav_active_ok) {
      for (const auto & n : nav_required_nodes()) {
        uint8_t id = 0;
        std::string label;
        const bool got = queryLifecycleState(n, id, label);
        RCLCPP_ERROR(get_logger(), "  /%-20s %s%s", n.c_str(),
          got ? label.c_str() : "查询失败",
          (got && id == 4) ? "  ← finalized[4]：RESUME 无效，必须重启导航栈" : "");
      }
    }
    return false;
  }

  // ------------------------------------------------------------
  // ★ 2026-12-01：航点耗时埋点
  // ------------------------------------------------------------
  static int64_t steadyNowNs()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void timingBegin(size_t index, size_t total, const std::string & name)
  {
    t_begin_ns_.store(steadyNowNs());
    t_near_done_ns_.store(0);
    t_plan_done_ns_.store(0);
    t_goal_sent_ns_.store(0);
    t_goal_accepted_ns_.store(0);
    t_first_cmd_ns_.store(0);
    t_first_motion_ns_.store(0);
    timing_active_.store(true);
    (void)index; (void)total; (void)name;
  }

  void timingEnd(size_t index, size_t total, const std::string & name)
  {
    timing_active_.store(false);
    const int64_t t0 = t_begin_ns_.load();
    const int64_t t_end = steadyNowNs();
    auto ms = [t0](int64_t v) -> std::string {
        if (v == 0 || t0 == 0) { return "-"; }
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.0f", static_cast<double>(v - t0) / 1.0e6);
        return std::string(buf);
      };
    RCLCPP_INFO(get_logger(),
      "[TIMING] 航点 %zu/%zu (%s)  near=%sms plan=%sms goal_sent=%sms "
      "goal_accept=%sms first_cmd=%sms first_motion=%sms total=%sms",
      index, total, name.c_str(),
      ms(t_near_done_ns_.load()).c_str(), ms(t_plan_done_ns_.load()).c_str(),
      ms(t_goal_sent_ns_.load()).c_str(), ms(t_goal_accepted_ns_.load()).c_str(),
      ms(t_first_cmd_ns_.load()).c_str(), ms(t_first_motion_ns_.load()).c_str(),
      ms(t_end).c_str());
  }

  /// 起点可规划性自检（把 Smac 的 "Starting point in lethal space" 提前暴露）
  /// ------------------------------------------------------------
  /// 2026-10-26 现场：车在 (0.79, 0.25)，静态地图那里有 1.72 m 净空，
  /// 但 Nav2 连刷 60 秒 `Starting point in lethal space! Cannot create feasible plan.`，
  /// BT 反复 Spin + Wait 全失败，最后只能 Ctrl+C。
  /// 判定来源：Smac 的 inCollision() 对起点看【中心格】：
  ///   中心格 == UNKNOWN(-1) 且不允许穿未知  → 碰撞
  ///   中心格 >= INSCRIBED(发布值 99)        → 碰撞
  /// 而静态地图是自由的 ⇒ 只能是【实时 obstacle_layer】在车心 0.26 m 内
  /// 标了东西（人或杂物），或 TF 位姿与车的实际位置不一致（搬车后没重跑 manda init）。
  /// 处理：先报清楚 → 清两层代价图 → 等 1.5 s 重查 → 仍不行就明确终止，
  ///       不再让 BT 白白折腾一分钟。
  bool ensureStartPlannable(const char * stage)
  {
    static constexpr int kInscribed = 99;   // 发布尺度：253(INSCRIBED) -> 99

    auto read_cost = [this](int & cost, double & x, double & y) -> bool {
        double d = 0.0, ey = 0.0, es = 0.0;
        geometry_msgs::msg::PoseStamped dm;
        if (!getPoseError(dm, d, ey, es)) {
          return false;
        }
        x = last_cur_x_;
        y = last_cur_y_;
        cost = costAt(x, y);
        return true;
      };

    // 车心到“最近不可通行格”的距离（点到格中心）。
    //   若 ≈ 静态地图净空(1.7 m) → 说明阻挡不是真障碍，而是 UNKNOWN 格 / 坐标系不一致；
    //   若 ≈ 0.1~0.3 m       → 传感器真的看到了东西（或 TF 位姿与实际位置不符）。
    auto nearest_blocked = [this](double wx, double wy, double radius, int & min_cost) -> double {
        min_cost = 0;
        if (!costmap_) {
          return -1.0;
        }
        const auto & info = costmap_->info;
        if (info.resolution <= 1e-9) {
          return -1.0;
        }
        const int cx = static_cast<int>(std::floor((wx - info.origin.position.x) / info.resolution));
        const int cy = static_cast<int>(std::floor((wy - info.origin.position.y) / info.resolution));
        const int r = static_cast<int>(std::ceil(radius / info.resolution));
        double best = -1.0;
        for (int dy = -r; dy <= r; ++dy) {
          for (int dx = -r; dx <= r; ++dx) {
            const int mx = cx + dx;
            const int my = cy + dy;
            if (mx < 0 || my < 0 ||
              mx >= static_cast<int>(info.width) || my >= static_cast<int>(info.height))
            {
              continue;
            }
            const int c = costmap_->data[static_cast<size_t>(my) * info.width + mx];
            if (!((c == -1) || (c >= kInscribed))) {
              continue;
            }
            const double gx = info.origin.position.x + (mx + 0.5) * info.resolution;
            const double gy = info.origin.position.y + (my + 0.5) * info.resolution;
            const double dist = std::hypot(gx - wx, gy - wy);
            if (best < 0.0 || dist < best) {
              best = dist;
              min_cost = c;
            }
          }
        }
        return best;
      };

    int c = 0;
    double x = 0.0, y = 0.0;
    if (!read_cost(c, x, y)) {
      return true;   // 读不到位姿就不拦，交给导航自己报
    }
    const bool bad = (c == -2) || (c == -1) || (c >= kInscribed);
    if (!bad) {
      return true;
    }

    RCLCPP_WARN(get_logger(),
      "[起点自检] %s: 当前位姿 (%.3f, %.3f) 在全局代价图上 cost=%d"
      "（>=%d 即 INSCRIBED、-1 为未知）—— Smac 会直接报 "
      "\"Starting point in lethal space\"。先清一次两层代价图再复查。",
      stage, x, y, c, kInscribed);
    {
      int mc = 0;
      const double db = nearest_blocked(x, y, 2.0, mc);
      RCLCPP_WARN(get_logger(),
        "[起点自检] 车心到最近不可通行格: %.3f m（该格 cost=%d）。"
        "静态地图在同一点有 1.7 m 净空 ⇒ %.3f m 说明是传感器实时看到的东西（或 TF 位姿与实际位置不符）。",
        db, mc, db);
    }

    auto call_clear = [this](rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr cli,
        const char * name) {
        if (!cli->service_is_ready()) {
          RCLCPP_WARN(get_logger(), "[起点自检] %s 服务未就绪，跳过", name);
          return;
        }
        auto req = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
        auto fut = cli->async_send_request(req);
        if (rclcpp::spin_until_future_complete(shared_from_this(), fut,
            std::chrono::seconds(3)) != rclcpp::FutureReturnCode::SUCCESS)
        {
          RCLCPP_WARN(get_logger(), "[起点自检] %s 调用超时", name);
        }
      };
    call_clear(global_clear_client_, "global_costmap/clear");
    call_clear(local_clear_client_, "local_costmap/clear");

    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    // 等代价图刷新（全局 1 Hz）
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < until) {
      rclcpp::spin_some(get_node_base_interface());
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    int c2 = 0;
    double x2 = 0.0, y2 = 0.0;
    if (!read_cost(c2, x2, y2)) {
      return true;
    }
    if (!((c2 == -2) || (c2 == -1) || (c2 >= kInscribed))) {
      RCLCPP_INFO(get_logger(), "[起点自检] %s: 清图后 cost=%d，已可规划，继续", stage, c2);
      return true;
    }

    int mc2 = 0;
    const double db2 = nearest_blocked(x2, y2, 2.0, mc2);
    RCLCPP_ERROR(get_logger(),
      "[起点自检] %s: 清图后当前位姿 (%.3f, %.3f) 仍不可规划（cost=%d, 最近阻挡 %.3f m）。\n"
      "  ⇒ 请按顺序排查：\n"
      "    ① 车心周围 30cm 内是否真有人/物或贴着门框（让开即可）\n"
      "    ② TF 位姿是否与实际位置不符（搬过车 → 把车放回标记起点后跑 manda init）\n"
      "    ③ 单步确认: ros2 topic echo /amcl_pose --once\n"
      "                 ros2 topic echo /scan --once（看最近距离）\n"
      "  终止本次任务，不发送任何导航目标。",
      stage, x2, y2, c2, db2);
    publishStop();
    return false;
  }

  bool waitForNavServer()
  {
    RCLCPP_INFO(get_logger(), "等待导航服务器...");
    if (!nav_client_->wait_for_action_server(std::chrono::seconds(nav_server_wait_sec_))) {
      RCLCPP_ERROR(get_logger(), "导航服务器在 %d 秒内不可用", nav_server_wait_sec_);
      return false;
    }
    // ★ action server 存在 ≠ 节点 active。必须再查 lifecycle。
    if (!waitForNavStackActive(nav_active_wait_sec_)) {
      RCLCPP_ERROR(get_logger(),
        "导航栈不是 active：拒绝发送任何航点目标。\n"
        "  最常见原因是断流保护把导航栈停了（PAUSE/SHUTDOWN）或 launch 还没起完。\n"
        "  处理：ros2 lifecycle get /bt_navigator 确认为 active [3]；\n"
        "        若是 finalized [4]，必须重启导航栈（RESUME 无效）。");
      return false;
    }
    RCLCPP_INFO(get_logger(), "导航服务器已就绪");
    return true;
  }

  /// 一次 Nav2 导航尝试的结果。
  /// terminal_stop=true 表示“本节点按 XY≤3cm 主动取消”，属于正常末端接管，
  /// 不是任务取消；near_takeover=true 表示“在 1m 包络内按近距策略提前接管”；
  /// fault_stop=true 表示急停/接管/运动保护锁存。
  struct NavAttempt
  {
    rclcpp_action::ResultCode code{rclcpp_action::ResultCode::ABORTED};
    bool terminal_stop{false};
    bool near_takeover{false};
    bool fault_stop{false};
    bool external_cancel{false};
    /// 取消后未收到 action 结束确认 / 无法确认目标已失效：禁止任何末端接管
    bool action_uncertain{false};
    /// ★ 2026-12-03：因“末端阶段已锁定”被拒绝发送（防御性，正常不应出现）
    bool nav_goal_refused{false};
  };

  /// 发送一次 NavigateToPose 目标并等待结果。
  /// terminal_stop_at_xy=true 时，在等待期间持续测量真实目标误差：
  ///   · XY ≤ position_tolerance_m_(3cm) ⇒ 取消 Nav2，交末端状态机；
  ///   · 或满足 1m 包络内的“阿克曼已完成不了”特征 ⇒ 取消并走近距接管。
  /// terminal_target 是最终任务位姿（含最终 yaw）；为空时用 pose。
  NavAttempt sendNavGoalAndWait(
    const geometry_msgs::msg::PoseStamped & pose,
    const std::string & waypoint_name,
    size_t waypoint_index,
    size_t waypoint_total,
    int timeout_sec,
    const std::string & behavior_tree = "",
    bool terminal_stop_at_xy = false,
    const geometry_msgs::msg::PoseStamped * terminal_target = nullptr,
    bool near_takeover_at_1m = false)
  {
    // ============================================================
    // ★ 2026-12-03：末端阶段硬锁（任务书硬约束）
    // ------------------------------------------------------------
    // 进入末端接管后，本航点**禁止**再发送任何 NavigateToPose 目标。
    // 这是纯防御性检查：删除“位置精修”分支后，正常路径不会再走到这里；
    // 但只要有人（或以后的新代码）在末端阶段试图重发目标，就会在这里
    // 被拦下并按失败终止 —— 绝不放行阿克曼绕行。
    // ============================================================
    if (!waypoint_nav::terminalPhaseAllowsNavGoal(terminal_phase_locked_)) {
      RCLCPP_ERROR(get_logger(),
        "拒绝发送导航目标（航点 %zu/%zu %s）：本航点已进入末端接管阶段，"
        "位置/姿态只允许由安全旋转 + 安全蟹行完成；"
        "剩余几厘米用 DUBIN(R_min=%.2f m) 无法规划，"
        "重发只会触发恢复动作把车开离目标 ⇒ 停车终止",
        waypoint_index, waypoint_total, waypoint_name.c_str(),
        min_turning_radius_hint_);
      publishStopFor(0.3);
      NavAttempt refused;
      refused.code = rclcpp_action::ResultCode::ABORTED;
      refused.fault_stop = true;
      refused.nav_goal_refused = true;
      return refused;
    }

    auto goal_pose = pose;
    goal_pose.header.stamp = now();

    NavigateToPose::Goal goal;
    goal.pose = goal_pose;
    // 非空 = 指定 nav2 用哪个 BT 文件跑本目标。
    // 近距离分流已在本节点做过时，这里指向"无 route"的变体，
    // 避免 bt_navigator 内的 MandaNearBranchRouter 再接管一次。
    if (!behavior_tree.empty()) {
      goal.behavior_tree = behavior_tree;
      RCLCPP_INFO(get_logger(),
        "本段已由 JSON 做过近距离分流 ⇒ 指定 BT=%s（不再让 BT 二次接管）",
        behavior_tree.c_str());
    }

    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    options.goal_response_callback =
      [this](const GoalHandleNav::SharedPtr & goal_handle) {
        if (!goal_handle) {
          RCLCPP_WARN(get_logger(), "目标被服务器拒绝");
        } else {
          if (timing_active_.load() && t_goal_accepted_ns_.load() == 0) {
            t_goal_accepted_ns_.store(steadyNowNs());
          }
          RCLCPP_INFO(get_logger(), "目标已被接受");
        }
      };

    options.feedback_callback =
      [this, waypoint_name, waypoint_index, waypoint_total](
        GoalHandleNav::SharedPtr,
        const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
        const double eta_sec =
          rclcpp::Duration(feedback->estimated_time_remaining).seconds();
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
          "航点 %zu/%zu (%s) 进行中: 剩余距离=%.2f m, 预计剩余=%.1f s, 恢复次数=%d",
          waypoint_index, waypoint_total, waypoint_name.c_str(),
          feedback->distance_remaining, eta_sec, feedback->number_of_recoveries);
      };

    RCLCPP_INFO(get_logger(),
      "发送导航目标: 航点 %zu/%zu (%s), frame=%s, x=%.3f, y=%.3f, z=%.3f",
      waypoint_index, waypoint_total, waypoint_name.c_str(),
      goal_pose.header.frame_id.c_str(),
      goal_pose.pose.position.x, goal_pose.pose.position.y, goal_pose.pose.position.z);

    // ★ 2026-12-02：**发送前必须确认运动保护为 READY**，而不只是"没锁存"。
    //   现场评审指出：STARTING（启动中未武装）和 FAIL（已武装但不健康）
    //   都没有锁存，但都不允许动车。判定逻辑在 decidePreSendGate() 里
    //   （纯函数，test_startup_gate.cpp 覆盖）。
    //   这里用**零等待**读取：只否决、不新增等待。
    {
      bool active = false;
      std::string detail;
      const bool active_known = queryNavStackActive(active, detail);
      waypoint_nav::GateInput gin;
      gin.nav_server_ok = nav_client_->action_server_is_ready();
      gin.nav_active_ok = active_known ? active : true;  // 查不到不否决
      gin.guard_ready = motionGuardReady();
      gin.guard_latched = guardLatched();
      gin.loc_ok = localizationReady();
      gin.tf_ok = tfReady();
      gin.require_guard = require_motion_guard_ready_;
      gin.require_loc = wait_for_pose_memory_;
      const auto dec = waypoint_nav::decidePreSendGate(gin);
      if (dec.action != waypoint_nav::GateAction::Pass) {
        RCLCPP_ERROR(get_logger(),
          "发送前复核未通过：%s。运动保护状态: %s；导航栈: %s",
          dec.reason, motionGuardStatus().c_str(),
          active_known ? (active ? "active" : detail.c_str()) : "查询失败");
        return NavAttempt{rclcpp_action::ResultCode::ABORTED, false, false, false};
      }
    }

    auto send_goal_future = nav_client_->async_send_goal(goal, options);
    if (timing_active_.load() && t_goal_sent_ns_.load() == 0) {
      t_goal_sent_ns_.store(steadyNowNs());
    }
    if (rclcpp::spin_until_future_complete(shared_from_this(), send_goal_future,
      std::chrono::seconds(goal_response_timeout_sec_)) != rclcpp::FutureReturnCode::SUCCESS)
    {
      RCLCPP_ERROR(get_logger(), "发送目标失败（%d 秒内未收到响应）", goal_response_timeout_sec_);
      return NavAttempt{rclcpp_action::ResultCode::ABORTED, false, false, false};
    }

    auto goal_handle = send_goal_future.get();

    // ---- 2026-10-23: 目标被拒时的诊断与一次重试 ----
    // 现场事故（17:47:19）：只有基础定位在跑（chassis_bridge/amcl/map_server），
    // nav2 导航节点（controller/planner/bt_navigator）一个都没启动，
    // 但 `wait_for_action_server` 却返回"就绪" —— 因为 DDS 里残留着上一次
    // 导航的 navigate_to_pose 端点（与 lifecycle 那个 2 秒超时同源）。
    // 于是发目标 → 无人应答 → goal_handle 为空 →"目标被拒绝"。
    // 处理：明确提示 + 等 3 秒重试一次（覆盖导航栈刚启动/刚切换的情况）。
    if (!goal_handle) {
      RCLCPP_WARN(get_logger(),
        "目标被拒绝 —— 最常见原因是【导航栈未启动或未 active】"
        "（只有 manda-localization 在跑，或 7 个 nav2 节点还没 active）。");
      // ★ 2026-11-30：不再“等 3 秒重试一次”就放弃。
      //   现场真因是导航栈被断流保护 PAUSE/SHUTDOWN 了，3 秒修不好；
      //   而且“放弃本航点”会连带终止整个航点任务，把一次可恢复的
      //   栈未就绪放大成任务失败。改成：先查真实 lifecycle 状态，
      //   在预算内等它 active，再重试一次。
      if (!waitForNavStackActive(nav_active_wait_sec_)) {
        RCLCPP_ERROR(get_logger(),
          "导航栈在 %d 秒内未变为 active，放弃本航点。\n"
          "  请确认 launch 已打出 bringup gate passed，且没有断流保护锁存。",
          nav_active_wait_sec_);
        return NavAttempt{rclcpp_action::ResultCode::ABORTED, false, false, false};
      }
      if (!nav_client_->wait_for_action_server(std::chrono::seconds(5))) {
        RCLCPP_ERROR(get_logger(),
          "导航栈已 active 但 action server 不可用（DDS 端点残留？）"
          "建议: ros2 run manda_bringup wait_nav_services_gone");
        return NavAttempt{rclcpp_action::ResultCode::ABORTED, false, false, false};
      }
      auto retry_future = nav_client_->async_send_goal(goal, options);
      if (rclcpp::spin_until_future_complete(shared_from_this(), retry_future,
        std::chrono::seconds(goal_response_timeout_sec_)) !=
        rclcpp::FutureReturnCode::SUCCESS)
      {
        RCLCPP_ERROR(get_logger(), "重试发送目标失败（无响应）");
        return NavAttempt{rclcpp_action::ResultCode::ABORTED, false, false, false};
      }
      goal_handle = retry_future.get();
      if (!goal_handle) {
        RCLCPP_ERROR(get_logger(),
          "重试仍被拒绝 —— 请先启动并确认导航栈 active 再跑航点："
          "ros2 run manda_bringup manda nav start（等 Managed nodes are active）");
        return NavAttempt{rclcpp_action::ResultCode::ABORTED, false, false, false};
      }
      RCLCPP_INFO(get_logger(), "重试成功，目标已被接受");
    }

    // ============================================================
    // ★ 2026-12-02：等待期间主动监视真实目标 XY
    // ------------------------------------------------------------
    // 不能等 Nav2 自己报成功再判位姿：它的 GoalChecker 看的是“路径终点”，
    // 而规划器 tolerance 允许路径终点离真实目标数厘米。本轮策略要求
    // “实际 XY≤3cm 就停止阿克曼”，因此必须在目标执行期间持续测量，
    // 达标就主动取消 Nav2 目标，再走停稳/交接/旋转/蟹行流程。
    // ============================================================
    NavAttempt attempt;
    auto result_future = nav_client_->async_get_result(goal_handle);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(timeout_sec);
    bool cancel_sent = false;
    bool cancel_for_terminal = false;
    bool cancel_for_near_takeover = false;
    bool cancel_for_fault = false;
    double low_cmd_since = -1.0;   // 亚底盘下限指令 + 实测停住的起始时刻

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (result_future.wait_for(100ms) == std::future_status::ready) {
        break;
      }
      rclcpp::spin_some(get_node_base_interface());

      // 故障/急停/人工接管：立即取消，并要求调用方停车退出，
      // 绝不当成“正常末端接管”去切换运动模式。
      if (!cancel_sent && (guardLatched() || motionStateFault())) {
        cancel_for_fault = true;
        cancel_sent = true;
        RCLCPP_ERROR(get_logger(),
          "导航中检测到故障/急停/人工接管（%s）⇒ 取消 Nav2 目标，"
          "停车终止，不切换运动模式", motionGuardStatus().c_str());
        nav_client_->async_cancel_goal(goal_handle);
      }

      if (!cancel_sent && terminal_stop_at_xy) {
        const auto & target = terminal_target ? *terminal_target : pose;
        double dist = 0.0, yaw_err = 0.0, signed_yaw_err = 0.0;
        if (getPoseError(target, dist, yaw_err, signed_yaw_err)) {
          const bool near_enabled =
            near_takeover_at_1m && near_takeover_while_navigating_ &&
            near_crab_enable_ && multimode_enable_;
          const double cmd_vx = std::abs(cmd_vx_.load());
          const double odom_vx = std::abs(odom_vx_.load());
          const double odom_wz = std::abs(odom_wz_.load());
          const bool below_min =
            cmd_vx > 1e-4 && cmd_vx < near_takeover_min_speed_mps_;
          const bool stopped_now = odom_vx < 0.01 && odom_wz < 0.02;

          // 亚下限指令计时：只统计“桥已经把非零指令归零”的情形，
          // 纯零速（Nav2 恢复/清图）不计入，避免误接管。
          const double now_sec = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
          if (near_enabled && dist <= near_crab_max_dist_m_ &&
            below_min && stopped_now)
          {
            if (low_cmd_since < 0.0) {
              low_cmd_since = now_sec;
            }
          } else {
            low_cmd_since = -1.0;
          }

          NearTakeoverInput in;
          in.dist_m = dist;
          in.yaw_err_rad = yaw_err;
          in.cmd_vx_mps = cmd_vx;
          in.odom_vx_mps = odom_vx;
          in.odom_wz_radps = odom_wz;
          in.low_cmd_elapsed_sec =
            low_cmd_since < 0.0 ? -1.0 : now_sec - low_cmd_since;
          in.envelope_enabled = near_enabled;
          in.envelope_m = near_crab_max_dist_m_;
          in.xy_tol_m = position_tolerance_m_;
          in.yaw_tol_rad = yaw_tolerance_rad_;
          in.yaw_ready_xy_m = near_takeover_xy_ready_m_;
          in.min_speed_mps = near_takeover_min_speed_mps_;
          in.stall_sec = near_takeover_stall_sec_;

          switch (decideNearTakeover(in)) {
            case NearTakeoverTrigger::XY_REACHED:
              cancel_for_terminal = true;
              cancel_sent = true;
              RCLCPP_INFO(get_logger(),
                "[末端] 实际 XY 已收敛到 %.3f m ≤ %.3f m ⇒ 主动取消 Nav2 目标"
                "（当前 yaw %.2f°，交给后续朝向阶段）",
                dist, position_tolerance_m_, yaw_err * 180.0 / M_PI);
              nav_client_->async_cancel_goal(goal_handle);
              break;

            case NearTakeoverTrigger::YAW_ONLY:
              cancel_for_near_takeover = true;
              cancel_sent = true;
              RCLCPP_INFO(get_logger(),
                "[近距接管] 距目标 %.3f m ≤ %.3f m，|yaw|=%.2f° > %.2f°，"
                "指令 vx=%.4f 已是亚下限圆弧 ⇒ 阿克曼已完成不了最终姿态，"
                "提前取消 Nav2，交给近距链路（先转到 task_yaw，再蟹行）"
                "+ 执行权交接",
                dist, near_takeover_xy_ready_m_,
                yaw_err * 180.0 / M_PI, yaw_tolerance_rad_ * 180.0 / M_PI,
                cmd_vx);
              nav_client_->async_cancel_goal(goal_handle);
              break;

            case NearTakeoverTrigger::DEADBAND_STALL:
              cancel_for_near_takeover = true;
              cancel_sent = true;
              RCLCPP_WARN(get_logger(),
                "[近距接管] 距目标 %.3f m ≤ %.3f m，指令 vx=%.4f m/s "
                "低于底盘下限 %.4f 且实测已停 %.1f s（桥已归零）⇒ "
                "提前取消 Nav2，交给近距链路 + 执行权交接"
                "（最终仍要求 XY≤%.3f m、|yaw|≤%.2f°）",
                dist, near_crab_max_dist_m_, cmd_vx,
                near_takeover_min_speed_mps_, in.low_cmd_elapsed_sec,
                position_tolerance_m_, yaw_tolerance_rad_ * 180.0 / M_PI);
              nav_client_->async_cancel_goal(goal_handle);
              break;

            case NearTakeoverTrigger::NONE:
              break;
          }
        }
      }
    }

    if (!cancel_sent && result_future.wait_for(0ms) != std::future_status::ready) {
      RCLCPP_ERROR(get_logger(), "导航超时（%d 秒），取消目标", timeout_sec);
      nav_client_->async_cancel_goal(goal_handle);
      cancel_sent = true;
      cancel_for_terminal = false;
    }

    if (cancel_sent) {
      // 取消后必须等 action 真正结束，才能保证 Nav2 不再下发速度；
      // 之后的停稳/owner 交接检查才算数。
      const auto cancel_deadline = std::chrono::steady_clock::now() + 10s;
      while (rclcpp::ok() &&
        result_future.wait_for(100ms) != std::future_status::ready &&
        std::chrono::steady_clock::now() < cancel_deadline)
      {
        rclcpp::spin_some(get_node_base_interface());
      }
      if (result_future.wait_for(0ms) != std::future_status::ready) {
        RCLCPP_ERROR(get_logger(),
          "已取消 Nav2 目标，但 10 秒内未收到 action 结束确认 ⇒ 视为失败，"
          "且禁止随后切换运动模式（目标可能仍在执行）");
        attempt.code = rclcpp_action::ResultCode::ABORTED;
        attempt.fault_stop = cancel_for_fault;
        attempt.action_uncertain = true;
        return attempt;
      }
      attempt.code = result_future.get().code;
      attempt.terminal_stop = cancel_for_terminal;
      attempt.near_takeover = cancel_for_near_takeover;
      attempt.fault_stop = cancel_for_fault;
      RCLCPP_INFO(get_logger(),
        "Nav2 目标已结束: code=%s（terminal_stop=%d near_takeover=%d fault_stop=%d）",
        resultCodeToString(attempt.code),
        static_cast<int>(attempt.terminal_stop),
        static_cast<int>(attempt.near_takeover),
        static_cast<int>(attempt.fault_stop));
      return attempt;
    }

    attempt.code = result_future.get().code;
    // 外部取消：不是本节点的末端接管，不得切换模式
    attempt.external_cancel =
      attempt.code == rclcpp_action::ResultCode::CANCELED;
    return attempt;
  }

  // ============================================================
  // 末端控制（2026-12-02 制定，2026-12-03 改为 **yaw 优先 + 末端锁定**）
  // ------------------------------------------------------------
  // 导航目标（navigation_pose）**只**负责“远距到达”：
  //   · 执行期间持续测真实目标 XY，≤ 3cm 就取消 Nav2；
  //   · 或满足 1m 包络内的“阿克曼已完成不了”特征 ⇒ 取消并走近距接管；
  //   · 取消后等停稳 + 执行权交还；
  //   · 此后**锁定本航点**：位置/姿态只由安全旋转 + 安全蟹行完成。
  //
  // ★ 2026-12-03：为什么必须删掉“位置精修”
  //   现场 15:18（航点 1/4）：取消时 XY 0.029 m，停稳后 0.049 m（滑行），
  //   旧代码因此重发 NavigateToPose；剩余 4.9 cm 用 DUBIN(R_min=0.5)
  //   无法规划 ⇒ behavior_server 恢复动作把车开出 3 m 并画 R=0.56 m 圆弧。
  //   结论：几厘米量级只能靠蟹行，重发目标必然触发恢复、越修越远。
  // final_pose 是包含任务最终 yaw 的位姿（rotate_in_place 时与导航位姿不同）。
  // ============================================================
  bool navigateToPose(
    const geometry_msgs::msg::PoseStamped & navigation_pose,
    const geometry_msgs::msg::PoseStamped & final_pose,
    const std::string & waypoint_name,
    size_t waypoint_index,
    size_t waypoint_total,
    bool enable_refine,
    const std::string & behavior_tree = "")
  {
    // ★ 2026-12-03：每个航点开始时复位末端锁。
    //   本函数内只有“远距导航”这一段允许发 NavigateToPose；
    //   一旦按 XY≤3cm 取消 / 1m 包络接管，就立刻上锁，
    //   之后不可能再发第二个目标（旧的位置精修分支已删除）。
    terminal_phase_locked_ = false;
    const auto nav_start_time = now();
    // ★ 2026-12-04：途中 ABORTED 的同航点有限重试（详见参数声明处说明）。
    //   只重试「非取消 / 非急停 / 非动作不确定」的 ABORTED，且必须在
    //   motion_guard 就绪 + 位姿链连续新鲜之后；不跳过航点、不放宽容差。
    NavAttempt attempt;
    int abort_retries = 0;
    for (;;) {
      attempt = sendNavGoalAndWait(navigation_pose, waypoint_name,
        waypoint_index, waypoint_total, nav_timeout_sec_, behavior_tree,
        /*terminal_stop_at_xy=*/true,
        /*terminal_target=*/&final_pose,
        /*near_takeover_at_1m=*/true);

      const bool unattributed_abort =
        waypoint_nav::isRetryableNavAbort({
          static_cast<int8_t>(attempt.code), attempt.external_cancel,
          attempt.action_uncertain, attempt.fault_stop, attempt.terminal_stop,
          attempt.near_takeover});
      if (!unattributed_abort ||
        !waypoint_nav::navAbortRetryBudgetLeft(abort_retries, nav_abort_retry_max_))
      {
        break;
      }
      if (!motionGuardReady()) {
        RCLCPP_WARN(get_logger(),
          "航点 %zu/%zu (%s): ABORTED 但运动保护未就绪 ⇒ 不重试（%s）",
          waypoint_index, waypoint_total, waypoint_name.c_str(),
          motionGuardStatus().c_str());
        break;
      }
      ++abort_retries;
      RCLCPP_WARN(get_logger(),
        "航点 %zu/%zu (%s): Nav2 ABORTED 且非取消/非急停/非动作不确定 ⇒ "
        "判为临时链路断流，同航点重试 %d/%d（等恢复最长 %.1f s；"
        "航点进度不前进、不跳过）",
        waypoint_index, waypoint_total, waypoint_name.c_str(),
        abort_retries, nav_abort_retry_max_, nav_abort_retry_wait_sec_);
      if (!waitForFreshPose(nav_abort_retry_wait_sec_, terminal_tf_fresh_sec_,
                            "ABORT重试"))
      {
        RCLCPP_ERROR(get_logger(),
          "航点 %zu/%zu (%s): 链路未在 %.1f s 内恢复 ⇒ 不再重试，按失败终止",
          waypoint_index, waypoint_total, waypoint_name.c_str(),
          nav_abort_retry_wait_sec_);
        break;
      }
      if (!motionGuardReady()) {
        RCLCPP_ERROR(get_logger(),
          "航点 %zu/%zu (%s): 链路虽恢复但运动保护未就绪 ⇒ 不重试（%s）",
          waypoint_index, waypoint_total, waypoint_name.c_str(),
          motionGuardStatus().c_str());
        break;
      }
      publishStopFor(0.3);
      RCLCPP_INFO(get_logger(),
        "航点 %zu/%zu (%s): 链路已明确恢复，重新发送**同一航点**目标"
        "（第 %d 次重试，剩余距离/路径由 Nav2 从当前位姿重新规划）",
        waypoint_index, waypoint_total, waypoint_name.c_str(), abort_retries);
    }

    if (attempt.fault_stop) {
      publishStopFor(0.3);
      if (attempt.nav_goal_refused) {
        RCLCPP_ERROR(get_logger(),
          "航点 %zu/%zu (%s): 导航目标被末端锁拒绝（不应发生）⇒ 停车终止",
          waypoint_index, waypoint_total, waypoint_name.c_str());
      } else {
        RCLCPP_ERROR(get_logger(),
          "航点 %zu/%zu (%s): 导航中发生故障/急停/人工接管 ⇒ 停车终止，"
          "不进行末端接管、不切换运动模式",
          waypoint_index, waypoint_total, waypoint_name.c_str());
      }
      return false;
    }

    if (attempt.code != rclcpp_action::ResultCode::SUCCEEDED &&
      !attempt.terminal_stop && !attempt.near_takeover)
    {
      RCLCPP_ERROR(get_logger(),
        "航点 %zu/%zu (%s): Nav2 未正常完成: %s"
        "（external_cancel=%d action_uncertain=%d），原因不明确的失败禁止末端接管",
        waypoint_index, waypoint_total, waypoint_name.c_str(),
        resultCodeToString(attempt.code),
        static_cast<int>(attempt.external_cancel),
        static_cast<int>(attempt.action_uncertain));
      return false;
    }

    if (attempt.near_takeover) {
      RCLCPP_WARN(get_logger(),
        "航点 %zu/%zu (%s): 在 1m 近距包络内提前接管（阿克曼已完成不了，"
        "见上方 [近距接管]），耗时 %.2f 秒",
        waypoint_index, waypoint_total, waypoint_name.c_str(),
        (now() - nav_start_time).seconds());
    } else if (attempt.terminal_stop) {
      RCLCPP_INFO(get_logger(),
        "航点 %zu/%zu (%s): 已按 XY≤%.3f m 主动取消 Nav2 目标，耗时 %.2f 秒 ⇒ "
        "进入末端位置/朝向两阶段控制",
        waypoint_index, waypoint_total, waypoint_name.c_str(),
        position_tolerance_m_, (now() - nav_start_time).seconds());
    } else {
      RCLCPP_INFO(get_logger(),
        "航点 %zu/%zu (%s): Nav2 报告导航成功，耗时 %.2f 秒 ⇒ "
        "进入末端位置/朝向两阶段核验",
        waypoint_index, waypoint_total, waypoint_name.c_str(),
        (now() - nav_start_time).seconds());
    }

    // 取消/成功后都必须先让底盘真正停住，再谈“位置精修/朝向调整”。
    publishStopFor(0.6);
    if (!waitUntilStopped(5.0, 0.40, 0.01, 0.02)) {
      RCLCPP_ERROR(get_logger(),
        "航点 %zu/%zu (%s): 无法确认底盘停稳 ⇒ 终止，不发送任何运动指令",
        waypoint_index, waypoint_total, waypoint_name.c_str());
      return false;
    }

    // ============================================================
    // ★ 2026-12-02：1m 近距接管分支
    // ------------------------------------------------------------
    // 此时已确认：Nav2 目标结束 + 底盘停稳 + 执行权已交还（上方）。
    // 直接交给已有的近距离链路，而不是再次发 Nav2 目标：
    //   · /execute_leg（near_branch_only）：|Δyaw|>3° ⇒ 先转到 task_yaw，
    //     停稳后保持朝向蟹行；|Δyaw|≤3° ⇒ 保持当前朝向蟹行；
    //   · 完成后仍走 runWaypointFinalAcceptance 做 3cm/3° 最终验收；
    //   · 几何拒绝 ⇒ 回退到末端安全蟹行/旋转（仍不用阿克曼绕行）。
    // 顺序不能反：必须先完成“取消 + 停稳 + 交接”才允许切运动模式。
    // ============================================================
    if (attempt.near_takeover) {
      return runNavigationNearTakeover(
        final_pose, waypoint_name, waypoint_index, waypoint_total);
    }

    // ============================================================
    // ★ 2026-12-03：末端阶段开始 —— **锁定本航点的运动模式**
    // ------------------------------------------------------------
    // 从这里开始，本航点的位置与姿态只允许由「安全原地旋转 + 安全蟹行」
    // 完成。任何再次调用 NavigateToPose 的行为都被 terminal_phase_locked_
    // 硬拦截（见 sendNavGoalAndWait 开头）。
    //
    // 【为什么必须删掉旧的“位置精修”分支】
    //   2026-12-03 15:18 现场（航点 1/4）：
    //     15:18:49 按 XY=0.029 m 主动取消（车速还有 0.077 m/s）
    //     15:18:51 停稳复测 XY=0.049 m ⇒ 旧代码判定“位置仍超差”
    //              ⇒ 重新发送 NavigateToPose（最多 2 次，单次 30 s）
    //     15:18:54~15:19:18 Nav2 反复触发恢复（剩余距离 0.00→3.09→2.80 m），
    //              底盘出现 R=0.56 m 的圆弧 —— 就是肉眼看到的“到点后绕圈”
    //     15:19:21 精修超时取消，才终于进入旋转/蟹行
    //   根因是几何不可行：剩余 4.9 cm，而 SmacPlannerHybrid 是 DUBIN、
    //   minimum_turning_radius=0.50 m —— 规划器算不出路径就只能失败，
    //   behavior_server 的恢复动作会把车开离目标，越修越远。
    //   因此精修分支被**删除**（不是关闭）：用参数禁止仍可能被现场改回来。
    // ============================================================
    terminal_phase_locked_ = true;

    double xy_err = 0.0;
    double yaw_err_deg = 0.0;
    if (!measureTerminalError(final_pose, xy_err, yaw_err_deg)) {
      RCLCPP_ERROR(get_logger(), "航点 %s: 无法读取末端真实位姿", waypoint_name.c_str());
      return false;
    }

    RCLCPP_INFO(get_logger(),
      "航点 %zu/%zu (%s): 末端阶段开始（已锁定：本航点不再发送任何 "
      "NavigateToPose 目标）｜取消时 XY 曾到 %.3f m，停稳复测 XY %.3f m / "
      "yaw %+.2f° ⇒ 先按 yaw 判断，再用蟹行补位置",
      waypoint_index, waypoint_total, waypoint_name.c_str(),
      position_tolerance_m_, xy_err, yaw_err_deg);

    // enable_refine 在新策略下不再触发 Nav2 重发；保留参数只为兼容旧 launch。
    if (enable_refine && enable_pose_refine_ && xy_err > position_tolerance_m_) {
      RCLCPP_INFO(get_logger(),
        "位置超差 %.3f m > %.3f m，但**不重发导航目标**（DUBIN R_min=%.2f m "
        "在几厘米量级无法规划，会触发恢复动作把车开离目标）⇒ 由安全蟹行收敛",
        xy_err, position_tolerance_m_, min_turning_radius_hint_);
    }

    return runWaypointFinalAcceptance(final_pose, waypoint_name, waypoint_index, waypoint_total);
  }

  // ============================================================
  // ★ 2026-12-02：导航中 1m 近距接管的执行器
  // ------------------------------------------------------------
  // 前置条件（由调用方保证）：
  //   · Nav2 目标已结束（本节点主动取消并等到 action 结果）；
  //   · 底盘已实测停稳；
  //   · 0x01/ACTIVE_01/owner=NONE/token=0 执行权已交还。
  // 执行顺序（复用已有近距策略，不新增运动能力）：
  //   ① /execute_leg（near_branch_only）：
  //        |Δyaw| ≤ 3°  → B：保持当前朝向蟹行到目标；
  //        |Δyaw| > 3°  → C：先原地转到 task_yaw，停稳，再蟹行到目标；
  //        位置已 ≤3cm  → R：只转到 task_yaw（由协调器判断）。
  //   ② 执行器成功后再确认停稳/交接，然后走公共航点最终验收。
  //   ③ 协调器“执行前拒绝”（几何不可行，未产生运动）⇒ 回退到末端安全
  //      蟹行/旋转（公共航点最终验收），**不回退 Nav2**；
  //   ④ 取消/急停/执行失败 ⇒ 停车终止，绝不再发导航目标。
  // ============================================================
  bool runNavigationNearTakeover(
    const geometry_msgs::msg::PoseStamped & target,
    const std::string & waypoint_name,
    size_t waypoint_index,
    size_t waypoint_total)
  {
    const double target_yaw = quaternionToYaw(target.pose.orientation);

    if (!multimode_client_ || !near_crab_enable_ || !multimode_allow_crab_) {
      RCLCPP_WARN(get_logger(),
        "航点 %zu/%zu (%s): 近距接管条件不完整"
        "（multimode_client=%d near_crab_enable=%d allow_crab=%d）⇒ "
        "改用末端安全蟹行/旋转链路（仍不用阿克曼绕行）",
        waypoint_index, waypoint_total, waypoint_name.c_str(),
        static_cast<int>(multimode_client_ != nullptr),
        static_cast<int>(near_crab_enable_),
        static_cast<int>(multimode_allow_crab_));
      return runWaypointFinalAcceptance(target, waypoint_name, waypoint_index, waypoint_total);
    }

    // ★ 切换任何运动模式前的硬性前置：停稳 + 0x01/owner=NONE 交接。
    //   调用方通常已做过一次，这里再做一次幂等确认；不满足就绝不发 /execute_leg。
    publishStopFor(0.6);
    if (!waitUntilStopped(5.0, 0.40, 0.01, 0.02)) {
      RCLCPP_ERROR(get_logger(),
        "航点 %zu/%zu (%s): 近距接管前无法确认底盘停稳 ⇒ 不切换运动模式",
        waypoint_index, waypoint_total, waypoint_name.c_str());
      return false;
    }
    if (!waitForTerminalHandoff(terminal_handoff_timeout_sec_, "1m 近距接管")) {
      RCLCPP_ERROR(get_logger(),
        "航点 %zu/%zu (%s): 近距接管前未完成停稳/0x01/owner=NONE 交接 ⇒ "
        "不切换运动模式",
        waypoint_index, waypoint_total, waypoint_name.c_str());
      return false;
    }

    RCLCPP_WARN(get_logger(),
      "航点 %zu/%zu (%s): 执行 1m 近距接管 → %s | pos(%.3f, %.3f) "
      "task_yaw=%.2f°（最终仍按 XY≤%.3f m、|yaw|≤%.2f° 验收）",
      waypoint_index, waypoint_total, waypoint_name.c_str(),
      multimode_action_name_.c_str(),
      target.pose.position.x, target.pose.position.y,
      target_yaw * 180.0 / M_PI,
      position_tolerance_m_, yaw_tolerance_rad_ * 180.0 / M_PI);

    const auto leg = executeLegGoal(
      target, target_yaw, multimode_allow_crab_,
      waypoint_name + "(1m近距接管)", waypoint_index, waypoint_total);

    if (leg.outcome == waypoint_nav::NearLegOutcome::SUCCESS) {
      // 协调器的 release 语义是“主动停车 → 确认停稳 → 切回 0x01”，
      // 这里再独立确认一次，然后做统一 3cm/3° 验收。
      if (!chassisAtRestForVerify()) {
        RCLCPP_ERROR(get_logger(),
          "航点 %zu/%zu (%s): 近距接管报成功，但底盘未确认停稳/回 0x01 ⇒ 终止",
          waypoint_index, waypoint_total, waypoint_name.c_str());
        return false;
      }
      return runWaypointFinalAcceptance(target, waypoint_name, waypoint_index, waypoint_total);
    }

    if (leg.outcome == waypoint_nav::NearLegOutcome::REJECTED) {
      // 执行前拒绝：没有产生运动，允许在本节点内改用末端安全蟹行/旋转。
      publishStopFor(0.3);
      RCLCPP_WARN(get_logger(),
        "航点 %zu/%zu (%s): 近距接管被拒绝（%s）⇒ 改用末端安全蟹行/旋转"
        "（不回退 Nav2，不用阿克曼绕行）",
        waypoint_index, waypoint_total, waypoint_name.c_str(), leg.message.c_str());
      if (!chassisAtRestForVerify() ||
        !runWaypointFinalAcceptance(target, waypoint_name, waypoint_index, waypoint_total))
      {
        RCLCPP_ERROR(get_logger(),
          "航点 %zu/%zu (%s): 末端安全蟹行/旋转也未通过 ⇒ 终止",
          waypoint_index, waypoint_total, waypoint_name.c_str());
        return false;
      }
      return true;
    }

    if (canRecoverLegFailureAtWaypoint(
        leg, target, "近距接管最终容差复核"))
    {
      RCLCPP_WARN(get_logger(),
        "航点 %zu/%zu (%s): 明确的末端容差异常"
        "（code=%u source=%u cause=%u: %s）⇒ 进入公共末端验收",
        waypoint_index, waypoint_total, waypoint_name.c_str(),
        leg.code, leg.failure_source, leg.cause_code, leg.message.c_str());
      return runWaypointFinalAcceptance(
        target, waypoint_name, waypoint_index, waypoint_total);
    }

    // 取消 / 急停 / 执行失败：已产生运动的失败不允许再自动重新导航。
    publishStopFor(0.3);
    RCLCPP_ERROR(get_logger(),
      "航点 %zu/%zu (%s): 近距接管未成功（%s, code=%u）：%s ⇒ "
      "停车终止，不再发导航目标",
      waypoint_index, waypoint_total, waypoint_name.c_str(),
      waypoint_nav::nearLegOutcomeName(leg.outcome), leg.code, leg.message.c_str());
    return false;
  }

  bool runWaypointFinalAcceptance(
    const geometry_msgs::msg::PoseStamped & target,
    const std::string & waypoint_name,
    size_t waypoint_index,
    size_t waypoint_total)
  {
    TerminalPolicy policy;
    policy.max_position_adjustments = terminal_max_position_adjustments_;
    policy.max_yaw_adjustments = terminal_max_yaw_adjustments_;
    TerminalState state;

    // ★ 2026-12-03：进入末端状态机 ⇒ 本航点永久上锁（本函数返回前不再解除）。
    //   位置与姿态只能由安全旋转 + 安全蟹行完成，任何重发 Nav2 目标都会被
    //   sendNavGoalAndWait 拒绝。这是“到点后不得阿克曼绕圈”的硬约束。
    terminal_phase_locked_ = true;

    // 切换到任何运动模式之前，必须完成“Nav2 已结束 + 停稳 + 执行权交还”。
    publishStopFor(0.6);
    if (!waitUntilStopped(5.0, 0.40, 0.01, 0.02)) {
      RCLCPP_ERROR(get_logger(),
        "末端接管失败：无法确认底盘停稳 ⇒ 不切换运动模式");
      return false;
    }
    if (!waitForTerminalHandoff(terminal_handoff_timeout_sec_, "末端接管")) {
      RCLCPP_ERROR(get_logger(),
        "末端接管失败：未完成 0x01/owner=NONE 执行权交接 ⇒ 不切换运动模式");
      return false;
    }
    if (!terminalSafetyReady("末端接管")) {
      return false;
    }

    const double target_yaw = quaternionToYaw(target.pose.orientation);

    for (int guard = 0; guard < 32; ++guard) {
      if (!terminalSafetyReady("最终验收")) {
        return false;
      }
      double xy_err = 0.0;
      double yaw_err_deg = 0.0;
      if (!measureFreshTerminalError(
          target, xy_err, yaw_err_deg, "公共航点最终验收"))
      {
        RCLCPP_ERROR(get_logger(),
          "航点 %zu/%zu (%s): 末端核验无法读取真实位姿 ⇒ 终止",
          waypoint_index, waypoint_total, waypoint_name.c_str());
        return false;
      }

      TerminalObservation obs;
      obs.xy_err_m = xy_err;
      obs.yaw_err_deg = yaw_err_deg;
      obs.ackermann_active = false;
      obs.stop_confirmed = true;
      obs.handoff_ready = true;
      obs.cause = TerminalCause::NORMAL_ARRIVAL;

      const auto decision = decideTerminalAction(policy, state, obs);
      RCLCPP_INFO(get_logger(),
        "[末端] 航点 %zu/%zu (%s): %s | %s | XY=%.3f m yaw=%+.2f° "
        "蟹行微调=%d/%d 旋转=%d/%d",
        waypoint_index, waypoint_total, waypoint_name.c_str(),
        terminalActionName(decision.action), decision.reason.c_str(),
        xy_err, yaw_err_deg,
        state.position_adjustments, policy.max_position_adjustments,
        state.yaw_adjustments, policy.max_yaw_adjustments);

      switch (decision.action) {
        case TerminalAction::ACCEPT: {
            // ★ 停车收尾统一复测（用户口径 2026-12-03）：
            //   先确认停稳 + 执行权交还，再用最终 3 cm / 3° 复测。
            //   内部蟹行 1.5 cm 目标未达不算失败 —— 只要停稳后达标就完成航点。
            const bool final_stopped = waitUntilStopped(3.0, 0.30, 0.01, 0.02);
            if (!final_stopped) {
              RCLCPP_ERROR(get_logger(),
                "末端最终验收时未确认停稳 ⇒ 终止");
              return false;
            }
            const bool final_handoff = waitForTerminalHandoff(
              terminal_handoff_timeout_sec_, "末端最终验收");
            if (!final_handoff) {
              RCLCPP_ERROR(get_logger(),
                "末端最终验收时未确认执行权交还 ⇒ 终止");
              return false;
            }
            if (!terminalSafetyReady("末端最终验收")) {
              return false;
            }
            double xy_final = 0.0;
            double yaw_final = 0.0;
            if (!measureFreshTerminalError(
                target, xy_final, yaw_final, "公共航点最终复测"))
            {
              RCLCPP_ERROR(get_logger(), "末端最终验收无法读取位姿 ⇒ 终止");
              return false;
            }
            if (terminalStopFinalAccepted(
                xy_final, yaw_final, final_stopped, final_handoff, policy))
            {
              RCLCPP_INFO(get_logger(),
                "航点 %zu/%zu (%s) 末端两阶段完成：XY %.3f m ≤ %.3f m，"
                "|yaw| %.2f° ≤ %.2f°，底盘已停稳且执行权已交还",
                waypoint_index, waypoint_total, waypoint_name.c_str(),
                xy_final, policy.xy_tol_m,
                std::abs(yaw_final), policy.yaw_tol_deg);
              return true;
            }
            RCLCPP_WARN(get_logger(),
              "末端最终复测发生漂移（XY %.3f m, yaw %.2f°）⇒ 重新进入阶段决策",
              xy_final, yaw_final);
            break;
          }

        case TerminalAction::CRAB_POSITION:
          ++state.position_adjustments;
          if (!terminalCrabAdjust(target, "末端位置微调")) {
            RCLCPP_ERROR(get_logger(),
              "航点 %zu/%zu (%s): 安全蟹行微调失败 ⇒ 终止（不改用阿克曼绕行）",
              waypoint_index, waypoint_total, waypoint_name.c_str());
            return false;
          }
          if (!waitUntilStopped(5.0, 0.40, 0.01, 0.02) ||
          !waitForTerminalHandoff(terminal_handoff_timeout_sec_, "蟹行后交接") ||
          !terminalSafetyReady("蟹行后交接"))
          {
            RCLCPP_ERROR(get_logger(),
              "蟹行微调后未确认停稳/执行权交还 ⇒ 终止");
            return false;
          }
          break;

        case TerminalAction::ROTATE_YAW:
          ++state.yaw_adjustments;
          if (!terminalRotateToYaw(target_yaw, "末端朝向旋转")) {
            RCLCPP_ERROR(get_logger(),
              "航点 %zu/%zu (%s): 安全原地旋转失败 ⇒ 终止",
              waypoint_index, waypoint_total, waypoint_name.c_str());
            return false;
          }
          if (!waitUntilStopped(5.0, 0.40, 0.01, 0.02) ||
            !waitForTerminalHandoff(terminal_handoff_timeout_sec_, "旋转后交接") ||
            !terminalSafetyReady("旋转后交接"))
          {
            RCLCPP_ERROR(get_logger(),
              "末端旋转后未确认停稳/执行权交还 ⇒ 终止");
            return false;
          }
          break;

        case TerminalAction::ABORT:
          publishStopFor(0.3);
          RCLCPP_ERROR(get_logger(),
            "航点 %zu/%zu (%s): 末端验收终止：%s",
            waypoint_index, waypoint_total, waypoint_name.c_str(),
            decision.reason.c_str());
          return false;

        case TerminalAction::HOLD_ACKERMANN:
        case TerminalAction::CANCEL_ACKERMANN:
        case TerminalAction::WAIT_HANDOFF:
          // 这些动作只应出现在导航执行/交接等待阶段；这里若出现说明状态机
          // 输入自相矛盾，按失败处理，绝不盲动。
          publishStopFor(0.3);
          RCLCPP_ERROR(get_logger(),
            "末端状态机收到不应出现的动作 %s ⇒ 停车终止",
            terminalActionName(decision.action));
          return false;
      }
    }

    publishStopFor(0.3);
    RCLCPP_ERROR(get_logger(),
      "航点 %zu/%zu (%s): 末端阶段循环超过上限 ⇒ 停车终止",
      waypoint_index, waypoint_total, waypoint_name.c_str());
    return false;
  }

  bool measureTerminalError(
    const geometry_msgs::msg::PoseStamped & target,
    double & xy_err, double & yaw_err_deg)
  {
    double yaw_rad = 0.0;
    double signed_yaw = 0.0;
    if (!getPoseError(target, xy_err, yaw_rad, signed_yaw)) {
      return false;
    }
    yaw_err_deg = yaw_rad * 180.0 / M_PI;
    return std::isfinite(xy_err) && std::isfinite(yaw_err_deg);
  }

  // ============================================================
  // ★ 2026-12-03：位姿链新鲜度（TF stamp 龄期）
  // ------------------------------------------------------------
  // 为什么不能用 getPoseError() 判新鲜：
  //   它用 tf2::TimePointZero 查“缓冲里最新的一帧”，TF 停更后仍会返回
  //   最后一次的旧变换（能读到 ≠ 新鲜）。现场 13:53 蟹行就是这样：
  //   EKF 停发 1.0 s，而 lookupTransform 仍然成功。
  // 这里直接看整链（map→base_footprint）的时间戳龄期。
  // 说明：AMCL 会把 map→odom 的时间戳前推 transform_tolerance，
  //   复合变换取两段中较早者，因此 EKF 一停，龄期立刻变大 —— 正是我们要的。
  // ============================================================
  bool poseChainFresh(double limit_sec, std::string * why = nullptr)
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(
        frame_id_, robot_base_frame_, tf2::TimePointZero,
        tf2::durationFromSec(0.2));
      const double stamp = static_cast<double>(tf.header.stamp.sec) +
        static_cast<double>(tf.header.stamp.nanosec) * 1e-9;
      const double age = now().seconds() - stamp;
      // 负数（AMCL 未来余量）不算过期；只拦“太旧”。
      if (!std::isfinite(age) || age > limit_sec) {
        if (why != nullptr) {
          char buf[192];
          std::snprintf(buf, sizeof(buf),
            "%s→%s TF 龄期 %.3f s > %.3f s（帧数未推进）",
            frame_id_.c_str(), robot_base_frame_.c_str(), age, limit_sec);
          *why = buf;
        }
        return false;
      }
      return true;
    } catch (const std::exception & e) {
      if (why != nullptr) {
        *why = std::string("位姿链查询失败: ") + e.what();
      }
      return false;
    }
  }

  bool measureFreshTerminalError(
    const geometry_msgs::msg::PoseStamped & target,
    double & xy_err, double & yaw_err_deg, const char * stage)
  {
    std::string why;
    if (!poseChainFresh(terminal_tf_fresh_sec_, &why)) {
      RCLCPP_ERROR(get_logger(),
        "[%s] 最新位姿不新鲜，拒绝末端验收: %s", stage, why.c_str());
      return false;
    }
    return measureTerminalError(target, xy_err, yaw_err_deg);
  }

  /// 等位姿链恢复新鲜（连续稳定一小段，避免“刚好闪一帧”就重试）。
  bool waitForFreshPose(double budget_sec, double fresh_sec, const char * stage)
  {
    const auto t0 = std::chrono::steady_clock::now();
    const auto deadline = t0 + std::chrono::duration<double>(budget_sec);
    std::chrono::steady_clock::time_point stable_since{};
    bool fresh_before = false;
    std::string last_why = "（尚未查询）";
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(get_node_base_interface());
      std::string why;
      if (poseChainFresh(fresh_sec, &why)) {
        const auto now_t = std::chrono::steady_clock::now();
        if (!fresh_before) {
          fresh_before = true;
          stable_since = now_t;
        } else if (std::chrono::duration<double>(now_t - stable_since).count() >= 0.3) {
          RCLCPP_INFO(get_logger(),
            "[%s] 位姿链已恢复（等待 %.2f s，TF 新鲜阈值 %.2f s）",
            stage,
            std::chrono::duration<double>(now_t - t0).count(), fresh_sec);
          return true;
        }
      } else {
        fresh_before = false;
        last_why = why;
      }
      std::this_thread::sleep_for(30ms);
    }
    RCLCPP_ERROR(get_logger(),
      "[%s] %.1f s 内位姿链未恢复 ⇒ 判不可恢复: %s",
      stage, budget_sec, last_why.c_str());
    return false;
  }

  struct CrabCallResult
  {
    bool ok{false};
    bool has_result{false};
    uint8_t code{255};
    std::string message;
    double position_error{0.0};
    double yaw_error_rad{0.0};
  };

  /// 发一次 /crab_to_pose 目标并等结果（不含重试与验收判定）。
  CrabCallResult sendCrabGoalOnce(
    const geometry_msgs::msg::PoseStamped & target, const char * stage,
    int attempt, int max_attempts)
  {
    CrabCallResult out;
    if (!crab_client_->wait_for_action_server(std::chrono::seconds(5))) {
      out.code = 255;
      out.message = "/crab_to_pose 动作服务器不可用";
      RCLCPP_ERROR(get_logger(), "[%s] %s ⇒ 不做位置微调", stage, out.message.c_str());
      return out;
    }

    CrabToPose::Goal goal;
    goal.target = target;
    goal.target.header.frame_id = frame_id_;
    goal.target.header.stamp = now();
    goal.keep_yaw = last_cur_yaw_;
    goal.max_speed = 0.0;   // 用执行器默认（参数化，不取消最低速度限制）
    goal.timeout_sec = terminal_crab_timeout_sec_;
    goal.require_wheel_ready = false;

    RCLCPP_INFO(get_logger(),
      "[%s] 发送安全蟹行微调(第 %d/%d 次): 目标(%.3f, %.3f) keep_yaw=%.1f° "
      "（位置阶段只平移，不改最终朝向；执行器内部停止容差严于最终验收 %.3f m）",
      stage, attempt, max_attempts,
      goal.target.pose.position.x, goal.target.pose.position.y,
      goal.keep_yaw * 180.0 / M_PI, position_tolerance_m_);

    auto send_future = crab_client_->async_send_goal(goal);
    if (rclcpp::spin_until_future_complete(
        shared_from_this(), send_future,
        std::chrono::seconds(goal_response_timeout_sec_)) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      out.code = 255;
      out.message = "蟹行目标发送超时";
      RCLCPP_ERROR(get_logger(), "[%s] %s", stage, out.message.c_str());
      return out;
    }
    auto handle = send_future.get();
    if (!handle) {
      out.code = 255;
      out.message = "蟹行目标被拒绝";
      RCLCPP_ERROR(get_logger(), "[%s] %s", stage, out.message.c_str());
      return out;
    }

    auto result_future = crab_client_->async_get_result(handle);
    const int wait_sec = static_cast<int>(
      std::ceil(std::max(terminal_crab_timeout_sec_, 5.0))) + 15;
    const auto wait_rc = rclcpp::spin_until_future_complete(
      shared_from_this(), result_future, std::chrono::seconds(wait_sec));
    if (wait_rc != rclcpp::FutureReturnCode::SUCCESS) {
      crab_client_->async_cancel_goal(handle);
      rclcpp::spin_until_future_complete(
        shared_from_this(), result_future, std::chrono::seconds(10));
      out.code = 255;
      out.message = "蟹行执行超时";
      RCLCPP_ERROR(get_logger(), "[%s] %s", stage, out.message.c_str());
      return out;
    }

    const auto wrapped = result_future.get();
    out.has_result = static_cast<bool>(wrapped.result);
    out.code = wrapped.result ? wrapped.result->result_code : 255;
    out.message = wrapped.result ? wrapped.result->message : "无结果，禁止报成功";
    if (wrapped.result) {
      out.position_error = wrapped.result->position_error;
      out.yaw_error_rad = wrapped.result->yaw_error;
    }
    out.ok = (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) &&
      out.has_result && out.code == CrabToPose::Result::SUCCESS;
    return out;
  }

  // ============================================================
  // 末端蟹行微调（含“临时 TF 断流”的同航点有限重试）
  // ------------------------------------------------------------
  // 顺序（严格）：
  //   ① 发一次蟹行（内部目标 1.5 cm，不放大）
  //   ② 成功 ⇒ 返回 true（外层继续复检 3cm/3°）
  //   ③ 失败 ⇒ 归类：
  //        锁存/急停/接管/取消/真实定位跳变 ⇒ **终止**，不重试、不放行
  //   ④ 明确的 ERR_NO_PROGRESS ⇒ 确认停稳、交权、保护 READY、TF 新鲜，
  //        再按最终 3cm/3° 核验；通过才视为内部 1.5cm 控制容差异常
  //   ⑤ 临时 TF 断流仅允许同航点内有界重试；不能仅凭恢复后的位姿放行
  //   ⑥ 碰撞、超时、模式/执行权故障、真实无进展等其它错误直接终止
  //
  // 注意：全程不改 tf_stale_stop_sec —— TF 过期仍然**立即停车**；
  //       “恢复后重试”只放宽“任务能否继续”，不放宽“运动安全”。
  // ============================================================
  bool terminalCrabAdjust(
    const geometry_msgs::msg::PoseStamped & target, const char * stage)
  {
    if (!crab_client_) {
      RCLCPP_ERROR(get_logger(),
        "[%s] 安全蟹行动作客户端未初始化（multimode_enable=false？）⇒ "
        "拒绝用阿克曼绕行替代", stage);
      return false;
    }
    if (!near_crab_enable_ || !multimode_allow_crab_) {
      RCLCPP_ERROR(get_logger(),
        "[%s] 蟹行未启用（near_crab_enable=%d multimode_allow_crab=%d）⇒ "
        "拒绝用阿克曼绕行替代",
        stage, static_cast<int>(near_crab_enable_),
        static_cast<int>(multimode_allow_crab_));
      return false;
    }

    // 最终验收口径（3cm/3°），与公共航点验收保持一致。
    TerminalPolicy pose_policy;

    waypoint_nav::CrabRetryPolicy retry_policy;
    retry_policy.max_retries = terminal_crab_retry_max_;
    retry_policy.tf_recover_sec = terminal_tf_recover_sec_;
    retry_policy.tf_fresh_sec = terminal_tf_fresh_sec_;
    waypoint_nav::CrabRetryState retry_state;

    const int max_attempts = terminal_crab_retry_max_ + 1;
    for (int attempt = 1; attempt <= max_attempts; ++attempt) {
      const auto r = sendCrabGoalOnce(target, stage, attempt, max_attempts);

      if (r.ok) {
        RCLCPP_INFO(get_logger(),
          "[%s] 蟹行完成: position_error=%.3f m, yaw_error=%.2f°"
          "（执行器已停车并交还执行权）",
          stage, r.position_error, r.yaw_error_rad * 180.0 / M_PI);
        return true;
      }

      // ---- 归类 ----
      waypoint_nav::TerminalFailureInput fin;
      fin.succeeded = false;
      fin.has_result = r.has_result;
      fin.result_code = r.code;
      fin.message = r.message;
      // 锁存 / 保护未就绪：不得放行，也不得重试
      fin.guard_denied = guardLatched() ||
        (require_motion_guard_ready_ && !motionGuardReady());
      // 急停 / 人工接管 / 底盘故障位（以 /chassis/motion_state 为唯一依据）
      fin.external_stop = motionStateFault();
      const auto cls = waypoint_nav::classifyTerminalFailure(fin);

      RCLCPP_ERROR(get_logger(),
        "[%s] 蟹行失败 第 %d/%d 次: action=%s code=%u 类别=%s "
        "position_error=%.3f m yaw_error=%.2f° | %s",
        stage, attempt, max_attempts,
        r.has_result ? "存在" : "缺失", r.code,
        waypoint_nav::terminalFailureName(cls),
        r.position_error, r.yaw_error_rad * 180.0 / M_PI,
        r.message.c_str());

      // 急停、锁存、取消、定位跳变必须立即终止。
      if (waypoint_nav::isTerminalFailure(cls)) {
        RCLCPP_ERROR(get_logger(),
          "[%s] 类别「%s」属必须终止（锁存/急停/接管/取消/真实定位异常）⇒ "
          "立即终止任务，不做任何重试，也不用“位姿看似达标”放行",
          stage, waypoint_nav::terminalFailureName(cls));
        return false;
      }

      // 除临时 TF 和可能属于内部控制容差的无进展外，其它原因均不得
      // 借助“位姿看似达标”放行（尤其是碰撞、超时、模式/执行权失败）。
      if (cls != waypoint_nav::TerminalFailureClass::kTransientTfStale &&
        cls != waypoint_nav::TerminalFailureClass::kExecution)
      {
        RCLCPP_ERROR(get_logger(),
          "[%s] 失败原因「%s」不属于可验收容差异常 ⇒ 停车终止",
          stage, waypoint_nav::terminalFailureName(cls));
        return false;
      }
      if (cls == waypoint_nav::TerminalFailureClass::kExecution &&
        r.code != waypoint_nav::kCrabErrNoProgress)
      {
        RCLCPP_ERROR(get_logger(),
          "[%s] 蟹行执行故障 code=%u（%s）不是末端容差异常 ⇒ 不继续任务",
          stage, r.code, r.message.c_str());
        return false;
      }

      // ---- 先确认停稳 + 执行权交还（切换模式前的前置条件）----
      publishStopFor(0.6);
      if (!waitUntilStopped(5.0, 0.40, 0.01, 0.02)) {
        RCLCPP_ERROR(get_logger(),
          "[%s] 蟹行失败后无法确认底盘停稳 ⇒ 终止", stage);
        return false;
      }
      if (!waitForTerminalHandoff(terminal_handoff_timeout_sec_, "蟹行失败后交接")) {
        RCLCPP_ERROR(get_logger(),
          "[%s] 蟹行失败后未完成 0x01/owner=NONE 执行权交还 ⇒ 终止", stage);
        return false;
      }
      if (!terminalSafetyReady("蟹行失败后交接")) {
        return false;
      }

      // ---- 等位姿链恢复（只放宽“能否继续任务”，不改运动安全阈值）----
      std::string fresh_why;
      bool tf_fresh_now = poseChainFresh(terminal_tf_fresh_sec_, &fresh_why);
      auto decision = waypoint_nav::decideCrabRetry(
        cls, retry_state, retry_policy, tf_fresh_now);
      RCLCPP_INFO(get_logger(),
        "[%s] 重试决策: %s（已用 %d/%d，TF 现在%s）",
        stage, waypoint_nav::crabRetryActionName(decision),
        retry_state.used, retry_policy.max_retries,
        tf_fresh_now ? "新鲜" : "未恢复");

      if (decision == waypoint_nav::CrabRetryAction::kWaitForTf ||
        !tf_fresh_now)
      {
        // 不管该类是否允许重试，都必须先拿到**新鲜**位姿才能做验收判定
        // （陈旧 TF 上的“位姿看似达标”不能作为放行依据）。
        if (!waitForFreshPose(retry_policy.tf_recover_sec,
            retry_policy.tf_fresh_sec, stage))
        {
          RCLCPP_ERROR(get_logger(),
            "[%s] 位姿链在 %.1f s 内未恢复 ⇒ 判为不可恢复，终止（不跳过航点）",
            stage, retry_policy.tf_recover_sec);
          return false;
        }
        tf_fresh_now = poseChainFresh(terminal_tf_fresh_sec_, &fresh_why);
        if (!tf_fresh_now) {
          RCLCPP_ERROR(get_logger(),
            "[%s] 等待后 TF 仍不新鲜（%s）⇒ 禁止位姿验收和重试",
            stage, fresh_why.c_str());
          return false;
        }
        decision = waypoint_nav::decideCrabRetry(
          cls, retry_state, retry_policy, tf_fresh_now);
      }

      // 只有明确的无进展结果，才可能被识别为“内部目标未达、最终目标已达”。
      // TF 故障本身必须先重试，不能用恢复后的位姿掩盖原始故障原因。
      double xy_now = 0.0;
      double yaw_now_deg = 0.0;
      if (!measureFreshTerminalError(
          target, xy_now, yaw_now_deg, "蟹行失败后最终容差复测"))
      {
        RCLCPP_ERROR(get_logger(),
          "[%s] TF 已恢复但读不到真实位姿 ⇒ 终止", stage);
        return false;
      }
      const bool final_xy_accepted = std::isfinite(xy_now) &&
        xy_now <= pose_policy.xy_tol_m;
      if (waypoint_nav::isCrabFinalToleranceException(fin, final_xy_accepted)) {
        if (!motionGuardStatusReady()) {
          RCLCPP_ERROR(get_logger(),
            "[%s] 末端容差异常恢复要求 motion_guard 明确 READY ⇒ 终止",
            stage);
          return false;
        }
        RCLCPP_WARN(get_logger(),
          "[%s] 蟹行以 ERR_NO_PROGRESS 停止，但已确认是内部控制容差异常，"
          "且停稳/交权/保护 READY/最新位姿均通过：XY %.3f m ≤ %.3f m"
          "（yaw %.2f° 仍由公共状态机判断）",
          stage, xy_now, pose_policy.xy_tol_m, std::abs(yaw_now_deg));
        return true;
      }

      RCLCPP_WARN(get_logger(),
        "[%s] 停车后未满足最终容差：XY %.3f m / yaw %.2f°（阈值 %.3f m / %.2f°）",
        stage, xy_now, std::abs(yaw_now_deg),
        pose_policy.xy_tol_m, pose_policy.yaw_tol_deg);

      if (cls != waypoint_nav::TerminalFailureClass::kTransientTfStale) {
        RCLCPP_ERROR(get_logger(),
          "[%s] 蟹行停止原因是实际无进展且最终验收未通过 ⇒ 终止本任务",
          stage);
        return false;
      }

      if (decision == waypoint_nav::CrabRetryAction::kExhausted ||
        decision == waypoint_nav::CrabRetryAction::kNotRetryable)
      {
        RCLCPP_ERROR(get_logger(),
          "[%s] 重试预算用尽（%d/%d）且位姿仍未达标 ⇒ 终止本任务"
          "（不跳过航点、不改用阿克曼绕行）",
          stage, retry_state.used, retry_policy.max_retries);
        return false;
      }

      // ---- 预算内重试同一目标 ----
      ++retry_state.used;
      RCLCPP_WARN(get_logger(),
        "[%s] 临时 TF 断流已恢复，位姿仍超差 ⇒ 在同一航点重试蟹行（第 %d/%d 次）",
        stage, retry_state.used, retry_policy.max_retries);
    }

    RCLCPP_ERROR(get_logger(),
      "[%s] 蟹行重试次数已达上限（%d 次尝试）仍未通过验收 ⇒ 终止",
      stage, max_attempts);
    return false;
  }

  bool terminalRotateToYaw(double target_yaw, const char * stage)
  {
    // ★ 2026-12-02：末端“仅朝向”阶段固定使用已有的原地旋转链路：
    //   · rotateToYaw 内部先做整段旋转扫掠预检，再发 Nav2 Spin；
    //   · Spin 只输出 vx=0 / wz，不存在阿克曼绕行修正 yaw 的可能；
    //   · 调用前公共航点最终验收已确认 Nav2 目标结束、底盘停稳、
    //     0x01/owner=NONE 执行权交还。
    // 不走 /execute_leg，是为了避免协调器在非 near_branch_only 配置下
    // 选出 ACKERMANN 候选、用绕行去修 yaw —— 这正是本轮明确禁止的。
    RCLCPP_INFO(get_logger(),
      "[%s] 使用已有安全原地旋转链路（Nav2 Spin + 整段扫掠预检），"
      "目标 yaw=%.2f°", stage, target_yaw * 180.0 / M_PI);
    return rotateToYaw(target_yaw, stage);
  }

  bool motionStateFault()
  {
    std::lock_guard<std::mutex> lock(motion_state_mutex_);
    if (!motion_state_seen_) {
      return false;
    }
    return motion_state_.estop || motion_state_.remote_override ||
           motion_state_.fault_flags != 0;
  }

  /// 结束 Nav2 目标后，切换任何运动模式前的统一交接确认：
  ///   停稳 + actual_mode=0x01 + stage=ACTIVE_01 + owner=NONE + token=0
  /// 故障/急停/人工接管一律返回 false（调用方必须停车退出）。
  bool waitForTerminalHandoff(double budget_sec, const char * stage)
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(budget_sec);
    MotionState st;
    double age = std::numeric_limits<double>::infinity();
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      publishStop();
      rclcpp::spin_some(get_node_base_interface());
      {
        std::lock_guard<std::mutex> lock(motion_state_mutex_);
        st = motion_state_;
        if (motion_state_seen_) {
          age = manda_motion::feedbackAgeSec(std::chrono::duration<double>(
            std::chrono::steady_clock::now() - motion_state_stamp_).count(),
            st.fb_age_sec);
        }
      }
      if (st.estop || st.remote_override || st.fault_flags != 0) {
        RCLCPP_ERROR(get_logger(),
          "[%s] 检测到底盘急停/人工接管/故障（estop=%d remote=%d fault=0x%X）"
          " ⇒ 不切换运动模式",
          stage, static_cast<int>(st.estop),
          static_cast<int>(st.remote_override),
          static_cast<unsigned>(st.fault_flags));
        return false;
      }
      if (manda_motion::readyForOriginal(
          st, age, MotionState::STAGE_ACTIVE_01, MotionState::OWNER_NONE))
      {
        RCLCPP_INFO(get_logger(),
          "[%s] 执行权交接完成：actual_mode=%u stage=%u owner=%u token=%u，"
          "实测速度已停稳",
          stage, static_cast<unsigned>(st.actual_mode),
          static_cast<unsigned>(st.stage),
          static_cast<unsigned>(st.owner),
          static_cast<unsigned>(st.owner_token));
        return true;
      }
      std::this_thread::sleep_for(30ms);
    }

    RCLCPP_ERROR(get_logger(),
      "[%s] %.1f 秒内未完成停稳/0x01/owner=NONE 交接"
      "（actual_mode=%u stage=%u owner=%u token=%u switch=%d）⇒ 不切换运动模式",
      stage, budget_sec,
      static_cast<unsigned>(st.actual_mode),
      static_cast<unsigned>(st.stage),
      static_cast<unsigned>(st.owner),
      static_cast<unsigned>(st.owner_token),
      static_cast<int>(st.switch_in_progress));
    return false;
  }

  // 最近一次 TF 查询到的当前位姿（仅用于日志）
  double last_cur_x_ = 0.0;
  double last_cur_y_ = 0.0;
  double last_cur_yaw_ = 0.0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<JsonWaypointNavigator>();

  if (!node->isReady()) {
    rclcpp::shutdown();
    return 1;
  }

  // ★ 2026-12-01：删掉固定 2 s「等待 DDS 发现」。
  //   DDS 发现是异步的，真正需要它的地方（action server / lifecycle /
  //   ready 话题）都由 waitForStartupGates() 事件驱动地等 —— 固定睡 2 s
  //   只是无条件推迟启动，且掩盖了真实的等待耗时。
  const bool ok = node->runNavigation();

  node.reset();                      // 显式析构，释放 Action Client
  std::this_thread::sleep_for(500ms);

  rclcpp::shutdown();
  return ok ? 0 : 1;
}
