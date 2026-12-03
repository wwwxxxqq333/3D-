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
// 2026-10-26: 任务层多模式协调器（0x01/0x02/0x04 组合）
//   默认【不启用】：multimode_enable=false 时本节点行为与改造前完全一致。
#include "manda_motion_interfaces/action/execute_leg.hpp"
// 2026-10-28: 近距离分支入口判定（纯函数，可单测）
//   距离与朝向差都用实时值现算，不写死航点对、不写死 180°。
#include "waypoint_action_publisher/near_branch.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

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
#include <sstream>
#include <string>
#include <thread>
#include <vector>

// 默认 waypoints_file 指向包源码目录下的 waypoints/current_position.json
// （由 CMakeLists 注入 WP_DEFAULT_WAYPOINTS_DIR，可在构建时覆盖）。
// 实际使用建议用参数指向你自己的航点文件。

#include "tf2/utils.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using json = nlohmann::json;
using namespace std::chrono_literals;

class JsonWaypointNavigator : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using Spin = nav2_msgs::action::Spin;
  using GoalHandleSpin = rclcpp_action::ClientGoalHandle<Spin>;
  using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
  using GoalHandlePlan = rclcpp_action::ClientGoalHandle<ComputePathToPose>;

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

    // ---- 到点判定阈值 ----
    // ★ 2026-10-23 修正：0.10 -> 0.15 ★
    // ------------------------------------------------------------
    // 三个容差必须形成"梯子"，不能有任何一个贴在一起：
    //   SmacPlannerHybrid.tolerance   = 0.03  (路径终点距目标最多 0.03)
    //   controller.goal_checker.xy    = 0.08  (车距【路径终点】<= 0.08 判到)
    //   本节点 position_tolerance_m_  = 0.15  (车距【真实目标】<= 0.15 验收)
    //
    // 旧值 0.10 的实测事故（2026-10-23 航点3）：
    //   规划器 tolerance 也是 0.10 → 车停在距目标 0.09996 m
    //   → controller 判 Reached the goal（它只看到路径终点）
    //   → 本节点算出 0.09996~0.1004 卡在 0.10 边界随机横跳
    //   → 2 次精修全部无效（规划器又在 0.10 处停下，controller 1ms 就返成功）
    //   → 最终判失败退出。
    // 现在 planner 0.03 + 滑行/AMCL 抖动(实测 1~3cm) ≈ 0.05，
    //   留到 0.15 有 10cm 余量，不会卡边界。
    position_tolerance_m_ = this->declare_parameter<double>("position_tolerance_m", 0.15);
    yaw_tolerance_rad_ = this->declare_parameter<double>("yaw_tolerance_rad", 0.60);

    // ---- 到点精修 ----
    enable_pose_refine_ = this->declare_parameter<bool>("enable_pose_refine", true);
    refine_max_attempts_ = this->declare_parameter<int>("refine_max_attempts", 2);
    refine_timeout_sec_ = this->declare_parameter<int>("refine_timeout_sec", 30);
    refine_settle_time_sec_ = this->declare_parameter<double>("refine_settle_time_sec", 0.5);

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
    spin_verify_yaw_tolerance_rad_ = this->declare_parameter<double>(
      "spin_verify_yaw_tolerance_rad", 0.25);      // 0.25 rad ≈ 14°
    // 2026-10-19: 0.08 -> 0.12。旋转期间的位置漂移是安全网,
    //   最终精度仍由到点验收 position_tolerance_m(0.10) 把关。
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

    // ---- 超时 ----
    nav_server_wait_sec_ = this->declare_parameter<int>("nav_server_wait_sec", 30);
    nav_timeout_sec_ = this->declare_parameter<int>("nav_timeout_sec", 180);
    goal_response_timeout_sec_ = this->declare_parameter<int>("goal_response_timeout_sec", 10);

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
    // dry-run 只在协调器内生效，但本节点也要记录并在启动日志里打印，
    // 否则“开了多模式”和“真的会动”分不清（复核要求三项都要可见）。
    multimode_dry_run_ = this->declare_parameter<bool>("multimode_dry_run", true);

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
    near_crab_max_dist_m_ = this->declare_parameter<double>(
      "near_crab_max_dist_m", 1.0);
    near_crab_yaw_tol_deg_ = this->declare_parameter<double>(
      "near_crab_yaw_tol_deg", 3.0);
    // 位置容差：进入即认为位置已到位，只处理朝向（不产生位移）。
    // 与到点验收用的 position_tolerance_m 分开：后者是全局验收阈值，
    // 这里只决定"要不要再平移"，不应被导航验收参数影响。
    near_crab_pos_tol_m_ = this->declare_parameter<double>(
      "near_crab_pos_tol_m", 0.05);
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
    RCLCPP_INFO(get_logger(),
      "[近距离] 分流配置: enable=%d (与 multimode_enable=%d 同时为 true 才生效) "
      "距离阈值=%.3f m 朝向容差=%.2f° 位置容差=%.3f m",
      static_cast<int>(near_crab_enable_), static_cast<int>(multimode_enable_),
      near_crab_max_dist_m_, near_crab_yaw_tol_deg_, near_crab_pos_tol_m_);
    if (multimode_enable_) {
      multimode_client_ = rclcpp_action::create_client<
        manda_motion_interfaces::action::ExecuteLeg>(this, multimode_action_name_);
      RCLCPP_INFO(get_logger(),
        "多模式任务层已启用: action=%s allow_crab=%d dry_run=%d"
        "（离站对齐/过门对正不再重复执行）",
        multimode_action_name_.c_str(),
        static_cast<int>(multimode_allow_crab_),
        static_cast<int>(multimode_dry_run_));
      if (multimode_dry_run_) {
        RCLCPP_INFO(get_logger(),
          "[多模式] dry-run=true：每个航点只做候选评估，不发送任何模式/速度指令");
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
        odom_stamp_ns_.store(
          std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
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
        cmdvel_stamp_ns_.store(
          std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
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
    RCLCPP_INFO(get_logger(), "到点判定阈值: 距离<=%.3f m, 角度<=%.3f rad",
      position_tolerance_m_, yaw_tolerance_rad_);
    RCLCPP_INFO(get_logger(),
      "到点精修: %s (最多 %d 次, 单次超时 %d 秒, 静稳等待 %.2f 秒) —— 由每个航点的 enable_refine 决定是否执行",
      enable_pose_refine_ ? "可用" : "全局禁用",
      refine_max_attempts_, refine_timeout_sec_, refine_settle_time_sec_);
  }

  bool isReady() const {return load_ok_;}

  /// 依次执行全部航点，全部成功返回 true
  bool runNavigation()
  {
    if (dry_run_) {
      return runDryRun();
    }

    if (!waitForNavServer()) {
      RCLCPP_ERROR(get_logger(), "导航服务器不可用");
      return false;
    }

    if (!waitForLocalization()) {
      RCLCPP_ERROR(get_logger(), "定位未就绪，未发送任何导航目标");
      return false;
    }

    RCLCPP_INFO(get_logger(), "开始执行航点导航...");

    for (size_t i = 0; i < waypoints_.size(); ++i) {
      // 不能只凭启动时收到一次 ready=true 就永久放行：pose_memory 在定位
      // 过期、TF 异常或 AMCL 未激活时会转为 false。
      if (!waitForLocalization()) {
        RCLCPP_ERROR(get_logger(), "航点 %zu 出发前定位未就绪，终止后续航点", i + 1);
        return false;
      }

      const auto & wp = waypoints_[i];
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
      if (near_outcome == waypoint_nav::NearLegOutcome::SUCCESS) {
        const double elapsed = (now() - waypoint_start_time).seconds();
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
        if (i + 1 < waypoints_.size() && wait_between_points_ && wp.wait_time > 0.0) {
          std::this_thread::sleep_for(std::chrono::duration<double>(wp.wait_time));
        }
        continue;
      }
      if (!waypoint_nav::mayFallBackToOriginal(near_outcome)) {
        // 只有 CANCELED 会走到这里：不得重新导航
        RCLCPP_ERROR(get_logger(),
          "航点 %zu/%zu (%s) 近距离分支结果为「%s」⇒ 终止后续航点，"
          "不回退原流程（取消/急停/人工接管期间不重新导航）",
          i + 1, waypoints_.size(), wp.name.c_str(),
          waypoint_nav::nearLegOutcomeName(near_outcome));
        return false;
      }
      if (near_outcome != waypoint_nav::NearLegOutcome::NOT_APPLICABLE) {
        RCLCPP_WARN(get_logger(),
          "航点 %zu/%zu (%s) 近距离分支「%s」⇒ 执行完整原导航流程",
          i + 1, waypoints_.size(), wp.name.c_str(),
          waypoint_nav::nearLegOutcomeName(near_outcome));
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

      if (!navigateToPose(
          navigation_pose, wp.name, i + 1, waypoints_.size(),
          wp.rotate_in_place ? false : wp.enable_refine)) {
        RCLCPP_ERROR(get_logger(), "航点 %zu/%zu (%s) 导航失败，终止后续航点",
          i + 1, waypoints_.size(), wp.name.c_str());
        return false;
      }

      if (wp.rotate_in_place && !rotateToYaw(target_yaw, "到点旋转")) {
        RCLCPP_ERROR(get_logger(), "航点 %s 原地旋转失败，终止后续航点", wp.name.c_str());
        return false;
      }

      if (wp.rotate_in_place) {
        std::this_thread::sleep_for(300ms);
        // 2026-10-23: 容差从 spin_yaw_tolerance_rad(0.035) 改为
        // spin_verify_yaw_tolerance_rad(0.25)。理由同 rotateToYaw() 末尾：
        // 底盘自旋收尾有 6~9° 物理过冲，用 2° 容差必然误报。
        if (!isPositionReached(
            wp.pose, position_tolerance_m_, spin_verify_yaw_tolerance_rad_))
        {
          RCLCPP_ERROR(get_logger(), "航点 %s 旋转后最终位姿未通过验收", wp.name.c_str());
          return false;
        }
      }

      const double elapsed_sec = (now() - waypoint_start_time).seconds();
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
        RCLCPP_INFO(get_logger(), "等待 %.1f 秒后前往下一个航点", wp.wait_time);
        std::this_thread::sleep_for(std::chrono::duration<double>(wp.wait_time));
      }
    }

    RCLCPP_INFO(get_logger(), "所有航点导航完成！");
    return true;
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
  double position_tolerance_m_ = 0.30;
  double yaw_tolerance_rad_ = 0.60;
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
  double spin_verify_yaw_tolerance_rad_ = 0.25;
  double spin_abort_drift_m_ = 0.50;
  double max_spin_position_drift_m_ = 0.12;
  bool wait_for_pose_memory_ = true;
  std::string pose_memory_ready_topic_ = "/pose_memory/ready";
  double pose_memory_ready_timeout_sec_ = 90.0;
  double pose_memory_ready_stale_sec_ = 3.0;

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
  double near_crab_max_dist_m_ = 1.0;
  double near_crab_yaw_tol_deg_ = 3.0;
  double near_crab_pos_tol_m_ = 0.05;
  bool multimode_dry_run_ = true;
  std::string multimode_action_name_ = "execute_leg";
  double multimode_timeout_sec_ = 240.0;
  rclcpp_action::Client<manda_motion_interfaces::action::ExecuteLeg>::SharedPtr
    multimode_client_;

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
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pose_memory_ready_sub_;
  std::atomic<bool> pose_memory_ready_{false};
  std::atomic<int64_t> last_pose_memory_ready_ns_{0};
  bool load_ok_ = false;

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
    publishStop();
    std::this_thread::sleep_for(200ms);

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
    const auto code = sendNavGoalAndWait(pose, tag, idx, total, nav_timeout_sec_);
    if (code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_ERROR(get_logger(), "[过门] %s 导航失败: %s",
        tag.c_str(), resultCodeToString(code));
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
    bool pose_ok = false;
    const auto dec = decideNearLegFor(wp.pose, &pose_ok);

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

    const auto outcome = executeLegViaCoordinator(wp, index, total);

    if (outcome == waypoint_nav::NearLegOutcome::SUCCESS) {
      // 协调器内部已做严格验收（pos_tol / yaw_tol + 实测轮速确认停稳）。
      // 这里再复核一次，防止"只完成平移就报整段成功"。
      if (!isPositionReached(wp.pose, position_tolerance_m_, yaw_tolerance_rad_)) {
        RCLCPP_WARN(get_logger(),
          "[近距离] 航点 %zu/%zu (%s): 协调器报成功，但本节点复核未通过"
          "（要求 距离<=%.3f m 且 角度<=%.3f rad）"
          " ⇒ 回退原导航流程做最终收敛",
          index, total, wp.name.c_str(),
          position_tolerance_m_, yaw_tolerance_rad_);
        return waypoint_nav::NearLegOutcome::REJECTED;
      }
      return waypoint_nav::NearLegOutcome::SUCCESS;
    }

    if (waypoint_nav::outcomeIsTerminal(outcome)) {
      // 取消/急停/人工接管：先确认停车，然后由调用方终止整条任务。
      // 绝不在这种状态下再发导航目标。
      publishStop();
      RCLCPP_ERROR(get_logger(),
        "[近距离] 航点 %zu/%zu (%s): %s ⇒ 停车并终止本条任务，"
        "不触发重新导航",
        index, total, wp.name.c_str(),
        waypoint_nav::nearLegOutcomeName(outcome));
      return outcome;
    }

    // FAILED / REJECTED：先确认停车，再把决定权交回调用方（可回退）。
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
  waypoint_nav::NearLegOutcome executeLegViaCoordinator(
    const Waypoint & wp, size_t index, size_t total)
  {
    using ExecuteLeg = manda_motion_interfaces::action::ExecuteLeg;
    using waypoint_nav::NearLegOutcome;
    if (!multimode_client_) {
      RCLCPP_ERROR(get_logger(), "多模式动作客户端未初始化");
      return NearLegOutcome::REJECTED;
    }
    if (!multimode_client_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(get_logger(),
        "多模式协调器动作 %s 不可用（manda_multimode_navigation 未启动？）",
        multimode_action_name_.c_str());
      return NearLegOutcome::REJECTED;
    }

    ExecuteLeg::Goal goal;
    goal.target = wp.pose;
    goal.target.header.frame_id = frame_id_;
    goal.target.header.stamp = now();
    goal.task_yaw = quaternionToYaw(wp.pose.pose.orientation);
    goal.max_speed = 0.0;   // 用协调器默认（参数化）
    goal.timeout_sec = multimode_timeout_sec_;
    goal.allow_crab = multimode_allow_crab_;

    if (wp.rotate_in_place) {
      RCLCPP_INFO(get_logger(),
        "[多模式] 航点 %s 的 rotate_in_place/approach_yaw 由协调器按"
        "「先到位置再转到 task_yaw」统一处理，本节点不再单独发 Spin",
        wp.name.c_str());
    }

    // 审计日志：把实际下发的目标字段打出来，便于核对
    // "launch 参数 → 航点节点 → 动作目标" 这条链路真的通了。
    RCLCPP_INFO(get_logger(),
      "[多模式] 发送目标 → %s | pos(%.3f,%.3f) task_yaw=%.1f° "
      "allow_crab=%d (参数 multimode_allow_crab=%d) timeout=%.1fs",
      multimode_action_name_.c_str(),
      goal.target.pose.position.x, goal.target.pose.position.y,
      goal.task_yaw * 180.0 / M_PI,
      static_cast<int>(goal.allow_crab),
      static_cast<int>(multimode_allow_crab_),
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
      RCLCPP_ERROR(get_logger(), "多模式目标发送失败（无响应）");
      return NearLegOutcome::FAILED;
    }
    auto handle = goal_future.get();
    if (!handle) {
      RCLCPP_ERROR(get_logger(), "多模式目标被拒绝");
      return NearLegOutcome::REJECTED;
    }

    auto result_future = multimode_client_->async_get_result(handle);
    const auto rc = rclcpp::spin_until_future_complete(
      shared_from_this(), result_future,
      std::chrono::seconds(static_cast<int>(multimode_timeout_sec_) + 60));
    if (rc != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "多模式执行超时/中断");
      multimode_client_->async_cancel_goal(handle);
      rclcpp::spin_until_future_complete(
        shared_from_this(), result_future, std::chrono::seconds(3));
      // 超时把控制权交回任务层；由任务层确认停车后回退原流程。
      // 不归类为 CANCELED：这不是操作者主动取消，不应终止整条任务。
      return NearLegOutcome::FAILED;
    }
    auto wrapped = result_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED) {
      // 区分"被取消/被中止"与"有具体失败类别"：前者没有 result 字段
      if (!wrapped.result) {
        RCLCPP_ERROR(get_logger(),
          "[近距离失败] 航点 %zu/%zu (%s) 类别=执行被中止（无结果）",
          index, total, wp.name.c_str());
        return NearLegOutcome::FAILED;
      }
      const uint8_t code = wrapped.result->result_code;
      const auto outcome = waypoint_nav::classifyExecuteLegCode(code);
      RCLCPP_ERROR(get_logger(),
        "[近距离失败] 航点 %zu/%zu (%s) 类别=%s | 结果=%s | code=%u | %s",
        index, total, wp.name.c_str(),
        classifyLegFailure(code, wrapped.result->message),
        waypoint_nav::nearLegOutcomeName(outcome), code,
        wrapped.result->message.c_str());
      return outcome;
    }
    if (wrapped.result) {
      RCLCPP_INFO(get_logger(), "[多模式] 成功: 候选#%d %s",
        wrapped.result->candidate_id, wrapped.result->message.c_str());
      RCLCPP_INFO(get_logger(),
        "[多模式] 末位姿 (%.3f, %.3f, %.1f°)",
        wrapped.result->final_pose.pose.position.x,
        wrapped.result->final_pose.pose.position.y,
        quaternionToYaw(wrapped.result->final_pose.pose.orientation) * 180.0 / M_PI);
    } else {
      RCLCPP_INFO(get_logger(), "[多模式] 成功（无结果字段）");
    }
    return NearLegOutcome::SUCCESS;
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
      rclcpp::spin_some(get_node_base_interface());
      if (localizationReady()) {
        RCLCPP_INFO(get_logger(), "定位已就绪，允许发送导航目标");
        return true;
      }
      std::this_thread::sleep_for(100ms);
    }

    RCLCPP_ERROR(get_logger(),
      "等待定位就绪超时 (%.1f 秒)，未发送导航目标。"
      "请检查 AMCL、/scan、TF 与 pose_memory 状态。",
      pose_memory_ready_timeout_sec_);
    return false;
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
    RCLCPP_INFO(get_logger(), "导航服务器已就绪");
    return true;
  }

  /// 发送一次 NavigateToPose 目标并等待结果
  rclcpp_action::ResultCode sendNavGoalAndWait(
    const geometry_msgs::msg::PoseStamped & pose,
    const std::string & waypoint_name,
    size_t waypoint_index,
    size_t waypoint_total,
    int timeout_sec)
  {
    auto goal_pose = pose;
    goal_pose.header.stamp = now();

    NavigateToPose::Goal goal;
    goal.pose = goal_pose;

    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    options.goal_response_callback =
      [this](const GoalHandleNav::SharedPtr & goal_handle) {
        if (!goal_handle) {
          RCLCPP_WARN(get_logger(), "目标被服务器拒绝");
        } else {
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

    auto send_goal_future = nav_client_->async_send_goal(goal, options);
    if (rclcpp::spin_until_future_complete(shared_from_this(), send_goal_future,
      std::chrono::seconds(goal_response_timeout_sec_)) != rclcpp::FutureReturnCode::SUCCESS)
    {
      RCLCPP_ERROR(get_logger(), "发送目标失败（%d 秒内未收到响应）", goal_response_timeout_sec_);
      return rclcpp_action::ResultCode::ABORTED;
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
        "（只有 manda-localization 在跑，或 7 个 nav2 节点还没 active）。"
        "诊断: ros2 lifecycle get /bt_navigator 应为 active [3]; "
        "ros2 run manda_bringup wait_nav_services_gone 可清理残留端点。"
        "3 秒后重试一次…");
      std::this_thread::sleep_for(3s);
      if (!nav_client_->wait_for_action_server(std::chrono::seconds(5))) {
        RCLCPP_ERROR(get_logger(),
          "重试前 action server 仍不可用，放弃本航点");
        return rclcpp_action::ResultCode::ABORTED;
      }
      auto retry_future = nav_client_->async_send_goal(goal, options);
      if (rclcpp::spin_until_future_complete(shared_from_this(), retry_future,
        std::chrono::seconds(goal_response_timeout_sec_)) !=
        rclcpp::FutureReturnCode::SUCCESS)
      {
        RCLCPP_ERROR(get_logger(), "重试发送目标失败（无响应）");
        return rclcpp_action::ResultCode::ABORTED;
      }
      goal_handle = retry_future.get();
      if (!goal_handle) {
        RCLCPP_ERROR(get_logger(),
          "重试仍被拒绝 —— 请先启动并确认导航栈 active 再跑航点："
          "ros2 run manda_bringup manda nav start（等 Managed nodes are active）");
        return rclcpp_action::ResultCode::ABORTED;
      }
      RCLCPP_INFO(get_logger(), "重试成功，目标已被接受");
    }

    auto result_future = nav_client_->async_get_result(goal_handle);
    const auto status = rclcpp::spin_until_future_complete(
      shared_from_this(), result_future, std::chrono::seconds(timeout_sec));

    if (status == rclcpp::FutureReturnCode::TIMEOUT) {
      RCLCPP_ERROR(get_logger(), "导航超时（%d 秒），取消目标", timeout_sec);
      nav_client_->async_cancel_goal(goal_handle);
      std::this_thread::sleep_for(500ms);
      return rclcpp_action::ResultCode::CANCELED;
    }
    if (status != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "获取导航结果失败");
      return rclcpp_action::ResultCode::ABORTED;
    }

    return result_future.get().code;
  }

  bool navigateToPose(const geometry_msgs::msg::PoseStamped & pose,
    const std::string & waypoint_name,
    size_t waypoint_index,
    size_t waypoint_total,
    bool enable_refine)
  {
    const auto nav_start_time = now();
    const auto code = sendNavGoalAndWait(pose, waypoint_name,
      waypoint_index, waypoint_total, nav_timeout_sec_);

    if (code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_ERROR(get_logger(), "Nav2 报告失败: %s", resultCodeToString(code));
      return false;
    }

    RCLCPP_INFO(get_logger(), "Nav2 报告导航成功，耗时 %.2f 秒", (now() - nav_start_time).seconds());

    if (refine_settle_time_sec_ > 0.0) {
      std::this_thread::sleep_for(std::chrono::duration<double>(refine_settle_time_sec_));
    }

    // ---- 位姿校验 ----
    if (isPositionReached(pose, position_tolerance_m_, yaw_tolerance_rad_)) {
      return true;
    }

    if (!enable_refine) {
      // manda V2.20 (2026-10-19): 严格验收 —— 超差一律判失败。
      // 旧行为是"跳过精修并当作成功"，会让 15cm 级偏差静默通过，
      // 与严格到点验收目标冲突；这里改为终止后续航点。
      RCLCPP_ERROR(get_logger(),
        "航点 %zu/%zu (%s): 未满足到点阈值(距离<=%.3f m, 角度<=%.3f rad)，"
        "且该点 enable_refine=false，判定失败并终止后续航点",
        waypoint_index, waypoint_total, waypoint_name.c_str(),
        position_tolerance_m_, yaw_tolerance_rad_);
      return false;
    }

    if (!enable_pose_refine_ || refine_max_attempts_ <= 0) {
      RCLCPP_ERROR(get_logger(),
        "Nav2 返回成功但位姿未满足阈值(距离<=%.3f m, 角度<=%.3f rad)，且精修已禁用",
        position_tolerance_m_, yaw_tolerance_rad_);
      return false;
    }

    RCLCPP_WARN(get_logger(),
      "航点 %zu/%zu (%s): enable_refine=true，位姿未满足阈值，开始到点精修(最多 %d 次)",
      waypoint_index, waypoint_total, waypoint_name.c_str(), refine_max_attempts_);

    for (int attempt = 1; attempt <= refine_max_attempts_; ++attempt) {
      auto refine_pose = pose;
      refine_pose.header.stamp = now();

      RCLCPP_INFO(get_logger(), "到点精修 %d/%d: 重新发送同一目标",
        attempt, refine_max_attempts_);

      // 记录精修前的位置，用于判断"精修是否真的让车动了"
      const double pre_x = last_cur_x_;
      const double pre_y = last_cur_y_;
      const auto refine_t0 = now();

      const auto refine_code = sendNavGoalAndWait(refine_pose,
        waypoint_name + "(精修)", waypoint_index, waypoint_total, refine_timeout_sec_);

      if (refine_code != rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_WARN(get_logger(), "到点精修 %d/%d: Nav2 结果=%s",
          attempt, refine_max_attempts_, resultCodeToString(refine_code));
        continue;
      }

      if (refine_settle_time_sec_ > 0.0) {
        std::this_thread::sleep_for(std::chrono::duration<double>(refine_settle_time_sec_));
      }

      // ============================================================
      // ★ 2026-10-23 新增：精修有效性检测 ★
      // ------------------------------------------------------------
      // 现象（2026-10-23 航点3 现场日志）：
      //   controller_server 收到精修目标后【1 毫秒】就打印 Reached the goal!
      //   两次精修耗时合计不到 2 秒，车完全没动，位置始终 0.100 m。
      // 原因：规划器 tolerance 与验收阈值相等（都是 0.10），
      //   重新规划得到的路径终点仍在距目标 0.10 m 处，
      //   controller 只比对"车 vs 路径终点"，一看已在 0.08 内就立刻返回成功。
      //   ⇒ 此时再怎么精修都不会改善，继续重试纯属浪费。
      // 处理：若精修耗时极短(<0.5s) 且车位移 <1cm，判定"精修无效"直接结束，
      //   把真实误差打印清楚（便于判断是阈值问题还是规划器 tolerance 问题）。
      // ============================================================
      const double refine_elapsed = (now() - refine_t0).seconds();
      const double moved = std::hypot(last_cur_x_ - pre_x, last_cur_y_ - pre_y);
      if (refine_elapsed < 0.5 && moved < 0.01) {
        // 重新测一次真实误差用于日志（dist 在外层作用域不可见）
        double cur_dist = 0.0, cur_yaw = 0.0, cur_signed = 0.0;
        if (getPoseError(refine_pose, cur_dist, cur_yaw, cur_signed)) {
          RCLCPP_WARN(get_logger(),
            "到点精修 %d/%d 无效：Nav2 在 %.2f 秒内返回成功，车仅移动 %.3f m。"
            "这通常说明规划器 tolerance 与验收阈值过近 —— 路径终点本身就距目标 "
            "%.3f m，controller 只会停在路径终点，再精修也无法更靠近。"
            "已跳过剩余精修。",
            attempt, refine_max_attempts_, refine_elapsed, moved, cur_dist);
        } else {
          RCLCPP_WARN(get_logger(),
            "到点精修 %d/%d 无效：Nav2 在 %.2f 秒内返回成功，车仅移动 %.3f m。"
            "已跳过剩余精修。",
            attempt, refine_max_attempts_, refine_elapsed, moved);
        }
        break;
      }

      if (isPositionReached(refine_pose, position_tolerance_m_, yaw_tolerance_rad_)) {
        RCLCPP_INFO(get_logger(), "到点精修成功，最终位姿满足阈值");
        return true;
      }

      RCLCPP_WARN(get_logger(), "到点精修 %d/%d 后仍未满足阈值（车移动 %.3f m），继续下一次",
        attempt, refine_max_attempts_, moved);
    }

    RCLCPP_ERROR(get_logger(),
      "Nav2 返回成功，但经过 %d 次到点精修后仍未满足阈值(距离<=%.3f m, 角度<=%.3f rad)",
      refine_max_attempts_, position_tolerance_m_, yaw_tolerance_rad_);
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

  std::this_thread::sleep_for(2s);   // 等待 DDS 发现完成
  const bool ok = node->runNavigation();

  node.reset();                      // 显式析构，释放 Action Client
  std::this_thread::sleep_for(500ms);

  rclcpp::shutdown();
  return ok ? 0 : 1;
}
