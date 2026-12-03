// Copyright 2026 manda project. MIT.
// ============================================================================
// MandaNearBranchRouter —— 让 **RViz 走的 NavigateToPose 也走近距离蟹行策略**
// ----------------------------------------------------------------------------
// 背景（2026-12-01 统一入口）
// --------------------------
// 到这一轮为止，近距离分支（距离 ≤1 m ⇒ 直接蟹行 / 先转后蟹）只接进了
// `json_waypoint_navigator` 的航点循环（`runNearLeg()`）。而在 RViz 里点
// 2D Goal Pose 走的是 nav2 的 `/navigate_to_pose` → `bt_navigator` →
// `navigate_forward_backup.xml`，**完全绕过了** 近距离决策：
//   · 近距离目标仍交给 Smac(DUBIN, R_min=0.50 m) 规划
//   · 起点到目标只差几十厘米时规划必然失败（远小于 R_min）
//   · 于是 RViz 点近处目标 → 规划失败 → 恢复旋转 → 也可能失败
// 这就是"JSON 航点能蟹行、RViz 不能"的来源。
//
// 本节点把同一个决策补进 BT 的最外层，**复用**已有的
// `manda_multimode_navigation` 协调器（`/execute_leg`），不重写蟹行运动学：
//   pos_tol < 距离 ≤ max_dist  ⇒ 调用 /execute_leg（协调器内部按
//                                  |Δyaw| 与 yaw_skip_deg 生成 B 或 C）
//   距离 > max_dist            ⇒ FAILURE，让 BT 继续走原阿克曼+旋转导航
//   距离 ≤ pos_tol             ⇒ FAILURE，交给 AlreadyAtGoal / 终点核验
//
// 两种 mode（同一份代码，避免两套判据）
// ------------------------------------
//   mode="route"：真正调用 /execute_leg
//       SUCCESS → 整棵树成功（近距离段已由协调器完成并验收）
//       FAILURE → "不适用 / 几何不可行"，Fallback 继续走原导航
//                 （对应要求"不具备蟹行条件时评估其他安全可行模式"）
//       安全类硬失败（取消/急停/接管/执行失败/超时）→
//                 置黑板 near_branch_abort=true 并返回 FAILURE
//   mode="guard"：放在原导航分支的最前面
//       读到 near_branch_abort=true ⇒ 返回 FAILURE ⇒ 整树失败，
//        **不再降级到阿克曼导航**（对应"安全故障时不得降级绕过保护"）
//       否则 SUCCESS
//
// 递归防护（关键）
// ----------------
// 协调器内部的 `ACKERMANN` 候选会调用 `/navigate_to_pose`，那会再次进入
// 本 BT。若不拦，就是 route → execute_leg → ACKERMANN → navigate_to_pose
// → route → … 的无限递归。
// 这里用**进程级重入计数** g_route_depth 兜底：route 模式在调用 /execute_leg
// 期间把计数 +1，嵌套进来的 BT 实例看到 depth>0 直接 FAILURE（交回原生
// nav2 导航）。因此即使有人把协调器的 near_branch_only 设成 false、
// 生成了阿克曼候选，也只会"内层用阿克曼跑完这一段"，不会无限套娃。
// 另外：只有 `pos_tol < 距离 ≤ max_dist` 才会 route，`near_branch_only=true`
// 时协调器根本不生成 ACKERMANN 候选，正常路径下这条递归链根本不存在。
//
// 执行权
// ------
// 本节点**不**申请执行权、**不**发布任何速度。执行权由协调器在每次
// 模式切换前申请/释放并做模式反馈确认（`motion_handoff.hpp`），
// 旋转由它自己的 OWNER_SPIN 链路完成。这样"三种模式统一执行权管理"
// 只有一个所有者，不会出现两处同时申请。
// ============================================================================

#ifndef MANDA_CONTROLLER_PLUGINS__NEAR_BRANCH_ROUTER_HPP_
#define MANDA_CONTROLLER_PLUGINS__NEAR_BRANCH_ROUTER_HPP_

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <manda_motion_interfaces/action/execute_leg.hpp>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace manda_bt
{

/// 黑板上"近距离分支已硬失败，禁止降级到原导航"的标志键
inline const char * kNearAbortKey = "near_branch_abort";

class MandaNearBranchRouter : public BT::StatefulActionNode
{
public:
  using ExecuteLeg = manda_motion_interfaces::action::ExecuteLeg;
  using GoalHandle = rclcpp_action::Client<ExecuteLeg>::GoalHandle;

  MandaNearBranchRouter(
    const std::string & name, const BT::NodeConfiguration & config)
  : BT::StatefulActionNode(name, config)
  {
    if (!config.blackboard->get("node", node_)) {
      RCLCPP_ERROR(rclcpp::get_logger("manda_near_router"),
        "黑板上没有 'node'，MandaNearBranchRouter 无法访问 ROS 接口");
      return;
    }
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("mode", "route", "route | guard"),
      BT::InputPort<std::string>("action_name", "execute_leg",
        "近距离协调器动作名"),
      BT::InputPort<double>("max_dist_m", 1.0,
        "近距离阈值（米）。超过即不接管，交回原阿克曼+旋转导航"),
      BT::InputPort<double>("pos_tol_m", 0.03,
        "位置容差（米）。进入即交给 AlreadyAtGoal/终点核验，不再平移"),
      BT::InputPort<double>("yaw_tol_deg", 3.0,
        "朝向容差（度）。仅用于日志说明协调器会选 B 还是 C"),
      BT::InputPort<double>("timeout_sec", 240.0, "单段总预算"),
      BT::InputPort<bool>("allow_crab", true, "是否允许协调器生成蟹行候选"),
      BT::InputPort<std::string>("global_frame", "", "留空则用 TF 目标 frame"),
      BT::InputPort<std::string>("robot_base_frame", "base_footprint",
        "车体 frame"),
      BT::InputPort<double>("server_wait_sec", 10.0,
        "等 /execute_leg 动作服务器的时间"),
      BT::InputPort<double>("pose_wait_sec", 3.0,
        "目标到达后等 TF 就绪的预算（TF 抖动时不误判为不接管）"),
      BT::InputPort<bool>("require_enable", true,
        "false 时无条件不接管（用于开关联动）"),
    };
  }

  BT::NodeStatus onStart() override
  {
    if (!node_) {
      return BT::NodeStatus::FAILURE;
    }
    readParams();

    // ---- guard 模式：只读黑板的"硬失败"标志 ----
    if (mode_ == "guard") {
      bool aborted = false;
      config().blackboard->get(kNearAbortKey, aborted);
      if (aborted) {
        RCLCPP_ERROR(node_->get_logger(),
          "[NEAR] 近距离分支已硬失败（取消/急停/接管/执行失败/超时）"
          "⇒ 禁止降级到阿克曼导航，整条任务终止");
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::SUCCESS;   // 无硬失败，放行原导航
    }

    // ---- route 模式 ----
    // 黑板在整个 bt_navigator 生命周期内复用（bt_action_server_impl.hpp:203
    // 每个目标只重设 "node" 等几项），所以上一条任务留下的 abort 标志
    // 必须在**本目标开头**清掉，否则一次硬失败会让之后所有目标都跑不了。
    config().blackboard->set(kNearAbortKey, false);

    if (!require_enable_) {
      RCLCPP_INFO(node_->get_logger(),
        "[NEAR] require_enable=false ⇒ 不接管，走原阿克曼+旋转导航");
      return BT::NodeStatus::FAILURE;
    }

    // 递归防护：嵌套进来的 BT 说明这是协调器内部的 ACKERMANN 候选在
    // 调 /navigate_to_pose。此时必须交回原生 nav2，不能再 route。
    if (g_route_depth.load() > 0) {
      RCLCPP_WARN(node_->get_logger(),
        "[NEAR] 检测到嵌套调用（深度=%d）⇒ 这是协调器内部 ACKERMANN 候选"
        "回调 /navigate_to_pose，本层不接管，交回原生导航（防止递归）",
        g_route_depth.load());
      return BT::NodeStatus::FAILURE;
    }

    if (!loadGoal()) {
      RCLCPP_ERROR(node_->get_logger(), "[NEAR] 黑板上没有 goal");
      return BT::NodeStatus::FAILURE;
    }
    if (!readPoseAndGoal()) {
      // ★ 2026-12-01：不能立刻判"不接管"。
      //   BT 插件里的 TransformListener 是随本节点构造才建立的，
      //   目标刚到达时 TF 可能还没进来（真机上 TF 也会短暂抖动）；
      //   这时直接 FAILURE 会把一个本该蟹行的近距离目标丢给 Smac，
      //   而 Smac 在 R_min=0.50 m 下对 0.6 m 段几乎必然失败。
      //   改为在 pose_wait_sec_ 预算内重试，超时才放弃。
      RCLCPP_DEBUG(node_->get_logger(),
        "[NEAR] 首拍取不到位姿 ⇒ 在 %.1f s 预算内重试", pose_wait_sec_);
      phase_ = Phase::kDecide;
      t_phase_ = nowSec();
      return BT::NodeStatus::RUNNING;
    }
    return routeNow();
  }

  /// 位姿与目标都就绪后的正式判定 + 接管。
  /// onStart（首拍就绪）与 tickRoute（kDecide 重试成功）共用，判据只有一份。
  BT::NodeStatus routeNow()
  {
    const double dist = std::hypot(gx_ - pose_x_, gy_ - pose_y_);
    const double yaw_err = std::abs(normRad(gyaw_ - pose_yaw_));

    if (dist > max_dist_m_) {
      RCLCPP_INFO(node_->get_logger(),
        "[NEAR] 距离 %.3f m > 阈值 %.3f m ⇒ 不接管，走原阿克曼+旋转导航",
        dist, max_dist_m_);
      return BT::NodeStatus::FAILURE;
    }
    if (dist <= pos_tol_m_) {
      RCLCPP_INFO(node_->get_logger(),
        "[NEAR] 距离 %.3f m ≤ 位置容差 %.3f m ⇒ 不接管平移"
        "（|Δyaw|=%.2f°，交给 AlreadyAtGoal / 终点核验）",
        dist, pos_tol_m_, yaw_err * 180.0 / M_PI);
      return BT::NodeStatus::FAILURE;
    }

    RCLCPP_WARN(node_->get_logger(),
      "[NEAR] 距离 %.3f m ≤ %.3f m，|Δyaw|=%.2f° %s %.1f° ⇒ 接管本段："
      "交给近距离协调器（%s）",
      dist, max_dist_m_, yaw_err * 180.0 / M_PI,
      (yaw_err * 180.0 / M_PI <= yaw_tol_deg_) ? "<=" : ">", yaw_tol_deg_,
      (yaw_err * 180.0 / M_PI <= yaw_tol_deg_)
        ? "保持当前朝向直接蟹行" : "先旋转对正、停稳后蟹行");

    if (!ensureClient()) {
      RCLCPP_ERROR(node_->get_logger(),
        "[NEAR] 动作 %s 在 %.1f s 内不可用（协调器未启动？）"
        "⇒ 不接管，走原导航", action_name_.c_str(), server_wait_sec_);
      return BT::NodeStatus::FAILURE;
    }

    // 进入 route：占用递归计数（立刻标记，保证任何早退都能归还）
    depth_taken_ = true;
    ++g_route_depth;

    ExecuteLeg::Goal goal;
    goal.target.header.frame_id = goal_.header.frame_id.empty()
      ? global_frame_ : goal_.header.frame_id;
    goal.target.header.stamp = node_->now();
    goal.target.pose = goal_.pose;
    goal.task_yaw = gyaw_;
    goal.max_speed = 0.0;
    goal.timeout_sec = timeout_sec_;
    goal.allow_crab = allow_crab_;
    // 注意：ExecuteLeg 动作没有 "near_branch_only" 字段 —— 那是协调器的
    // **节点参数**（multimode.yaml / launch 注入）。所以“不得生成 ACKERMANN”
    // 这一层由节点参数保证，而万一它被设成 false，则由上面的
    // g_route_depth 重入计数作最后兜底（嵌套调用一律不接管）。

    RCLCPP_INFO(node_->get_logger(),
      "[NEAR] 发送 ExecuteLeg → %s | pos(%.3f,%.3f) task_yaw=%.1f° "
      "allow_crab=%d timeout=%.0fs",
      action_name_.c_str(), goal.target.pose.position.x,
      goal.target.pose.position.y, goal.task_yaw * 180.0 / M_PI,
      static_cast<int>(goal.allow_crab), goal.timeout_sec);

    auto options = rclcpp_action::Client<ExecuteLeg>::SendGoalOptions();
    options.feedback_callback =
      [this](GoalHandle::SharedPtr, const std::shared_ptr<const ExecuteLeg::Feedback> fb) {
        (void)fb;
      };
    goal_future_ = client_->async_send_goal(goal, options);
    phase_ = Phase::kWaitAccept;    t_phase_ = nowSec();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (!node_ || mode_ == "guard") {
      return BT::NodeStatus::FAILURE;
    }
    spinClients();
    const BT::NodeStatus st = tickRoute();
    if (st == BT::NodeStatus::FAILURE) {
      // ★ 2026-12-01：BT.CPP v3 的 StatefulActionNode 返回 FAILURE 时
      //   **不会**再调 onHalted()，所以任何“已占用递归计数后走 FAILURE”
      //   的路径都会把 g_route_depth 泄在进程里。一旦泄漏，之后所有
      //    RViz/JSON 目标都会被“检测到嵌套调用”误拒，蟹行永久失效。
      //   这里统一兜底（与 MandaSafeRotate 的 stopAndReleaseIfHeld 同思路）。
      if (depth_taken_) {
        RCLCPP_WARN(node_->get_logger(),
          "[NEAR] tick 失败但递归计数未归还 ⇒ 兜底释放（depth=%d）",
          g_route_depth.load());
        releaseDepth();
      }
    }
    return st;
  }

  void onHalted() override
  {
    // 取消 / 抢占 / 新目标到来：必须把递归计数还回去，否则后续所有目标
    // 都会被误判成“嵌套调用”而永不接管。同时取消在飞的动作。
    if (handle_) {
      if (client_) {
        client_->async_cancel_goal(handle_);
      }
      handle_.reset();
    }
    releaseDepth();
    // ★ 黑板在 bt_navigator 生命周期内复用（bt_action_server_impl.hpp:203
    //   每个目标只重设几项），所以被取消/抢占时也要把 abort 标志清掉，
    //   否则下一条任务一开始就被 guard 阻断。
    config().blackboard->set(kNearAbortKey, false);
    phase_ = Phase::kDone;
  }

private:
  enum class Phase { kDecide, kWaitAccept, kWaitResult, kDone };

  // ---- 递归防护计数（进程级，跨 BT 实例共享）----
  static inline std::atomic<int> g_route_depth{0};

  void releaseDepth()
  {
    if (depth_taken_) {
      --g_route_depth;
      depth_taken_ = false;
    }
  }

  void readParams()
  {
    getInput("mode", mode_);
    getInput("action_name", action_name_);
    getInput("max_dist_m", max_dist_m_);
    getInput("pos_tol_m", pos_tol_m_);
    getInput("yaw_tol_deg", yaw_tol_deg_);
    getInput("timeout_sec", timeout_sec_);
    getInput("allow_crab", allow_crab_);
    getInput("global_frame", global_frame_);
    getInput("robot_base_frame", base_frame_);
    getInput("server_wait_sec", server_wait_sec_);
    getInput("pose_wait_sec", pose_wait_sec_);
    if (pose_wait_sec_ < 0.0) {pose_wait_sec_ = 0.0;}
    getInput("require_enable", require_enable_);
    if (mode_ != "route" && mode_ != "guard") {
      RCLCPP_ERROR(node_->get_logger(),
        "[NEAR] 未知 mode=%s（应为 route 或 guard）", mode_.c_str());
      mode_ = "route";
    }
    if (max_dist_m_ <= 0.0) {
      RCLCPP_WARN(node_->get_logger(),
        "[NEAR] max_dist_m=%.3f ≤ 0 ⇒ 近距离接管实际关闭", max_dist_m_);
    }
    if (pos_tol_m_ < 0.0) {
      pos_tol_m_ = 0.0;
    }
  }

  bool loadGoal()
  {
    return config().blackboard->get("goal", goal_);
  }

  /// 本插件必须自己 spin：Nav2 的 BT 节点是不被任何 executor spin 的
  /// （见 nav2_behavior_tree/bt_action_server.hpp 的 "non-spinning ROS node"）。
  void spinClients()
  {
    cbg_exec_.spin_some(std::chrono::milliseconds(0));
  }

  bool ensureClient()
  {
    if (!cbg_) {
      cbg_ = node_->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive, false);
      cbg_exec_.add_callback_group(cbg_, node_->get_node_base_interface());
      client_ = rclcpp_action::create_client<ExecuteLeg>(
        node_, action_name_, cbg_);
    }
    if (client_->action_server_is_ready()) {
      return true;
    }
    return client_->wait_for_action_server(
      std::chrono::duration<double>(std::max(0.1, server_wait_sec_)));
  }

  BT::NodeStatus tickRoute()
  {
    const double elapsed = nowSec() - t_phase_;

    if (phase_ == Phase::kDecide) {
      if (readPoseAndGoal()) {
        return routeNow();          // 位姿就绪 ⇒ 正式判定并接管
      }
      if (elapsed > pose_wait_sec_) {
        RCLCPP_WARN(node_->get_logger(),
          "[NEAR] %.1f s 内取不到位姿/目标 ⇒ 无法判定距离，不接管（走原导航）",
          pose_wait_sec_);
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }

    if (phase_ == Phase::kWaitAccept) {
      if (goal_future_.wait_for(std::chrono::seconds(0)) !=
        std::future_status::ready)
      {
        if (elapsed > server_wait_sec_ + 10.0) {
          RCLCPP_ERROR(node_->get_logger(),
            "[NEAR] %.1f s 内未收到 /execute_leg 的接受确认 ⇒ 判失败", elapsed);
          markAbort("动作未被接受");
          // 这里已经占用了递归计数，必须归还（否则后续目标全被误判嵌套）
          releaseDepth();
          return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
      }
      handle_ = goal_future_.get();
      if (!handle_) {
        RCLCPP_WARN(node_->get_logger(),
          "[NEAR] /execute_leg 拒绝了目标 ⇒ 不接管，交回原导航");
        releaseDepth();
        return BT::NodeStatus::FAILURE;
      }
      RCLCPP_INFO(node_->get_logger(), "[NEAR] 协调器已接受目标");
      result_future_ = client_->async_get_result(handle_);
      phase_ = Phase::kWaitResult;
      t_phase_ = nowSec();
      return BT::NodeStatus::RUNNING;
    }

    if (phase_ == Phase::kWaitResult) {
      if (result_future_.wait_for(std::chrono::seconds(0)) !=
        std::future_status::ready)
      {
        if (elapsed > timeout_sec_ + 30.0) {
          RCLCPP_ERROR(node_->get_logger(),
            "[NEAR] 执行超时（%.0f s）⇒ 取消并判硬失败", elapsed);
          client_->async_cancel_goal(handle_);
          markAbort("执行超时");
          releaseDepth();
          return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
      }
      const auto wrapped = result_future_.get();
      releaseDepth();
      handle_.reset();
      phase_ = Phase::kDone;

      const uint8_t code = wrapped.result ? wrapped.result->result_code : 255;
      const std::string msg = wrapped.result ? wrapped.result->message
                                             : "无结果";

      if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
        code == ExecuteLeg::Result::SUCCESS)
      {
        RCLCPP_INFO(node_->get_logger(),
          "[NEAR] 近距离段完成（候选#%d）：%s",
          wrapped.result ? wrapped.result->candidate_id : -1, msg.c_str());
        return BT::NodeStatus::SUCCESS;
      }

      // 取消 / 急停 / 接管：绝不降级
      if (code == ExecuteLeg::Result::ERR_CANCELED ||
        code == ExecuteLeg::Result::ERR_ESTOP ||
        wrapped.code == rclcpp_action::ResultCode::CANCELED)
      {
        RCLCPP_ERROR(node_->get_logger(),
          "[NEAR] 结果为「取消/急停/人工接管」（code=%u）：%s"
          "⇒ 禁止降级到阿克曼导航", code, msg.c_str());
        markAbort("取消/急停/接管");
        return BT::NodeStatus::FAILURE;
      }

      // 几何不可行 / 能力不足：允许回退原导航（这是安全侧）
      if (code == ExecuteLeg::Result::ERR_NO_CANDIDATE) {
        RCLCPP_WARN(node_->get_logger(),
          "[NEAR] 近距离方案不可行（code=%u）：%s ⇒ 回退原阿克曼+旋转导航",
          code, msg.c_str());
        return BT::NodeStatus::FAILURE;
      }

      // 其余（横移执行失败 / 旋转失败 / 导航失败 / 超时 / 非法目标）
      RCLCPP_ERROR(node_->get_logger(),
        "[NEAR] 近距离段执行失败（code=%u）：%s ⇒ 判硬失败，不再降级",
        code, msg.c_str());
      markAbort("执行失败");
      return BT::NodeStatus::FAILURE;
    }

    return BT::NodeStatus::SUCCESS;
  }

  void markAbort(const char * why)
  {
    config().blackboard->set(kNearAbortKey, true);
    RCLCPP_ERROR(node_->get_logger(),
      "[NEAR] 已标记 near_branch_abort=true（原因：%s）⇒ "
      "后续 guard 节点将阻断阿克曼降级", why);
  }

  static double nowSec()
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  static double normRad(double a)
  {
    if (!std::isfinite(a)) {
      return 0.0;
    }
    a = std::fmod(a + M_PI, 2.0 * M_PI);
    if (a < 0.0) {
      a += 2.0 * M_PI;
    }
    return a - M_PI;
  }

  /// 不用 tf2::getYaw(Quaternion msg)：那需要 tf2_geometry_msgs 的 fromMsg
  /// 符号，本机 /opt 里没有可链接实现。
  static double yawFromMsg(const geometry_msgs::msg::Quaternion & q)
  {
    const double siny = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny, cosy);
  }

  /// 取当前位姿与目标（统一在**目标自身 frame** 下比较）
  ///
  /// ★ 为什么不做 PoseStamped 的 frame 变换
  ///   `tf2_ros::Buffer::transform(PoseStamped,...)` 会实例化
  ///   `tf2::getTimestamp<geometry_msgs::msg::PoseStamped>`，而该符号在本机
  ///   /opt 的 libtf2_ros 里没有可链接实现（与 tf2::getYaw(Quaternion) 同源
  ///   问题），dlopen 时报 undefined symbol。
  ///   实际上**完全不需要**它：距离与 |Δyaw| 在刚体变换下不变，所以只要把
  ///   车体位姿用 lookupTransform 直接取到"目标所在 frame"里，就能比较。
  bool readPoseAndGoal()
  {
    const std::string cmp_frame = goal_.header.frame_id.empty()
      ? (global_frame_.empty() ? std::string("map") : global_frame_)
      : goal_.header.frame_id;
    try {
      auto tr = tf_buffer_->lookupTransform(
        cmp_frame, base_frame_, tf2::TimePointZero);
      pose_x_ = tr.transform.translation.x;
      pose_y_ = tr.transform.translation.y;
      pose_yaw_ = yawFromMsg(tr.transform.rotation);
    } catch (const std::exception & e) {
      RCLCPP_DEBUG(node_->get_logger(),
        "[NEAR] TF %s→%s 不可用：%s", cmp_frame.c_str(),
        base_frame_.c_str(), e.what());
      return false;
    }

    gx_ = goal_.pose.position.x;
    gy_ = goal_.pose.position.y;
    gyaw_ = yawFromMsg(goal_.pose.orientation);
    return true;
  }

  // ---- 成员 ----
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::CallbackGroup::SharedPtr cbg_;
  rclcpp::executors::SingleThreadedExecutor cbg_exec_;
  rclcpp_action::Client<ExecuteLeg>::SharedPtr client_;
  // rclcpp_action Humble 的 async_send_goal / async_get_result 都返回
  // std::shared_future（不是 std::future），赋值时必须类型一致。
  std::shared_future<GoalHandle::SharedPtr> goal_future_;
  std::shared_future<typename GoalHandle::WrappedResult> result_future_;
  GoalHandle::SharedPtr handle_;

  Phase phase_{Phase::kWaitAccept};
  double t_phase_{0.0};
  bool depth_taken_{false};

  std::string mode_{"route"};
  std::string action_name_{"execute_leg"};
  std::string global_frame_;
  std::string base_frame_{"base_footprint"};
  double max_dist_m_{1.0};
  double pos_tol_m_{0.03};
  double yaw_tol_deg_{3.0};
  double timeout_sec_{240.0};
  double server_wait_sec_{10.0};
  double pose_wait_sec_{3.0};
  bool allow_crab_{true};
  bool require_enable_{true};

  geometry_msgs::msg::PoseStamped goal_;
  double pose_x_{0.0};
  double pose_y_{0.0};
  double pose_yaw_{0.0};
  double gx_{0.0};
  double gy_{0.0};
  double gyaw_{0.0};
};

inline void registerMandaNearBranchRouter(BT::BehaviorTreeFactory & factory)
{
  factory.registerNodeType<MandaNearBranchRouter>("MandaNearBranchRouter");
}

}  // namespace manda_bt

#endif  // MANDA_CONTROLLER_PLUGINS__NEAR_BRANCH_ROUTER_HPP_
