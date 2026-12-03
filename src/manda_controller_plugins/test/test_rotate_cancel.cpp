// Copyright 2026 manda project. MIT.
// 旋转途中取消目标：实际验证
//   ① /cmd_vel_spin 上确实出现非零旋转指令（证明真的在转）；
//   ② haltTree()（等价 bt_navigator 收到 cancel/preempt）之后，
//      /cmd_vel_spin 只剩零速，绝无残留非零指令；
//   ③ /chassis/release_motion_owner 被真正调用，且带的是当初申请的 token。
//
// 为什么必须"实测"而不是只测 halt 不抛异常
// -----------------------------------------
// halt 里如果只是发零速、不释放执行权，桥会一直把 owner 记在 OWNER_SPIN 上，
// 期间 Nav2 的 /cmd_vel 被丢弃 —— 表现为"任务取消了但车再也不动"。
// 只断言"不抛异常"完全看不出来，所以这里用假的底盘服务端把两条都记下来。
//
// 不启动 nav2、不连接真车。

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <manda_motion_interfaces/msg/motion_state.hpp>
#include <manda_motion_interfaces/srv/acquire_motion_owner.hpp>
#include <manda_motion_interfaces/srv/release_motion_owner.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/blackboard.h"

namespace
{
using Acquire = manda_motion_interfaces::srv::AcquireMotionOwner;
using Release = manda_motion_interfaces::srv::ReleaseMotionOwner;
using MotionState = manda_motion_interfaces::msg::MotionState;

constexpr uint32_t kToken = 4242;

/// 假的底盘桥：只实现本测试关心的两个服务 + 三个状态话题。
class FakeChassis
{
public:
  explicit FakeChassis(const rclcpp::Node::SharedPtr & node)
  : node_(node)
  {
    acquire_srv_ = node_->create_service<Acquire>(
      "/chassis/acquire_motion_owner",
      [this](
        const std::shared_ptr<Acquire::Request>,
        std::shared_ptr<Acquire::Response> res) {
        ++acquire_calls;
        granted.store(true);          // 授予之后才对外报 0x04
        res->success = true;
        res->token = kToken;
        res->message = "fake grant";
      });

    release_srv_ = node_->create_service<Release>(
      "/chassis/release_motion_owner",
      [this](
        const std::shared_ptr<Release::Request> req,
        std::shared_ptr<Release::Response> res) {
        {
          std::lock_guard<std::mutex> lock(mu);
          release_tokens.push_back(req->token);
          released_token = req->token;
        }
        ++release_calls;
        granted.store(false);         // 释放后回到 0x01
        res->success = true;
        res->message = "fake released";
      });

    state_pub_ = node_->create_publisher<MotionState>(
      "/chassis/motion_state", rclcpp::QoS(20));
    health_pub_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/perception_health", rclcpp::QoS(10));
    costmap_pub_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/local_costmap/costmap",
      rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
      "/odom_wheel", rclcpp::QoS(20));

    tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(node_);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = node_->now();
    tf.header.frame_id = "odom_combined";
    tf.child_frame_id = "base_footprint";
    tf.transform.rotation.w = 1.0;
    tf_broadcaster_->sendTransform(tf);

    timer_ = node_->create_wall_timer(
      std::chrono::milliseconds(50), [this]() {publishAll();});
  }

  void publishAll()
  {
    MotionState st;
    st.header.stamp = node_->now();
    // ★ 2026-12-01：空闲时必须报"0x01 + owner=0"。
    //   旧版本无条件报 MODE_SPIN/OWNER_SPIN/token=kToken，与真实底盘不符：
    //   真底盘空闲时 owner=OWNER_NONE、actual_mode=MODE_ACKERMANN。
    //   现在插件有一条安全守卫"底盘已被 OWNER_SPIN 持有 ⇒ 不抢执行权"，
    //   假底盘若一直谎称被别人持有，就会被正确拒绝。
    if (granted.load()) {
      st.actual_mode = MotionState::MODE_SPIN;
      st.stage = MotionState::STAGE_ACTIVE_04;
      st.owner = MotionState::OWNER_SPIN;
      st.owner_token = kToken;
    } else {
      st.actual_mode = MotionState::MODE_ACKERMANN;
      st.stage = MotionState::STAGE_ACTIVE_01;
      st.owner = MotionState::OWNER_NONE;
      st.owner_token = 0;
    }
    st.requested_mode = st.actual_mode;
    st.mode_ready = true;
    st.switch_in_progress = false;
    st.estop = false;
    st.remote_override = false;
    state_pub_->publish(st);

    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = node_->now();
    diagnostic_msgs::msg::DiagnosticStatus ok;
    ok.name = "扫描 /scan";
    ok.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    ok.message = "ok";
    arr.status.push_back(ok);
    health_pub_->publish(arr);

    nav_msgs::msg::OccupancyGrid g;
    g.header.stamp = node_->now();
    g.header.frame_id = "odom_combined";
    g.info.resolution = 0.05f;
    g.info.width = 120;
    g.info.height = 120;
    g.info.origin.position.x = -3.0;
    g.info.origin.position.y = -3.0;
    g.info.origin.orientation.w = 1.0;
    g.data.assign(static_cast<std::size_t>(120) * 120, 0);   // 全自由 ⇒ 扫掠必过
    costmap_pub_->publish(g);

    nav_msgs::msg::Odometry odom;   // 静止
    odom.header.stamp = node_->now();
    odom.header.frame_id = "odom_combined";
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.orientation.w = 1.0;
    odom_pub_->publish(odom);
  }

  std::atomic<bool> granted{false};
  int acquire_calls{0};
  std::atomic<int> release_calls{0};
  std::mutex mu;
  std::vector<uint32_t> release_tokens;
  uint32_t released_token{0};

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Service<Acquire>::SharedPtr acquire_srv_;
  rclcpp::Service<Release>::SharedPtr release_srv_;
  rclcpp::Publisher<MotionState>::SharedPtr state_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr health_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

/// 记录 /cmd_vel_spin 与 /cmd_vel_nav 上的所有指令。
struct VelRecorder
{
  std::mutex mu;
  std::vector<geometry_msgs::msg::Twist> spin;
  std::vector<geometry_msgs::msg::Twist> nav;

  bool sawNonZeroSpin() const
  {
    std::lock_guard<std::mutex> lock(const_cast<std::mutex &>(mu));
    for (const auto & t : spin) {
      if (std::abs(t.angular.z) > 1e-6 || std::abs(t.linear.x) > 1e-6) {
        return true;
      }
    }
    return false;
  }

  /// halt 之后是否还能看到非零指令
  bool nonZeroAfter(std::size_t from) const
  {
    std::lock_guard<std::mutex> lock(const_cast<std::mutex &>(mu));
    for (std::size_t i = from; i < spin.size(); ++i) {
      if (std::abs(spin[i].angular.z) > 1e-6 ||
        std::abs(spin[i].linear.x) > 1e-6)
      {
        return true;
      }
    }
    for (std::size_t i = from; i < nav.size(); ++i) {
      if (std::abs(nav[i].angular.z) > 1e-6 || std::abs(nav[i].linear.x) > 1e-6) {
        return true;
      }
    }
    return false;
  }
};
}  // namespace

TEST(RotateCancel, HaltDuringRotationPublishesZeroAndReleasesOwner)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  auto node = std::make_shared<rclcpp::Node>("rotate_cancel_test");
  auto exec = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  exec->add_node(node);

  std::atomic<bool> run{true};
  std::thread spin_thread([&]() {
    while (run.load() && rclcpp::ok()) {
      exec->spin_some(std::chrono::milliseconds(10));
    }
  });

  FakeChassis chassis(node);

  // 记录速度
  VelRecorder rec;
  auto spin_sub = node->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel_spin", rclcpp::QoS(50),
    [&rec](geometry_msgs::msg::Twist::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(rec.mu);
      rec.spin.push_back(*m);
    });
  auto nav_sub = node->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel_nav", rclcpp::QoS(50),
    [&rec](geometry_msgs::msg::Twist::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(rec.mu);
      rec.nav.push_back(*m);
    });

  // 建树
  BT::BehaviorTreeFactory factory;
  ASSERT_NO_THROW(factory.registerFromPlugin("libmanda_bt_plugins.so"));

  auto blackboard = BT::Blackboard::create();
  blackboard->set("node", node);

  // 目标在正 +y 方向、要求朝向 0 ⇒ 航向差 90° > 60° ⇒ 必须起步旋转
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "odom_combined";
  goal.pose.position.x = 0.0;
  goal.pose.position.y = 2.0;
  goal.pose.orientation.w = 1.0;
  blackboard->set("goal", goal);

  const std::string xml =
    R"(<root main_tree_to_execute="Main">
         <BehaviorTree ID="Main">
           <MandaSafeRotate name="CancelRotate" mode="start"
             cmd_vel_topic="cmd_vel_nav"
             costmap_topic="/local_costmap/costmap"
             global_frame="" robot_base_frame="base_footprint"
             footprint="[[-0.365,-0.25],[-0.365,0.25],[0.365,0.25],[0.365,-0.25]]"
             spin_speed="0.10" start_trigger_deg="60.0" yaw_tolerance_deg="10.0"
             candidate_max_deg="150.0" timeout_sec="20.0"
             min_timeout_sec="6.0" max_timeout_sec="60.0" timeout_pad_sec="8.0"
             no_motion_timeout_sec="2.5" costmap_wait_sec="2.0"
             costmap_stale_sec="1.5" health_stale_sec="3.0" recheck_sec="0.2"
             mode_confirm_sec="3.0" require_plan_check="false"
             require_owner="true" allow_degraded_owner="false"
             max_rotations_per_goal="2"/>
         </BehaviorTree>
       </root>)";

  auto tree = factory.createTreeFromText(xml, blackboard);

  // 反复 tick 直到真的开始旋转（出现非零 /cmd_vel_spin），最多 6 s
  bool started = false;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);
  while (std::chrono::steady_clock::now() < deadline) {
    tree.tickRoot();
    if (rec.sawNonZeroSpin()) {
      started = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  ASSERT_TRUE(started) << "未能进入旋转阶段：检查 TF/代价图/健康/motion_state 是否就绪";
  EXPECT_GE(chassis.acquire_calls, 1) << "应当先申请 OWNER_SPIN";
  EXPECT_EQ(chassis.release_calls.load(), 0) << "旋转过程中不应已经释放";

  // ---- 取消 ----
  tree.haltTree();

  // halt 后应立刻有零速；后台线程完成释放
  const auto rel_deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < rel_deadline &&
    chassis.release_calls.load() == 0)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  // 先让 DDS 把 halt 之前已经在途的指令帧排空，
  // 之后再取样，才能区分"在途残余"与"halt 之后仍在发"。
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  std::size_t spin_mark = 0;
  {
    std::lock_guard<std::mutex> lock(rec.mu);
    spin_mark = rec.spin.size();
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(400));

  EXPECT_EQ(chassis.release_calls.load(), 1)
    << "halt 必须释放 OWNER_SPIN（否则 Nav2 的 /cmd_vel 会被桥长期丢弃）";
  {
    std::lock_guard<std::mutex> lock(chassis.mu);
    ASSERT_FALSE(chassis.release_tokens.empty());
    EXPECT_EQ(chassis.release_tokens.front(), kToken)
      << "释放时必须带当初申请到的 token";
  }
  EXPECT_FALSE(rec.nonZeroAfter(spin_mark))
    << "halt 排空之后仍出现非零速度指令（零速没有真正落地）";

  // halt 之后必须至少有一帧明确的零速（证明是主动停车，而不是"停止发布"）
  {
    std::lock_guard<std::mutex> lock(rec.mu);
    bool saw_zero = false;
    for (const auto & t : rec.spin) {
      if (std::abs(t.angular.z) < 1e-6 && std::abs(t.linear.x) < 1e-6) {
        saw_zero = true;
        break;
      }
    }
    EXPECT_TRUE(saw_zero) << "/cmd_vel_spin 上从未出现零速帧";
  }

  run.store(false);
  spin_thread.join();
  rclcpp::shutdown();
}

// ---------------------------------------------------------------------------
// 独立 DDS 域：本测试自带假底盘，绝不能被在跑的实车/导航栈污染。
// （现场事故：未隔离时 /chassis/motion_state、代价图都被真实节点抢答，
//   位姿变成真实车的 (3.06, -2.29)，代价图扫掠超出范围，测试必然失败。）
// ---------------------------------------------------------------------------
class RotateCancelPrivateDomain : public ::testing::Environment
{
public:
  void SetUp() override
  {
    setenv("ROS_DOMAIN_ID", "138", 1);
    setenv("ROS_LOCALHOST_ONLY", "1", 1);
  }
};

static ::testing::Environment * const g_rc_domain =
  ::testing::AddGlobalTestEnvironment(new RotateCancelPrivateDomain);
