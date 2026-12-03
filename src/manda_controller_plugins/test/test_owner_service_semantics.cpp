// Copyright 2026 manda project. MIT.
// ============================================================================
// MandaSafeRotate 执行权申请/释放的离线语义测试
// ----------------------------------------------------------------------------
// 【为什么必须新增这一组，而不是复用 test_rotate_cancel.cpp】
//   test_rotate_cancel.cpp 把 BT 黑板上那个 `node` 用 MultiThreadedExecutor
//   在独立线程里 spin 了，于是 acquire/release 的响应能被默认 callback group
//   正常 take —— 这**恰好掩盖了真实缺陷**：
//   真机上 Nav2 的 BT 节点（bt_navigator_navigate_to_pose_rclcpp_node）
//   **不被任何 executor spin**，所以 BT 插件必须自带 callback group +
//   本地 executor 并显式 spin（见 nav2_behavior_tree/bt_action_node.hpp）。
//
//   本文件的所有用例都**故意不 spin 黑板上的 node**（只用一个极短的
//   graph-only 线程做 DDS 发现），从而复现现场症状：
//     [ROTATE] 12.0 s 内未收到 acquire 响应
//     [ROTATE] 候选 +30° 规划无响应 ⇒ 跳过
//
// 【覆盖场景】（对应任务书"延迟响应/申请失败/旋转中断"）
//   1. DelayedAcquireResponse  : 底盘延迟 1.2 s 才回包，节点仍须成功
//   2. AcquireRejected         : 底盘拒绝，节点判失败且不发任何非零速度
//   3. ForeignOwnerHeld        : 底盘已被别人持有 0x04 ⇒ 失败且**不得**代释放
//   4. RotateThenHalt          : 旋转中 halt ⇒ 零速 + 释放自身 token + 模式确认
//
// 不启动 nav2、不连接真车。
// ============================================================================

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

constexpr uint32_t kOurToken = 7171;

/// 假底盘：可控地制造"延迟回包 / 拒绝 / 他人持有"三种局面。
class FakeChassis
{
public:
  enum class AcquireMode
  {
    kGrantImmediately,
    kGrantDelayed,
    kReject,
  };

  FakeChassis()
  {
    // ★ 假底盘必须是**独立节点 + 独立线程**。
    //   第一版把它挂在 BT 那个"从不被 spin"的节点上，定时器永远不触发，
    //   于是代价图/状态/健康一帧都没发，测试全废。
    //   这也正好对应真机拓扑：底盘桥是另一个进程。
    node_ = std::make_shared<rclcpp::Node>("fake_chassis");
    ex_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    ex_->add_node(node_);
    start();          // 先建好 service/发布者，再开 spin 线程
    run_.store(true);
    thread_ = std::thread([this]() {
      while (run_.load() && rclcpp::ok()) {
        ex_->spin_some(std::chrono::milliseconds(5));
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    });
  }

  ~FakeChassis()
  {
    run_.store(false);
    if (thread_.joinable()) {
      thread_.join();
    }
    if (ex_ && node_) {
      ex_->remove_node(node_);
    }
    node_.reset();
  }

  FakeChassis(const FakeChassis &) = delete;
  FakeChassis & operator=(const FakeChassis &) = delete;

  void start()
  {
    acquire_srv_ = node_->create_service<Acquire>(
      "/chassis/acquire_motion_owner",
      [this](
        const std::shared_ptr<Acquire::Request> req,
        std::shared_ptr<Acquire::Response> res) {
        ++acquire_calls;
        last_owner_name = req->owner_name;
        last_requested_mode = req->requested_mode;
        if (mode == AcquireMode::kReject) {
          res->success = false;
          res->token = 0;
          res->message = "fake reject: 人工接管中";
          return;
        }
        if (mode == AcquireMode::kGrantDelayed) {
          // 关键：只在**响应**这一侧制造延迟。
          // 真机上的延迟来自"主动停车→确认停稳→发模式命令"，
          // 对客户端而言就是回包晚。
          std::this_thread::sleep_for(delay);
        }
        res->success = true;
        res->token = kOurToken;
        res->message = "fake grant";
        owned_by_us = true;
      });

    release_srv_ = node_->create_service<Release>(
      "/chassis/release_motion_owner",
      [this](
        const std::shared_ptr<Release::Request> req,
        std::shared_ptr<Release::Response> res) {
        {
          std::lock_guard<std::mutex> lock(mu);
          release_tokens.push_back(req->token);
        }
        ++release_calls;
        owned_by_us = false;
        // 桥的真实语义：先停车，再显式切回 0x01，异步完成。
        res->success = true;
        res->message = "fake released, returning to 0x01";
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
    if (foreign_owner) {
      // 别人持有 0x04：owner=SPIN 但 token 不是我们的
      st.actual_mode = MotionState::MODE_SPIN;
      st.stage = MotionState::STAGE_ACTIVE_04;
      st.owner = MotionState::OWNER_SPIN;
      st.owner_token = kForeignToken;
      st.mode_ready = true;
    } else if (owned_by_us) {
      st.actual_mode = MotionState::MODE_SPIN;
      st.stage = MotionState::STAGE_ACTIVE_04;
      st.owner = MotionState::OWNER_SPIN;
      st.owner_token = kOurToken;
      st.mode_ready = true;
    } else {
      // 空闲：0x01 阿克曼
      st.actual_mode = MotionState::MODE_ACKERMANN;
      st.stage = MotionState::STAGE_ACTIVE_01;
      st.owner = MotionState::OWNER_NONE;
      st.owner_token = 0;
      st.mode_ready = true;
    }
    st.requested_mode = st.actual_mode;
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
    g.info.width = 200;
    g.info.height = 200;
    g.info.origin.position.x = -5.0;
    g.info.origin.position.y = -5.0;
    g.info.origin.orientation.w = 1.0;
    g.data.assign(static_cast<std::size_t>(200) * 200, 0);   // 全自由 ⇒ 扫掠必过
    if (block_front) {
      // 在车正前方 0.30~0.40 m 处立一堵横跨整幅图的墙（lethal=100）。
      // 用来验证：航向差很小、但车体根本无法前进时，绝不能判"无需起步旋转"。
      for (int iy = 0; iy < 200; ++iy) {
        for (int ix = 0; ix < 200; ++ix) {
          const double wx = -5.0 + (ix + 0.5) * 0.05;
          if (wx >= 0.30 && wx <= 0.40) {
            g.data[static_cast<std::size_t>(iy) * 200 + ix] = 100;
          }
        }
      }
    }
    costmap_pub_->publish(g);

    nav_msgs::msg::Odometry odom;   // 静止
    odom.header.stamp = node_->now();
    odom.header.frame_id = "odom_combined";
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.orientation.w = 1.0;
    odom_pub_->publish(odom);
  }

  static constexpr uint32_t kForeignToken = 999;

  AcquireMode mode{AcquireMode::kGrantImmediately};
  std::chrono::milliseconds delay{0};
  std::atomic<bool> foreign_owner{false};
  std::atomic<bool> block_front{false};
  std::atomic<bool> owned_by_us{false};

  std::atomic<int> acquire_calls{0};
  std::atomic<int> release_calls{0};
  std::mutex mu;
  std::vector<uint32_t> release_tokens;
  std::string last_owner_name;
  uint32_t last_requested_mode{0};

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
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> ex_;
  std::atomic<bool> run_{false};
  std::thread thread_;
};

/// 记录 /cmd_vel_spin 与 /cmd_vel_nav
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

  bool sawAnyNonZero() const
  {
    std::lock_guard<std::mutex> lock(const_cast<std::mutex &>(mu));
    for (const auto & t : spin) {
      if (std::abs(t.angular.z) > 1e-6 || std::abs(t.linear.x) > 1e-6) {
        return true;
      }
    }
    for (const auto & t : nav) {
      if (std::abs(t.angular.z) > 1e-6 || std::abs(t.linear.x) > 1e-6) {
        return true;
      }
    }
    return false;
  }
};

/// 测试夹具：**完全不 spin 黑板上的 `node`**。
///
/// 这是整个文件的立论基础：真机上 Nav2 的 BT 节点不被任何 executor spin
/// （`nav2_behavior_tree/bt_action_server.hpp:214` 注释原文
/// "A regular, non-spinning ROS node"，且 `bt_action_server_impl.hpp` 里
/// `client_node_` 从未 add_node 到任何 executor）。
/// 所以插件必须自带 callback group + 本地 executor，并把自己**所有**订阅
/// 都挂在那个组上；否则订阅/service/action 的响应没人 take。
///
/// 夹具本身什么都不用 spin：DDS 发现由 rmw 后台完成。
class OwnerSemanticsTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    node_ = std::make_shared<rclcpp::Node>("owner_semantics_test");
    {
      std::lock_guard<std::mutex> lock(rec_.mu);
      rec_.spin.clear();
      rec_.nav.clear();
    }

    // ★ 侦听节点：必须被真正 spin，否则测试自己的订阅也收不到
    //   /cmd_vel_spin（BT 那个 node 是不被 spin 的）。
    //   第一版就踩了这个坑：执行权拿到了、旋转也下了，但测试断言
    //   "没看到非零速度"，白判失败。
    spy_node_ = std::make_shared<rclcpp::Node>("vel_spy");
    spy_ex_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    spy_ex_->add_node(spy_node_);
    spy_run_.store(true);
    spy_thread_ = std::thread([this]() {
      while (spy_run_.load() && rclcpp::ok()) {
        spy_ex_->spin_some(std::chrono::milliseconds(5));
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    });
  }

  void TearDown() override
  {
    spy_run_.store(false);
    if (spy_thread_.joinable()) {
      spy_thread_.join();
    }
    if (spy_ex_ && spy_node_) {
      spy_ex_->remove_node(spy_node_);
    }
    spy_node_.reset();
    node_.reset();
  }

  /// 在侦听节点上订阅一个 Twist 话题，记录到夹具成员 rec_
  ///
  /// ★ 记录器必须是**夹具成员**：早先写成 TEST 体内的局部变量，而侦听
  ///   线程在 TEST 体结束后、TearDown 之前仍可能回调 —— 于是 lambda 里的
  ///   `&rec` 悬垂，触发 "double free or corruption (fasttop)" 崩溃。
  void spyTwist(const std::string & topic, bool is_spin)
  {
    auto sub = spy_node_->create_subscription<geometry_msgs::msg::Twist>(
      topic, rclcpp::QoS(100),
      [this, is_spin](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(rec_.mu);
        if (is_spin) {
          rec_.spin.push_back(*m);
        } else {
          rec_.nav.push_back(*m);
        }
      });
    spy_subs_.push_back(sub);
  }

  /// 建树并把 goal 放到黑板上（目标在 +y、要求朝向 0 ⇒ 航向差 90°）
  std::unique_ptr<BT::Tree> makeTree(const std::string & extra_ports = "")
  {
    // 每个夹具都有自己的 factory_，必须各自注册（不能用一个 static 标志，
    // 否则只有第一个用例能建树，后面全报 "Node not recognized: MandaSafeRotate"）
    if (!registered_) {
      factory_.registerFromPlugin("libmanda_bt_plugins.so");
      registered_ = true;
    }
    auto blackboard = BT::Blackboard::create();
    blackboard->set("node", node_);

    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "odom_combined";
    goal.pose.position.x = 0.0;
    goal.pose.position.y = 2.0;
    goal.pose.orientation.w = 1.0;
    blackboard->set("goal", goal);

    const std::string xml =
      R"(<root main_tree_to_execute="Main">
           <BehaviorTree ID="Main">
             <MandaSafeRotate name="T" mode="start"
               cmd_vel_topic="cmd_vel_nav"
               costmap_topic="/local_costmap/costmap"
               global_frame="" robot_base_frame="base_footprint"
               footprint="[[-0.365,-0.25],[-0.365,0.25],[0.365,0.25],[0.365,-0.25]]"
               spin_speed="0.10" start_trigger_deg="60.0"
               yaw_tolerance_deg="10.0" candidate_max_deg="150.0"
               timeout_sec="20.0" min_timeout_sec="6.0" max_timeout_sec="60.0"
               timeout_pad_sec="8.0" no_motion_timeout_sec="2.5"
               costmap_wait_sec="3.0" costmap_stale_sec="3.0"
               health_stale_sec="3.0" recheck_sec="0.2"
               mode_confirm_sec="3.0" require_plan_check="false"
               require_owner="true" allow_degraded_owner="false"
               max_rotations_per_goal="2" )" + extra_ports + R"(/>
           </BehaviorTree>
         </root>)";
    return std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, blackboard));
  }

  /// 反复 tick 直到 tickRoot 返回非 RUNNING，或超时
  BT::NodeStatus tickUntilDone(BT::Tree & tree, std::chrono::seconds budget)
  {
    const auto deadline = std::chrono::steady_clock::now() + budget;
    while (std::chrono::steady_clock::now() < deadline) {
      const auto st = tree.tickRoot();
      if (st != BT::NodeStatus::RUNNING) {
        return st;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return BT::NodeStatus::RUNNING;
  }

  rclcpp::Node::SharedPtr node_;
  BT::BehaviorTreeFactory factory_;
  bool registered_{false};

  VelRecorder rec_;
  rclcpp::Node::SharedPtr spy_node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> spy_ex_;
  std::atomic<bool> spy_run_{false};
  std::thread spy_thread_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr> spy_subs_;
};
}  // namespace

// ---------------------------------------------------------------------------
// 1) 延迟响应：底盘 1.2 s 后才回包，节点仍须拿到执行权并开始转
// ---------------------------------------------------------------------------
TEST_F(OwnerSemanticsTest, DelayedAcquireResponseStillSucceeds)
{
  FakeChassis chassis;
  chassis.mode = FakeChassis::AcquireMode::kGrantDelayed;
  chassis.delay = std::chrono::milliseconds(1200);

  spyTwist("/cmd_vel_spin", true);

  auto tree = makeTree();

  // 至少 tick 到"开始转"或超时
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(12);
  while (std::chrono::steady_clock::now() < deadline) {
    tree->tickRoot();
    if (rec_.sawNonZeroSpin()) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  EXPECT_GE(chassis.acquire_calls.load(), 1)
    << "应已发出 acquire 请求";
  EXPECT_EQ(chassis.last_owner_name, "nav2_recovery_rotate");
  EXPECT_EQ(chassis.last_requested_mode, MotionState::MODE_SPIN);
  EXPECT_TRUE(rec_.sawNonZeroSpin())
    << "延迟 1.2 s 的响应必须仍能被取到并推进到旋转阶段"
       "（若失败，说明 service 响应没有被本节点自己的 callback group spin 到）";
  EXPECT_EQ(chassis.release_calls.load(), 0) << "旋转过程中不应释放";

  tree->haltTree();
  // 收尾不在这里断言（见 RotateThenHaltPublishesZeroAndReleases）
}

// ---------------------------------------------------------------------------
// 2) 申请失败：底盘拒绝 ⇒ 节点 FAILURE，且绝不下发非零速度
// ---------------------------------------------------------------------------
TEST_F(OwnerSemanticsTest, AcquireRejectedFailsWithoutMotion)
{
  FakeChassis chassis;
  chassis.mode = FakeChassis::AcquireMode::kReject;

  spyTwist("/cmd_vel_spin", true);

  auto tree = makeTree();
  const auto st = tickUntilDone(*tree, std::chrono::seconds(12));

  EXPECT_EQ(st, BT::NodeStatus::FAILURE)
    << "执行权被拒时必须判失败（生产配置禁止降级写 /cmd_vel_nav）";
  EXPECT_GE(chassis.acquire_calls.load(), 1);
  EXPECT_FALSE(rec_.sawAnyNonZero())
    << "执行权被拒时绝不能出现任何非零速度指令";
  EXPECT_EQ(chassis.release_calls.load(), 0)
    << "没有拿到 token，就不应该调用 release";
}

// ---------------------------------------------------------------------------
// 3) 他人持有 0x04：必须失败，且**不得**替别人释放 token
// ---------------------------------------------------------------------------
TEST_F(OwnerSemanticsTest, ForeignOwnerHeldMustNotBeReleasedByUs)
{
  FakeChassis chassis;
  chassis.foreign_owner.store(true);      // 底盘报 owner=SPIN token=999

  spyTwist("/cmd_vel_spin", true);

  auto tree = makeTree();
  const auto st = tickUntilDone(*tree, std::chrono::seconds(10));

  EXPECT_EQ(st, BT::NodeStatus::FAILURE)
    << "底盘已被他人持有 0x04 时应直接失败，而不是抢执行权";
  EXPECT_EQ(chassis.release_calls.load(), 0)
    << "★ 禁止自动释放未知 owner_token —— 那可能属于 CrabToPose 或人工接管";
  EXPECT_FALSE(rec_.sawAnyNonZero()) << "不得发出任何速度";
}

// ---------------------------------------------------------------------------
// 3.5) 正前方被堵：航向差很小也不能放行，必须进入旋转搜索
//
//   现场事故（20:07）：车朝向 88.6°，正前方 0.30 m 就是膨胀层，
//   R_min=0.50 m 且 DUBIN 不能倒车 ⇒ 规划必然失败。
//   旧实现用"中心线采样"判前方，车体宽度被忽略，误判"前方 0.55 m 可通行"
//   ⇒ StartAlign 直接 SUCCESS ⇒ 规划器反复失败 ⇒ 恢复旋转又拿不到执行权
//   ⇒ 车一步不动、任务 ABORTED。
//   本用例用**完整车体轮廓**在正前方 0.30~0.40 m 立墙，要求节点必须
//   转入候选角度搜索（表现为发起 acquire 请求），而不是报"无需起步旋转"。
// ---------------------------------------------------------------------------
TEST_F(OwnerSemanticsTest, FrontBlockedForcesRotationSearchInsteadOfPassing)
{
  FakeChassis chassis;
  chassis.block_front.store(true);

  auto tree = makeTree();

  // 目标在 +x 方向稍微偏一点：与车头(+x, yaw=0)差 ~2.9°，
  // 远小于 60° 的起步旋转触发阈值。
  // （makeTree 默认给 (0,2)；这里换一个近 +x 的目标）
  // 注意：goal 存在黑板上，改写它需要重新建树，故这里直接用 setBlackboard。
  // makeTree 已把 goal 设成 (0,2)；为保证航向差 < 60° 我们重建一次。
  auto tree2 = makeTree();
  geometry_msgs::msg::PoseStamped g;
  g.header.frame_id = "odom_combined";
  g.pose.position.x = 2.0;
  g.pose.position.y = 0.10;
  g.pose.orientation.w = 1.0;                 // 期望朝向 0
  tree2->rootBlackboard()->set("goal", g);
  (void)tree;

  // tick 一段时间：要么 FAILURE（安全拒绝），要么在申请执行权；
  // 关键断言是"不能直接 SUCCESS 放行"。
  bool saw_success_without_owner = false;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(8);
  while (std::chrono::steady_clock::now() < deadline) {
    const auto st = tree2->tickRoot();
    if (st == BT::NodeStatus::SUCCESS && chassis.acquire_calls.load() == 0) {
      saw_success_without_owner = true;
      break;
    }
    if (chassis.acquire_calls.load() > 0) {
      break;                                   // 已进入旋转搜索，符合预期
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  EXPECT_FALSE(saw_success_without_owner)
    << "★ 正前方 0.30 m 有墙时必须转入旋转搜索；"
       "若这里 SUCCESS 说明前方可通行判定又退化成只看中心线了";
  EXPECT_GE(chassis.acquire_calls.load(), 1)
    << "应已发起 OWNER_SPIN 申请（证明进入了候选旋转流程）";

  tree2->haltTree();
}

// ---------------------------------------------------------------------------
// 4) 旋转中断：halt ⇒ 零速 + 只释放自己的 token + 模式确认回到 0x01
// ---------------------------------------------------------------------------
TEST_F(OwnerSemanticsTest, RotateThenHaltPublishesZeroAndReleasesOwnToken)
{
  FakeChassis chassis;
  chassis.mode = FakeChassis::AcquireMode::kGrantImmediately;

  spyTwist("/cmd_vel_spin", true);
  spyTwist("/cmd_vel_nav", false);

  auto tree = makeTree();

  // 等到真的开始转
  const auto start_deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(12);
  bool started = false;
  while (std::chrono::steady_clock::now() < start_deadline) {
    tree->tickRoot();
    if (rec_.sawNonZeroSpin()) {
      started = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_TRUE(started) << "未能进入旋转阶段（TF/代价图/健康/motion_state 未就绪？）"
                          " —— 若此处失败说明 callback group 的 spin 仍未生效";
  EXPECT_EQ(chassis.release_calls.load(), 0) << "旋转途中不应已释放";

  // ---- 中断 ----
  tree->haltTree();

  const auto rel_deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(6);
  while (std::chrono::steady_clock::now() < rel_deadline &&
    chassis.release_calls.load() == 0)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }

  EXPECT_GE(chassis.release_calls.load(), 1)
    << "halt 必须释放 OWNER_SPIN（否则 Nav2 的 /cmd_vel 会被桥长期丢弃）";
  {
    std::lock_guard<std::mutex> lock(chassis.mu);
    ASSERT_FALSE(chassis.release_tokens.empty());
    EXPECT_EQ(chassis.release_tokens.front(), kOurToken)
      << "释放时必须带**自己申请到的** token";
  }

  // 排空在途帧后确认零速已落地
  std::this_thread::sleep_for(std::chrono::milliseconds(400));
  std::size_t mark = 0;
  {
    std::lock_guard<std::mutex> lock(rec_.mu);
    mark = rec_.spin.size();
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  {
    std::lock_guard<std::mutex> lock(rec_.mu);
    for (std::size_t i = mark; i < rec_.spin.size(); ++i) {
      EXPECT_LT(std::abs(rec_.spin[i].angular.z), 1e-6)
        << "halt 排空后 /cmd_vel_spin 仍出现非零角速度";
    }
  }
}

// ============================================================================
// 独立 DDS 域：这些是**离线**测试，绝不能被在跑的实车/导航栈污染。
// 现场教训：第一版测试没隔离域，结果 /chassis/motion_state、
// /perception_health、/local_costmap/costmap 全被真实节点抢答，
// 位姿变成真实车的 (3.06, -2.29)，健康被判 bad，四个用例全废。
// ============================================================================
class PrivateDomainEnv : public ::testing::Environment
{
public:
  void SetUp() override
  {
    // ROS_DOMAIN_ID 必须在 rclcpp::init() 之前设置；全局环境的 SetUp
    // 早于任何 TEST_F 的 SetUp，正好满足。
    setenv("ROS_DOMAIN_ID", "137", 1);
    setenv("ROS_LOCALHOST_ONLY", "1", 1);
  }
};

static ::testing::Environment * const g_private_domain =
  ::testing::AddGlobalTestEnvironment(new PrivateDomainEnv);
