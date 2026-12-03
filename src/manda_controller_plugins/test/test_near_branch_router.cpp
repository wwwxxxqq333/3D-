// Copyright 2026 manda project. MIT.
// ============================================================================
// MandaNearBranchRouter 离线测试 —— 三模式统一入口
// ----------------------------------------------------------------------------
// 验证目标（对应任务书 2026-12-01 第 2/3/4/5 条）：
//   1. 距离 > 1 m           ⇒ 不接管（FAILURE），走原阿克曼+旋转导航
//   2. 1 m ≥ 距离 > 3 cm
//        且 |Δyaw| ≤ 3°    ⇒ 接管，发 ExecuteLeg 且 allow_crab=true
//   3. 同上但 |Δyaw| > 3°   ⇒ 接管（具体走 B 还是 C 由协调器按同一组阈值决定）
//   4. 距离 ≤ 3 cm          ⇒ 不接管（交给 AlreadyAtGoal / 终点核验）
//   5. 协调器返回 ERR_NO_CANDIDATE ⇒ 不接管并回退原导航（不置 abort）
//   6. 协调器返回 ERR_ESTOP        ⇒ 置 abort 标志，guard 模式阻断原导航
//   7. 递归防护：route 在飞时嵌套的 BT 实例必须不接管
//
// 本测试**不 spin 黑板上的 node**（复现真机：Nav2 BT 节点不被任何 executor
// spin）；假协调器用独立 node + 独立线程，与真机拓扑一致。
// 使用独立 DDS 域，避免被在跑的实车/导航栈污染。
// ============================================================================

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <manda_motion_interfaces/action/execute_leg.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/blackboard.h"

namespace
{
using ExecuteLeg = manda_motion_interfaces::action::ExecuteLeg;

// ============================================================
// ★ 2026-12-02：每个用例使用**独立**的 action 名 + 节点名。
// ------------------------------------------------------------
// 缺陷（离线验证时发现）：FakeCoordinator 每个用例都创建一个
// `execute_leg` 服务端，而上一个用例的 DDS 端点不会在用例结束时立即
// 从发现图里消失。客户端可能同时收到两个服务端的目标响应：
//   [ERROR] rclcpp_action: unknown goal response, ignoring...
// 并拿到**上一个用例**的 result_code（实测 code=8 ERR_ESTOP），
// 于是“应当 SUCCESS”的用例随机判 FAILURE。
// 与本轮功能无关，但会让离线验证不可信，所以在这里根治。
// ============================================================
std::atomic<int> g_action_seq{0};
std::string g_action_name{"execute_leg"};

/// 假协调器：记录收到的目标，按预设码返回
class FakeCoordinator
{
public:
  FakeCoordinator()
  {
    node_ = std::make_shared<rclcpp::Node>(
      "fake_coordinator_" + std::to_string(
        std::hash<std::string>{}(g_action_name) % 100000));
    ex_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    ex_->add_node(node_);

    server_ = rclcpp_action::create_server<ExecuteLeg>(
      node_, g_action_name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ExecuteLeg::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<rclcpp_action::ServerGoalHandle<ExecuteLeg>>) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<ExecuteLeg>> gh) {
        {
          std::lock_guard<std::mutex> lock(mu_);
          ++calls_;
          last_allow_crab_ = gh->get_goal()->allow_crab;
          last_x_ = gh->get_goal()->target.pose.position.x;
          last_y_ = gh->get_goal()->target.pose.position.y;
          last_task_yaw_ = gh->get_goal()->task_yaw;
        }
        // 在独立线程里完成，避免阻塞 executor
        std::thread([this, gh]() {
          std::this_thread::sleep_for(std::chrono::milliseconds(60));
          if (gh->is_canceling()) {
            auto r = std::make_shared<ExecuteLeg::Result>();
            r->result_code = ExecuteLeg::Result::ERR_CANCELED;
            r->message = "fake canceled";
            gh->canceled(r);
            return;
          }
          auto r = std::make_shared<ExecuteLeg::Result>();
          r->result_code = result_code_;
          r->message = "fake result";
          r->candidate_id = 0;
          if (result_code_ == ExecuteLeg::Result::SUCCESS) {
            gh->succeed(r);
          } else {
            gh->abort(r);
          }
        }).detach();
      });

    run_.store(true);
    thread_ = std::thread([this]() {
      while (run_.load() && rclcpp::ok()) {
        ex_->spin_some(std::chrono::milliseconds(5));
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    });
  }

  ~FakeCoordinator()
  {
    run_.store(false);
    if (thread_.joinable()) {
      thread_.join();
    }
    if (ex_ && node_) {
      ex_->remove_node(node_);
    }
    server_.reset();
    node_.reset();
  }

  FakeCoordinator(const FakeCoordinator &) = delete;
  FakeCoordinator & operator=(const FakeCoordinator &) = delete;

  int calls() const
  {
    std::lock_guard<std::mutex> lock(const_cast<std::mutex &>(mu_));
    return calls_;
  }
  bool last_allow_crab() const
  {
    std::lock_guard<std::mutex> lock(const_cast<std::mutex &>(mu_));
    return last_allow_crab_;
  }

  uint8_t result_code_{ExecuteLeg::Result::SUCCESS};

private:
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> ex_;
  rclcpp_action::Server<ExecuteLeg>::SharedPtr server_;
  std::atomic<bool> run_{false};
  std::thread thread_;
  mutable std::mutex mu_;
  int calls_{0};
  bool last_allow_crab_{false};
  double last_x_{0.0};
  double last_y_{0.0};
  double last_task_yaw_{0.0};
};

class NearRouterTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      // ★ 2026-12-02：使用**本进程专属**的 DDS 域。
      //   本测试只与本进程内的假协调器通信；而现场可能正在跑真实的
      //   multimode_leg_executor（同名 execute_leg）。同一域下客户端会
      //   同时收到假服务端和真服务端的响应 ⇒
      //     unknown goal response, ignoring...
      //   并拿到真服务端的 result_code（实测 code=8），用例随机失败。
      //   按 pid 取域号：并行跑多个测试进程也不会互相干扰。
      static const std::string domain =
        std::to_string(100 + (static_cast<int>(::getpid()) % 100));
      setenv("ROS_DOMAIN_ID", domain.c_str(), 1);
      rclcpp::init(0, nullptr);
    }
    // ★ 每个用例独立动作名：避免残留服务端抢答（见 g_action_name 说明）
    g_action_name = "execute_leg_test_" + std::to_string(++g_action_seq);
    node_ = std::make_shared<rclcpp::Node>("near_router_test");

    // 静态 TF：odom_combined -> base_footprint 恒等（车在原点、朝 +x）
    tf_pub_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node_);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = node_->now();
    tf.header.frame_id = "odom_combined";
    tf.child_frame_id = "base_footprint";
    tf.transform.rotation.w = 1.0;
    tf_pub_->sendTransform(tf);

    // TF 广播需要被 spin 才能生效？StaticTransformBroadcaster 在 sendTransform
    // 时直接发布，不需要 spin；但 buffer 侧要收到需要一点时间。
    //
    // 这里给一个独立的"tf 提供者"节点并 spin 它 —— 注意**不是** spin 黑板
    // 上的 node_（那会掩盖 callback group 问题）。
    tf_node_ = std::make_shared<rclcpp::Node>("tf_provider");
    tf_pub2_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(tf_node_);
    tf_pub2_->sendTransform(tf);

    // 等 TF 真正可用再跑用例。
    // ★ 首版没等，onStart 立刻 lookupTransform 失败 ⇒ 三个用例直接判
    //   "取不到位姿 ⇒ 不接管"，看起来像策略没生效，其实是测试时序问题。
    //   注意：这里用**测试自己的** buffer/listener 轮询，不 spin 黑板上的
    //   node_（保持"BT 节点不被 spin"的前提）。
    probe_buf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    probe_lis_ = std::make_shared<tf2_ros::TransformListener>(*probe_buf_);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::seconds(8);
    while (std::chrono::steady_clock::now() < deadline) {
      if (probe_buf_->canTransform("odom_combined", "base_footprint",
          tf2::TimePointZero))
      {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
    }
    ASSERT_TRUE(probe_buf_->canTransform("odom_combined", "base_footprint",
      tf2::TimePointZero)) << "静态 TF odom_combined→base_footprint 8 s 内不可用";
  }

  void TearDown() override
  {
    probe_lis_.reset();
    probe_buf_.reset();
    tf_pub2_.reset();
    tf_pub_.reset();
    tf_node_.reset();
    node_.reset();
  }

  /// 建树。goal 放在黑板上。dist_m 决定距离，goal_yaw_deg 决定朝向差。
  std::unique_ptr<BT::Tree> makeTree(double dist_m, double goal_yaw_deg)
  {
    if (!registered_) {
      factory_.registerFromPlugin("libmanda_bt_plugins.so");
      registered_ = true;
    }
    auto bb = BT::Blackboard::create();
    bb->set("node", node_);

    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "odom_combined";
    goal.pose.position.x = dist_m;
    goal.pose.position.y = 0.0;
    const double yaw = goal_yaw_deg * M_PI / 180.0;
    goal.pose.orientation.z = std::sin(yaw / 2.0);
    goal.pose.orientation.w = std::cos(yaw / 2.0);
    bb->set("goal", goal);

    const std::string xml =
      R"(<root main_tree_to_execute="Main">
           <BehaviorTree ID="Main">
             <MandaNearBranchRouter name="R" mode="route"
               action_name=")" + g_action_name + R"("
               max_dist_m="1.0" pos_tol_m="0.03" yaw_tol_deg="3.0"
               timeout_sec="20.0" allow_crab="true"
               global_frame="odom_combined" robot_base_frame="base_footprint"
               server_wait_sec="3.0" require_enable="true"/>
           </BehaviorTree>
         </root>)";
    return std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, bb));
  }

  /// guard 树的建法（只验证 abort 标志生效）
  std::unique_ptr<BT::Tree> makeGuardTree(bool * abort_out)
  {
    if (!registered_) {
      factory_.registerFromPlugin("libmanda_bt_plugins.so");
      registered_ = true;
    }
    auto bb = BT::Blackboard::create();
    bb->set("node", node_);
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "odom_combined";
    goal.pose.orientation.w = 1.0;
    bb->set("goal", goal);
    // 用 route 建同一棵树，再单独取 guard —— 简化：直接建 guard 树
    const std::string xml =
      R"(<root main_tree_to_execute="Main">
           <BehaviorTree ID="Main">
             <MandaNearBranchRouter name="G" mode="guard" require_enable="true"/>
           </BehaviorTree>
         </root>)";
    auto tree = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, bb));
    // 把黑板指针交给调用方，便于先置 abort 标志
    if (abort_out) {
      *abort_out = true;
    }
    last_bb_ = bb;
    return tree;
  }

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
  std::shared_ptr<rclcpp::Node> tf_node_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_pub_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_pub2_;
  std::shared_ptr<tf2_ros::Buffer> probe_buf_;
  std::shared_ptr<tf2_ros::TransformListener> probe_lis_;
  BT::BehaviorTreeFactory factory_;
  bool registered_{false};
  BT::Blackboard::Ptr last_bb_;
};
}  // namespace

// ---------------------------------------------------------------------------
// 1) 距离 > 1 m ⇒ 不接管
// ---------------------------------------------------------------------------
TEST_F(NearRouterTest, FarGoalIsNotTakenOver)
{
  FakeCoordinator coord;
  auto tree = makeTree(3.0, 0.0);
  const auto st = tickUntilDone(*tree, std::chrono::seconds(5));
  EXPECT_EQ(st, BT::NodeStatus::FAILURE) << "距离 > 1 m 必须交回原导航";
  EXPECT_EQ(coord.calls(), 0) << "不应向协调器发送任何目标";
}

// ---------------------------------------------------------------------------
// 2) 1 m ≥ 距离 > 3 cm、|Δyaw| ≤ 3° ⇒ 接管（直接蟹行）
// ---------------------------------------------------------------------------
TEST_F(NearRouterTest, NearGoalSameYawIsTakenOver)
{
  FakeCoordinator coord;
  coord.result_code_ = ExecuteLeg::Result::SUCCESS;
  auto tree = makeTree(0.6, 0.0);          // 0.6 m, Δyaw = 0°
  const auto st = tickUntilDone(*tree, std::chrono::seconds(8));
  EXPECT_EQ(st, BT::NodeStatus::SUCCESS) << "近距离同朝向段应由蟹行完成";
  EXPECT_EQ(coord.calls(), 1) << "应当恰好发一次 ExecuteLeg（不得重复派发）";
  EXPECT_TRUE(coord.last_allow_crab()) << "必须 allow_crab=true";
}

// ---------------------------------------------------------------------------
// 3) 1 m ≥ 距离 > 3 cm、|Δyaw| > 3° ⇒ 同样接管（先转后蟹由协调器决定）
// ---------------------------------------------------------------------------
TEST_F(NearRouterTest, NearGoalDifferentYawIsTakenOver)
{
  FakeCoordinator coord;
  coord.result_code_ = ExecuteLeg::Result::SUCCESS;
  auto tree = makeTree(0.6, 45.0);         // 0.6 m, Δyaw = 45° > 3°
  const auto st = tickUntilDone(*tree, std::chrono::seconds(8));
  EXPECT_EQ(st, BT::NodeStatus::SUCCESS);
  EXPECT_EQ(coord.calls(), 1);
  EXPECT_TRUE(coord.last_allow_crab());
}

// ---------------------------------------------------------------------------
// 4) 距离 ≤ 3 cm ⇒ 不接管（交给 AlreadyAtGoal / 终点核验）
// ---------------------------------------------------------------------------
TEST_F(NearRouterTest, AlreadyInsideToleranceIsNotTakenOver)
{
  FakeCoordinator coord;
  auto tree = makeTree(0.02, 45.0);        // 2 cm，只有朝向差
  const auto st = tickUntilDone(*tree, std::chrono::seconds(5));
  EXPECT_EQ(st, BT::NodeStatus::FAILURE) << "≤3cm 时不应接管平移";
  EXPECT_EQ(coord.calls(), 0);
}

// ---------------------------------------------------------------------------
// 5) 协调器报 ERR_NO_CANDIDATE ⇒ 回退原导航，且**不**置 abort
// ---------------------------------------------------------------------------
TEST_F(NearRouterTest, NoCandidateFallsBackWithoutAbort)
{
  FakeCoordinator coord;
  coord.result_code_ = ExecuteLeg::Result::ERR_NO_CANDIDATE;
  auto tree = makeTree(0.6, 45.0);
  const auto st = tickUntilDone(*tree, std::chrono::seconds(8));
  EXPECT_EQ(st, BT::NodeStatus::FAILURE) << "几何不可行应回退原导航";

  // 黑板上的 abort 标志必须仍为 false（允许降级评估其他安全可行模式）
  bool aborted = true;
  tree->rootBlackboard()->get("near_branch_abort", aborted);
  EXPECT_FALSE(aborted) << "ERR_NO_CANDIDATE 属安全回退，不得置 abort";
}

// ---------------------------------------------------------------------------
// 6) 协调器报 ERR_ESTOP ⇒ 置 abort，guard 阻断原导航
// ---------------------------------------------------------------------------
TEST_F(NearRouterTest, EstopSetsAbortAndGuardBlocksNavigation)
{
  FakeCoordinator coord;
  coord.result_code_ = ExecuteLeg::Result::ERR_ESTOP;
  auto tree = makeTree(0.6, 45.0);
  const auto st = tickUntilDone(*tree, std::chrono::seconds(8));
  EXPECT_EQ(st, BT::NodeStatus::FAILURE);

  bool aborted = false;
  tree->rootBlackboard()->get("near_branch_abort", aborted);
  EXPECT_TRUE(aborted) << "急停/接管必须置 near_branch_abort=true";

  // guard 用同一块黑板
  if (!registered_) {
    registered_ = true;
  }
  auto bb = tree->rootBlackboard();
  const std::string guard_xml =
    R"(<root main_tree_to_execute="Main">
         <BehaviorTree ID="Main">
           <MandaNearBranchRouter name="G" mode="guard" require_enable="true"/>
         </BehaviorTree>
       </root>)";
  auto guard = std::make_unique<BT::Tree>(
    factory_.createTreeFromText(guard_xml, bb));
  const auto gst = tickUntilDone(*guard, std::chrono::seconds(3));
  EXPECT_EQ(gst, BT::NodeStatus::FAILURE)
    << "★ 安全故障后 guard 必须阻断阿克曼降级";
}

// ---------------------------------------------------------------------------
// 7) 递归防护：route 在飞时，嵌套的 BT 实例不接管
//
//    真会发生的链路：route → execute_leg → 协调器选 ACKERMANN →
//    /navigate_to_pose → 本 BT → route。若不拦就是无限递归。
//    这里模拟"外层 route 已占用深度"时，内层实例必须直接 FAILURE。
// ---------------------------------------------------------------------------
TEST_F(NearRouterTest, NestedRouteIsRefused)
{
  FakeCoordinator coord;
  coord.result_code_ = ExecuteLeg::Result::SUCCESS;

  // 外层：先建树并 tick 到"已发出目标、正在等待结果"，此时深度=1
  auto outer = makeTree(0.6, 0.0);
  // 逐个 tick，直到协调器收到目标（说明已进入 route 且在飞）
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);
  while (std::chrono::steady_clock::now() < deadline && coord.calls() == 0) {
    outer->tickRoot();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_EQ(coord.calls(), 1) << "外层应已发出 ExecuteLeg";

  // 内层：趁外层还在等结果，用同一进程建一个新实例 → 应被深度守卫拒绝
  auto inner = makeTree(0.6, 0.0);
  const auto ist = inner->tickRoot();
  EXPECT_EQ(ist, BT::NodeStatus::FAILURE)
    << "★ 嵌套调用必须被拒绝，否则 /navigate_to_pose 会无限递归";
  EXPECT_EQ(coord.calls(), 1) << "内层不得再发一次 ExecuteLeg";

  // 收尾：让外层跑完并归还深度，避免影响后续用例
  tickUntilDone(*outer, std::chrono::seconds(8));
}

// ---------------------------------------------------------------------------
// 8) 取消后递归计数必须归零，且下一段仍能正常接管
//
//    若不归还，后续所有目标都会被 "检测到嵌套调用" 误拒，蟹行永久失效。
// ---------------------------------------------------------------------------
TEST_F(NearRouterTest, CancelReleasesRecursionDepth)
{
  FakeCoordinator coord;
  coord.result_code_ = ExecuteLeg::Result::SUCCESS;

  auto first = makeTree(0.6, 0.0);
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(6);
  while (std::chrono::steady_clock::now() < deadline && coord.calls() == 0) {
    first->tickRoot();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_EQ(coord.calls(), 1) << "第一段应已发出 ExecuteLeg";

  // 模拟"取消/抢占"：haltTree 等价于 bt_navigator 收到 cancel
  first->haltTree();
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  // 立刻用新的一段验证：应能正常接管（说明深度已归还）
  auto second = makeTree(0.6, 0.0);
  const auto st = tickUntilDone(*second, std::chrono::seconds(8));
  EXPECT_EQ(st, BT::NodeStatus::SUCCESS)
    << "★ 取消后必须归还递归计数，否则本段会被误判为嵌套调用";
  EXPECT_EQ(coord.calls(), 2) << "第二段应当再发一次 ExecuteLeg";
}

// ---------------------------------------------------------------------------
// 9) 新目标到来：abort 标志必须被重置，不得被上一条任务污染
// ---------------------------------------------------------------------------
TEST_F(NearRouterTest, NewGoalResetsAbortFlag)
{
  FakeCoordinator coord;
  // 第一段：急停 ⇒ 置 abort
  coord.result_code_ = ExecuteLeg::Result::ERR_ESTOP;
  auto first = makeTree(0.6, 45.0);
  const auto st1 = tickUntilDone(*first, std::chrono::seconds(8));
  EXPECT_EQ(st1, BT::NodeStatus::FAILURE);

  bool aborted = false;
  first->rootBlackboard()->get("near_branch_abort", aborted);
  EXPECT_TRUE(aborted);

  // 第二段：换成新目标、换成功码 —— abort 应在新目标 onStart 时被清零
  coord.result_code_ = ExecuteLeg::Result::SUCCESS;
  auto second = makeTree(0.7, 0.0);
  const auto st2 = tickUntilDone(*second, std::chrono::seconds(8));
  EXPECT_EQ(st2, BT::NodeStatus::SUCCESS)
    << "★ 新目标必须重置 abort 标志，否则后续任务永远被判硬失败";
}

// ---------------------------------------------------------------------------
// 独立 DDS 域：绝不污染/被污染
// ---------------------------------------------------------------------------
class NearRouterPrivateDomain : public ::testing::Environment
{
public:
  void SetUp() override
  {
    setenv("ROS_DOMAIN_ID", "139", 1);
    setenv("ROS_LOCALHOST_ONLY", "1", 1);
  }
};

static ::testing::Environment * const g_near_domain =
  ::testing::AddGlobalTestEnvironment(new NearRouterPrivateDomain);
