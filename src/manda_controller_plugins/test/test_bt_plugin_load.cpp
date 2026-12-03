// Copyright 2026 manda project. MIT.
// 行为树插件的**真实加载**测试（不只是 XML 语法）。
//
// 为什么需要它
// ------------
// bt_navigator 加载自定义节点的方式是：
//   dlopen(libmanda_bt_plugins.so) → dlsym("BT_RegisterNodesFromPlugin") → 调用
// 任何一环缺失都会在运行期报
//   "can't find symbol [BT_RegisterNodesFromPlugin]"
// 或 "Node not recognized: MandaSafeRotate"，而那时导航已经在跑。
// 这里在同一进程里做同样的事，并真的用 XML 建一次树。
//
// 注意：本测试**不**启动 nav2、不发送目标、不产生任何运动。

#include <gtest/gtest.h>

#include <cstdio>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/blackboard.h"

namespace
{
/// 用真实共库名加载 manda BT 插件（与 plugin_lib_names 中的一项对应）。
/// 建 rclcpp::Node 之前必须先 init（否则 guard condition 创建失败）
void ensureRos()
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
}

bool loadMandaPlugin(BT::BehaviorTreeFactory & factory, std::string & error)
{
  try {
    factory.registerFromPlugin("libmanda_bt_plugins.so");
    return true;
  } catch (const std::exception & e) {
    error = e.what();
    return false;
  }
}

bool manifestHas(
  const BT::BehaviorTreeFactory & factory, const std::string & node_name)
{
  // 该版本 manifests() 返回 key = 注册名 的映射
  for (const auto & m : factory.manifests()) {
    if (m.first == node_name) {
      return true;
    }
  }
  return false;
}
}  // namespace

TEST(BtPluginLoad, LoadsSharedLibraryAndExportsRegistrationSymbol)
{
  BT::BehaviorTreeFactory factory;
  std::string error;
  ASSERT_TRUE(loadMandaPlugin(factory, error))
    << "加载 libmanda_bt_plugins.so 失败：" << error
    << "\n  常见原因：BT_PLUGIN_EXPORT 未定义 / 未安装到 lib / "
       "BT_REGISTER_NODES 被定义了两份";

  EXPECT_TRUE(manifestHas(factory, "MandaHealthGate")) << "缺少 MandaHealthGate";
  EXPECT_TRUE(manifestHas(factory, "MandaSafeRotate")) << "缺少 MandaSafeRotate";
}

TEST(BtPluginLoad, BuildsMinimalTreeWithBothNodes)
{
  BT::BehaviorTreeFactory factory;
  std::string error;
  ASSERT_TRUE(loadMandaPlugin(factory, error)) << error;

  ensureRos();
  // MandaSafeRotate 需要黑板上的 'node'（构造时会建 publisher/subscription）
  auto node = std::make_shared<rclcpp::Node>("bt_plugin_load_test");
  auto blackboard = BT::Blackboard::create();
  blackboard->set("node", node);

  const std::string xml =
    R"(<root main_tree_to_execute="Main">
         <BehaviorTree ID="Main">
           <Sequence>
             <MandaHealthGate topic="/perception_health" fail_open="false"/>
             <Fallback>
               <MandaSafeRotate mode="start" require_owner="false"
                                require_plan_check="false"/>
               <AlwaysSuccess/>
             </Fallback>
           </Sequence>
         </BehaviorTree>
       </root>)";

  std::shared_ptr<BT::Tree> tree;
  ASSERT_NO_THROW(tree = std::make_shared<BT::Tree>(
      factory.createTreeFromText(xml, blackboard)));

  ASSERT_TRUE(tree != nullptr);
  // 只 tick 一次：本用例只验证"节点能被实例化并接受 tick"，
  // 具体状态由下面的 fail-closed / fail-open 用例单独断言。
  BT::NodeStatus status = BT::NodeStatus::IDLE;
  EXPECT_NO_THROW(status = tree->tickRoot());
  std::printf("[bt_plugin_load] 首次 tick 结果 = %d\n", static_cast<int>(status));
  EXPECT_TRUE(status == BT::NodeStatus::SUCCESS ||
    status == BT::NodeStatus::RUNNING ||
    status == BT::NodeStatus::FAILURE);   // 无健康数据 ⇒ FAILURE 属预期
  tree->haltTree();
}

TEST(BtPluginLoad, HealthGateFailsClosedWithoutHealthData)
{
  BT::BehaviorTreeFactory factory;
  std::string error;
  ASSERT_TRUE(loadMandaPlugin(factory, error)) << error;
  ensureRos();

  auto node = std::make_shared<rclcpp::Node>("bt_plugin_gate_test");
  auto blackboard = BT::Blackboard::create();
  blackboard->set("node", node);

  // fail_open=false（默认）：拿不到 /perception_health ⇒ 必须 FAILURE
  const std::string closed =
    R"(<root main_tree_to_execute="Main">
         <BehaviorTree ID="Main">
           <MandaHealthGate topic="/perception_health" fail_open="false"/>
         </BehaviorTree>
       </root>)";
  auto tree = factory.createTreeFromText(closed, blackboard);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  tree.haltTree();

  // fail_open=true：同样没有数据，但明确允许放行
  const std::string open_xml =
    R"(<root main_tree_to_execute="Main">
         <BehaviorTree ID="Main">
           <MandaHealthGate topic="/perception_health" fail_open="true"/>
         </BehaviorTree>
       </root>)";
  auto tree2 = factory.createTreeFromText(open_xml, blackboard);
  EXPECT_EQ(tree2.tickRoot(), BT::NodeStatus::SUCCESS);
  tree2.haltTree();
}

TEST(BtPluginLoad, CancelsAndStopsOnHalt)
{
  BT::BehaviorTreeFactory factory;
  std::string error;
  ASSERT_TRUE(loadMandaPlugin(factory, error)) << error;
  ensureRos();

  auto node = std::make_shared<rclcpp::Node>("bt_plugin_halt_test");
  auto blackboard = BT::Blackboard::create();
  blackboard->set("node", node);

  // 给一个真实目标，让节点进入"等代价图"阶段（RUNNING），
  // 然后 haltTree() 模拟目标取消：必须不抛异常、并回到非运行状态。
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.position.x = 1.0;
  goal.pose.position.y = 0.0;
  goal.pose.orientation.w = 1.0;
  blackboard->set("goal", goal);

  const std::string xml =
    R"(<root main_tree_to_execute="Main">
         <BehaviorTree ID="Main">
           <MandaSafeRotate mode="recovery" require_owner="false"
                            require_plan_check="false"
                            costmap_wait_sec="0.1"/>
         </BehaviorTree>
       </root>)";

  auto tree = factory.createTreeFromText(xml, blackboard);
  const auto first = tree.tickRoot();
  std::printf("[bt_plugin_halt] 取消前状态 = %d\n", static_cast<int>(first));
  EXPECT_TRUE(first == BT::NodeStatus::RUNNING ||
    first == BT::NodeStatus::FAILURE);   // 无代价图 → 0.1s 后 FAILURE 也属预期

  EXPECT_NO_THROW(tree.haltTree());

  // halt 之后再 tick 必须是"重新开始"而不是继续旧状态
  BT::NodeStatus after = BT::NodeStatus::IDLE;
  EXPECT_NO_THROW(after = tree.tickRoot());
  EXPECT_NE(after, BT::NodeStatus::SUCCESS);
  tree.haltTree();
}

TEST(BtPluginLoad, RejectsUnknownPortName)
{
  BT::BehaviorTreeFactory factory;
  std::string error;
  ASSERT_TRUE(loadMandaPlugin(factory, error)) << error;

  ensureRos();
  auto node = std::make_shared<rclcpp::Node>("bt_plugin_port_test");
  auto blackboard = BT::Blackboard::create();
  blackboard->set("node", node);

  // 拼错的端口必须被拒绝（createTreeFromText 会抛异常）
  const std::string xml =
    R"(<root main_tree_to_execute="Main">
         <BehaviorTree ID="Main">
           <MandaSafeRotate mode="start" spin_speeed="0.1"/>
         </BehaviorTree>
       </root>)";

  EXPECT_THROW(
    factory.createTreeFromText(xml, blackboard),
    std::exception);
}
