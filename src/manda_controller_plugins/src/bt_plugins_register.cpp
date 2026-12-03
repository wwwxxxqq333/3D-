// Copyright 2026 manda project. MIT.
//
// bt_plugins_register — manda_bt_plugins 的**唯一**行为树注册入口
//
// ============================================================
// 为什么必须集中到这一个文件
// ============================================================
// BT_REGISTER_NODES 会展开出一个 C 符号 BT_RegisterNodesFromPlugin。
// 如果 MandaHealthGate 和 MandaSafeRotate 各写一份该宏，链接时会报
//   multiple definition of `BT_RegisterNodesFromPlugin'
// 而 bt_navigator 每个 .so 只查这一个符号。
//
// 所以各节点实现文件只提供 registerXxx(factory) 普通函数，
// 由本文件统一调用一次并导出符号。

#include <behaviortree_cpp_v3/bt_factory.h>

// ★ MandaNearBranchRouter 是 header-only（inline registerMandaNearBranchRouter），
//   必须在本 TU 里包含头文件才能拿到定义。只在外面写一个前置声明会链接成
//   未定义符号，libmanda_bt_plugins.so 加载时报：
//     undefined symbol: manda_bt::registerMandaNearBranchRouter(BT::BehaviorTreeFactory&)
#include "manda_controller_plugins/near_branch_router.hpp"

namespace manda_bt
{
void registerMandaHealthGate(BT::BehaviorTreeFactory & factory);
void registerMandaSafeRotate(BT::BehaviorTreeFactory & factory);
}  // namespace manda_bt

BT_REGISTER_NODES(factory)
{
  manda_bt::registerMandaHealthGate(factory);
  manda_bt::registerMandaSafeRotate(factory);
  manda_bt::registerMandaNearBranchRouter(factory);
}
