// Copyright 2026 manda project. MIT.
//
// startup_gate.hpp — 航点启动门 / 发送前复核的**纯逻辑**（无 ROS 依赖）
//
// 为什么要抽出来（2026-12-02 现场缺陷）
// ====================================
// 1) 旧启动门用 `if (!tf_ok) tf_ok = tfReady();`，一旦为 true 就永不复查。
//    于是"等待 TF 期间导航栈被 motion_guard PAUSE"这种情况完全看不到，
//    门仍拿旧的 nav_active_ok=true 放行，目标被 inactive 的
//    Action Server 立刻拒绝。
// 2) 发送目标前只查了"是否锁存"，但 STARTING（启动中未武装）与
//    FAIL（已武装但不健康）都没有锁存，同样不允许动车。
//
// 这两段判定都是"若干布尔条件 + 一个状态字符串"的组合逻辑，
// 放进纯函数才能被单元测试覆盖（见 test/test_startup_gate.cpp）。
// 节点里只负责取数据、发日志、执行动作。
//
// 规则（刻意从严）
// ================
//   decideStartupGate  : 锁存 ⇒ Abort（立即失败，不再等预算）
//                        全部满足 ⇒ Pass
//                        其余 ⇒ Wait（事件驱动继续等）
//   decidePreSendGate  : 锁存 ⇒ Abort
//                        任一项不满足 ⇒ Abort（发送是一次性的，不能等）
//                        全部满足 ⇒ Pass
//   guardStatusIsReady : 只认 "READY"（允许前后空白）；
//                        "FAULT_LATCHED"/"STARTING"/"FAIL" 一律不算就绪。

#ifndef WAYPOINT_ACTION_PUBLISHER__STARTUP_GATE_HPP_
#define WAYPOINT_ACTION_PUBLISHER__STARTUP_GATE_HPP_

#include <string>

namespace waypoint_nav
{

enum class GateAction
{
  Wait,     // 事件驱动继续等（仅启动门）
  Pass,     // 放行
  Abort,    // 立即终止本任务
};

struct GateInput
{
  bool nav_server_ok = false;   // navigate_to_pose action server 存在
  bool nav_active_ok = false;   // lifecycle_manager_navigation is_active
  bool guard_ready = false;     // /motion_guard/ready 为 true 且新鲜
  bool guard_latched = false;   // /motion_guard/status 以 FAULT_LATCHED 开头
  bool loc_ok = false;          // /pose_memory/ready 为 true 且新鲜
  bool tf_ok = false;           // 本节点 TF 缓冲能查到 map->base_footprint
  bool require_guard = true;    // 与参数 require_motion_guard_ready 一致
  bool require_loc = true;      // 与参数 wait_for_pose_memory 一致
};

struct GateDecision
{
  GateAction action = GateAction::Wait;
  const char * reason = "";
};

/// 状态串是否为"就绪"。
/// ★ 只认 READY：STARTING（启动中未武装）与 FAIL（已武装但不健康）
///   都不代表可以动车。
inline bool guardStatusIsReady(const std::string & status)
{
  std::size_t b = status.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) {
    return false;
  }
  std::size_t e = status.find_last_not_of(" \t\r\n");
  return status.substr(b, e - b + 1) == "READY";
}

/// 状态串是否为"已锁存"。
inline bool guardStatusIsLatched(const std::string & status)
{
  return status.find("FAULT_LATCHED") != std::string::npos;
}

/// 启动门判定：可以等，但锁存必须立刻失败。
inline GateDecision decideStartupGate(const GateInput & in)
{
  if (in.require_guard && in.guard_latched) {
    return {GateAction::Abort, "运动保护已故障锁存（人工干预前不会恢复）"};
  }
  const bool guard_ok = !in.require_guard || in.guard_ready;
  const bool loc_ok = !in.require_loc || in.loc_ok;
  if (in.nav_server_ok && in.nav_active_ok && guard_ok && loc_ok && in.tf_ok) {
    return {GateAction::Pass, ""};
  }
  return {GateAction::Wait, ""};
}

/// 发送目标前的复核：任一项不满足都**不得**发送。
/// 注意：这里不能返回 Wait —— 发送是一次性动作，等下去只会让下游误判。
inline GateDecision decidePreSendGate(const GateInput & in)
{
  if (in.require_guard && in.guard_latched) {
    return {GateAction::Abort, "运动保护已故障锁存"};
  }
  if (in.require_guard && !in.guard_ready) {
    return {GateAction::Abort, "运动保护未就绪（非 READY）"};
  }
  if (in.require_loc && !in.loc_ok) {
    return {GateAction::Abort, "定位未就绪"};
  }
  if (!in.tf_ok) {
    return {GateAction::Abort, "TF map->base_footprint 不可用"};
  }
  if (!in.nav_server_ok) {
    return {GateAction::Abort, "navigate_to_pose action server 不可用"};
  }
  if (!in.nav_active_ok) {
    return {GateAction::Abort, "导航栈不是 active"};
  }
  return {GateAction::Pass, ""};
}

}  // namespace waypoint_nav

#endif  // WAYPOINT_ACTION_PUBLISHER__STARTUP_GATE_HPP_
