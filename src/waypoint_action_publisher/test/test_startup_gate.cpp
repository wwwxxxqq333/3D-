// Copyright 2026 manda project. MIT.
//
// test_startup_gate.cpp — 启动门 / 发送前复核的回归测试
//
// 覆盖现场真实竞态（2026-12-02）：
//   ① 等待 TF 期间导航被暂停 ⇒ 启动门**不得**放行
//   ② 传感器恢复正常但仍锁存 ⇒ **不得**发送目标
//   ③ STARTING（启动中未武装）/ FAIL（已武装但不健康）不算就绪
//   ④ 故障解除并人工重启后 ⇒ 正常准入
//   ⑤ 锁存时启动门立刻 Abort（不空等预算）

#include <cstdio>
#include <string>

#include "waypoint_action_publisher/startup_gate.hpp"

using waypoint_nav::decidePreSendGate;
using waypoint_nav::decideStartupGate;
using waypoint_nav::GateAction;
using waypoint_nav::GateInput;
using waypoint_nav::guardStatusIsLatched;
using waypoint_nav::guardStatusIsReady;

namespace {

int g_fail = 0;

void check(bool ok, const char * what)
{
  if (!ok) {
    ++g_fail;
    std::printf("  FAIL  %s\n", what);
  } else {
    std::printf("  ok    %s\n", what);
  }
}

GateInput all_ok()
{
  GateInput in;
  in.nav_server_ok = true;
  in.nav_active_ok = true;
  in.guard_ready = true;
  in.guard_latched = false;
  in.loc_ok = true;
  in.tf_ok = true;
  return in;
}

// ---------------------------------------------------------------- 状态串
void test_status_strings()
{
  check(guardStatusIsReady("READY"), "READY 判定为就绪");
  check(guardStatusIsReady("  READY  "), "READY 前后空白仍判就绪");
  check(!guardStatusIsReady("STARTING: 尚未武装"),
        "STARTING 不算就绪（未武装也不许动车）");
  check(!guardStatusIsReady("FAIL: 雷达 /scan"),
        "FAIL 不算就绪（已武装但不健康）");
  check(!guardStatusIsReady("FAULT_LATCHED: 雷达 /scan"),
        "FAULT_LATCHED 不算就绪");
  check(!guardStatusIsReady(""), "空串不算就绪");
  check(guardStatusIsLatched("FAULT_LATCHED: 雷达 /scan"),
        "能识别锁存前缀");
  check(!guardStatusIsLatched("FAIL: 雷达 /scan"), "FAIL 不是锁存");
}

// ------------------------------------------------------- ① 启动门竞态
void test_startup_gate_race()
{
  GateInput in = all_ok();
  check(decideStartupGate(in).action == GateAction::Pass, "全部就绪 ⇒ Pass");

  // 等待 TF 期间导航被 PAUSE：tf 刚就绪，但 nav_active 变 false
  in = all_ok();
  in.nav_active_ok = false;
  check(decideStartupGate(in).action == GateAction::Wait,
        "等待 TF 期间导航被暂停 ⇒ Wait（绝不 Pass）");

  // TF 尚未进入本节点缓冲
  in = all_ok();
  in.tf_ok = false;
  check(decideStartupGate(in).action == GateAction::Wait,
        "TF 未就绪 ⇒ Wait");

  // 运动保护启动中（未武装）
  in = all_ok();
  in.guard_ready = false;
  check(decideStartupGate(in).action == GateAction::Wait,
        "运动保护 STARTING ⇒ Wait（正常启动，不是故障）");
}

// ------------------------------------------------------- ② 锁存优先
void test_startup_gate_latched()
{
  GateInput in = all_ok();
  in.guard_ready = false;      // 锁存时 ready 必为 false
  in.guard_latched = true;
  const auto d = decideStartupGate(in);
  check(d.action == GateAction::Abort, "锁存 ⇒ 启动门立刻 Abort");
  check(d.reason != nullptr && d.reason[0] != '\0', "Abort 必须带原因");

  // 即使传感器已恢复（这里 ready 仍为 false，但栈已被 PAUSE）
  in = all_ok();
  in.guard_ready = false;
  in.guard_latched = true;
  in.nav_active_ok = false;
  check(decideStartupGate(in).action == GateAction::Abort,
        "传感器恢复但锁存 ⇒ 仍 Abort，不放行");
}

// ------------------------------------------------------- ③ 发送前复核
void test_presend_gate()
{
  GateInput in = all_ok();
  check(decidePreSendGate(in).action == GateAction::Pass, "全部就绪 ⇒ 可发目标");

  struct Case { const char * name; bool GateInput::* field; };
  const Case cases[] = {
    {"导航栈 not active ⇒ Abort", &GateInput::nav_active_ok},
    {"action server 缺失 ⇒ Abort", &GateInput::nav_server_ok},
    {"TF 不可用 ⇒ Abort", &GateInput::tf_ok},
    {"定位不就绪 ⇒ Abort", &GateInput::loc_ok},
    {"运动保护未 READY ⇒ Abort", &GateInput::guard_ready},
  };
  for (const auto & c : cases) {
    GateInput bad = all_ok();
    bad.*(c.field) = false;
    check(decidePreSendGate(bad).action == GateAction::Abort, c.name);
  }

  GateInput latched = all_ok();
  latched.guard_ready = false;
  latched.guard_latched = true;
  check(decidePreSendGate(latched).action == GateAction::Abort,
        "锁存 ⇒ 不得发目标");
}

// ------------------------------------------------------- ④ 关闭门控
void test_gates_disabled()
{
  GateInput in = all_ok();
  in.require_guard = false;
  in.guard_ready = false;
  in.guard_latched = true;
  check(decideStartupGate(in).action == GateAction::Pass,
        "require_guard=false 时忽略 guard（与参数语义一致）");
  check(decidePreSendGate(in).action == GateAction::Pass,
        "require_guard=false 时发送前也忽略 guard");

  in = all_ok();
  in.require_loc = false;
  in.loc_ok = false;
  check(decideStartupGate(in).action == GateAction::Pass,
        "require_loc=false 时忽略定位门控");
}

// ------------------------------------------------------- ⑤ 恢复路径
void test_recovery_path()
{
  // 锁存 → 人工重启 → 全链路恢复 ⇒ 正常准入
  GateInput in = all_ok();
  in.guard_latched = true;
  in.guard_ready = false;
  check(decideStartupGate(in).action == GateAction::Abort, "锁存时阻断");

  in = all_ok();     // 重新启动后
  check(decideStartupGate(in).action == GateAction::Pass, "人工重启后正常准入");
  check(decidePreSendGate(in).action == GateAction::Pass, "人工重启后正常发目标");
}

}  // namespace

int main()
{
  std::printf("== 启动门 / 发送前复核 ==\n");
  test_status_strings();
  test_startup_gate_race();
  test_startup_gate_latched();
  test_presend_gate();
  test_gates_disabled();
  test_recovery_path();
  std::printf(g_fail == 0 ? "\n全部启动门测试通过。\n" : "\n有 %d 项失败。\n", g_fail);
  return g_fail == 0 ? 0 : 1;
}
