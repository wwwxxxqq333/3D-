// 运动保护许可的纯逻辑测试（2026-12-02 18:34 事故回归）
// ============================================================
// 现场事实：
//   · 航点末端做受控 0x04 旋转时，motion_guard 把这次旋转误判成
//     “静止时航向漂移 15.9°”，锁存并 PAUSE 整个导航栈；
//   · 之后航点发起蟹行微调，底盘桥仍然正常授予 OWNER_CRAB，
//     蟹行真的动了几厘米，最后因局部代价图停发才中止。
//
// 本测试锁四件事：
//   ① FAULT_LATCHED / READY / STARTING / FAIL 能被区分；
//   ② 锁存优先级最高，且状态过期不得当作放行；
//   ③ 锁存粘滞：只有 guard 重新 READY（人工重启）才清除；
//   ④ 锁存期间收到新蟹行目标 ⇒ 必须拒绝，且属于“终止、不得回退其它模式”。
#include "manda_motion_interfaces/motion_permission.hpp"

#include <gtest/gtest.h>

#include <limits>

using namespace manda_motion;

namespace
{

GuardSnapshot snap(bool latched, bool ready, bool seen = true, double age = 0.1)
{
  GuardSnapshot s;
  s.latched = latched;
  s.ready = ready;
  s.status_seen = seen;
  s.status_age_sec = age;
  return s;
}

}  // namespace

TEST(MotionPermission, ClassifiesStatusContract)
{
  EXPECT_TRUE(classifyGuardStatusText("FAULT_LATCHED: 位姿质量").latched);
  EXPECT_TRUE(classifyGuardStatusText("READY").ready);
  EXPECT_TRUE(classifyGuardStatusText("STARTING: 尚未武装").starting);
  EXPECT_TRUE(classifyGuardStatusText("FAIL: 雷达 /scan").fail);
  // 未知格式不得被误判成任一允许状态
  const auto k = classifyGuardStatusText("");
  EXPECT_FALSE(k.latched || k.ready || k.starting || k.fail);
}

TEST(MotionPermission, LatchHasHighestPriority)
{
  EXPECT_EQ(decideGuardPermission(snap(true, true)),
    GuardPermission::kDenyLatched);
  EXPECT_EQ(decideGuardPermission(snap(true, false)),
    GuardPermission::kDenyLatched);
}

TEST(MotionPermission, ReadyAllowsAndFailDenies)
{
  EXPECT_EQ(decideGuardPermission(snap(false, true)), GuardPermission::kAllow);
  EXPECT_EQ(decideGuardPermission(snap(false, false)), GuardPermission::kDenyFault);
}

TEST(MotionPermission, StaleOrMissingStatusIsUnknownNotAllow)
{
  EXPECT_EQ(decideGuardPermission(snap(false, true, false)),
    GuardPermission::kUnknown);
  EXPECT_EQ(decideGuardPermission(snap(false, true, true, 10.0)),
    GuardPermission::kUnknown);
  EXPECT_EQ(decideGuardPermission(snap(false, false, true,
    std::numeric_limits<double>::infinity())),
    GuardPermission::kUnknown);
  // 负龄期（时钟回退）同样不能放行
  EXPECT_EQ(decideGuardPermission(snap(false, true, true, -1.0)),
    GuardPermission::kUnknown);
}

TEST(GuardLatchTracker, LatchesOnFaultAndStaysLatched)
{
  GuardLatchTracker t;
  EXPECT_FALSE(t.latched());
  EXPECT_TRUE(t.observe(true, "FAULT_LATCHED: 位姿质量", false));  // 新进入
  EXPECT_TRUE(t.latched());
  // 即使后续帧看起来 READY（传感器恢复）也不得解除
  EXPECT_FALSE(t.observe(true, "FAULT_LATCHED: 位姿质量", false));
  EXPECT_TRUE(t.latched());
  EXPECT_FALSE(t.observe(true, "FAIL: 雷达 /scan", false));
  EXPECT_TRUE(t.latched());
}

TEST(GuardLatchTracker, OnlyGuardReadyClearsLatch)
{
  GuardLatchTracker t;
  t.observe(true, "FAULT_LATCHED: x", false);
  EXPECT_TRUE(t.latched());
  // FAIL / STARTING 都不清除
  t.observe(true, "FAIL: 雷达 /scan", false);
  EXPECT_TRUE(t.latched());
  t.observe(true, "STARTING: 尚未武装", false);
  EXPECT_TRUE(t.latched());
  t.observe(true, "READY", true);
  EXPECT_FALSE(t.latched()) << "guard 重新 READY 表示已人工重启，可以恢复";
}

TEST(CrabAdmission, LatchedRejectsEvenWhenOwnerFree)
{
  // ★ 正是 18:34 的漏洞：执行权空闲、蟹行能力已标定，但保护已锁存。
  CrabAdmissionInput in;
  in.guard = GuardPermission::kDenyLatched;
  in.owner_free = true;
  in.crab_enabled = true;
  in.remote_override = false;
  EXPECT_EQ(decideCrabAdmission(in), CrabAdmission::kRejectLatched);
  EXPECT_TRUE(crabAdmissionIsTerminal(decideCrabAdmission(in)));
}

TEST(CrabAdmission, LatchedBeatsManualAndDisabled)
{
  CrabAdmissionInput in;
  in.guard = GuardPermission::kDenyLatched;
  in.remote_override = true;
  in.crab_enabled = false;
  EXPECT_EQ(decideCrabAdmission(in), CrabAdmission::kRejectLatched);
}

TEST(CrabAdmission, FaultAndManualAreTerminalOthersAreRecoverable)
{
  CrabAdmissionInput in;
  in.guard = GuardPermission::kDenyFault;
  EXPECT_EQ(decideCrabAdmission(in), CrabAdmission::kRejectFault);
  EXPECT_TRUE(crabAdmissionIsTerminal(CrabAdmission::kRejectFault));

  in = CrabAdmissionInput{};
  in.remote_override = true;
  EXPECT_EQ(decideCrabAdmission(in), CrabAdmission::kRejectManual);
  EXPECT_TRUE(crabAdmissionIsTerminal(CrabAdmission::kRejectManual));

  in = CrabAdmissionInput{};
  in.owner_free = false;
  EXPECT_EQ(decideCrabAdmission(in), CrabAdmission::kRejectOwnerBusy);
  EXPECT_FALSE(crabAdmissionIsTerminal(CrabAdmission::kRejectOwnerBusy));

  in = CrabAdmissionInput{};
  in.crab_enabled = false;
  EXPECT_EQ(decideCrabAdmission(in), CrabAdmission::kRejectDisabled);
  EXPECT_FALSE(crabAdmissionIsTerminal(CrabAdmission::kRejectDisabled));

  // 未知（guard 未运行）按兼容放行；正常时放行
  in = CrabAdmissionInput{};
  in.guard = GuardPermission::kUnknown;
  EXPECT_EQ(decideCrabAdmission(in), CrabAdmission::kAccept);
  in.guard = GuardPermission::kAllow;
  EXPECT_EQ(decideCrabAdmission(in), CrabAdmission::kAccept);
}
