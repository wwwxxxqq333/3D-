// Copyright 2026 manda
//
// 蟹行执行许可闸门单测
// ------------------------------------------------------------
// 2026-10-27 复核第 7 条要求至少验证三个场景：
//   ① 未验证时实跑被拒；
//   ② 未验证时可做纯 dry-run；
//   ③ 已验证且条件满足时正常通过。
// 另加：所需轮角覆盖、三处实测值一致、不含横移不拦、失败分支齐全。

#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "manda_multimode_navigation/crab_exec_gate.hpp"
#include "manda_multimode_navigation/leg_candidates.hpp"

using manda_multimode::CrabGateInput;
using manda_multimode::CrabGateState;
using manda_multimode::evaluateCrabGate;

namespace
{

constexpr double kDeg = M_PI / 180.0;

/// 一套“全部就绪且已实测”的基线输入，各用例只改其中一个维度
CrabGateInput baseline(double verified = 90.0)
{
  CrabGateInput in;
  in.dry_run = false;
  in.uses_crab = true;
  in.required_wheel_deg = 80.55;     // 现场 WP3→WP4 的 C 段实际需要

  in.node_effective_deg = verified > 0.0 ? verified : 90.0;
  in.node_verified_deg = verified;
  in.node_allow_reverse = false;

  in.bridge_params_ok = true;
  in.bridge_effective_deg = verified > 0.0 ? verified : 90.0;
  in.bridge_verified_deg = verified;
  in.bridge_allow_unverified = false;
  in.bridge_allow_reverse = false;
  in.bridge_enabled = true;

  in.ctp_ok = true;
  in.ctp_effective_deg = verified > 0.0 ? verified : 90.0;
  in.ctp_verified_deg = verified;
  in.ctp_allow_reverse = false;

  in.fb_fresh = true;
  return in;
}

/// 复刻协调器的两处用法：
///   dry-run（步骤 4）  → 只读 state 打印，**不** gate
///   真机执行（步骤 5b）→ if (!ready.can_execute()) 拒绝整条方案
bool nodeWouldAbort(bool dry_run, const manda_multimode::CrabGateResult & r)
{
  return !dry_run && !r.can_execute();
}

}  // namespace

// ============================================================
// 场景 ①：未验证时实跑被拒
// ------------------------------------------------------------
// 这正是旧实现的漏洞：
//   node 与 bridge 都设 crab_allow_unverified_start=true ⇒
//   有效转角都是 90° ⇒ 无冲突 ⇒ 旧逻辑判 OK ⇒ 真的执行。
// ============================================================
TEST(CrabExecGate, UnverifiedCapabilityRejectedForRealRun)
{
  CrabGateInput in = baseline(0.0);      // verified=0 三处都未标定
  in.node_effective_deg = 90.0;          // 但 allow_unverified=true 使有效值=90
  in.bridge_effective_deg = 90.0;
  in.bridge_allow_unverified = true;
  in.ctp_effective_deg = 90.0;
  in.dry_run = false;

  const auto r = evaluateCrabGate(in);
  EXPECT_EQ(r.state, CrabGateState::UNVERIFIED) << r.detail;
  EXPECT_FALSE(r.can_execute()) << "未验证能力绝不能获得执行许可";
  EXPECT_TRUE(nodeWouldAbort(/*dry_run=*/false, r));

  // 有效转角一致**不代表**可执行 —— 这点必须写死在断言里
  EXPECT_NE(r.detail.find("未经实车标定"), std::string::npos) << r.detail;
  EXPECT_NE(r.detail.find("不构成执行许可"), std::string::npos) << r.detail;
  std::printf("[GATE] 未验证 + 实跑 ⇒ %s\n  %s\n",
    crabGateStateName(r.state), r.detail.c_str());
}

// ============================================================
// 场景 ②：未验证时可做纯 dry-run
// ============================================================
TEST(CrabExecGate, UnverifiedStillAllowedForDryRun)
{
  CrabGateInput in = baseline(0.0);
  in.node_effective_deg = 90.0;
  in.bridge_effective_deg = 90.0;
  in.bridge_allow_unverified = true;
  in.ctp_effective_deg = 90.0;
  in.dry_run = true;

  const auto r = evaluateCrabGate(in);
  // 状态仍然如实报 UNVERIFIED（不能假装 OK）
  EXPECT_EQ(r.state, CrabGateState::UNVERIFIED) << r.detail;
  EXPECT_FALSE(r.can_execute());
  // 但 dry-run 路径不 gate ⇒ 评估照样进行
  EXPECT_FALSE(nodeWouldAbort(/*dry_run=*/true, r))
    << "dry-run 必须能继续评估，否则连候选都看不到";
  EXPECT_NE(r.detail.find("dry-run 仍可继续评估"), std::string::npos)
    << r.detail;
  std::printf("[GATE] 未验证 + dry-run ⇒ 不阻断评估\n  %s\n", r.detail.c_str());
}

// ============================================================
// 场景 ③：已验证且条件满足 ⇒ 正常通过
// ============================================================
TEST(CrabExecGate, VerifiedAndConsistentPasses)
{
  const auto r = evaluateCrabGate(baseline(90.0));
  EXPECT_EQ(r.state, CrabGateState::OK) << r.detail;
  EXPECT_TRUE(r.can_execute());
  EXPECT_FALSE(nodeWouldAbort(false, r));
  std::printf("[GATE] 已实测 90° + 条件满足 ⇒ %s\n  %s\n",
    crabGateStateName(r.state), r.detail.c_str());
}

// ============================================================
// 实测能力必须覆盖本方案所需轮角
// ============================================================
TEST(CrabExecGate, VerifiedButTooSmallForRequiredWheelAngleRejected)
{
  // 实测只标定到 75°，而 C 段需要 80.55° ⇒ 必须拒绝
  CrabGateInput in = baseline(75.0);
  const auto r = evaluateCrabGate(in);
  EXPECT_EQ(r.state, CrabGateState::DIR_EXCEEDS) << r.detail;
  EXPECT_FALSE(r.can_execute());
  EXPECT_NE(r.detail.find("80.5"), std::string::npos) << r.detail;
  std::printf("[GATE] 实测 75° < 所需 80.55° ⇒ %s\n", crabGateStateName(r.state));
}

TEST(CrabExecGate, VerifiedJustAboveRequiredPasses)
{
  // 实测 85° > 80.55° ⇒ 通过（不必标定到协议上限 90°）
  const auto r = evaluateCrabGate(baseline(85.0));
  EXPECT_EQ(r.state, CrabGateState::OK) << r.detail;
  EXPECT_TRUE(r.can_execute());
  std::printf("[GATE] 实测 85° >= 所需 80.55° ⇒ %s\n", crabGateStateName(r.state));
}

TEST(CrabExecGate, RequiredWheelAngleIgnoresToleranceTinyGap)
{
  // 所需 80.55°，实测 80.55° 恰好相等 ⇒ 通过（容差 0.5°）
  const auto r = evaluateCrabGate(baseline(80.55));
  EXPECT_EQ(r.state, CrabGateState::OK) << r.detail;
}

// ============================================================
// 三处实测值必须一致
// ============================================================
TEST(CrabExecGate, InconsistentVerifiedValuesRejected)
{
  // 注意：正常情况下"有效转角"也会随之不等，会先报 CONFLICT。
  // 这里用"协议封顶"构造出**只有实测值不等**的局面（有效转角都是 45°），
  // 专门验证"三处 crab_dir_verified_deg 必须一致"这条独立判据。
  CrabGateInput in = baseline(90.0);
  in.node_effective_deg = 45.0;
  in.bridge_effective_deg = 45.0;
  in.ctp_effective_deg = 45.0;
  in.node_verified_deg = 90.0;
  in.bridge_verified_deg = 60.0;      // 桥与另外两处不一致
  in.ctp_verified_deg = 90.0;
  in.required_wheel_deg = 40.0;       // 不超过任何一处实测值
  const auto r = evaluateCrabGate(in);
  EXPECT_EQ(r.state, CrabGateState::CONFLICT) << r.detail;
  EXPECT_FALSE(r.can_execute());
  EXPECT_NE(r.detail.find("crab_dir_verified_deg 不一致"), std::string::npos)
    << r.detail;
  std::printf("[GATE] 三处实测不一致 ⇒ %s\n  %s\n",
    crabGateStateName(r.state), r.detail.c_str());
}

// ============================================================
// 其余失败分支
// ============================================================
TEST(CrabExecGate, NotNeededWhenNoCrab)
{
  CrabGateInput in = baseline(0.0);   // 全部未标定，但方案不含横移
  in.uses_crab = false;
  in.dry_run = false;
  const auto r = evaluateCrabGate(in);
  EXPECT_EQ(r.state, CrabGateState::NOT_NEEDED) << r.detail;
  EXPECT_TRUE(r.can_execute());
}

TEST(CrabExecGate, NotOpenReportedBeforeConflict)
{
  CrabGateInput in = baseline(90.0);
  in.bridge_enabled = false;
  in.bridge_effective_deg = 0.0;
  in.node_effective_deg = 90.0;        // 同时“本节点比桥宽”
  const auto r = evaluateCrabGate(in);
  EXPECT_EQ(r.state, CrabGateState::NOT_OPEN) << r.detail;
  EXPECT_NE(r.detail.find("enable_crab_mode=false"), std::string::npos) << r.detail;
}

TEST(CrabExecGate, MissingBridgeParamsIsUnknown)
{
  CrabGateInput in = baseline(90.0);
  in.bridge_params_ok = false;
  const auto r = evaluateCrabGate(in);
  EXPECT_EQ(r.state, CrabGateState::UNKNOWN) << r.detail;
  EXPECT_FALSE(r.can_execute());
}

TEST(CrabExecGate, StaleFeedbackRejected)
{
  CrabGateInput in = baseline(90.0);
  in.fb_fresh = false;
  const auto r = evaluateCrabGate(in);
  EXPECT_EQ(r.state, CrabGateState::UNKNOWN) << r.detail;
  EXPECT_FALSE(r.can_execute());
  EXPECT_NE(r.detail.find("反馈不新鲜"), std::string::npos) << r.detail;
}

TEST(CrabExecGate, NodeWiderThanBridgeIsConflict)
{
  CrabGateInput in = baseline(90.0);
  in.node_effective_deg = 90.0;
  in.bridge_effective_deg = 80.0;
  in.bridge_verified_deg = 80.0;
  in.ctp_effective_deg = 80.0;
  in.ctp_verified_deg = 80.0;
  in.required_wheel_deg = 70.0;
  const auto r = evaluateCrabGate(in);
  EXPECT_EQ(r.state, CrabGateState::CONFLICT) << r.detail;
}

TEST(CrabExecGate, ReverseEnabledOnlyLocallyIsConflict)
{
  CrabGateInput in = baseline(90.0);
  in.node_allow_reverse = true;
  in.bridge_allow_reverse = false;
  const auto r = evaluateCrabGate(in);
  EXPECT_EQ(r.state, CrabGateState::CONFLICT) << r.detail;
  EXPECT_NE(r.detail.find("反向"), std::string::npos) << r.detail;
}

// ============================================================
// 现场几何：C 段所需轮角必须由候选实算得出，且 80.55° 在 90° 内
// ============================================================
TEST(CrabExecGate, FieldCrabCandidateRequiresAbout80Deg)
{
  const manda_multimode::Pose2D wp3{
    6.10661762576167, 5.136868066323556, 1.5277719594261279};
  const manda_multimode::Pose2D wp4{
    6.804872369138608, 4.992630931682628, -1.6095811317323159};

  manda_multimode::PlannerConfig cfg;
  cfg.allow_crab = true;
  cfg.crab.protocol_dir_deg = 90.0;
  cfg.crab.verified_dir_deg = 90.0;
  cfg.crab.allow_reverse = false;

  const auto cands = manda_multimode::generateCandidates(wp3, wp4, wp4.yaw, cfg);
  const manda_multimode::Candidate * c_cand = nullptr;
  const manda_multimode::Candidate * b_cand = nullptr;
  for (const auto & c : cands) {
    if (c.name == "C") {c_cand = &c;}
    if (c.name == "B") {b_cand = &c;}
  }
  ASSERT_NE(c_cand, nullptr);
  ASSERT_NE(b_cand, nullptr);

  const double req_c = manda_multimode::requiredWheelAngleDeg(*c_cand, wp3);
  const double req_b = manda_multimode::requiredWheelAngleDeg(*b_cand, wp3);
  EXPECT_NEAR(req_c, 80.55, 0.3) << "C 段所需轮角应为 ~80.55°";
  EXPECT_NEAR(req_b, 80.79, 0.3) << "B 段所需轮角应为 ~80.79°";
  EXPECT_LT(req_c, 90.0) << "C 不需要超过 ±90°";

  // 纯阿克曼候选无需蟹形，所需轮角为 0
  for (const auto & c : cands) {
    if (c.name == "A") {
      EXPECT_DOUBLE_EQ(manda_multimode::requiredWheelAngleDeg(c, wp3), 0.0);
    }
  }

  // 实测 85° 时 C 可执行、而不足时拒绝
  CrabGateInput in = baseline(85.0);
  in.required_wheel_deg = req_c;
  EXPECT_EQ(evaluateCrabGate(in).state, CrabGateState::OK);
  CrabGateInput in2 = baseline(75.0);
  in2.required_wheel_deg = req_c;
  EXPECT_EQ(evaluateCrabGate(in2).state, CrabGateState::DIR_EXCEEDS);

  std::printf("[GATE] 现场 C 段所需轮角 %.2f°；实测 85° 通过、75° 拒绝\n", req_c);
}
