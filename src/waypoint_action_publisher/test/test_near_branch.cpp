// 通用性回归测试：近距离航段模块的判定 + 任务层调用顺序
// ============================================================
// 现场要求："这些测试应覆盖实际任务入口的调用顺序，
//            不能只测候选生成函数。"
//
// 因此本文件做了三件事：
//   ① 逐条验证 decideNearBranch() 的通用规则（阈值两侧、朝向差归一化、
//      位置已到位、阈值可配、无位姿回退）；
//   ② 验证执行结果分类（成功 / 拒绝 / 失败 / 取消，取消不得回退）；
//   ③ 用一个【任务层顺序模拟器】复现 runNavigation() 的真实调用顺序：
//        每段开头：decideNearBranch → takes_over ? 近距离链 : 原流程
//        每段末尾：departureAlignMayRun(下一段的决定) → 决定是否做离站对齐
//      并断言：近距离段不会被上一轮的阿克曼式离站检查截断。
//
// 关键断言（对应 2026-10-28 现场事故）：
//   当某段属近距离分支、而该段的阿克曼规划【必然失败】时，
//   上一段的离站对齐必须让位，整条任务不得因此终止。
//
// 注意：本测试不写死任何真实航点编号；
//       下面的坐标只是"任意一组"输入，可随意替换。
#include "waypoint_action_publisher/near_branch.hpp"
#include "waypoint_action_publisher/near_result_safety.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <string>
#include <vector>

using namespace waypoint_nav;

namespace
{

struct Pose2
{
  double x;
  double y;
  double yaw_deg;
};

double dist(const Pose2 & a, const Pose2 & b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

NearBranchDecision decide(
  const NearBranchConfig & cfg, const Pose2 & from, const Pose2 & to,
  bool pose_valid = true)
{
  return decideNearBranch(
    cfg, dist(from, to), absAngleDiffDeg(to.yaw_deg, from.yaw_deg), pose_valid);
}

}  // namespace

TEST(NearLegResultSafety, OnlyExplicitFinalToleranceWithSafeHandoffCanRecover)
{
  constexpr uint8_t final_tolerance_code = 11;
  constexpr uint8_t leg_source = 1;
  constexpr uint8_t crab_source = 2;
  constexpr uint8_t crab_no_progress = 11;
  EXPECT_TRUE(mayRecoverCrabToleranceFailure(
    NearLegOutcome::FAILED, final_tolerance_code, leg_source,
    final_tolerance_code, final_tolerance_code, crab_source,
    crab_no_progress, true, false));
  EXPECT_FALSE(mayRecoverCrabToleranceFailure(
    NearLegOutcome::FAILED, 4, crab_source, 4, final_tolerance_code,
    crab_source, crab_no_progress, true, true));
  EXPECT_FALSE(mayRecoverCrabToleranceFailure(
    NearLegOutcome::FAILED, 4, crab_source, 2, final_tolerance_code,
    crab_source, crab_no_progress, true, true));
  EXPECT_FALSE(mayRecoverCrabToleranceFailure(
    NearLegOutcome::FAILED, 4, crab_source, crab_no_progress,
    final_tolerance_code, crab_source, crab_no_progress, true, false));
  EXPECT_TRUE(mayRecoverCrabToleranceFailure(
    NearLegOutcome::FAILED, 4, crab_source, crab_no_progress,
    final_tolerance_code, crab_source, crab_no_progress, true, true));
  EXPECT_FALSE(mayRecoverCrabToleranceFailure(
    NearLegOutcome::FAILED, final_tolerance_code, leg_source,
    final_tolerance_code, final_tolerance_code, crab_source,
    crab_no_progress, false, false));
  EXPECT_FALSE(mayRecoverCrabToleranceFailure(
    NearLegOutcome::CANCELED, final_tolerance_code, leg_source,
    final_tolerance_code, final_tolerance_code, crab_source,
    crab_no_progress, true, true));
}

// ============================================================
// 一、通用规则
// ============================================================

TEST(NearLegRules, FarDistanceIsNotApplicable)
{
  NearBranchConfig cfg;   // 默认 1.0 m / 3° / 0.03 m
  const Pose2 from{0.0, 0.0, 0.0};
  const Pose2 to{1.001, 0.0, 0.0};
  const auto d = decide(cfg, from, to);

  EXPECT_EQ(d.branch, NearBranch::FAR_ORIGINAL);
  EXPECT_FALSE(routeNearLeg(d)) << "超过阈值必须明确交给原流程，不能只是降低优先级";
}

TEST(NearLegRules, FarDistanceEvenWithReflexAngle)
{
  NearBranchConfig cfg;
  const Pose2 from{0.0, 0.0, 0.0};
  const Pose2 to{5.0, 0.0, 179.0};
  EXPECT_EQ(decide(cfg, from, to).branch, NearBranch::FAR_ORIGINAL);
}

TEST(NearLegRules, NearSameYawKeepsCurrentHeading)
{
  NearBranchConfig cfg;
  const Pose2 from{3.0, 4.0, 30.0};
  const Pose2 to{3.42, 4.10, 32.0};
  const auto d = decide(cfg, from, to);

  EXPECT_EQ(d.branch, NearBranch::CRAB_KEEP_YAW);
  EXPECT_TRUE(routeNearLeg(d));
  EXPECT_TRUE(isCrabBranch(d.branch));
}

TEST(NearLegRules, NearDifferentYawRotatesFirst)
{
  NearBranchConfig cfg;
  const Pose2 from{3.0, 4.0, 30.0};
  const Pose2 to{3.42, 4.10, 120.0};
  const auto d = decide(cfg, from, to);

  EXPECT_EQ(d.branch, NearBranch::CRAB_ROTATE_FIRST);
  EXPECT_TRUE(routeNearLeg(d));
  EXPECT_TRUE(isCrabBranch(d.branch));
  // 转角必须是现算的实际值，不是写死的 180°
  EXPECT_NEAR(d.yaw_diff_deg, 90.0, 1e-6);
}

TEST(NearLegRules, RotateFirstUsesActualAngleNotHardcoded180)
{
  NearBranchConfig cfg;
  const Pose2 from{0.0, 0.0, 0.0};
  // 任意不同转角都必须进 rotate_first，并带上本次实际角度
  for (double to_yaw : {4.0, 17.5, 91.0, 133.3, 179.9, -179.9}) {
    const Pose2 to{0.4, 0.2, to_yaw};
    const auto d = decide(cfg, from, to);
    EXPECT_EQ(d.branch, NearBranch::CRAB_ROTATE_FIRST) << "to_yaw=" << to_yaw;
    EXPECT_NEAR(d.yaw_diff_deg, absAngleDiffDeg(to_yaw, 0.0), 1e-9);
  }
}

TEST(NearLegRules, PositionReachedHandlesOnlyOrientation)
{
  NearBranchConfig cfg;
  cfg.pos_tol_m = 0.03;

  const Pose2 from{1.0, 1.0, 10.0};

  // 位置已到、朝向也在容差内 ⇒ 只做收尾核查
  EXPECT_EQ(decide(cfg, from, Pose2{1.01, 1.01, 11.0}).branch,
    NearBranch::POSE_ONLY);
  // 位置已到、朝向超容差 ⇒ 只做必要旋转
  const auto rot = decide(cfg, from, Pose2{1.01, 1.01, 80.0});
  EXPECT_EQ(rot.branch, NearBranch::POSE_ONLY);
  EXPECT_TRUE(routeNearLeg(rot));
  EXPECT_FALSE(isCrabBranch(rot.branch)) << "只转向的分支不需要蟹行";
  EXPECT_NE(rot.reason.find("只做必要旋转"), std::string::npos);
}

TEST(NearLegRules, ThresholdBoundaryIsInclusive)
{
  NearBranchConfig cfg;
  cfg.max_dist_m = 1.0;
  cfg.yaw_tol_deg = 3.0;
  cfg.pos_tol_m = 0.03;

  EXPECT_EQ(decideNearBranch(cfg, 1.0, 3.0, true).branch,
    NearBranch::CRAB_KEEP_YAW) << "正好等于阈值应进入近距离分支";
  EXPECT_EQ(decideNearBranch(cfg, 1.0 + 1e-6, 3.0, true).branch,
    NearBranch::FAR_ORIGINAL);
  EXPECT_EQ(decideNearBranch(cfg, 0.5, 3.0 + 1e-6, true).branch,
    NearBranch::CRAB_ROTATE_FIRST);
  EXPECT_EQ(decideNearBranch(cfg, 0.03, 0.0, true).branch,
    NearBranch::POSE_ONLY) << "位置容差边界应判为只转向";
}

TEST(NearLegRules, ThresholdsAreConfigurable)
{
  NearBranchConfig cfg;
  cfg.max_dist_m = 0.35;
  cfg.yaw_tol_deg = 10.0;
  cfg.pos_tol_m = 0.02;

  EXPECT_EQ(decideNearBranch(cfg, 0.40, 1.0, true).branch,
    NearBranch::FAR_ORIGINAL);
  EXPECT_EQ(decideNearBranch(cfg, 0.30, 9.0, true).branch,
    NearBranch::CRAB_KEEP_YAW);
  EXPECT_EQ(decideNearBranch(cfg, 0.30, 11.0, true).branch,
    NearBranch::CRAB_ROTATE_FIRST);
  EXPECT_EQ(decideNearBranch(cfg, 0.02, 45.0, true).branch,
    NearBranch::POSE_ONLY);

  // 阈值调大后，原本"远距离"的段会变成近距离 —— 证明没有写死 1.0 m
  NearBranchConfig big = cfg;
  big.max_dist_m = 3.0;
  EXPECT_EQ(decideNearBranch(big, 2.5, 1.0, true).branch,
    NearBranch::CRAB_KEEP_YAW);
}

TEST(NearLegRules, NoPoseFallsBackToOriginal)
{
  NearBranchConfig cfg;
  const auto d = decideNearBranch(cfg, 0.2, 0.0, false);
  EXPECT_EQ(d.branch, NearBranch::FAR_ORIGINAL);
  EXPECT_NE(d.reason.find("TF"), std::string::npos);
}

TEST(NearLegRules, NonFiniteFallsBackToOriginal)
{
  NearBranchConfig cfg;
  EXPECT_EQ(decideNearBranch(cfg, std::nan(""), 0.0, true).branch,
    NearBranch::FAR_ORIGINAL);
  EXPECT_EQ(decideNearBranch(cfg, 0.2, std::nan(""), true).branch,
    NearBranch::FAR_ORIGINAL);
  EXPECT_EQ(decideNearBranch(cfg, INFINITY, 0.0, true).branch,
    NearBranch::FAR_ORIGINAL);
}

TEST(NearLegRules, ZeroThresholdDisables)
{
  NearBranchConfig cfg;
  cfg.max_dist_m = 0.0;
  EXPECT_EQ(decideNearBranch(cfg, 0.1, 0.0, true).branch,
    NearBranch::FAR_ORIGINAL);
  EXPECT_NE(decideNearBranch(cfg, 0.1, 0.0, true).reason.find("关闭"),
    std::string::npos);
}

TEST(NearLegRules, AngleDifferenceIsNormalized)
{
  EXPECT_NEAR(absAngleDiffDeg(179.0, -179.0), 2.0, 1e-9)
    << "+179° 与 -179° 只差 2°，不能算成 358°";
  EXPECT_NEAR(absAngleDiffDeg(-179.0, 179.0), 2.0, 1e-9);
  EXPECT_NEAR(absAngleDiffDeg(180.0, 0.0), 180.0, 1e-6);
  EXPECT_NEAR(absAngleDiffDeg(10.0, 350.0), 20.0, 1e-9);
  EXPECT_NEAR(absAngleDiffDeg(0.0, 359.0), 1.0, 1e-9);
  EXPECT_NEAR(absAngleDiffDeg(90.0, -90.0), 180.0, 1e-9);
}

TEST(NearLegRules, CrossBranchBoundaryNearZero)
{
  NearBranchConfig cfg;
  const Pose2 from{0.0, 0.0, 179.0};
  const Pose2 to{0.5, 0.0, -179.0};   // 归一化后只差 2° ⇒ 判同朝向

  const auto d = decide(cfg, from, to);
  EXPECT_EQ(d.branch, NearBranch::CRAB_KEEP_YAW)
    << "跨越 ±180 边界但实际只差 2°，必须按同朝向处理";
  EXPECT_NEAR(d.yaw_diff_deg, 2.0, 1e-9);
}

// ============================================================
// 二、执行结果分类（复用协调器返回码）
// ============================================================

TEST(NearLegOutcome, Classification)
{
  EXPECT_EQ(classifyExecuteLegCode(0), NearLegOutcome::SUCCESS);
  EXPECT_EQ(classifyExecuteLegCode(7), NearLegOutcome::CANCELED);   // 取消
  EXPECT_EQ(classifyExecuteLegCode(8), NearLegOutcome::CANCELED);   // 急停/接管
  EXPECT_EQ(classifyExecuteLegCode(2), NearLegOutcome::FAILED);     // 无候选
  EXPECT_EQ(classifyExecuteLegCode(4), NearLegOutcome::FAILED);     // 横移失败
  EXPECT_EQ(classifyExecuteLegCode(5), NearLegOutcome::FAILED);     // 旋转失败
  EXPECT_EQ(classifyExecuteLegCode(6), NearLegOutcome::FAILED);     // 超时
  EXPECT_EQ(classifyExecuteLegCode(9), NearLegOutcome::FAILED);     // 位姿不可用
}

TEST(NearLegOutcome, CanceledNeverFallsBack)
{
  EXPECT_FALSE(mayFallBackToOriginal(NearLegOutcome::CANCELED))
    << "取消/急停/人工接管期间不得重新导航";
  EXPECT_TRUE(outcomeIsTerminal(NearLegOutcome::CANCELED));

  EXPECT_TRUE(mayFallBackToOriginal(NearLegOutcome::NOT_APPLICABLE));
  EXPECT_TRUE(mayFallBackToOriginal(NearLegOutcome::REJECTED))
    << "只有“执行前拒绝”（未产生运动）才允许安全交接后回退原流程";
  // 2026-11-01: 执行阶段失败（含交接失败/定位跳变/横移中止）已产生运动，
  // 不得再自动发起 Nav2；必须终止本任务，由人确认后再决定。
  EXPECT_FALSE(mayFallBackToOriginal(NearLegOutcome::FAILED))
    << "运行中失败不得自动回退 Nav2";
  EXPECT_TRUE(outcomeIsTerminal(NearLegOutcome::FAILED));
  EXPECT_FALSE(mayFallBackToOriginal(NearLegOutcome::SUCCESS))
    << "成功之后不应再跑原流程";
}

// ============================================================
// 三、任务层调用顺序（真实入口的模拟）
// ============================================================
// 复现 runNavigation() 的顺序，把"阿克曼能否规划"抽象成一个可注入谓词：
//   真机上它来自 ComputePathToPose；测试里直接给出结果，
//   以便断言"即使阿克曼必然失败，近距离段也不被截断"。

namespace
{

enum class Chain
{
  NEAR,       // 由近距离模块执行
  ORIGINAL,   // 由原导航流程执行
};

struct LegRun
{
  size_t index{0};
  Chain chain{Chain::ORIGINAL};
  NearBranch branch{NearBranch::FAR_ORIGINAL};
  bool departure_align_ran{false};
  std::string note;
};

struct TaskRun
{
  std::vector<LegRun> legs;
  bool completed{false};
  std::string aborted_reason;
};

/// 任务层顺序模拟器。
///   route[i]          : 第 i 段的起点位姿（route[0] = 车当前位置）
///   route[i+1]        : 第 i 段的目标位姿（含任务朝向）
///   ackermann_can_plan: 给定段号，阿克曼是否走得通
///   near_executes     : 给定段号，近距离链的结果
TaskRun simulateTask(
  const NearBranchConfig & cfg,
  const std::vector<Pose2> & route,
  const std::function<bool(size_t)> & ackermann_can_plan,
  const std::function<NearLegOutcome(size_t)> & near_executes)
{
  TaskRun run;
  const size_t n = route.size() - 1;

  for (size_t i = 0; i < n; ++i) {
    LegRun leg;
    leg.index = i;

    const auto dec = decide(cfg, route[i], route[i + 1]);
    leg.branch = dec.branch;

    // ① 每段开头：近距离入口（先于任何阿克曼检查）
    if (routeNearLeg(dec)) {
      const auto outcome = near_executes(i);
      if (outcome == NearLegOutcome::SUCCESS) {
        leg.chain = Chain::NEAR;
        // 末尾③：离站对齐按"下一段"的决定让位
        if (i + 1 < n) {
          const auto next_dec = decide(cfg, route[i + 1], route[i + 2]);
          leg.departure_align_ran = departureAlignMayRun(next_dec);
          if (!leg.departure_align_ran) {
            leg.note = "离站对齐让位给下一段近距离入口";
          }
        }
        run.legs.push_back(leg);
        continue;
      }
      if (!mayFallBackToOriginal(outcome)) {
        leg.chain = Chain::NEAR;
        run.legs.push_back(leg);
        run.aborted_reason = "近距离结果不可回退: " +
          std::string(nearLegOutcomeName(outcome));
        return run;
      }
      // 回退到原流程，继续走 ②
      leg.chain = Chain::ORIGINAL;
    }

    // ② 原流程：阿克曼
    if (!ackermann_can_plan(i)) {
      run.legs.push_back(leg);
      run.aborted_reason = "原流程规划失败（段 " + std::to_string(i) + "）";
      return run;
    }

    // ③ 本段末尾：离站对齐（只针对下一段，且必须先判定让位）
    if (i + 1 < n) {
      const auto next_dec = decide(cfg, route[i + 1], route[i + 2]);
      if (departureAlignMayRun(next_dec)) {
        leg.departure_align_ran = true;
        // 旧的离站对齐会用阿克曼检查"下一段"，不可行则整个任务终止
        if (!ackermann_can_plan(i + 1)) {
          run.legs.push_back(leg);
          run.aborted_reason = "离站对齐用阿克曼检查下一段失败（段 " +
            std::to_string(i + 1) + "）";
          return run;
        }
      } else {
        leg.note = "离站对齐让位给下一段近距离入口";
      }
    }

    run.legs.push_back(leg);
  }

  run.completed = true;
  return run;
}

}  // namespace

TEST(NearLegOrder, NearLegNotTruncatedByPreviousDepartureAlign)
{
  // 2026-10-28 事故的抽象：
  //   段 0：远距离，阿克曼可行
  //   段 1：近距离 + 大转角（阿克曼必然失败）
  //   段 2：远距离
  NearBranchConfig cfg;

  const std::vector<Pose2> route = {
    {0.0, 0.0, 90.0},      // 起点
    {3.0, 0.0, 90.0},      // 段0 目标（3 m，远）
    {3.70, 0.05, -92.0},   // 段1 目标（0.71 m，近，Δyaw≈178°）
    {8.0, 0.05, -92.0},    // 段2 目标（4.3 m，远）
  };

  // 段 1 的阿克曼必然失败（近距离大转角在 DUBIN 下几何不可能）
  auto ackermann = [](size_t idx) {return idx != 1;};
  auto near = [](size_t idx) {
      return idx == 1 ? NearLegOutcome::SUCCESS : NearLegOutcome::NOT_APPLICABLE;
    };

  const auto run = simulateTask(cfg, route, ackermann, near);

  ASSERT_TRUE(run.completed) << "整条任务不应因段1的阿克曼不可行而终止；"
    "aborted=" << run.aborted_reason;
  ASSERT_EQ(run.legs.size(), 3u);

  EXPECT_EQ(run.legs[1].chain, Chain::NEAR);
  EXPECT_EQ(run.legs[1].branch, NearBranch::CRAB_ROTATE_FIRST);

  // 段 0 末尾的离站对齐必须让位（否则它会用阿克曼检查段1 → 失败 → 终止）
  EXPECT_FALSE(run.legs[0].departure_align_ran)
    << "下一段由近距离接管时，本轮离站对齐必须跳过";
  EXPECT_NE(run.legs[0].note.find("让位"), std::string::npos);

  // 段 1 之后是远距离段 ⇒ 离站对齐恢复正常执行
  EXPECT_TRUE(run.legs[1].departure_align_ran);
}

TEST(NearLegOrder, FarLegsKeepOriginalFlowAndDepartureAlign)
{
  NearBranchConfig cfg;
  const std::vector<Pose2> route = {
    {0.0, 0.0, 0.0},
    {4.0, 0.0, 0.0},
    {8.0, 0.0, 0.0},
  };
  auto ackermann = [](size_t) {return true;};
  auto near = [](size_t) {return NearLegOutcome::NOT_APPLICABLE;};

  const auto run = simulateTask(cfg, route, ackermann, near);
  ASSERT_TRUE(run.completed);
  ASSERT_EQ(run.legs.size(), 2u);

  for (const auto & leg : run.legs) {
    EXPECT_EQ(leg.chain, Chain::ORIGINAL) << "远距离段必须保持原流程";
    EXPECT_EQ(leg.branch, NearBranch::FAR_ORIGINAL);
  }
  // 下一段也是远距离 ⇒ 离站对齐照旧执行
  EXPECT_TRUE(run.legs[0].departure_align_ran);
}

TEST(NearLegOrder, OrderChangeIsReEvaluated)
{
  // 同一组点位换顺序后必须重新决策，不能沿用旧结论
  NearBranchConfig cfg;

  const Pose2 a{0.0, 0.0, 0.0};
  const Pose2 b{0.7, 0.0, 0.0};      // 与 a 距离 0.7 m，同朝向
  const Pose2 c{5.0, 0.0, 0.0};      // 与 b 距离 4.3 m

  EXPECT_EQ(decide(cfg, a, b).branch, NearBranch::CRAB_KEEP_YAW);
  EXPECT_EQ(decide(cfg, b, a).branch, NearBranch::CRAB_KEEP_YAW)
    << "反向也要判为近距离（距离与朝向都是现算的）";
  EXPECT_EQ(decide(cfg, b, c).branch, NearBranch::FAR_ORIGINAL);
  EXPECT_EQ(decide(cfg, c, b).branch, NearBranch::FAR_ORIGINAL);

  // 换一组完全不同的坐标，规则同样成立
  const Pose2 p{100.5, -42.25, -170.0};
  const Pose2 q{100.9, -42.30, -170.0};
  const Pose2 r{100.9, -42.30, 20.0};
  EXPECT_EQ(decide(cfg, p, q).branch, NearBranch::CRAB_KEEP_YAW);
  EXPECT_EQ(decide(cfg, p, r).branch, NearBranch::CRAB_ROTATE_FIRST);
  EXPECT_NEAR(decide(cfg, p, r).yaw_diff_deg, 170.0, 1e-6);
}

TEST(NearLegOrder, RejectedNearLegFallsBackToOriginal)
{
  NearBranchConfig cfg;
  const std::vector<Pose2> route = {
    {0.0, 0.0, 0.0},
    {0.6, 0.0, 0.0},
  };
  auto ackermann = [](size_t) {return true;};
  auto near = [](size_t) {return NearLegOutcome::REJECTED;};

  const auto run = simulateTask(cfg, route, ackermann, near);
  ASSERT_TRUE(run.completed) << "拒绝后应回退原流程，而不是终止任务";
  ASSERT_EQ(run.legs.size(), 1u);
  EXPECT_EQ(run.legs[0].chain, Chain::ORIGINAL);
}

TEST(NearLegOrder, CanceledAbortsWithoutRenavigating)
{
  NearBranchConfig cfg;
  const std::vector<Pose2> route = {
    {0.0, 0.0, 0.0},
    {0.6, 0.0, 0.0},
    {5.0, 0.0, 0.0},
  };
  auto ackermann = [](size_t) {return true;};
  auto near = [](size_t) {return NearLegOutcome::CANCELED;};

  const auto run = simulateTask(cfg, route, ackermann, near);
  EXPECT_FALSE(run.completed) << "取消/急停必须终止整条任务";
  EXPECT_NE(run.aborted_reason.find("不可回退"), std::string::npos);
  ASSERT_EQ(run.legs.size(), 1u) << "不得继续执行后续航点";
  EXPECT_EQ(run.legs[0].chain, Chain::NEAR)
    << "不得回退到原流程重新导航";
}

TEST(NearLegOrder, FailedNearLegAbortsWithoutRenavigating)
{
  NearBranchConfig cfg;
  const std::vector<Pose2> route = {
    {0.0, 0.0, 0.0},
    {0.6, 0.0, 0.0},
    {5.0, 0.0, 0.0},
  };
  auto ackermann = [](size_t) {return true;};
  auto near = [](size_t idx) {
      return idx == 0 ? NearLegOutcome::FAILED : NearLegOutcome::NOT_APPLICABLE;
    };

  const auto run = simulateTask(cfg, route, ackermann, near);
  // 2026-11-01: 旧行为是“FAILED 后回退原流程继续跑”，这会在交接未确认时
  // 重新发起导航。新行为：执行失败终止整条任务，不再追加 Nav2。
  EXPECT_FALSE(run.completed) << "近距离执行失败必须终止任务";
  EXPECT_NE(run.aborted_reason.find("不可回退"), std::string::npos);
  ASSERT_EQ(run.legs.size(), 1u) << "不得继续执行后续航点";
  EXPECT_EQ(run.legs[0].chain, Chain::NEAR)
    << "不得回退到原流程重新导航";
}

TEST(NearLegOrder, ConsecutiveNearLegsSkipDepartureAlign)
{
  NearBranchConfig cfg;
  const std::vector<Pose2> route = {
    {0.0, 0.0, 0.0},
    {0.5, 0.0, 0.0},
    {0.9, 0.2, 0.0},
    {5.0, 0.2, 0.0},
  };
  auto ackermann = [](size_t) {return true;};
  auto near = [](size_t idx) {
      return idx < 2 ? NearLegOutcome::SUCCESS : NearLegOutcome::NOT_APPLICABLE;
    };

  const auto run = simulateTask(cfg, route, ackermann, near);
  ASSERT_TRUE(run.completed);
  ASSERT_EQ(run.legs.size(), 3u);
  EXPECT_EQ(run.legs[0].chain, Chain::NEAR);
  EXPECT_EQ(run.legs[1].chain, Chain::NEAR);
  // 段0 之后仍是近距离段 ⇒ 让位
  EXPECT_FALSE(run.legs[0].departure_align_ran);
  // 段1 之后是远距离段 ⇒ 离站对齐恢复正常执行
  EXPECT_TRUE(run.legs[1].departure_align_ran)
    << "下一段回到远距离后，离站对齐必须恢复，不能一路跳过";
  // 最后一段之后没有下一段，不应有离站对齐
  EXPECT_FALSE(run.legs[2].departure_align_ran);
}

TEST(NearLegOrder, PoseOnlyLegRunsNearChainNotAckermann)
{
  NearBranchConfig cfg;
  cfg.pos_tol_m = 0.03;
  const std::vector<Pose2> route = {
    {2.0, 2.0, 0.0},
    {2.01, 2.01, 60.0},   // 位置已到，仅朝向差
  };
  auto ackermann = [](size_t) {return false;};   // 阿克曼不可行也无所谓
  auto near = [](size_t) {return NearLegOutcome::SUCCESS;};

  const auto run = simulateTask(cfg, route, ackermann, near);
  ASSERT_TRUE(run.completed)
    << "位置已到位、只需转向时，不应依赖阿克曼规划";
  ASSERT_EQ(run.legs.size(), 1u);
  EXPECT_EQ(run.legs[0].chain, Chain::NEAR);
  EXPECT_EQ(run.legs[0].branch, NearBranch::POSE_ONLY);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
