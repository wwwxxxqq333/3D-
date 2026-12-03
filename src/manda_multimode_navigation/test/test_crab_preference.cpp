// Copyright 2026 manda
//
// 近距离优先"保持车身朝向平移"策略的回归测试。
//
// 2026-10-27 复核第 1 条原文：
//   "目前是'生成多种候选，再按分数选'，还不能保证近点之间会按你的目标行动。
//    ……不要只给蟹行稍微降低评分，否则评分结果仍可能选阿克曼。
//    应明确执行'满足条件的近距离转移优先蟹行'的策略。"
//
// 这些用例证明的核心是：**策略胜出不依赖评分数值**。
// 特意构造一个"阿克曼明显更便宜"的场景，验证横移仍然被选中。

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "manda_multimode_navigation/leg_candidates.hpp"

using manda_multimode::ActionKind;
using manda_multimode::Candidate;
using manda_multimode::CrabCone;
using manda_multimode::generateCandidates;
using manda_multimode::PlannerConfig;
using manda_multimode::Pose2D;
using manda_multimode::scoreAll;

namespace
{

constexpr double kDeg = M_PI / 180.0;

CrabCone okCone(double verified = 90.0)
{
  CrabCone c;
  c.allow_reverse = true;
  c.protocol_dir_deg = 90.0;
  c.verified_dir_deg = verified;
  return c;
}

PlannerConfig baseCfg(bool allow_crab, CrabCone cone = okCone())
{
  PlannerConfig cfg;
  cfg.allow_crab = allow_crab;
  cfg.crab = cone;
  cfg.crab_build_margin_deg = 5.0;
  // 故意让阿克曼估时非常便宜：如果只靠评分，阿克曼一定赢
  cfg.ack_speed = 0.30;
  cfg.crab_speed = 0.05;
  cfg.rotate_speed = 0.20;
  cfg.switch_time = 1.0;
  cfg.switch_penalty = 2.0;
  cfg.yaw_deviation_penalty = 6.0;
  return cfg;
}

/// 把候选全标成可行（跳过真实扫掠，本测试只关心选择策略）
void markAllFeasible(std::vector<Candidate> & cs)
{
  for (auto & c : cs) {
    c.feasible = true;
    c.reject_reason.clear();
  }
}

const Candidate * firstFeasible(const std::vector<Candidate> & cs)
{
  for (const auto & c : cs) {
    if (c.feasible) {
      return &c;
    }
  }
  return nullptr;
}

// ------------------------------------------------------------
// 1. 核心：近距离时策略必须压过评分
// ------------------------------------------------------------
TEST(CrabPreference, ShortLegPrefersKeepsYawCrabDespiteScore)
{
  const Pose2D s{0.0, 0.0, 0.0};
  // 0.8 m 正前方，任务朝向相同 ⇒ 阿克曼一冲就到，est 明显最小
  const Pose2D g{0.8, 0.0, 0.0};
  auto cfg = baseCfg(true);
  auto cands = generateCandidates(s, g, g.yaw, cfg);
  markAllFeasible(cands);

  // 先看"纯评分"会选谁 —— 应当选阿克曼（否则用例没有说服力）
  manda_multimode::applyCrabPreference(cands, 0.8, 0.0, 90.0, true);
  scoreAll(cands, cfg);
  const Candidate * by_score = firstFeasible(cands);
  ASSERT_NE(by_score, nullptr);
  ASSERT_EQ(by_score->name, "A")
    << "用例设计错误：纯评分下应选阿克曼，实际选了 " << by_score->name;

  // 再开策略：横移必须胜出
  auto cands2 = generateCandidates(s, g, g.yaw, cfg);
  markAllFeasible(cands2);
  const auto pref = manda_multimode::applyCrabPreference(
    cands2, 0.8, 1.0, 90.0, true);
  ASSERT_TRUE(pref.triggered) << pref.reason;
  EXPECT_GT(pref.preferred_count, 0);
  scoreAll(cands2, cfg);
  const Candidate * by_policy = firstFeasible(cands2);
  ASSERT_NE(by_policy, nullptr);
  EXPECT_TRUE(by_policy->keeps_yaw_while_moving)
    << "近距离但选中了不保朝向的方案：" << by_policy->name;
  EXPECT_TRUE(by_policy->uses_crab) << by_policy->name;
  EXPECT_NE(by_policy->name, "A")
    << "策略没有压过评分，仍然选了阿克曼";
  std::printf(
    "[POLICY] 0.8 m：纯评分选 %s(score=%.2f) → 策略后选 %s(score=%.2f)\n",
    by_score->name.c_str(), by_score->score,
    by_policy->name.c_str(), by_policy->score);
}

TEST(CrabPreference, LongLegFallsBackToScore)
{
  const Pose2D s{0.0, 0.0, 0.0};
  const Pose2D g{3.0, 0.0, 0.0};   // 超过 1.0 m 阈值
  auto cfg = baseCfg(true);
  auto cands = generateCandidates(s, g, g.yaw, cfg);
  markAllFeasible(cands);

  const auto pref = manda_multimode::applyCrabPreference(
    cands, 3.0, 1.0, 90.0, true);
  EXPECT_FALSE(pref.triggered) << pref.reason;
  EXPECT_NE(pref.reason.find("未触发"), std::string::npos) << pref.reason;
  scoreAll(cands, cfg);
  const Candidate * best = firstFeasible(cands);
  ASSERT_NE(best, nullptr);
  EXPECT_EQ(best->name, "A") << "长距离不该被横移抢走";
}

// ------------------------------------------------------------
// 2. 触发条件缺一不可
// ------------------------------------------------------------
TEST(CrabPreference, NotTriggeredWhenCrabDisabled)
{
  const Pose2D s{0.0, 0.0, 0.0};
  const Pose2D g{0.8, 0.0, 0.0};
  auto cfg = baseCfg(false);
  auto cands = generateCandidates(s, g, g.yaw, cfg);
  markAllFeasible(cands);
  const auto pref = manda_multimode::applyCrabPreference(
    cands, 0.8, 1.0, 90.0, /*allow_crab=*/false);
  EXPECT_FALSE(pref.triggered);
  EXPECT_NE(pref.reason.find("allow_crab=false"), std::string::npos) << pref.reason;
}

TEST(CrabPreference, NotTriggeredWhenCapabilityUnverified)
{
  const Pose2D s{0.0, 0.0, 0.0};
  const Pose2D g{0.8, 0.0, 0.0};
  // 有效轮角 0 = 未标定且不允许未验证
  auto cfg = baseCfg(true, okCone(0.0));
  auto cands = generateCandidates(s, g, g.yaw, cfg);
  markAllFeasible(cands);
  const auto pref = manda_multimode::applyCrabPreference(
    cands, 0.8, 1.0, cfg.crab.effectiveDirDeg(), true);
  EXPECT_FALSE(pref.triggered)
    << "能力未开放时不该触发（否则会选出真机做不了的方案）";
  EXPECT_NE(pref.reason.find("能力未开放"), std::string::npos) << pref.reason;
}

TEST(CrabPreference, NotTriggeredWhenThresholdDisabled)
{
  const Pose2D s{0.0, 0.0, 0.0};
  const Pose2D g{0.8, 0.0, 0.0};
  auto cfg = baseCfg(true);
  auto cands = generateCandidates(s, g, g.yaw, cfg);
  markAllFeasible(cands);
  const auto pref = manda_multimode::applyCrabPreference(
    cands, 0.8, /*max_dist=*/0.0, 90.0, true);
  EXPECT_FALSE(pref.triggered);
  EXPECT_NE(pref.reason.find("未启用"), std::string::npos) << pref.reason;
}

// ------------------------------------------------------------
// 3. "触发评估 ≠ 一定能通过"：没有可行保朝向候选时回退
// ------------------------------------------------------------
TEST(CrabPreference, NoFeasibleKeepsYawCandidateFallsBack)
{
  const Pose2D s{0.0, 0.0, 0.0};
  const Pose2D g{0.8, 0.0, 0.0};
  auto cfg = baseCfg(true);
  auto cands = generateCandidates(s, g, g.yaw, cfg);
  // 把所有权移类候选标成不可行（模拟"中间隔墙/扫掠碰障"）
  for (auto & c : cands) {
    if (c.keeps_yaw_while_moving) {
      c.feasible = false;
      c.reject_reason = "平移扫掠不通过: 模拟障碍";
    } else {
      c.feasible = true;
    }
  }
  const auto pref = manda_multimode::applyCrabPreference(
    cands, 0.8, 1.0, 90.0, true);
  EXPECT_FALSE(pref.triggered);
  EXPECT_NE(pref.reason.find("没有可行"), std::string::npos) << pref.reason;
  scoreAll(cands, cfg);
  const Candidate * best = firstFeasible(cands);
  ASSERT_NE(best, nullptr);
  EXPECT_FALSE(best->keeps_yaw_while_moving)
    << "保朝向候选都被淘汰了却还选中它？";
  std::printf("[POLICY] 横移全被淘汰 ⇒ 回退选中 %s（符合\"触发≠能过\"）\n",
    best->name.c_str());
}

// ------------------------------------------------------------
// 4. 朝向语义：保朝向平移只解决位置，任务朝向另行完成
// ------------------------------------------------------------
TEST(CrabPreference, KeepsYawCrabStillEndsAtTaskYaw)
{
  const Pose2D s{0.0, 0.0, 0.0};
  // 位移 0.8 m，但任务朝向 177°（近似反向）
  const Pose2D g{0.8, 0.0, 177.0 * kDeg};
  auto cfg = baseCfg(true);
  auto cands = generateCandidates(s, g, g.yaw, cfg);
  markAllFeasible(cands);
  manda_multimode::applyCrabPreference(cands, 0.8, 1.0, 90.0, true);
  scoreAll(cands, cfg);
  const Candidate * best = firstFeasible(cands);
  ASSERT_NE(best, nullptr);

  EXPECT_TRUE(best->keeps_yaw_while_moving);
  // 平移阶段保持出发朝向
  for (const auto & a : best->actions) {
    if (a.kind == ActionKind::TRANSLATE) {
      EXPECT_NEAR(a.yaw, s.yaw, 1e-9) << "平移不应改变车头";
    }
  }
  // 但必须以 ROTATE 收尾，且末朝向 = task_yaw
  ASSERT_FALSE(best->actions.empty());
  EXPECT_EQ(best->actions.back().kind, ActionKind::ROTATE)
    << "任务朝向 ≠ 出发朝向时，平移后必须单独旋转";
  EXPECT_NEAR(best->actions.back().yaw, g.yaw, 1e-9);
  EXPECT_LE(best->yaw_deviation_deg, 5.0)
    << "末朝向偏差 " << best->yaw_deviation_deg << "° 超容差";
  std::printf(
    "[POLICY] 位移 0.80 m / 朝向差 177°：选 %s，序列 %s\n",
    best->name.c_str(), best->sequence_text.c_str());
}

TEST(CrabPreference, SameYawShortLegIsPureTranslation)
{
  const Pose2D s{0.0, 0.0, 30.0 * kDeg};
  const Pose2D g{0.8 * std::cos(30.0 * kDeg), 0.8 * std::sin(30.0 * kDeg),
    30.0 * kDeg};
  auto cfg = baseCfg(true);
  auto cands = generateCandidates(s, g, g.yaw, cfg);
  markAllFeasible(cands);
  manda_multimode::applyCrabPreference(cands, 0.8, 1.0, 90.0, true);
  scoreAll(cands, cfg);
  const Candidate * best = firstFeasible(cands);
  ASSERT_NE(best, nullptr);
  EXPECT_TRUE(best->keeps_yaw_while_moving);
  // 朝向一致时不该有多余的旋转
  int n_rot = 0;
  for (const auto & a : best->actions) {
    if (a.kind == ActionKind::ROTATE) {
      ++n_rot;
    }
  }
  EXPECT_EQ(n_rot, 0) << "朝向已一致，不该再旋转：" << best->sequence_text;
  std::printf("[POLICY] 同朝向 0.80 m：选 %s，序列 %s（无多余旋转）\n",
    best->name.c_str(), best->sequence_text.c_str());
}

// ------------------------------------------------------------
// 5. keeps_yaw_while_moving 的判定本身要准
// ------------------------------------------------------------
TEST(CrabPreference, KeepsYawFlagIsAccurate)
{
  const Pose2D s{0.0, 0.0, 0.0};
  const Pose2D g{1.5, 0.5, 90.0 * kDeg};
  auto cfg = baseCfg(true);
  const auto cands = generateCandidates(s, g, g.yaw, cfg);
  ASSERT_FALSE(cands.empty());
  for (const auto & c : cands) {
    bool any_translate = false;
    bool all_start_yaw = true;
    for (const auto & a : c.actions) {
      if (a.kind == ActionKind::TRANSLATE) {
        any_translate = true;
        if (std::abs(manda_multimode::angleDiff(a.yaw, s.yaw)) > 1e-6) {
          all_start_yaw = false;
        }
      }
    }
    EXPECT_EQ(c.keeps_yaw_while_moving, any_translate && all_start_yaw)
      << "候选 " << c.name << " 的 keeps_yaw_while_moving 标记与动作序列不符";
    // 阿克曼类不可能"保持朝向平移"
    if (c.name == "A") {
      EXPECT_FALSE(c.keeps_yaw_while_moving);
    }
  }
}

// ============================================================
// 2026-10-27 复核第 5 条：近点蟹行优先拆成两支
// ------------------------------------------------------------
// 原文要求：
//   ① <=1.0 m 且任务朝向基本相同 ⇒ 直接横移/斜移，移动期间保持车身朝向
//   ② <=1.0 m 且任务朝向不同   ⇒ 先原地转到任务朝向，停稳后保持新朝向平移
//   >1.0 m 或条件不满足或蟹行不可用 ⇒ 沿用现有运动策略
// ============================================================

namespace
{
/// 不允许反向的锥：验证"先转后蟹"根本不需要 Vx<0
CrabCone fwdOnlyCone(double lim = 90.0)
{
  CrabCone c;
  c.allow_reverse = false;
  c.protocol_dir_deg = lim;
  c.verified_dir_deg = lim;
  return c;
}

/// 判断候选的平移动作是否全部使用 task_yaw
bool allTranslateAtTaskYaw(const Candidate & c, double task_yaw)
{
  bool any = false;
  for (const auto & a : c.actions) {
    if (a.kind == ActionKind::TRANSLATE) {
      any = true;
      if (std::abs(manda_multimode::angleDiff(a.yaw, task_yaw)) > 1e-6) {
        return false;
      }
    }
  }
  return any;
}

/// 按**方向锥**标记可行性（单元测试里代替真实代价图扫掠）。
/// 只要有一条 TRANSLATE 的方向超出蟹形能力锥，该候选判为不可行。
/// 这不是"证明可通行"，只是复刻 validateAll 的方向锥这一关。
void markFeasibleByCone(
  std::vector<Candidate> & cs, const Pose2D & start, const PlannerConfig & cfg)
{
  for (auto & c : cs) {
    bool ok = true;
    Pose2D p = start;
    for (const auto & a : c.actions) {
      if (a.kind == ActionKind::TRANSLATE) {
        const double dx = a.x - p.x;
        const double dy = a.y - p.y;
        if (std::hypot(dx, dy) > 1e-6) {
          const double cc = std::cos(p.yaw);
          const double ss = std::sin(p.yaw);
          const double phi = std::atan2(-dx * ss + dy * cc, dx * cc + dy * ss);
          if (!cfg.crab.contains(phi)) {
            ok = false;
          }
        }
      }
      p = manda_multimode::advance(p, a);
    }
    c.feasible = ok;
    c.reject_reason = ok ? "" : "方向锥不通过";
  }
}
}  // namespace

TEST(CrabPreference, KeepsTaskYawFlagMatchesRotateThenCrab)
{
  // C 候选 = [rot=task_yaw][crab@task_yaw]，必须被标成 keeps_task_yaw_while_moving
  const Pose2D s{0.0, 0.0, 0.0};
  const Pose2D g{0.0, 0.6, 90.0 * kDeg};   // 正左方 0.6 m，朝向要转 90°
  auto cfg = baseCfg(true, fwdOnlyCone());
  const auto cands = generateCandidates(s, g, g.yaw, cfg);

  const Candidate * c_cand = nullptr;
  for (const auto & c : cands) {
    if (c.name == "C") {
      c_cand = &c;
      break;
    }
  }
  ASSERT_NE(c_cand, nullptr) << "未生成 C 候选";
  EXPECT_TRUE(c_cand->keeps_task_yaw_while_moving)
    << "C 的平移都在 task_yaw 上，应标为 keeps_task_yaw_while_moving";
  EXPECT_FALSE(c_cand->keeps_yaw_while_moving)
    << "C 平移时用的是 task_yaw 而非出发朝向，不应标 keeps_yaw_while_moving";
  EXPECT_TRUE(c_cand->uses_crab);
  EXPECT_TRUE(allTranslateAtTaskYaw(*c_cand, g.yaw));

  // 每个候选的标记都必须与动作序列一致
  for (const auto & c : cands) {
    EXPECT_EQ(c.keeps_task_yaw_while_moving, allTranslateAtTaskYaw(c, g.yaw))
      << "候选 " << c.name << " 的 keeps_task_yaw_while_moving 标记不符";
  }
}

TEST(CrabPreference, RotateFirstBranchPickedWhenYawDiffers)
{
  const Pose2D s{0.0, 0.0, 0.0};
  const Pose2D g{0.0, 0.6, 90.0 * kDeg};   // Δyaw=90° > yaw_skip_deg
  auto cfg = baseCfg(true, fwdOnlyCone());
  auto cands = generateCandidates(s, g, g.yaw, cfg);
  markAllFeasible(cands);

  // 纯评分会选谁
  scoreAll(cands, cfg);
  const Candidate * by_score = firstFeasible(cands);
  ASSERT_NE(by_score, nullptr);

  auto cands2 = generateCandidates(s, g, g.yaw, cfg);
  markAllFeasible(cands2);
  const auto pref = manda_multimode::applyCrabPreference(
    cands2, 0.6, /*yaw_diff_deg=*/90.0, /*max_dist=*/1.0,
    /*yaw_same_deg=*/3.0, 90.0, true);
  ASSERT_TRUE(pref.triggered) << pref.reason;
  EXPECT_STREQ(pref.branch, "rotate_first") << pref.reason;
  EXPECT_GT(pref.preferred_count, 0);

  scoreAll(cands2, cfg);
  const Candidate * best = firstFeasible(cands2);
  ASSERT_NE(best, nullptr);
  EXPECT_TRUE(best->keeps_task_yaw_while_moving)
    << "朝向不同时应选\"先转后蟹\"类，实际选了 " << best->name
    << "：" << best->sequence_text;
  EXPECT_TRUE(best->uses_crab);
  // 第一个动作必须是旋转（先转到任务朝向）
  ASSERT_FALSE(best->actions.empty());
  EXPECT_EQ(best->actions.front().kind, ActionKind::ROTATE)
    << "支2 要求先旋转再平移：" << best->sequence_text;
  EXPECT_NEAR(best->actions.front().yaw, g.yaw, 1e-9)
    << "旋转目标必须是 task_yaw，不能固定 180°";
  std::printf(
    "[POLICY] Δyaw=90°：纯评分选 %s(score=%.2f) → 支2 选 %s(score=%.2f) %s\n",
    by_score->name.c_str(), by_score->score,
    best->name.c_str(), best->score, best->sequence_text.c_str());
}

TEST(CrabPreference, SameYawUsesKeepStartBranch)
{
  const Pose2D s{0.0, 0.0, 0.0};
  const Pose2D g{0.6, 0.0, 0.0};           // Δyaw=0 ⇒ 支1
  auto cfg = baseCfg(true, fwdOnlyCone());
  auto cands = generateCandidates(s, g, g.yaw, cfg);
  markAllFeasible(cands);
  const auto pref = manda_multimode::applyCrabPreference(
    cands, 0.6, /*yaw_diff_deg=*/0.0, 1.0, 3.0, 90.0, true);
  ASSERT_TRUE(pref.triggered) << pref.reason;
  EXPECT_STREQ(pref.branch, "keep_start") << pref.reason;
  scoreAll(cands, cfg);
  const Candidate * best = firstFeasible(cands);
  ASSERT_NE(best, nullptr);
  EXPECT_TRUE(best->keeps_yaw_while_moving) << best->name;
  EXPECT_NE(best->name, "A");
}

TEST(CrabPreference, ThresholdBoundaryAxesAppliedToYaw)
{
  // 同一条 0.6 m 的段，只改任务朝向，必须切到不同分支。
  // 分界用既有容差 cfg.yaw_skip_deg（默认 3°）。
  const Pose2D s{0.0, 0.0, 0.0};
  auto cfg = baseCfg(true, fwdOnlyCone());

  // (a) Δyaw = 2° < 3° ⇒ 支1 keep_start，且不应有旋转
  const Pose2D g_same{0.6, 0.0, 2.0 * kDeg};
  auto a = generateCandidates(s, g_same, g_same.yaw, cfg);
  markAllFeasible(a);
  const auto same = manda_multimode::applyCrabPreference(
    a, 0.6, /*yaw_diff_deg=*/2.0, 1.0, cfg.yaw_skip_deg, 90.0, true);
  ASSERT_TRUE(same.triggered) << same.reason;
  EXPECT_STREQ(same.branch, "keep_start") << same.reason;
  scoreAll(a, cfg);
  const Candidate * best_same = firstFeasible(a);
  ASSERT_NE(best_same, nullptr);
  EXPECT_TRUE(best_same->keeps_yaw_while_moving);
  for (const auto & act : best_same->actions) {
    EXPECT_NE(act.kind, ActionKind::ROTATE)
      << "朝向差在容差内不该旋转：" << best_same->sequence_text;
  }

  // (b) Δyaw = 12° > 3° ⇒ 支2 rotate_first，先转到 12° 再平移
  const Pose2D g_diff{0.6, 0.0, 12.0 * kDeg};
  auto b = generateCandidates(s, g_diff, g_diff.yaw, cfg);
  markAllFeasible(b);
  const auto diff = manda_multimode::applyCrabPreference(
    b, 0.6, /*yaw_diff_deg=*/12.0, 1.0, cfg.yaw_skip_deg, 90.0, true);
  ASSERT_TRUE(diff.triggered) << diff.reason;
  EXPECT_STREQ(diff.branch, "rotate_first") << diff.reason;
  scoreAll(b, cfg);
  const Candidate * best_diff = firstFeasible(b);
  ASSERT_NE(best_diff, nullptr);
  EXPECT_TRUE(best_diff->keeps_task_yaw_while_moving)
    << best_diff->name << "：" << best_diff->sequence_text;
  ASSERT_FALSE(best_diff->actions.empty());
  EXPECT_EQ(best_diff->actions.front().kind, ActionKind::ROTATE);
  EXPECT_NEAR(best_diff->actions.front().yaw, g_diff.yaw, 1e-9)
    << "旋转目标必须是 task_yaw 本身，不能固定 180°";
  std::printf(
    "[POLICY] 0.6 m：Δyaw=2° ⇒ %s；Δyaw=12° ⇒ %s %s\n",
    same.branch, best_diff->name.c_str(), best_diff->sequence_text.c_str());
}

// ------------------------------------------------------------
// 现场几何：WP3 → WP4（2026-10-27 航点文件）
//   位移 0.713 m，Δyaw ≈ 179.8°
//   · 先蟹行后转（B）：phi=-99.21° ⇒ 超 ±90° 锥 9.21°，需 Vx<0
//   · 先转后蟹（C）：phi=+80.55° ⇒ 在 ±90° 锥内，不需要 Vx<0
//   因此在"不允许反向"的真实配置下，只有 C 能过方向锥，
//   策略必须能选中它 —— 这正是旧实现（只认 keeps_yaw_while_moving）的盲区。
// ------------------------------------------------------------
TEST(CrabPreference, FieldWp3ToWp4SelectsRotateThenCrab)
{
  const Pose2D wp3{6.10661762576167, 5.136868066323556, 1.5277719594261279};
  const Pose2D wp4{6.804872369138608, 4.992630931682628, -1.6095811317323159};

  auto cfg = baseCfg(true, fwdOnlyCone(90.0));   // 不允许反向 = 现场配置
  const double dist = std::hypot(wp4.x - wp3.x, wp4.y - wp3.y);
  const double yaw_diff =
    std::abs(manda_multimode::angleDiffDeg(wp4.yaw, wp3.yaw));
  ASSERT_NEAR(dist, 0.7130, 0.002);
  ASSERT_NEAR(yaw_diff, 179.76, 0.5);

  auto cands = generateCandidates(wp3, wp4, wp4.yaw, cfg);

  // B（先蟹行）方向超锥 ⇒ 应被判不可行；C（先转）应通过方向锥
  for (auto & c : cands) {
    bool cone_ok = true;
    Pose2D p = wp3;
    for (const auto & a : c.actions) {
      if (a.kind == ActionKind::TRANSLATE) {
        const double ddx = a.x - p.x;
        const double ddy = a.y - p.y;
        if (std::hypot(ddx, ddy) > 1e-6) {
          const double cc = std::cos(p.yaw);
          const double ss = std::sin(p.yaw);
          const double phi =
            std::atan2(-ddx * ss + ddy * cc, ddx * cc + ddy * ss);
          if (!cfg.crab.contains(phi)) {
            cone_ok = false;
          }
        }
      }
      p = manda_multimode::advance(p, a);
    }
    c.feasible = cone_ok;
    if (!cone_ok) {
      c.reject_reason = "方向锥不通过";
    }
  }

  const Candidate * b_cand = nullptr;
  const Candidate * c_cand = nullptr;
  for (const auto & c : cands) {
    if (c.name == "B") {b_cand = &c;}
    if (c.name == "C") {c_cand = &c;}
  }
  ASSERT_NE(b_cand, nullptr);
  ASSERT_NE(c_cand, nullptr);
  EXPECT_FALSE(b_cand->feasible)
    << "B（先蟹行）需 -99.21°，超 ±90° 锥，应被淘汰";
  EXPECT_TRUE(c_cand->feasible)
    << "C（先转后蟹）需 +80.55°，在锥内，应通过";

  const auto pref = manda_multimode::applyCrabPreference(
    cands, dist, yaw_diff, 1.0, cfg.yaw_skip_deg, 90.0, true);
  ASSERT_TRUE(pref.triggered) << pref.reason;
  EXPECT_STREQ(pref.branch, "rotate_first") << pref.reason;

  scoreAll(cands, cfg);
  const Candidate * best = firstFeasible(cands);
  ASSERT_NE(best, nullptr);
  EXPECT_EQ(best->name, "C") << "现场几何下应选 C，实际选 " << best->name;
  ASSERT_FALSE(best->actions.empty());
  EXPECT_EQ(best->actions.front().kind, ActionKind::ROTATE);
  EXPECT_NEAR(best->actions.front().yaw, wp4.yaw, 1e-6);
  EXPECT_EQ(best->actions.back().kind, ActionKind::TRANSLATE);
  EXPECT_LT(best->yaw_deviation_deg, 1.0)
    << "先转后蟹到位时应已满足任务朝向";
  std::printf(
    "[POLICY] 现场 WP3→WP4：dist=%.3f m Δyaw=%.1f° ⇒ 支 %s，选 %s %s\n",
    dist, yaw_diff, pref.branch, best->name.c_str(),
    best->sequence_text.c_str());
}

// ============================================================
// 2026-10-27 复核第 6 条：蟹行阶段保持的是“进入该阶段时的参考朝向”
// ------------------------------------------------------------
// 原文要求：
//   "不要再用'平移朝向必须等于最初 start.yaw'限制 C。
//    蟹行阶段应保持的是'进入该阶段时的参考朝向'。"
//   "这两个近距离方案需要通过旋转和平移扫掠，但**不应以阿克曼规划成功
//    作为前提**。"
//   "C：转到绝对朝向 −92.22° → 确认停稳 → 切换 0x02，确认完成 →
//    保持 −92.22°，蟹行到 (6.8049, 4.9926) → 停稳并验收位置、朝向"
// ============================================================

TEST(CrabPreference, CrabHeadingIsDerivedNotBoundToStartYaw)
{
  // crab_heading 必须由动作序列推导：B→start.yaw，C→task_yaw，D→mid
  const Pose2D s{0.0, 0.0, 0.0};
  const Pose2D g{0.0, 0.8, 90.0 * kDeg};
  auto cfg = baseCfg(true, fwdOnlyCone());
  const auto cands = generateCandidates(s, g, g.yaw, cfg);

  bool saw_b = false, saw_c = false;
  for (const auto & c : cands) {
    if (!c.uses_crab) {
      continue;
    }
    if (c.single_crab_heading) {
      // 单一参考朝向：keeps_yaw/keeps_task_yaw 必须与 crab_heading 自洽
      const bool is_start =
        std::abs(manda_multimode::angleDiff(c.crab_heading, s.yaw)) <= 1e-6;
      const bool is_task =
        std::abs(manda_multimode::angleDiff(c.crab_heading, g.yaw)) <= 1e-6;
      EXPECT_EQ(c.keeps_yaw_while_moving, is_start)
        << c.name << " keeps_yaw_while_moving 与 crab_heading 不符";
      EXPECT_EQ(c.keeps_task_yaw_while_moving, is_task)
        << c.name << " keeps_task_yaw_while_moving 与 crab_heading 不符";
    } else {
      EXPECT_FALSE(c.keeps_yaw_while_moving) << c.name;
      EXPECT_FALSE(c.keeps_task_yaw_while_moving) << c.name;
    }
    if (c.name == "B") {
      saw_b = true;
      ASSERT_TRUE(c.single_crab_heading) << "B 应只有一个蟹行朝向";
      EXPECT_NEAR(c.crab_heading, s.yaw, 1e-9);
    }
    if (c.name == "C") {
      saw_c = true;
      ASSERT_TRUE(c.single_crab_heading) << "C 应只有一个蟹行朝向";
      EXPECT_NEAR(c.crab_heading, g.yaw, 1e-9)
        << "C 的蟹行朝向必须是 task_yaw，而不是 start.yaw";
    }
  }
  EXPECT_TRUE(saw_b);
  EXPECT_TRUE(saw_c);
}

TEST(CrabPreference, NearBranchSurvivesAckermannPlannerFailure)
{
  // “不应以阿克曼规划成功作为前提”：
  // 把所有权移含 ACKERMANN 的候选标成 PLANNER_UNAVAILABLE，
  // C（只含 ROTATE + TRANSLATE）必须仍然被选中。
  const Pose2D s{0.0, 0.0, 0.0};
  const Pose2D g{0.0, 0.7, 90.0 * kDeg};
  auto cfg = baseCfg(true, fwdOnlyCone());
  auto cands = generateCandidates(s, g, g.yaw, cfg);

  for (auto & c : cands) {
    bool has_ack = false;
    for (const auto & a : c.actions) {
      if (a.kind == ActionKind::ACKERMANN) {
        has_ack = true;
      }
    }
    c.feasible = !has_ack;
    c.reject_reason = has_ack
      ? "PLANNER_UNAVAILABLE: /compute_path_to_pose 不可用，本候选未评估"
      : "";
  }

  const auto pref = manda_multimode::applyCrabPreference(
    cands, 0.7, /*yaw_diff_deg=*/90.0, 1.0, cfg.yaw_skip_deg, 90.0, true);
  ASSERT_TRUE(pref.triggered) << pref.reason;
  EXPECT_STREQ(pref.branch, "rotate_first") << pref.reason;

  scoreAll(cands, cfg);
  const Candidate * best = firstFeasible(cands);
  ASSERT_NE(best, nullptr);
  EXPECT_TRUE(best->uses_crab) << best->name;
  for (const auto & a : best->actions) {
    EXPECT_NE(a.kind, ActionKind::ACKERMANN)
      << "规划器不可用时仍应能靠扫掠执行：" << best->sequence_text;
  }
  std::printf(
    "[POLICY] 阿克曼全部 PLANNER_UNAVAILABLE ⇒ 仍选 %s %s\n",
    best->name.c_str(), best->sequence_text.c_str());
}

TEST(CrabPreference, FieldWp3ToWp4ExactSequence)
{
  // 逐项钉住现场应有的动作序列（转角用实时位姿重算，不写死数值）
  const Pose2D wp3{6.10661762576167, 5.136868066323556, 1.5277719594261279};
  const Pose2D wp4{6.804872369138608, 4.992630931682628, -1.6095811317323159};
  auto cfg = baseCfg(true, fwdOnlyCone(90.0));

  auto cands = generateCandidates(wp3, wp4, wp4.yaw, cfg);
  const Candidate * c_cand = nullptr;
  for (const auto & c : cands) {
    if (c.name == "C") {c_cand = &c;}
  }
  ASSERT_NE(c_cand, nullptr) << "未生成 C 候选";

  // 1) 恰好两步：旋转 + 平移，没有多余收尾旋转
  ASSERT_EQ(c_cand->actions.size(), 2u) << c_cand->sequence_text;
  EXPECT_EQ(c_cand->actions[0].kind, ActionKind::ROTATE);
  EXPECT_EQ(c_cand->actions[1].kind, ActionKind::TRANSLATE);

  // 2) 旋转目标 = task_yaw（不是固定 180°，也不是 start.yaw）
  EXPECT_NEAR(c_cand->actions[0].yaw, wp4.yaw, 1e-9);
  const double rot_deg =
    manda_multimode::angleDiffDeg(c_cand->actions[0].yaw, wp3.yaw);
  EXPECT_NEAR(std::abs(rot_deg), 179.76, 0.5)
    << "转角应由实时位姿现算，此处应约为 -179.76°";

  // 3) 平移段：目标是 WP4，且平移时保持 task_yaw
  EXPECT_NEAR(c_cand->actions[1].x, wp4.x, 1e-9);
  EXPECT_NEAR(c_cand->actions[1].y, wp4.y, 1e-9);
  EXPECT_NEAR(c_cand->actions[1].yaw, wp4.yaw, 1e-9)
    << "平移段必须保持 −92.22°，不能在移动中转向";

  // 4) 蟹行参考朝向 = task_yaw，且是单一朝向
  EXPECT_TRUE(c_cand->single_crab_heading);
  EXPECT_NEAR(c_cand->crab_heading, wp4.yaw, 1e-9);
  EXPECT_TRUE(c_cand->keeps_task_yaw_while_moving);
  EXPECT_FALSE(c_cand->keeps_yaw_while_moving)
    << "C 不应被要求平移朝向等于 start.yaw";

  // 5) 到位即满足任务朝向（不再需要收尾旋转）
  EXPECT_LT(c_cand->yaw_deviation_deg, 1e-6);

  std::printf(
    "[POLICY] 现场 C 序列：%s（转角 %.2f°，蟹行朝向 %.2f°）\n",
    c_cand->sequence_text.c_str(), rot_deg, c_cand->crab_heading * 180.0 / M_PI);
}

TEST(CrabPreference, DryRunConfigWithUnverifiedProtocolPicksC)
{
  // 精确模拟 runtime/dryrun_probe.yaml 的组合：
  //   protocol=90, verified=0, allow_unverified=true, allow_reverse=false
  // 即"未实车标定，但允许按协议 ±90° 先算候选"，
  // 不谎报 crab_dir_verified_deg。dry-run 下必须能选出 C。
  const Pose2D wp3{6.10661762576167, 5.136868066323556, 1.5277719594261279};
  const Pose2D wp4{6.804872369138608, 4.992630931682628, -1.6095811317323159};

  CrabCone cone;
  cone.protocol_dir_deg = 90.0;
  cone.verified_dir_deg = 0.0;      // 未标定
  cone.allow_unverified = true;     // 允许按协议值放行
  cone.allow_reverse = false;       // 不放开反向

  ASSERT_DOUBLE_EQ(cone.effectiveDirDeg(), 90.0)
    << "未标定但允许放行时，有效上限应取协议值 90°";

  auto cfg = baseCfg(true, cone);
  auto cands = generateCandidates(wp3, wp4, wp4.yaw, cfg);
  markFeasibleByCone(cands, wp3, cfg);   // 复刻方向锥这一关

  const double dist = std::hypot(wp4.x - wp3.x, wp4.y - wp3.y);
  const double yaw_diff = std::abs(manda_multimode::angleDiffDeg(wp4.yaw, wp3.yaw));

  // C 应通过方向锥、B 应被淘汰（需 -99.21°，超 ±90° 且不许倒车）
  const Candidate * b_cand = nullptr;
  const Candidate * c_cand = nullptr;
  for (const auto & c : cands) {
    if (c.name == "B") {b_cand = &c;}
    if (c.name == "C") {c_cand = &c;}
  }
  ASSERT_NE(b_cand, nullptr);
  ASSERT_NE(c_cand, nullptr);
  EXPECT_FALSE(b_cand->feasible) << "B 需 -99.21°，应被方向锥淘汰";
  EXPECT_TRUE(c_cand->feasible) << "C 需 +80.55°，应通过方向锥";

  const auto pref = manda_multimode::applyCrabPreference(
    cands, dist, yaw_diff, /*max_dist=*/1.0, cfg.yaw_skip_deg,
    cone.effectiveDirDeg(), /*allow_crab=*/true);
  ASSERT_TRUE(pref.triggered)
    << "dry-run 配置下策略应当触发，实际：" << pref.reason;
  EXPECT_STREQ(pref.branch, "rotate_first") << pref.reason;

  scoreAll(cands, cfg);
  const Candidate * best = firstFeasible(cands);
  ASSERT_NE(best, nullptr);
  EXPECT_EQ(best->name, "C");

  std::printf("[POLICY] dry-run 配置（verified=0, unverified=允许）⇒ %s\n",
    pref.reason.c_str());

  // 再验证反向配置：不允许未验证时应整体关闭（不生成横移能力）
  CrabCone closed;
  closed.protocol_dir_deg = 90.0;
  closed.verified_dir_deg = 0.0;
  closed.allow_unverified = false;
  ASSERT_DOUBLE_EQ(closed.effectiveDirDeg(), 0.0);
  auto cfg2 = baseCfg(true, closed);
  auto cands2 = generateCandidates(wp3, wp4, wp4.yaw, cfg2);
  markFeasibleByCone(cands2, wp3, cfg2);
  const auto pref2 = manda_multimode::applyCrabPreference(
    cands2, dist, yaw_diff, 1.0, cfg2.yaw_skip_deg,
    closed.effectiveDirDeg(), true);
  EXPECT_FALSE(pref2.triggered);
  EXPECT_NE(pref2.reason.find("能力未开放"), std::string::npos) << pref2.reason;
}

// ------------------------------------------------------------
// 6. 策略不影响可行性判定
// ------------------------------------------------------------
TEST(CrabPreference, PolicyDoesNotChangeFeasibility)
{
  const Pose2D s{0.0, 0.0, 0.0};
  const Pose2D g{0.8, 0.0, 0.0};
  auto cfg = baseCfg(true);
  auto cands = generateCandidates(s, g, g.yaw, cfg);
  // 只让部分候选可行
  for (size_t i = 0; i < cands.size(); ++i) {
    cands[i].feasible = (i % 2 == 0);
  }
  std::vector<bool> before;
  for (const auto & c : cands) {
    before.push_back(c.feasible);
  }
  manda_multimode::applyCrabPreference(cands, 0.8, 1.0, 90.0, true);
  for (size_t i = 0; i < cands.size(); ++i) {
    EXPECT_EQ(cands[i].feasible, before[i])
      << "策略只应改优先级，不应改动可行性";
  }
}

}  // namespace
