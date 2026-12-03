// Copyright 2026 manda
//
// failure_memory 的回归测试。
//
// 直接对应 2026-10-27 复核意见里对 `forbid_ackermann` 的四条批评：
//   1. 只限制"同一条失败路径/同一个动作方案"，不是整个模式
//   2. 对失败方案增加代价或冷却
//   3. 地图或实际位姿变化后，允许重新评估
//   4. 冷却会退避、也会过期，不会永久禁死

#include <gtest/gtest.h>

#include <string>

#include "manda_multimode_navigation/failure_memory.hpp"

using manda_multimode::FailureKey;
using manda_multimode::FailureKind;
using manda_multimode::FailureMemory;
using manda_multimode::FailureMemoryConfig;

namespace
{

// ------------------------------------------------------------
// 1. 只禁"同一个方案"，不禁整个模式
// ------------------------------------------------------------
TEST(FailureMemory, SameGoalSameStartIsCooling)
{
  FailureMemory mem;
  const auto k = mem.makeKey(6.85, 5.07, 1.32, 2.21, FailureKind::STALLED);
  mem.record(k, 100.0);

  const auto q = mem.query(k, 105.0);
  EXPECT_TRUE(q.cooling);
  EXPECT_EQ(q.count, 1);
  EXPECT_GT(q.remaining_sec, 10.0);
  EXPECT_NE(q.reason.find("冷却剩余"), std::string::npos);
}

TEST(FailureMemory, DifferentGoalIsNotAffected)
{
  // 旧实现：一次失败 => 整个阿克曼模式被禁，飞完全不同的目标也走不了。
  FailureMemory mem;
  const auto failed = mem.makeKey(6.85, 5.07, 1.32, 2.21, FailureKind::STALLED);
  mem.record(failed, 100.0);

  const auto other_goal = mem.makeKey(3.00, 1.50, 1.32, 2.21,
      FailureKind::STALLED);
  EXPECT_FALSE(mem.query(other_goal, 105.0).cooling)
    << "换了目标却仍被禁 —— 这就是\"因一次失败禁用整个模式\"";
}

TEST(FailureMemory, DifferentStartRegionIsNotAffected)
{
  // 车被推到别的位置后，同一个目标的约束已经变了，应该允许重试。
  FailureMemory mem;
  const auto failed = mem.makeKey(6.85, 5.07, 1.32, 2.21, FailureKind::STALLED);
  mem.record(failed, 100.0);

  // 起点挪了 1 m
  const auto moved = mem.makeKey(6.85, 5.07, 2.32, 2.21, FailureKind::STALLED);
  EXPECT_FALSE(mem.query(moved, 105.0).cooling);
}

TEST(FailureMemory, DifferentKindIsIndependent)
{
  // 规划器说无路，不代表"执行时会卡住"这结论也成立。
  FailureMemory mem;
  const auto planned = mem.makeKey(6.85, 5.07, 1.32, 2.21,
      FailureKind::PLANNER_NO_PATH);
  mem.record(planned, 100.0);

  const auto stalled = mem.makeKey(6.85, 5.07, 1.32, 2.21, FailureKind::STALLED);
  EXPECT_FALSE(mem.query(stalled, 105.0).cooling);
}

// ------------------------------------------------------------
// 2. 冷却会退避，并且会结束
// ------------------------------------------------------------
TEST(FailureMemory, CooldownExpiresAndAllowsRetry)
{
  FailureMemoryConfig cfg;
  cfg.base_cooldown_sec = 10.0;
  FailureMemory mem(cfg);

  const auto k = mem.makeKey(1.0, 2.0, 0.0, 0.0, FailureKind::STALLED);
  mem.record(k, 0.0);
  EXPECT_TRUE(mem.query(k, 5.0).cooling);
  EXPECT_FALSE(mem.query(k, 10.5).cooling) << "冷却结束后必须允许重试";
}

TEST(FailureMemory, RepeatedFailureBacksOff)
{
  FailureMemoryConfig cfg;
  cfg.base_cooldown_sec = 10.0;
  cfg.cooldown_growth = 2.0;
  cfg.max_cooldown_sec = 100.0;
  FailureMemory mem(cfg);

  const auto k = mem.makeKey(1.0, 2.0, 0.0, 0.0, FailureKind::STALLED);
  mem.record(k, 0.0);
  EXPECT_DOUBLE_EQ(mem.query(k, 0.0).remaining_sec, 10.0);

  mem.record(k, 11.0);
  EXPECT_DOUBLE_EQ(mem.query(k, 11.0).remaining_sec, 20.0);

  mem.record(k, 32.0);
  EXPECT_DOUBLE_EQ(mem.query(k, 32.0).remaining_sec, 40.0);

  mem.record(k, 73.0);
  EXPECT_DOUBLE_EQ(mem.query(k, 73.0).remaining_sec, 80.0);

  // 不超过上限
  mem.record(k, 154.0);
  EXPECT_LE(mem.query(k, 154.0).remaining_sec, 100.0);
}

TEST(FailureMemory, EntryExpiresAfterTtl)
{
  FailureMemoryConfig cfg;
  cfg.base_cooldown_sec = 1000.0;   // 故意很长
  cfg.entry_ttl_sec = 60.0;
  FailureMemory mem(cfg);

  const auto k = mem.makeKey(1.0, 2.0, 0.0, 0.0, FailureKind::STALLED);
  mem.record(k, 0.0);
  EXPECT_TRUE(mem.query(k, 30.0).cooling);
  // 超过 TTL：即使 cooldown 名义上还没走完，也不再参考
  EXPECT_FALSE(mem.query(k, 61.0).cooling)
    << "记录过期后必须重新评估，不能永久禁死";
}

// ------------------------------------------------------------
// 3. 地图变化后允许重新评估
// ------------------------------------------------------------
TEST(FailureMemory, MapEpochChangeInvalidatesAll)
{
  FailureMemory mem;
  const auto k = mem.makeKey(6.85, 5.07, 1.32, 2.21,
      FailureKind::PLANNER_NO_PATH);
  mem.record(k, 100.0);
  ASSERT_TRUE(mem.query(k, 101.0).cooling);

  // 补图了：原来的"无路"结论无效
  EXPECT_TRUE(mem.onMapEpoch(1));
  EXPECT_FALSE(mem.query(k, 101.0).cooling)
    << "补图后仍禁 —— 复核明确要求\"地图变化后允许重新评估\"";

  // 同一版本号重复调用不应反复清空（避免误清）
  mem.record(k, 102.0);
  EXPECT_FALSE(mem.onMapEpoch(1));
  EXPECT_TRUE(mem.query(k, 103.0).cooling);
}

TEST(FailureMemory, InvalidateAllClearsEverything)
{
  FailureMemory mem;
  mem.record(mem.makeKey(1, 1, 0, 0, FailureKind::STALLED), 0.0);
  mem.record(mem.makeKey(2, 2, 0, 0, FailureKind::STALLED), 0.0);
  ASSERT_EQ(mem.size(), 2u);
  mem.invalidateAll();
  EXPECT_EQ(mem.size(), 0u);
}

// ------------------------------------------------------------
// 4. 记录容量有上限
// ------------------------------------------------------------
TEST(FailureMemory, EvictsOldestBeyondCapacity)
{
  FailureMemoryConfig cfg;
  cfg.max_entries = 4;
  FailureMemory mem(cfg);
  for (int i = 0; i < 10; ++i) {
    mem.record(mem.makeKey(i * 5.0, 0.0, 0.0, 0.0, FailureKind::STALLED),
      static_cast<double>(i));
  }
  EXPECT_EQ(mem.size(), 4u);
}

// ------------------------------------------------------------
// 5. 容差边界
// ------------------------------------------------------------
TEST(FailureMemory, ToleranceGroupsNearbyTargets)
{
  FailureMemoryConfig cfg;
  cfg.goal_tol_m = 0.10;
  cfg.start_tol_m = 0.15;
  FailureMemory mem(cfg);

  const auto a = mem.makeKey(6.847, 5.074, 1.3175, 2.2065,
      FailureKind::STALLED);
  // 差 4 cm：规划器看是同一个目标，应算同类
  const auto b = mem.makeKey(6.887, 5.074, 1.3175, 2.2065,
      FailureKind::STALLED);
  mem.record(a, 0.0);
  EXPECT_TRUE(mem.query(b, 1.0).cooling)
    << "固定分桶会因跨桶边界而误判，必须用距离容差";

  // 差 35 cm：不同目标
  const auto c = mem.makeKey(7.197, 5.074, 1.3175, 2.2065,
      FailureKind::STALLED);
  EXPECT_FALSE(mem.query(c, 1.0).cooling);

  // 起点差 20 cm（超过 start_tol 0.15）：视为约束变了
  const auto d = mem.makeKey(6.847, 5.074, 1.5175, 2.2065,
      FailureKind::STALLED);
  EXPECT_FALSE(mem.query(d, 1.0).cooling);
}

}  // namespace
