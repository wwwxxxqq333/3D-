// Copyright 2026 manda
//
// 失败方案记忆（纯逻辑，无 ROS 依赖，可离线单测）
// ------------------------------------------------------------
// 2026-10-27 复核意见：
//   "不要因一次失败，就禁用整个阿克曼模式……应限制立即重复**同一条
//    失败路径或同一动作方案**；对失败方案增加代价或冷却；地图或实际
//    位姿变化后，允许重新评估；没有安全替代动作时，停车等待或分类
//    报错，不能为了换模式强制旋转。"
//
// 旧实现是一个 bool `forbid_ackermann`，一触发就把**整个模式**从首动作
// 里剔掉。它的问题：
//   · 目标换了一个（完全不同方向、中间没有障碍），也照样禁；
//   · 地图补了新区域（原来缺图导致规划失败），也照样禁；
//   · 车被推到别的位置了（起点变了、约束变了），也照样禁；
//   · 禁掉之后如果横移/旋转也不可行，就只剩"强制旋转"一条路 ——
//     这正是复核里点出的坏结果。
//
// 现在改成按**失败签名**记忆：
//   签名 = (目标位姿量化) × (起点区域量化) × (失败类别)
//   · 同目标 + 同起点区域 ⇒ 视为"同一个方案又试了一次"，进入冷却；
//   · 只要目标或起点区域变了，旧记录不适用 ⇒ 允许重新评估；
//   · 地图版本变化（补图/新障碍）⇒ 整体作废，全部允许重试；
//   · 冷却期结束 ⇒ 自动恢复。
// 这样"禁"的范围严格等于"刚失败的那件事"，而不是整个模式。

#ifndef MANDA_MULTIMODE_NAVIGATION__FAILURE_MEMORY_HPP_
#define MANDA_MULTIMODE_NAVIGATION__FAILURE_MEMORY_HPP_

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <string>
#include <vector>

namespace manda_multimode
{

// 动作/执行阶段，用于区分"哪一类失败"
enum class FailureKind
{
  PLANNER_NO_PATH = 0,   // 规划器给不出路径
  STALLED,               // 走了但没进展 / 抖动
  CRAB_FAILED,           // 横移失败
  ROTATE_FAILED,         // 旋转失败
  COLLISION,             // 扫掠不通过
};

inline const char * failureKindName(FailureKind k)
{
  switch (k) {
    case FailureKind::PLANNER_NO_PATH: return "planner-no-path";
    case FailureKind::STALLED: return "stalled";
    case FailureKind::CRAB_FAILED: return "crab-failed";
    case FailureKind::ROTATE_FAILED: return "rotate-failed";
    case FailureKind::COLLISION: return "collision";
  }
  return "?";
}

// ------------------------------------------------------------
// 失败签名
// ------------------------------------------------------------
// 注意：不能用"固定分桶量化"来判断"是不是同一个方案"。
//   反例：两个目标相差 4 cm，但恰好落在不同桶里（6.847/0.1=68.47→68，
//   6.887/0.1=68.87→69），于是被当成不同目标，冷却形同虚设。
//   反过来，桶边缘的两个目标差 1 mm 也会被判成不同。
// 所以改存原始坐标，用**距离容差**匹配。
struct FailureKey
{
  double goal_x{0.0};
  double goal_y{0.0};
  double start_x{0.0};
  double start_y{0.0};
  FailureKind kind{FailureKind::PLANNER_NO_PATH};
};

/// 两个签名是否属于"同一个方案"。
inline bool sameFailure(const FailureKey & a, const FailureKey & b,
  double goal_tol_m, double start_tol_m)
{
  if (a.kind != b.kind) {
    return false;
  }
  if (std::hypot(a.goal_x - b.goal_x, a.goal_y - b.goal_y) > goal_tol_m) {
    return false;
  }
  return std::hypot(a.start_x - b.start_x, a.start_y - b.start_y) <= start_tol_m;
}

inline std::string describeKey(const FailureKey & k)
{
  char buf[256];
  std::snprintf(buf, sizeof(buf),
    "%s 目标(%.2f,%.2f) 起点(%.2f,%.2f)",
    failureKindName(k.kind), k.goal_x, k.goal_y, k.start_x, k.start_y);
  return std::string(buf);
}

// ------------------------------------------------------------
// 配置
// ------------------------------------------------------------
struct FailureMemoryConfig
{
  /// 目标容差：两个目标相距不超过它就视为"同一个目标"。
  double goal_tol_m{0.10};

  /// 起点容差：车挪出这个范围就算"约束变了"，可以重新评估。
  double start_tol_m{0.15};

  /// 首次失败的冷却时间。
  double base_cooldown_sec{20.0};

  /// 每多失败一次，冷却时间乘这个系数（指数退避）。
  double cooldown_growth{2.0};

  /// 冷却时间上限。
  double max_cooldown_sec{120.0};

  /// 记录的存活时间：太久以前的失败不再参考（环境可能已变）。
  double entry_ttl_sec{300.0};

  /// 最多保留多少条记录。
  std::size_t max_entries{64};
};

struct FailureEntry
{
  FailureKey key;
  double stamp_sec{0.0};
  double cooldown_sec{0.0};
  int count{1};
};

// ------------------------------------------------------------
// 查询结果：给调用方足够信息写进日志，而不是只说"被禁了"
// ------------------------------------------------------------
struct FailureQuery
{
  bool cooling{false};
  int count{0};
  double remaining_sec{0.0};
  std::string reason;   // 人类可读
};

class FailureMemory
{
public:
  explicit FailureMemory(const FailureMemoryConfig & cfg = FailureMemoryConfig())
  : cfg_(cfg) {}

  void setConfig(const FailureMemoryConfig & c) {cfg_ = c;}
  const FailureMemoryConfig & config() const {return cfg_;}

  FailureKey makeKey(double goal_x, double goal_y,
    double start_x, double start_y, FailureKind kind) const
  {
    FailureKey k;
    k.goal_x = goal_x;
    k.goal_y = goal_y;
    k.start_x = start_x;
    k.start_y = start_y;
    k.kind = kind;
    return k;
  }

  /// 记录一次失败；同一签名（按容差匹配）连续失败会触发指数退避。
  void record(const FailureKey & key, double now_sec)
  {
    purgeExpired(now_sec);
    for (auto & e : entries_) {
      if (sameFailure(e.key, key, cfg_.goal_tol_m, cfg_.start_tol_m)) {
        e.count += 1;
        e.stamp_sec = now_sec;
        // 用最新一次的位置刷新签名，避免"车慢慢挪一点"后又重复计入
        e.key = key;
        e.cooldown_sec = std::min(
          cfg_.max_cooldown_sec,
          cfg_.base_cooldown_sec *
          std::pow(cfg_.cooldown_growth, static_cast<double>(e.count - 1)));
        return;
      }
    }
    FailureEntry e;
    e.key = key;
    e.stamp_sec = now_sec;
    e.count = 1;
    e.cooldown_sec = cfg_.base_cooldown_sec;
    entries_.push_back(e);
    evictOldest();
  }

  /// 查询某个签名当前是否在冷却中。
  FailureQuery query(const FailureKey & key, double now_sec) const
  {
    FailureQuery q;
    for (const auto & e : entries_) {
      if (!sameFailure(e.key, key, cfg_.goal_tol_m, cfg_.start_tol_m)) {
        continue;
      }
      const double age = now_sec - e.stamp_sec;
      if (age > cfg_.entry_ttl_sec) {
        continue;   // 记录过期，视为没失败过
      }
      const double left = e.cooldown_sec - age;
      if (left > 0.0) {
        q.cooling = true;
        q.count = e.count;
        q.remaining_sec = left;
        q.reason = describeKey(key) +
          " 刚失败 " + std::to_string(e.count) + " 次，冷却剩余 " +
          std::to_string(static_cast<int>(std::ceil(left))) + " s";
      }
      return q;
    }
    return q;
  }

  /// 地图发生变化（补图/新障碍）=> 所有历史失败结论都不再可靠。
  void invalidateAll() {entries_.clear();}

  /// 地图版本号变化时调用；返回是否真的清空了东西（便于打日志）。
  bool onMapEpoch(uint64_t epoch)
  {
    if (epoch == map_epoch_) {
      return false;
    }
    const bool had = !entries_.empty();
    map_epoch_ = epoch;
    entries_.clear();
    return had;
  }

  std::size_t size() const {return entries_.size();}

  const std::vector<FailureEntry> & entries() const {return entries_;}

private:
  void purgeExpired(double now_sec)
  {
    entries_.erase(
      std::remove_if(entries_.begin(), entries_.end(),
        [&](const FailureEntry & e) {
          return (now_sec - e.stamp_sec) > cfg_.entry_ttl_sec;
        }),
      entries_.end());
  }

  void evictOldest()
  {
    if (entries_.size() <= cfg_.max_entries) {
      return;
    }
    auto oldest = std::min_element(
      entries_.begin(), entries_.end(),
      [](const FailureEntry & a, const FailureEntry & b) {
        return a.stamp_sec < b.stamp_sec;
      });
    if (oldest != entries_.end()) {
      entries_.erase(oldest);
    }
  }

  FailureMemoryConfig cfg_;
  std::vector<FailureEntry> entries_;
  uint64_t map_epoch_{0};
};

}  // namespace manda_multimode

#endif  // MANDA_MULTIMODE_NAVIGATION__FAILURE_MEMORY_HPP_
