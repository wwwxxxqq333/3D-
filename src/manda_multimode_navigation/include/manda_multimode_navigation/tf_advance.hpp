// TF 新鲜度判定（两段分判 + 时间戳推进 + 时间戳回退）
// ============================================================
// 为什么需要它不是简单的 "age < 1s"
// ------------------------------------------------------------
// 1) 必须分两段判
//    lookupTransform(map, base_footprint, TimePointZero) 返回的
//    header.stamp 是两段的 latest common time（取 min）：
//      · EKF 停了   ⇒ 公共时间戳停在 EKF 一侧 ⇒ 龄期变大，能抓到
//      · AMCL 停了  ⇒ AMCL 的时间戳是**未来**值（见下），公共时间取 min
//                     ⇒ 仍停在 EKF 的当前时刻 ⇒ 龄期≈0 ⇒ **抓不到**
//    所以必须分别查 map→odom 与 odom→base。
//
// 2) AMCL 的时间戳天生超前，不能当成"刚更新"
//    nav2_amcl 用 `scan_stamp + transform_tolerance` 作为 TF 时间戳
//    （本机 transform_tolerance = 1.0 s），所以正常工作时
//    age = now − stamp ≈ −0.9 s（负值）。
//    ⇒ 对这一段，"age 很小/为负"完全不能证明它在更新；
//       唯一可靠的判据是**时间戳是否还在推进**。
//    本机实测：静止时 map→odom_combined 仍以 ~10 Hz 发布
//    （与 /scan 同频，100 ms 中位间隔），所以 1 s 不推进就是异常。
//
// 3) 时间戳回退必须立刻判死
//    之前现场故障正是 `Message Filter dropping message ... timestamp
//    earlier than all the data in the transform cache`：AMCL 的
//    MessageFilter 队列被堵死后永不自愈。只要看到 stamp 回退，
//    就说明发布侧或时钟出了结构性问题，不该再拿它做控制。
//
// 4) 接收间隔要用单调钟
//    断档判定用 steady_clock；与 header.stamp 的差值只用于"延迟"，
//    两者绝不能混用（本工程在取证工具里踩过这个坑：
//    monotonic − header.stamp 会得到 −1.79e12 ms）。
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace manda_multimode
{

/// 时间戳推进状态的分类
enum class TfStampAdvance
{
  First = 0,   ///< 第一次观测到该段
  Advancing,   ///< 时间戳在往前走
  Frozen,      ///< 时间戳与上次完全相同（发布侧停了/被堵住）
  Backwards,   ///< 时间戳倒退（tf2 缓存会被污染，必须判死）
};

/// 纯逻辑：比较本帧 stamp 与上一帧 stamp。
/// 阈值 eps 用来吸收 1e-9 级的序列化误差。
inline TfStampAdvance classifyTfStampAdvance(
  double stamp_sec, bool seen, double last_stamp_sec, double eps = 1e-6)
{
  if (!seen) {
    return TfStampAdvance::First;
  }
  if (stamp_sec < last_stamp_sec - eps) {
    return TfStampAdvance::Backwards;
  }
  if (std::abs(stamp_sec - last_stamp_sec) <= eps) {
    return TfStampAdvance::Frozen;
  }
  return TfStampAdvance::Advancing;
}

/// 单段判定结果
struct TfSegmentVerdict
{
  bool ok{false};
  bool lookup_failed{false};
  bool too_old{false};        ///< now − stamp > age_limit
  bool stamp_frozen{false};   ///< 时间戳超过 stall_limit 没推进
  bool backwards{false};      ///< 本帧 stamp < 上一帧 stamp
  double age_sec{0.0};        ///< now − stamp（AMCL 正常为负）
  double frozen_sec{0.0};     ///< 距上次 stamp 变化过了多久
  std::string reason;
};

/// 纯逻辑：给一帧观测出结论并更新观测状态（传引用，便于测试）。
///
/// age_limit_sec ：龄期上限（EKF 段用；AMCL 段应设得很宽，因为它的
///                 stamp 本就超前 transform_tolerance）
/// stall_limit_sec：时间戳不推进的上限（**两段都应设**，这是主判据）
inline TfSegmentVerdict judgeTfSegment(
  double now_sec, double stamp_sec, bool & seen, double & last_stamp_sec,
  double & last_change_sec, double age_limit_sec, double stall_limit_sec,
  const std::string & label)
{
  TfSegmentVerdict v;
  v.age_sec = now_sec - stamp_sec;

  const TfStampAdvance adv =
    classifyTfStampAdvance(stamp_sec, seen, last_stamp_sec);
  if (adv == TfStampAdvance::First || adv == TfStampAdvance::Advancing) {
    last_stamp_sec = stamp_sec;
    last_change_sec = now_sec;
    seen = true;
  }
  v.frozen_sec = seen ? (now_sec - last_change_sec) : 0.0;

  if (adv == TfStampAdvance::Backwards) {
    v.backwards = true;
    v.reason = label + " 时间戳回退（" + std::to_string(stamp_sec) +
      " < " + std::to_string(last_stamp_sec) +
      "）⇒ tf2 缓存会被污染（AMCL 队列被堵死的根源）";
    // 回退时把基线重置到当前值，否则接下来每帧都会误报
    last_stamp_sec = stamp_sec;
    last_change_sec = now_sec;
    return v;
  }
  // 判定顺序有讲究：
  //   backwards  → 结构性故障，立刻判死
  //   frozen     → 发布侧真的停了（最可诊断，优先报它）
  //   too_old    → 还在推进但追不上（积压/延迟）
  // 注意 frozen 用的是"距上次 stamp 变化"，不是发布频率：
  //   1 Hz 慢速发布每帧都会变化 ⇒ frozen_sec 每帧归零 ⇒ 不会误报；
  //   只有真的连续 N 秒一模一样才算冻结。
  if (v.frozen_sec > stall_limit_sec) {
    v.stamp_frozen = true;
    v.reason = label + " 时间戳已 " +
      std::to_string(static_cast<int>(v.frozen_sec * 1000.0)) +
      " ms 没有推进（上限 " +
      std::to_string(static_cast<int>(stall_limit_sec * 1000.0)) +
      " ms）⇒ 发布侧已停或队列被堵";
    return v;
  }
  if (v.age_sec > age_limit_sec) {
    v.too_old = true;
    v.reason = label + " 已 " + std::to_string(static_cast<int>(v.age_sec * 1000.0)) +
      " ms 未更新（龄期上限 " +
      std::to_string(static_cast<int>(age_limit_sec * 1000.0)) + " ms）";
    return v;
  }
  v.ok = true;
  return v;
}

/// 两段的组合判定
struct TfChainsVerdict
{
  bool ok{false};
  TfSegmentVerdict odom_base;   ///< odom_combined → base_footprint（EKF）
  TfSegmentVerdict map_odom;    ///< map → odom_combined（AMCL）
  std::string reason;           ///< 第一个失败原因（便于日志）
};

inline TfChainsVerdict combineTfChains(
  const TfSegmentVerdict & odom_base, const TfSegmentVerdict & map_odom)
{
  TfChainsVerdict c;
  c.odom_base = odom_base;
  c.map_odom = map_odom;
  c.ok = odom_base.ok && map_odom.ok;
  if (!odom_base.ok) {
    c.reason = odom_base.reason;
  } else if (!map_odom.ok) {
    c.reason = map_odom.reason;
  }
  return c;
}

}  // namespace manda_multimode
