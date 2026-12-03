// 单元测试：TF 新鲜度判定（tf_advance.hpp）
// ------------------------------------------------------------
// 为什么值得单测
//   现场那次"没有 map 帧 / 没有小车模型"的根因是
//     AMCL 的 tf2 MessageFilter 被堵死后**永不恢复**，
//   而当时没有任何一处代码能发现它。修法不是放宽容差，而是把
//   "时间戳是否还在推进"变成可判定的条件。判错了的后果两头都严重：
//     · 太松 ⇒ 拿旧位姿继续开车（现场 15:24 就是这样，行为像"迷路"）
//     · 太严 ⇒ 静止时因为有 update_min_d=0.25 不发 TF 而误停车
//   所以这里把每条规则的正例/反例都钉住。
#include "manda_multimode_navigation/tf_advance.hpp"

#include <cmath>
#include <cstdio>
#include <string>

using namespace manda_multimode;

static int g_fail = 0;

static void check(bool cond, const std::string & what)
{
  std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what.c_str());
  if (!cond) {
    ++g_fail;
  }
}

int main()
{
  // 一个"健康"的观测器状态
  struct Watch
  {
    bool seen{false};
    double stamp{-1.0};
    double change{0.0};
  };

  std::printf("== 1. 时间戳推进分类 ==\n");
  {
    check(classifyTfStampAdvance(100.0, false, -1.0) == TfStampAdvance::First,
      "首次观测 => First");
    check(classifyTfStampAdvance(100.1, true, 100.0) == TfStampAdvance::Advancing,
      "stamp 变大 => Advancing");
    check(classifyTfStampAdvance(100.0, true, 100.0) == TfStampAdvance::Frozen,
      "stamp 相同 => Frozen");
    check(classifyTfStampAdvance(99.9, true, 100.0) == TfStampAdvance::Backwards,
      "stamp 变小 => Backwards");
    // 1e-9 级序列化误差不能被当成回退
    check(classifyTfStampAdvance(100.0 - 1e-9, true, 100.0) == TfStampAdvance::Frozen,
      "1e-9 级抖动被 eps 吸收（不误判回退）");
  }

  std::printf("== 2. 正常 10 Hz 推进：一直通过 ==\n");
  {
    Watch w;
    bool all_ok = true;
    for (int i = 0; i < 50; ++i) {
      const double now = 1000.0 + i * 0.1;
      const auto v = judgeTfSegment(
        now, now - 0.02, w.seen, w.stamp, w.change, 1.0, 1.2, "map->odom");
      all_ok = all_ok && v.ok;
    }
    check(all_ok, "50 帧连续推进，全部判 ok");
    check(w.seen, "观测器已建立基线");
  }

  std::printf("== 3. 时间戳冻结 ⇒ 在 stall 上限处判死（主判据）==\n");
  {
    Watch w;
    // 用 AMCL 那种"未来时间戳"的参数（age 上限很宽），把龄期判据摘出去，
    // 这样才能验证 stall 判据本身。
    for (int i = 0; i < 2; ++i) {
      const double now = 100.0 + i * 0.1;
      judgeTfSegment(now, now + 0.9, w.seen, w.stamp, w.change, 5.0, 1.2, "map->odom");
    }
    const double frozen_stamp = w.stamp;
    const double base_now = 100.1;          // 最后一次推进时的 now
    // 冻结 1.1 s：还能忍（未超 1.2 s）
    auto v1 = judgeTfSegment(
      base_now + 1.1, frozen_stamp, w.seen, w.stamp, w.change, 5.0, 1.2, "map->odom");
    check(v1.ok && !v1.stamp_frozen, "冻结 1.1 s < 1.2 s ⇒ 暂不报（给足余量）");
    // 冻结 1.3 s：必须报
    auto v2 = judgeTfSegment(
      base_now + 1.3, frozen_stamp, w.seen, w.stamp, w.change, 5.0, 1.2, "map->odom");
    check(!v2.ok && v2.stamp_frozen,
      "冻结 1.3 s > 1.2 s ⇒ stamp_frozen 判死");
    check(v2.reason.find("没有推进") != std::string::npos,
      "原因里写明是时间戳没推进（可区别于龄期超限）");
  }

  std::printf("== 4. AMCL 的未来时间戳：龄期是负的，不能当'刚更新' ==\n");
  {
    Watch w;
    // AMCL: stamp = now + 0.9（transform_tolerance=1.0）
    // 健康：每 100 ms 推进一次
    bool healthy_ok = true;
    for (int i = 0; i < 10; ++i) {
      const double now = 200.0 + i * 0.1;
      const auto v = judgeTfSegment(
        now, now + 0.9, w.seen, w.stamp, w.change, 5.0, 1.2, "map->odom");
      healthy_ok = healthy_ok && v.ok;
    }
    check(healthy_ok, "未来时间戳 + 持续推进 ⇒ 判 ok（age 为负不是问题）");
    check(w.stamp > 200.0 + 0.9,
      "基线记的是那个未来时间戳本身");

    // 停更：stamp 冻结在未来值上 ⇒ 龄期仍为负，但推进停了
    const double frozen = w.stamp;
    const double now_at_stop = frozen - 0.9;      // 刚停那一刻
    auto a = judgeTfSegment(
      now_at_stop + 1.5, frozen, w.seen, w.stamp, w.change, 5.0, 1.2, "map->odom");
    check(!a.too_old, "停更 1.5 s 时龄期仍在 age 上限内（所以龄期抓不到）");
    check(!a.ok && a.stamp_frozen,
      "但 stamp_frozen 抓到了 ⇒ 这正是必须用推进判据的原因");

    std::printf("     实测注释：本机 AMCL 静止时仍 ~10 Hz 发布，故 1.2 s 即异常\n");
  }

  std::printf("== 5. 时间戳回退 ⇒ 立刻判死（AMCL 队列被堵死的成因）==\n");
  {
    Watch w;
    judgeTfSegment(300.0, 300.0, w.seen, w.stamp, w.change, 1.0, 1.2, "map->odom");
    auto v = judgeTfSegment(
      300.1, 299.5, w.seen, w.stamp, w.change, 1.0, 1.2, "map->odom");
    check(!v.ok && v.backwards, "stamp 回退 0.5 s => backwards 判死");
    check(v.reason.find("回退") != std::string::npos, "原因写明回退");
    // 回退后基线被重置，下一帧正常推进不应再报
    auto v2 = judgeTfSegment(
      300.2, 300.15, w.seen, w.stamp, w.change, 1.0, 1.2, "map->odom");
    check(v2.ok, "回退后基线已重置，下一帧正常推进即恢复 ok");
  }

  std::printf("== 6. EKF 段：龄期判据生效（stamp 与 now 同基准）==\n");
  {
    Watch w;
    judgeTfSegment(400.0, 400.0, w.seen, w.stamp, w.change, 1.0, 1.0, "odom->base");
    // 时间戳继续推进但落后 1.5 s（EKF 内部积压）
    auto v = judgeTfSegment(
      401.5, 400.0 + 0.1 - 1.5 + 1.5, w.seen, w.stamp, w.change, 1.0, 1.0,
      "odom->base");
    // 这里 stamp=400.1，now=401.5 => age=1.4 > 1.0 ⇒ too_old
    check(!v.ok && v.too_old, "EKF 段龄期 1.4 s > 1.0 s ⇒ too_old");
    check(v.reason.find("未更新") != std::string::npos, "原因写明龄期超限");
  }

  std::printf("== 7. 两段组合：任一段失败即整体失败，且原因可定位 ==\n");
  {
    TfSegmentVerdict ok;
    ok.ok = true;
    TfSegmentVerdict bad_map;
    bad_map.ok = false;
    bad_map.stamp_frozen = true;
    bad_map.reason = "map->odom_combined 时间戳已 1300 ms 没有推进";

    auto c1 = combineTfChains(ok, ok);
    check(c1.ok && c1.reason.empty(), "两段都好 ⇒ ok");

    auto c2 = combineTfChains(ok, bad_map);
    check(!c2.ok, "只在定位段失败 ⇒ 整体失败（这正是单段判不出的情形）");
    check(c2.reason.find("map->") != std::string::npos,
      "原因指向定位段");

    TfSegmentVerdict bad_odom;
    bad_odom.ok = false;
    bad_odom.too_old = true;
    bad_odom.reason = "odom_combined->base_footprint 已 1400 ms 未更新";
    auto c3 = combineTfChains(bad_odom, ok);
    check(!c3.ok && c3.reason.find("odom_combined->") != std::string::npos,
      "只在里程段失败 ⇒ 原因指向里程段");

    auto c4 = combineTfChains(bad_odom, bad_map);
    check(!c4.ok && c4.reason == bad_odom.reason,
      "两段都失败 ⇒ 报第一段（控制环首先依赖它）");
  }

  std::printf("== 8. 慢速发布（1 Hz）不误报：判据是'有没有变化'不是'频率' ==\n");
  {
    // 配置里 update_min_d=0.25 / update_min_a=0.2：AMCL 在车不动时
    // 可以少更新。但只要每帧**有变化**，frozen_sec 就归零，不会误报。
    // 真正的前提是"间隔必须小于 stall 上限"（本机实测 10 Hz）。
    Watch w;
    bool ok_at_1hz = true;
    for (int i = 0; i < 5; ++i) {
      const double now = 500.0 + i * 1.0;      // 1 Hz 发布
      const auto v = judgeTfSegment(
        now, now + 0.9, w.seen, w.stamp, w.change, 5.0, 1.2, "map->odom");
      ok_at_1hz = ok_at_1hz && v.ok;
    }
    check(ok_at_1hz, "1 Hz 慢速但持续推进 ⇒ 全 ok（不因频率低误停）");

    // 0.5 Hz（间隔 2 s > 1.2 s）⇒ 会误报，这才是需要现场确认的前提
    Watch w2;
    judgeTfSegment(600.0, 600.9, w2.seen, w2.stamp, w2.change, 5.0, 1.2, "map->odom");
    auto v2 = judgeTfSegment(
      602.0, 602.9, w2.seen, w2.stamp, w2.change, 5.0, 1.2, "map->odom");
    check(v2.ok,
      "0.5 Hz 也能通过（因为这一帧 stamp 变了，frozen 归零）");
    std::printf("     注：stall 判据只抓\"完全不变\"，不抓\"慢\"；慢由 age 判据管\n");
  }

  if (g_fail == 0) {
    std::printf("\n全部 TF 推进判定测试通过。\n");
    return 0;
  }
  std::printf("\n%d 项失败\n", g_fail);
  return 1;
}
