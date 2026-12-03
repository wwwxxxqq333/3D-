// 离线测试：底盘桥状态守卫 + 0x02 入口决策
// ------------------------------------------------------------
// 对应评审要求的 6 项状态机证据：
//   ① 0x401 后静默窗口内所有发送入口都被拦住（含零速帧）
//   ② 旧反馈 / 切换中反馈不会被误当成本次切换成功
//   ③ 停车超时确实【失败】，不会"超时当成已停稳"
//   ④ 租约过期 / 取消 / 遥控接管后旧令牌失效、旧速度不复活
//   ⑤ 首帧零速立即清掉待发非零值（同一帧生效）
//   ⑥ 纯横移不被 |Vx| 门槛归零（0x02 入口决策）
#include "turn_on_wheeltec_robot_01/bridge_guard.h"
#include "turn_on_wheeltec_robot_01/motion_policy.h"

#include <cmath>
#include <cstdio>
#include <string>

using manda_guard::ModeReqTracker;
using manda_guard::OwnerArbiter;
using manda_guard::SilenceWindow;
using manda_guard::StopConfirmation;
using manda_guard::VelocityCache;

static int g_failures = 0;

static void check(bool cond, const std::string & what)
{
  std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what.c_str());
  if (!cond) {
    ++g_failures;
  }
}

int main()
{
  // ==========================================================
  std::printf("== 1. 0x401 静默窗口：窗口内任何运动帧都被拦 ==\n");
  {
    SilenceWindow w;
    w.setDurationMs(250.0);
    check(!w.blocked(0), "未发 0x401 前不阻塞");
    w.onModeRequestSent(1000);
    check(w.blocked(1000), "t+0ms 阻塞（不能紧跟一帧 0x402）");
    check(w.blocked(1150), "t+150ms 阻塞");
    check(w.blocked(1249), "t+249ms 阻塞");
    check(!w.blocked(1250), "t+250ms 解禁");
    // 协议下限
    SilenceWindow w2;
    w2.setDurationMs(150.0);
    check(w2.durationMs() >= 200.0, "参数低于协议 200ms 时被抬到 200ms");
    w2.onModeRequestSent(0);
    check(w2.blocked(199), "协议下限 200ms：t+199 仍阻塞");
    check(!w2.blocked(200), "协议下限 200ms：t+200 解禁");
    w2.disarm();
    check(!w2.blocked(0), "disarm 后不阻塞");
  }

  // ==========================================================
  std::printf("== 2. 模式确认：只接受请求之后的新鲜反馈 ==\n");
  {
    ModeReqTracker t;
    t.onRequest(0x02, /*fb_seq_at_request=*/100, /*now=*/1000);
    check(t.pending() && t.target() == 0x02, "请求 0x02 进入 pending");

    ModeReqTracker::Feedback fb;
    fb.silence_ms = 250.0;

    fb.seq = 100; fb.mode = 0x02; fb.switch_flag = 0; fb.now_ms = 1400;
    check(!t.accept(fb), "seq==请求时序号被拒（可能是请求前就排队的旧帧）");

    fb.seq = 99; fb.mode = 0x02; fb.switch_flag = 0; fb.now_ms = 1400;
    check(!t.accept(fb), "seq<请求时序号被拒（旧反馈）");

    fb.seq = 101; fb.mode = 0x02; fb.switch_flag = 1; fb.now_ms = 1400;
    check(!t.accept(fb), "切换中(flag=1)被拒");

    fb.seq = 101; fb.mode = 0x01; fb.switch_flag = 0; fb.now_ms = 1400;
    check(!t.accept(fb), "模式不匹配(0x01)被拒");

    fb.seq = 101; fb.mode = 0x02; fb.switch_flag = 0; fb.now_ms = 1200;
    check(!t.accept(fb), "静默期未满(200ms)被拒");

    fb.seq = 101; fb.mode = 0x02; fb.switch_flag = 0; fb.now_ms = 1300;
    check(t.accept(fb), "seq 更新 + flag=0 + 模式匹配 + 静默满 -> 接受");

    t.confirmed();
    check(!t.pending(), "确认后离开 pending");
    check(!t.accept(fb), "落定后不再重复确认");
  }

  // ==========================================================
  std::printf("== 3. 停车确认：超时必须失败，不能当已停稳 ==\n");
  {
    StopConfirmation sc;
    sc.configure(400.0, 1200.0, 200.0);

    StopConfirmation::Input in;
    in.fb_fresh = true;
    in.wheel_fresh = true;
    in.fb_stopped = true;
    in.wheels_still = true;
    in.last_fb_ms = 1000;
    in.last_wheel_ms = 1000;
    in.now_ms = 1000;
    in.dt_ms = 100.0;

    StopConfirmation::State s = StopConfirmation::State::Waiting;
    // 4 个 100ms 周期 → 稳定 400ms
    for (int i = 0; i < 4; ++i) {
      in.now_ms = 1000 + (i + 1) * 100;
      in.last_fb_ms = in.now_ms;
      in.last_wheel_ms = in.now_ms;
      s = sc.update(in);
    }
    check(s == StopConfirmation::State::Confirmed, "连续稳定 400ms -> Confirmed");

    // 车还在动：一直 Waiting，最终 TimedOut
    StopConfirmation sc2;
    sc2.configure(400.0, 1200.0, 200.0);
    StopConfirmation::Input moving = in;
    moving.fb_stopped = false;
    moving.wheels_still = false;
    StopConfirmation::State s2 = StopConfirmation::State::Waiting;
    for (int i = 0; i < 20; ++i) {
      moving.now_ms = 2000 + i * 100;
      moving.last_fb_ms = moving.now_ms;
      moving.last_wheel_ms = moving.now_ms;
      s2 = sc2.update(moving);
      if (s2 == StopConfirmation::State::TimedOut) {
        break;
      }
    }
    check(s2 == StopConfirmation::State::TimedOut,
      "车仍在动 -> 超时返回 TimedOut（调用方必须失败）");
    check(s2 != StopConfirmation::State::Confirmed, "超时绝不被当成 Confirmed");

    // 反馈过期（10s 没有新 0x104）也不能算停稳
    StopConfirmation sc3;
    sc3.configure(400.0, 1200.0, 200.0);
    StopConfirmation::Input stale = in;
    stale.last_fb_ms = 0;          // 从未收到
    stale.last_wheel_ms = 0;
    StopConfirmation::State s3 = StopConfirmation::State::Waiting;
    for (int i = 0; i < 20; ++i) {
      stale.now_ms = 3000 + i * 100;
      s3 = sc3.update(stale);
      if (s3 == StopConfirmation::State::TimedOut) {
        break;
      }
    }
    check(s3 == StopConfirmation::State::TimedOut,
      "从未收到 0x104 -> 不能确认停稳");

    // 轮速仍在转（0x104 报 0 但 0x101 轮速非零）
    StopConfirmation sc4;
    sc4.configure(400.0, 1200.0, 200.0);
    StopConfirmation::Input wheelspin = in;
    wheelspin.wheels_still = false;
    StopConfirmation::State s4 = StopConfirmation::State::Waiting;
    for (int i = 0; i < 20; ++i) {
      wheelspin.now_ms = 4000 + i * 100;
      wheelspin.last_fb_ms = wheelspin.now_ms;
      wheelspin.last_wheel_ms = wheelspin.now_ms;
      s4 = sc4.update(wheelspin);
      if (s4 == StopConfirmation::State::TimedOut) {
        break;
      }
    }
    check(s4 == StopConfirmation::State::TimedOut, "轮速非零 -> 不能确认停稳");
  }

  // ==========================================================
  std::printf("== 4. 执行权：租约过期 / 释放后旧令牌失效 ==\n");
  {
    OwnerArbiter a;
    check(a.allows(OwnerArbiter::Nav2, 0), "无执行权时 Nav2 通道仍放行（原行为）");
    check(!a.allows(OwnerArbiter::Crab, 0), "无执行权时 Crab 通道不放行");

    auto g1 = a.acquire(OwnerArbiter::Crab, "crab_to_pose", 1000, 5.0);
    check(g1.ok && g1.token != 0, "Crab 取得执行权");
    check(a.allows(OwnerArbiter::Crab, 1000), "持有期内 Crab 放行");
    check(!a.allows(OwnerArbiter::Nav2, 1000), "持有期内 Nav2 被挡");
    check(a.tokenValid(g1.token, 1000), "令牌有效");

    // 别人来抢
    auto g2 = a.acquire(OwnerArbiter::Nav2, "nav2", 1000, 5.0);
    check(!g2.ok, "租约未过期时其它执行者被拒");

    // 租约过期
    check(a.leaseExpired(7000), "租约到期被识别");
    check(!a.allows(OwnerArbiter::Crab, 7000), "过期后 Crab 也不放行");
    check(!a.tokenValid(g1.token, 7000), "过期后旧令牌失效");
    check(!a.allows(OwnerArbiter::Nav2, 7000), "过期后 Nav2 也不放行（需先释放）");

    // 释放后旧令牌永久失效
    a.release("done");
    check(a.kind() == OwnerArbiter::None, "释放后回到 None");
    check(!a.tokenValid(g1.token, 1000), "释放后旧令牌失效");
    auto g3 = a.acquire(OwnerArbiter::Nav2, "nav2", 1000, 5.0);
    check(g3.ok && g3.token != g1.token, "重新授予产生新令牌");
    check(!a.tokenValid(g1.token, 1000), "旧令牌在新授予后仍无效");
  }

  // ==========================================================
  std::printf("== 5. 首帧零速立即清空待发速度 ==\n");
  {
    VelocityCache c;
    c.setTarget(VelocityCache::Value{0.03, 0.04, 0.0});
    c.setCommand(VelocityCache::Value{0.03, 0.04, 0.0});
    check(!c.commandIsZero(), "已有待发非零速度");

    // 首帧零速
    c.setTarget(VelocityCache::Value{0.0, 0.0, 0.0});
    check(c.commandIsZero(), "首帧零速【同一帧】就清空待发值（不等第二帧/看门狗）");
    check(VelocityCache::isZero(c.target()), "目标也被清零");

    // 零指令下不允许斜坡写回非零
    c.setCommand(VelocityCache::Value{0.0, 0.0, 0.01});
    check(c.commandIsZero(), "零目标下斜坡写入非零被拒绝");

    // clear() 同样立即生效
    c.setTarget(VelocityCache::Value{0.05, 0.0, 0.0});
    c.setCommand(VelocityCache::Value{0.05, 0.0, 0.0});
    c.clear();
    check(c.commandIsZero() && VelocityCache::isZero(c.target()), "clear() 立即清空");
  }

  // ==========================================================
  std::printf("== 6. 0x02 入口决策：纯横移 + 首帧停止 + 模式未激活 ==\n");
  {
    manda_policy::CrabLimits lim;
    lim.max_speed = 0.05;
    lim.max_vx = 0.10;
    lim.max_vy = 0.08;
    lim.min_moving_speed = 0.005;
    lim.allow_reverse_vx = false;

    auto e1 = manda_policy::crabEntry(0.0, 0.05, lim, true);
    check(e1.publish && !e1.clear_all, "纯横移 (Vx=0,Vy=0.05) 有效");
    check(std::abs(e1.vx) < 1e-9 && std::abs(e1.vy - 0.05) < 1e-9, "Vx=0, Vy=0.05");

    auto e2 = manda_policy::crabEntry(0.0, 0.0, lim, true);
    check(e2.clear_all && !e2.publish, "首帧零速 -> clear_all");

    auto e3 = manda_policy::crabEntry(-0.03, 0.0, lim, true);
    check(e3.clear_all && !e3.publish && e3.blocked_reverse,
      "负 Vx 默认被拒（独立开关，不顺带放开）");

    auto e4 = manda_policy::crabEntry(0.03, 0.04, lim, false);
    check(e4.clear_all && !e4.publish && e4.mode_not_active,
      "模式未激活 -> 只记意图，清空待发（不留残余）");

    auto e5 = manda_policy::crabEntry(0.03, 0.04, lim, true);
    check(e5.publish, "斜移有效");
    const double dir = manda_policy::crabDirection(e5.vx, e5.vy);
    check(std::abs(dir - std::atan2(0.04, 0.03)) < 1e-9, "方向不变");

    auto e6 = manda_policy::crabEntry(NAN, 0.0, lim, true);
    check(e6.clear_all && !e6.publish, "非法输入(NaN) -> 停车而非产生运动");
  }

  if (g_failures == 0) {
    std::printf("\n全部状态守卫测试通过。\n");
    return 0;
  }
  std::printf("\n%d 项失败。\n", g_failures);
  return 1;
}
