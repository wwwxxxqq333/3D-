// 0x04 进入/保持/退出判定的回归测试
// ------------------------------------------------------------
// 这一组直接对应现场缺陷：一条导航目标内 0x04 进出 5 次、净转角≈0，
// 最后 controller_server 判 "Failed to make progress" → ABORTED。
// 必须钉住：
//   · 短暂零速只停车、不退出（否则退化成切进切出的死循环）
//   · 一个导航目标内只发起一次进入请求
//   · 前进命令立即退出、取消/急停/硬超时立即退出并带原因
//   · 切换期间缓存的 wz 过期后不得重放
#include "manda_motion_interfaces/spin_control.hpp"

#include <cstdio>
#include <string>

using namespace manda_motion;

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
  SpinHoldConfig cfg;      // 默认：fresh 0.35 / hold 1.5 / max 30

  std::printf("== 1. ★零速只停车，不退出 0x04（本条是本次修复的核心）★\n");
  {
    SpinHoldInput in;
    in.have_spin_intent = false;
    in.since_last_spin_intent_sec = 0.05;      // 刚停 50 ms
    in.since_active_sec = 0.2;
    const auto out = decideSpinHold(in, cfg);
    check(!out.allow_spin, "零速 ⇒ 立即停车（allow_spin=false）");
    check(!out.request_exit,
      "但 50 ms < 保持窗口 1.5 s ⇒ 仍留在 0x04，不退出");
    check(out.reason == SpinExitReason::None, "此时没有退出原因");
  }

  std::printf("== 2. 零速达到保持窗口才认定本次旋转结束 ==\n");
  {
    SpinHoldInput in;
    in.since_last_spin_intent_sec = 1.49;
    const auto a = decideSpinHold(in, cfg);
    check(!a.request_exit, "1.49 s < 1.5 s ⇒ 仍保持");

    in.since_last_spin_intent_sec = 1.51;
    const auto b = decideSpinHold(in, cfg);
    check(b.request_exit && b.reason == SpinExitReason::CmdStale,
      "1.51 s > 1.5 s ⇒ 退出，原因 CMD_STALE");
    check(std::string(spinExitReasonName(b.reason)) == "CMD_STALE",
      "原因名可读（写日志用）");
  }

  std::printf("== 3. 模拟现场：5 次 0.6 s 短旋转不应被打断 ==\n");
  {
    // 旧实现 hold≈0.1 s：0.6 s 内只要有 2 帧空档就退出。
    // 新实现：0.6 s 连续旋转期间从不退出。
    SpinHoldConfig c = cfg;
    int exits = 0;
    for (int k = 1; k <= 40; ++k) {
      SpinHoldInput in;
      in.have_spin_intent = true;              // 20 Hz 连续旋转
      in.since_last_spin_intent_sec = 0.0;
      in.since_active_sec = k * 0.05;
      if (decideSpinHold(in, c).request_exit) {
        ++exits;
      }
    }
    check(exits == 0, "连续旋转 2 s 内退出 0 次（现场旧实现会中途退出）");
  }

  std::printf("== 4. 前进命令 / 取消 / 急停 / 硬超时都立即退出 ==\n");
  {
    SpinHoldInput fwd;
    fwd.have_spin_intent = true;
    fwd.forward_intent = true;
    const auto a = decideSpinHold(fwd, cfg);
    check(a.request_exit && a.reason == SpinExitReason::ForwardCmd,
      "收到前进命令 ⇒ 立即退出，原因 FORWARD_CMD（Shim→MPPI 正常切换）");

    SpinHoldInput cancel;
    cancel.have_spin_intent = true;
    cancel.cancel = true;
    check(decideSpinHold(cancel, cfg).reason == SpinExitReason::Cancel,
      "取消 ⇒ CANCEL");

    SpinHoldInput estop;
    estop.have_spin_intent = true;
    estop.estop = true;
    const auto e = decideSpinHold(estop, cfg);
    check(e.request_exit && !e.allow_spin && e.reason == SpinExitReason::Estop,
      "急停 ⇒ ESTOP，且不允许继续转");

    SpinHoldInput vcu;
    vcu.have_spin_intent = true;
    vcu.vcu_left_spin = true;
    check(decideSpinHold(vcu, cfg).reason == SpinExitReason::VcuLeftSpin,
      "底盘自行离开 0x04 ⇒ VCU_LEFT_SPIN");

    SpinHoldInput tf;
    tf.have_spin_intent = true;
    tf.tf_stale = true;
    const auto t = decideSpinHold(tf, cfg);
    check(t.request_exit && !t.allow_spin && t.reason == SpinExitReason::TfStale,
      "TF 失效 ⇒ TF_STALE（盲转必须停）");
  }

  std::printf("== 5. 硬超时：有意图但车不转也要退出 ==\n");
  {
    SpinHoldInput in;
    in.have_spin_intent = true;               // 一直在下指令
    in.since_last_spin_intent_sec = 0.0;
    in.since_active_sec = 31.0;
    check(!decideSpinHold(in, cfg).request_exit,
      "decideSpinHold 本身不判硬超时（有意图就继续）");
    check(spinExceededMaxDuration(in, cfg),
      "spinExceededMaxDuration 单独判出 31 s > 30 s ⇒ 调用方据此退出");
  }

  std::printf("== 6. 缓存指令新鲜度：切换期间的旧 wz 不得重放 ==\n");
  {
    check(spinCommandStillValid(0.10, cfg), "100 ms 内 ⇒ 仍可执行");
    check(spinCommandStillValid(0.35, cfg), "恰为上限 ⇒ 可执行");
    check(!spinCommandStillValid(0.36, cfg), "360 ms > 350 ms ⇒ 作废");
    check(!spinCommandStillValid(1.20, cfg),
      "1.2 s（一次模式切换的耗时）⇒ 必须作废，否则朝旧方向转");
    check(!spinCommandStillValid(-1.0, cfg), "从未收到过 ⇒ 不可执行");
  }

  std::printf("== 7. ★一个导航目标内只发起一次进入请求★\n");
  {
    SpinEnterConfig ec;        // confirm 3 帧
    SpinEnterState st;
    int requests = 0;

    // 连续 10 帧旋转意图：只应产生 1 次进入请求
    for (int i = 0; i < 10; ++i) {
      if (updateSpinEnter(st, true, ec).request_enter) {
        ++requests;
      }
    }
    check(requests == 1,
      "连续 10 帧意图只请求进入 1 次（旧实现在退出后会被重新触发）");
    check(!st.armed, "已进入，armed=false ⇒ 后续意图不再触发");

    // 回到 ACTIVE_01 后复位，才允许下一次
    rearmSpinEnter(st);
    check(st.armed, "rearm 后允许下一次进入");

    // 防抖：不足 confirm 帧数不请求
    SpinEnterState st2;
    check(!updateSpinEnter(st2, true, ec).request_enter, "第 1 帧不请求");
    check(!updateSpinEnter(st2, true, ec).request_enter, "第 2 帧不请求");
    check(updateSpinEnter(st2, true, ec).request_enter, "第 3 帧才请求");

    // 意图中断要清零
    SpinEnterState st3;
    updateSpinEnter(st3, true, ec);
    updateSpinEnter(st3, true, ec);
    const auto o = updateSpinEnter(st3, false, ec);
    check(o.streak == 0 && !o.request_enter, "意图中断 ⇒ 计数归零");
  }

  std::printf("== 8. 参数边界：hold=0 时退化为立即退出（不静默失效）==\n");
  {
    SpinHoldConfig c;
    c.zero_hold_sec = 0.0;
    SpinHoldInput in;
    in.since_last_spin_intent_sec = 0.01;
    check(decideSpinHold(in, c).request_exit,
      "hold=0 ⇒ 一帧无意图即退出（显式退化，不静默保持）");
  }

  if (g_fail == 0) {
    std::printf("\n全部 0x04 进入/保持/退出判定测试通过。\n");
    return 0;
  }
  std::printf("\n%d 项失败\n", g_fail);
  return 1;
}
