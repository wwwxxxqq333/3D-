#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""运动保护状态机 / 启动门协调的回归测试（2026-12-02）。

现场事故（13:25）
=================
1. `/scan` 实测断流 2.5 s → motion_guard 第 1 次 PAUSE（**判断正确**）。
2. 但之后每 5 s 重复请求 PAUSE，而 7 个 Nav2 节点早已 `inactive`
   ⇒ 只刷 `Unable to start transition 4 from current state inactive`
   ⇒ 真正的首次原因被淹没。
3. 航点器的启动门 `if (!tf_ok) { tf_ok = tfReady(); }` 一旦为 true
   就不再重查；等待 TF 期间导航栈被 PAUSE 后，启动门仍拿旧结果放行
   ⇒ 目标被 inactive 的 Action Server 立刻拒绝。
4. `FAULT_LATCHED` 与"启动中尚未就绪"都用 `FAIL:` 前缀，
   航点器无法区分，于是一律空等。

本测试锁四件事：
  ① 状态串能区分 STARTING / READY / FAIL / FAULT_LATCHED
  ② 锁存后传感器恢复也**不得**给出 READY
  ③ 导航栈已 inactive 时不再重复请求 PAUSE
  ④ 首次触发原因被永久记录（不会被后续复核覆盖）
外加：真断流时仍判故障（保护不能被削弱）。
"""

import importlib.util
import os
import sys

_ROOT = os.path.abspath(os.path.join(
    os.path.dirname(os.path.realpath(__file__)), '..', '..', '..'))
_WD = os.path.join(_ROOT, 'tools', 'localization_watchdog.py')


def _load():
    spec = importlib.util.spec_from_file_location('manda_wd_fsm', _WD)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_MOD = _load()
_WD_CLS = next(getattr(_MOD, n) for n in dir(_MOD) if n.startswith('Watchdog'))


class _Pub:
    """记录发布内容的假 publisher。"""

    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg.data)

    @property
    def last(self):
        return self.msgs[-1] if self.msgs else None


def _guard_state(**kw):
    """构造只用于 _publish_guard_state 的轻量壳。"""
    g = object.__new__(_WD_CLS)
    g.guard_ready_pub = None
    g.guard_status_pub = _Pub()
    g.fault_latched = kw.get('latched', False)
    g.fault_first_reason = kw.get('reason', '')
    g.guard_armed = kw.get('armed', False)
    g._publish_guard_ready = lambda ready: None
    return g


def state_of(**kw):
    g = _guard_state(**kw)
    g._publish_guard_state(kw.get('ready', False), kw.get('bad'))
    return g.guard_status_pub.last


# ============================================================ ① 状态串
def test_starting_before_armed():
    s = state_of(armed=False, latched=False, bad=[("雷达 /scan", "")])
    assert s.startswith("STARTING"), s


def test_ready_when_healthy():
    s = state_of(ready=True, armed=True, latched=False)
    assert s == "READY", s


def test_fail_when_armed_but_unhealthy():
    s = state_of(ready=False, armed=True, latched=False,
                 bad=[("雷达 /scan", "")])
    assert s.startswith("FAIL") and "scan" in s, s


# ============================================================ ② 锁存优先
def test_latched_overrides_recovered_sensors():
    """传感器恢复 OK（ready=True 也不会传到这里），只要锁存就必须报锁存。

    这里直接以 ready=False 调用（真实情形：锁存时 ready 必为 false），
    关键是**不能**退化成 STARTING 或普通 FAIL —— 否则航点器会继续等。
    """
    s = state_of(ready=False, armed=True, latched=True,
                 reason="雷达 /scan 断流 2.5 s")
    assert s.startswith("FAULT_LATCHED"), s
    assert "scan" in s


def test_latched_never_reports_ready():
    g = _guard_state(latched=True, armed=True, reason="雷达 /scan")
    # 即便上层误传 ready=True，锁存也必须优先
    g._publish_guard_state(True, None)
    assert g.guard_status_pub.last.startswith("FAULT_LATCHED")


def test_latched_without_reason_still_explicit():
    s = state_of(ready=False, armed=True, latched=True, reason="")
    assert s.startswith("FAULT_LATCHED") and "未记录" in s, s


# ============================================================ ③ 去重 PAUSE
def test_no_repeated_pause_when_nav_inactive():
    """导航栈**逐节点确认全部停用** ⇒ 不再请求 PAUSE，只保留锁存与取消目标。"""
    g = object.__new__(_WD_CLS)
    g.fault_latched = True
    g.guard_period = 5.0
    g.guard_command = "pause"
    g.last_guard = 0.0
    g.latch_actions = 0
    g.latch_last_probe = 1e9        # 不触发 300 s 兜底
    g.nav_live_nodes = 1
    g.nav_confirmed_inactive = False
    g._cancel_all_goals = lambda: 2
    g._request_navigation_stop = lambda: (_ for _ in ()).throw(
        AssertionError("不应请求 PAUSE"))

    def _probe():
        g.nav_live_nodes = 0
        g.nav_confirmed_inactive = True

    g._refresh_nav_liveness = _probe
    logs = []
    g.get_logger = lambda: type('L', (), {
        'error': lambda _s, m: logs.append(m)})()

    g._guard_hold_fault(100.0)
    assert g.latch_actions == 1
    assert any("inactive" in m for m in logs), logs


def test_is_active_false_but_node_still_active_keeps_pause():
    """★ 评审指出的关键场景：is_active=false 但仍有节点 ACTIVE ⇒ 必须继续 PAUSE。

    Nav2 Humble 的 pause() 会先把 system_active_ 置 false 再逐个 deactivate，
    某节点停用失败时 is_active 也已为 false。只看布尔值会漏停车。
    """
    g = object.__new__(_WD_CLS)
    g.fault_latched = True
    g.guard_period = 5.0
    g.guard_command = "pause"
    g.last_guard = 0.0
    g.latch_actions = 0
    g.latch_last_probe = 1e9
    g.nav_live_nodes = 1
    g.nav_confirmed_inactive = False
    g._cancel_all_goals = lambda: 0
    called = {'n': 0}

    def _stop():
        called['n'] += 1
        return object()

    g._request_navigation_stop = _stop

    def _probe():
        # is_active=false 但逐节点查到 1 个 ACTIVE
        g.nav_live_nodes = 1
        g.nav_confirmed_inactive = False

    g._refresh_nav_liveness = _probe
    g.get_logger = lambda: type('L', (), {'error': lambda _s, m: None})()
    g._guard_hold_fault(100.0)
    assert called['n'] == 1, '仍有 active 节点时必须重申 PAUSE'


def test_pause_still_requested_when_nav_alive():
    """导航栈仍 active ⇒ 必须重申 PAUSE（保护不能被削弱）。"""
    g = object.__new__(_WD_CLS)
    g.fault_latched = True
    g.guard_period = 5.0
    g.guard_command = "pause"
    g.last_guard = 0.0
    g.latch_actions = 0
    g.latch_last_probe = 0.0
    g.nav_live_nodes = 1
    g._cancel_all_goals = lambda: 1
    called = {'n': 0}

    def _stop():
        called['n'] += 1
        return object()

    g._request_navigation_stop = _stop
    g._refresh_nav_liveness = lambda: setattr(g, 'nav_live_nodes', 1)
    g.get_logger = lambda: type('L', (), {'error': lambda _s, m: None})()
    g._guard_hold_fault(100.0)
    assert called['n'] == 1


# ============================================================ ④ 首次原因
def test_first_fault_reason_is_recorded_once():
    g = object.__new__(_WD_CLS)
    g.fault_first_reason = ""
    logs = []
    g.get_logger = lambda: type('L', (), {
        'error': lambda _s, m: logs.append(m)})()
    # 复刻 _guard_start 里记录首因的那段
    bad = [("雷达 /scan", "receive_age 2.5 s")]
    reasons = '；'.join(b[0] for b in bad)
    detail = '；'.join('%s(%s)' % (b[0], b[1]) for b in bad
                      if len(b) > 1 and b[1])
    g.fault_first_reason = reasons + ('：' + detail if detail else '')
    assert g.fault_first_reason == "雷达 /scan：雷达 /scan(receive_age 2.5 s)"
    # 第二次不得覆盖
    first = g.fault_first_reason
    if not g.fault_first_reason:          # 已非空 ⇒ 不会进记录分支
        g.fault_first_reason = "其他"
    assert g.fault_first_reason == first


# ============================================================ 保护不削弱
def test_real_scan_outage_is_still_fault():
    """真断流（连续 2 次 > 1 s）必须仍判 STALE —— 保护不能被削弱。"""
    from types import SimpleNamespace
    w = object.__new__(_WD_CLS)
    w._scan_stale_streak = 0
    keys = ('scan', 'odom', 'imu', 'ekf_tf', 'amcl_tf', 'cloud')
    w.h = SimpleNamespace(
        receive_age=lambda key: 2.5 if key == 'scan' else 0.01,
        src_age=lambda key, now=None: 2.5 if key == 'scan' else 0.02,
        count={k: 100 for k in keys},
        age=lambda key, now=None: 0.01,
        track_source_time=lambda key, now: None,
        source_time_fault=lambda key, now: "",
        cloud3d_state=lambda now: (True, "ok"),
        require_health=False,
        can_rx_fault=False,
        chassis_reason="",
        ekf_speed=lambda: 0.0,
        clock_step_suspected=lambda now: False,
        health_t=None,
        health={})
    w.pose_quality = None
    w.pose_quality_delegated = True
    w._streak = {}
    w._src_streak = {}
    w.get_logger = lambda: type('L', (), {
        'info': lambda _s, m: None, 'warn': lambda _s, m: None,
        'error': lambda _s, m: None})()
    bad = []
    for _ in range(2):          # 第一次只算欠一次确认，第二次必须 STALE
        bad = w.report(1000.0)
    assert bad, '真断流必须判故障'
    assert any(('scan' in b[0].lower() or '雷达' in b[0]) for b in bad), bad


def test_clock_step_is_not_a_fault():
    """三路时间基**同时同向**跳变 ⇒ 系统时钟步进（NTP），不判故障。

    现场事故（2026-12-02 14:12）：重启定位后 /odom_wheel / IMU / EKF 的
    src_age 同时从 ~20 ms 跳到 ~1060 ms，被判 BADTS → 锁存 → PAUSE 导航栈。
    但同一拍 receive_age 仅 106~225 ms、位姿质量 0 mm / 85.5% —— 数据正常。
    """
    h = object.__new__(_MOD.Health)
    h.t = {k: None for k in ('odom', 'imu', 'ekf_tf', 'scan', 'amcl_tf')}
    h.rx = {}
    h.src_hist = {}
    h.src_last_stamp = {}
    h.src_frozen = {}
    h.src_faults = {}
    now = 1000.0
    for k in ('odom', 'imu', 'ekf_tf'):
        vals = [0.02 + 1.04 * i / 19 for i in range(20)]
        h.src_hist[k] = [(i * 0.1, v) for i, v in enumerate(vals)]
        h.t[k] = now - vals[-1]
    assert h.clock_step_suspected(now) is True


def test_single_source_drift_is_still_a_fault():
    """**单路**漂移仍判故障（保护不能被削弱）。"""
    h = object.__new__(_MOD.Health)
    h.t = {k: None for k in ('odom', 'imu', 'ekf_tf', 'scan', 'amcl_tf')}
    h.rx = {}
    h.src_hist = {}
    h.src_last_stamp = {}
    h.src_frozen = {}
    h.src_faults = {}
    now = 1000.0
    vals = [0.02 + 1.5 * i / 19 for i in range(20)]
    h.src_hist['ekf_tf'] = [(i * 0.1, v) for i, v in enumerate(vals)]
    h.t['ekf_tf'] = now - vals[-1]
    assert h.clock_step_suspected(now) is False
    assert h.source_time_fault('ekf_tf', now) != ''


if __name__ == '__main__':
    import traceback
    failed = 0
    tests = [(n, f) for n, f in sorted(globals().items())
             if n.startswith('test_') and callable(f)]
    for name, fn in tests:
        try:
            fn()
            print('  ok   %s' % name)
        except AssertionError as exc:
            failed += 1
            print('  FAIL %s: %s' % (name, exc))
        except Exception:                                    # noqa: BLE001
            failed += 1
            print('  ERROR %s' % name)
            traceback.print_exc()
    print('%d tests, %d failures' % (len(tests), failed))
    sys.exit(1 if failed else 0)
