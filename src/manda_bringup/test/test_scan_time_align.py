#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""扫描-位姿时间对齐的回归测试（2026-12-03）。

现场事故（14:50，航点 1/4）
==========================
剩余 1.85 m、车速 0.16 m/s 时，motion_guard 报：

    [BAD] 位姿质量（扫描-地图吻合） 中位残差 71 mm  <0.10m 占比 56.3%
    结论: AMCL 收敛到了错误位姿 …… 跑 tools/relocalize_by_scan.py --apply
    ⇒ 锁存 + PAUSE 导航栈 ⇒ Nav2 CANCELED ⇒ 整个 4 航点任务在第 1 点终止

而车停稳后同一位置：**中位残差 0 mm、贴合 90.8%** —— 定位本来就是对的。

原始日志核对（三段互相印证）
----------------------------
  ① cloud_to_scan 自报 input_age_max≈20 ms / convert≈10 ms / output_age≈20 ms
     ⇒ 点云 → /scan 这一段**没有**积压；
  ② 另起干净 Python 订阅者（depth=10）实测 /scan：stamp 龄期中位 8 ms、
     最大 32 ms、接收间隔 100 ms ⇒ 发布端与传输正常；
  ③ 但 motion_guard 自己"刚收到"的扫描 stamp 已 900~1000 ms 旧
     （同拍 receive_age 只有 2 ms）⇒ 积压在**本进程的 /scan 订阅队列**。

旧实现用「最新 TF」配「~1 s 前的扫描」：
    假残差 ≈ v·Δt = 0.16 m/s × 0.4~0.9 s = 64~144 mm
正好落进诊断投票（中位 > 60 mm 且 贴合 < 80%）⇒ 误判为定位故障。

本测试锁五件事
==============
  ① 位姿按**扫描采集时刻**取；拿不到该时刻的 TF 就放弃这一帧，
     **绝不**用最新位姿代替（任务书硬要求）；
  ② 三个时间量（数据龄期 / 接收间隔 / 对齐误差）分开归因，
     链路时延不得升级成"定位漂移"；
  ③ 未对齐的样本不参与位姿质量判定；
  ④ 真实定位异常仍被判出（对齐良好 + 位姿持续漂移 ⇒ BAD）；
  ⑤ 运动期间的对齐样本仍参与判定（不能因为"在动"就放弃检查）；
  外加：故障锁存后即使数据恢复也不得报 READY（保护不能被削弱）。
"""

import importlib.util
import math
import os

_ROOT = os.path.abspath(os.path.join(
    os.path.dirname(os.path.realpath(__file__)), '..', '..', '..'))
_WD = os.path.join(_ROOT, 'tools', 'localization_watchdog.py')


def _load():
    spec = importlib.util.spec_from_file_location('manda_wd_align', _WD)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_MOD = _load()
_WD_CLS = next(getattr(_MOD, n) for n in dir(_MOD) if n.startswith('Watchdog'))

compose_planar = _MOD.compose_planar
scan_timing_verdict = _MOD.scan_timing_verdict
ScanTiming = _MOD.ScanTiming


class _NS:
    def __init__(self, **kw):
        self.__dict__.update(kw)


def _q(yaw):
    return _NS(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def _tr(x, y, yaw):
    return _NS(transform=_NS(translation=_NS(x=x, y=y),
                             rotation=_q(yaw)))


class _Hist:
    """只绑定 _pose_stats / _pose_verdict 的轻量壳。"""

    def __init__(self):
        self.pose_hist = []

    def add(self, x, y, yaw, static, med=0.0, hit=0.90,
            aligned=True, align_ms=0.0):
        self.pose_hist.append(
            (0.0, med, hit, 0.02, x, y, yaw, static, aligned, align_ms))


def _hist():
    h = _Hist()
    h._pose_stats = _WD_CLS._pose_stats.__get__(h)
    h._pose_verdict = _WD_CLS._pose_verdict.__get__(h)
    return h


# ================================================================
# 一、时间对齐的合成数学
# ================================================================

def test_compose_planar_equals_chain():
    """T_map_base = T_map_odom ∘ T_odom_base。"""
    x, y, yaw = compose_planar(10.0, 5.0, 0.0, 1.0, 0.0, 0.0)
    assert abs(x - 11.0) < 1e-9 and abs(y - 5.0) < 1e-9 and abs(yaw) < 1e-9
    # 父系转 90°：子系 +x 应变成 map 系的 +y
    x, y, yaw = compose_planar(0.0, 0.0, math.pi / 2, 1.0, 0.0, 0.0)
    assert abs(x) < 1e-9 and abs(y - 1.0) < 1e-9
    assert abs(yaw - math.pi / 2) < 1e-9


# ================================================================
# 二、三个时间量分开归因
# ================================================================

def test_backlog_is_labelled_data_lag_not_localization_error():
    """到达就旧 0.9 s、但位姿已按扫描时刻对齐 ⇒ 只告警，不是定位故障。"""
    tag, why = scan_timing_verdict(0.90, 0.10, 0.0)
    assert tag == 'data_lag', (tag, why)


def test_receive_gap_is_labelled_separately_from_data_lag():
    """本进程自己卡住（接收间隔超限）必须与"数据本身晚到"区分开。"""
    tag, why = scan_timing_verdict(0.05, 2.4, 0.0)
    assert tag == 'recv_gap', (tag, why)


def test_unaligned_sample_is_refused_before_anything_else():
    tag, why = scan_timing_verdict(0.02, 0.10, None)
    assert tag == 'unaligned', (tag, why)
    tag, why = scan_timing_verdict(0.02, 0.10, 900.0)
    assert tag == 'unaligned', (tag, why)


def test_healthy_stream_is_ok():
    tag, why = scan_timing_verdict(0.02, 0.10, 0.0)
    assert tag == 'ok' and why == ''


def test_scan_timing_summary_keeps_three_metrics_apart():
    t = ScanTiming(window=5)
    for _ in range(5):
        t.observe(data_age=0.90, rx_interval=0.10, align_ms=0.0)
    s = t.summary()
    assert abs(s['data_age'] - 0.90) < 1e-9
    assert abs(s['rx_interval'] - 0.10) < 1e-9
    assert s['align_ms'] == 0.0
    assert t.verdict()[0] == 'data_lag'


# ================================================================
# 三、位姿必须按扫描时刻取：缺 TF 时禁止用最新位姿代替
# ================================================================

class _FakeTf:
    """按 (target, source) 给出结果；可以用 at 限定"只在某个时刻可用"。"""

    def __init__(self, table):
        self.table = table

    def lookup_transform(self, target, source, time, timeout=None):
        del timeout
        item = self.table.get((target, source))
        if item is None:
            raise RuntimeError('%s->%s 不存在' % (target, source))
        value, at = item
        if at is not None:
            stamp = getattr(time, 'nanoseconds', None)
            if stamp != at:
                raise RuntimeError(
                    'Lookup would require extrapolation at %s' % str(stamp))
        return value


def _wd(table, correction_age=0.3):
    w = object.__new__(_WD_CLS)
    w.tf = _FakeTf(table)
    w.h = _NS(age=lambda key: (correction_age
                               if key == 'amcl_tf' else 0.0))
    return w


SCAN_NS = 1_000_000_000


def test_pose_at_scan_prefers_exact_time():
    w = _wd({('map', 'base_footprint'): (_tr(1.0, 2.0, 0.1), SCAN_NS)})
    pose, mode, align_ms, why = w.pose_at_scan(SCAN_NS)
    assert why == ''
    assert mode == 'exact'
    assert align_ms == 0.0
    assert abs(pose[0] - 1.0) < 1e-9 and abs(pose[1] - 2.0) < 1e-9


def test_pose_at_scan_refuses_latest_when_scan_time_tf_missing():
    """★ 硬要求：扫描时刻没有 TF ⇒ 返回 None，不得回退到最新位姿。"""
    table = {
        # 整链只在"最新时刻"可用（AMCL 前推 transform_tolerance 的真实形态）
        ('map', 'base_footprint'): (_tr(9.0, 9.0, 0.0), -1),
        # odom→base 在任何时刻都拿不到（EKF 真的没有该时刻的数据）
        ('odom_combined', 'base_footprint'): (_tr(0.0, 0.0, 0.0), -2),
    }
    w = _wd(table)
    pose, mode, align_ms, why = w.pose_at_scan(SCAN_NS)
    assert pose is None and mode == ''
    assert align_ms is None
    assert 'odom_combined' in why and '不使用最新位姿代替' in why


def test_pose_at_scan_splits_odom_exactly_and_reports_correction_age():
    """AMCL 前推时间戳导致整链无法按时刻查 ⇒ 分解：odom 严格按时刻。"""
    table = {
        ('map', 'base_footprint'): (_tr(9.0, 9.0, 0.0), -1),      # 只有最新
        ('odom_combined', 'base_footprint'): (_tr(1.0, 0.0, 0.0),
                                             SCAN_NS),
        ('map', 'odom_combined'): (_tr(10.0, 3.0, 0.0), None),
    }
    w = _wd(table, correction_age=0.4)
    pose, mode, align_ms, why = w.pose_at_scan(SCAN_NS)
    assert why == ''
    assert mode == 'split'
    assert align_ms == 0.0                     # 运动项严格对齐
    assert abs(w.pose_correction_age_ms - 400.0) < 1e-6
    assert abs(pose[0] - 11.0) < 1e-9 and abs(pose[1] - 3.0) < 1e-9


def test_pose_at_scan_gives_up_when_correction_is_stale():
    table = {
        ('odom_combined', 'base_footprint'): (_tr(0.0, 0.0, 0.0), SCAN_NS),
        ('map', 'odom_combined'): (_tr(0.0, 0.0, 0.0), None),
    }
    w = _wd(table, correction_age=30.0)
    pose, mode, align_ms, why = w.pose_at_scan(SCAN_NS)
    assert pose is None and mode == '' and align_ms is None
    assert '修正项' in why


def test_pose_at_scan_gives_up_when_correction_never_arrived():
    table = {
        ('odom_combined', 'base_footprint'): (_tr(0.0, 0.0, 0.0), SCAN_NS),
        ('map', 'odom_combined'): (_tr(0.0, 0.0, 0.0), None),
    }
    w = _wd(table, correction_age=None)
    pose, _mode, _align, why = w.pose_at_scan(SCAN_NS)
    assert pose is None and '尚未收到' in why


# ================================================================
# 四、未对齐样本不投票；对齐样本（含运动中）照常判定
# ================================================================

def test_unaligned_samples_never_produce_a_verdict():
    h = _hist()
    for i in range(5):
        h.add(0.0, 0.0, 0.0, True, med=0.30, hit=0.10, aligned=False)
    assert h._pose_stats() is None
    assert h._pose_verdict() is None


def test_old_latest_pose_sample_can_no_longer_latch():
    """复刻 14:50：链路时延造成的 71 mm 残差，对齐后不再判 BAD。"""
    h = _hist()
    # 旧实现会拿到的样本（未对齐，残差被车速放大）
    for i in range(3):
        h.add(0.0, 0.0, 0.0, False, med=0.071, hit=0.563, aligned=False)
    # 对齐后的真实残差（车停稳时实测 0 mm / 90.8%）
    for i in range(3):
        h.add(0.0, 0.0, 0.0, True, med=0.0, hit=0.908)
    st = h._pose_stats()
    assert st['n_basis'] == 3 and st['n_aligned'] == 3
    assert abs(st['median']) < 1e-9
    assert h._pose_verdict()[2] is False


def test_motion_samples_are_still_judged_when_aligned():
    """运动期间不能因为"在动"就放弃定位质量检查。"""
    h = _hist()
    for i in range(4):
        h.add(0.10 * i, 0.0, 0.0, False, med=0.15, hit=0.45)
    verdict = h._pose_verdict()
    assert verdict is not None
    assert verdict[2] is True, verdict


def test_real_localization_drift_is_still_detected():
    """对齐良好 + 长时间无运动 + 位姿缓慢漂移 ⇒ 真实定位异常。"""
    h = _hist()
    for i in range(5):
        h.add(0.05 * i, 0.0, 0.0, True, med=0.02, hit=0.88)
    verdict = h._pose_verdict()
    assert verdict[2] is True
    assert '漂移' in verdict[3]


def test_yaw_drift_is_still_detected():
    h = _hist()
    for i in range(5):
        h.add(0.0, 0.0, math.radians(4.0) * i, True, med=0.02, hit=0.88)
    verdict = h._pose_verdict()
    assert verdict[2] is True
    assert '航向漂移' in verdict[3]


# ================================================================
# 五、故障锁存：数据恢复也不得放行
# ================================================================

class _Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg.data)

    @property
    def last(self):
        return self.msgs[-1] if self.msgs else None


def _latched_guard():
    g = object.__new__(_WD_CLS)
    g.guard_ready_pub = None
    g.guard_status_pub = _Pub()
    g.fault_latched = True
    g.fault_first_reason = '位姿质量：多帧扫描-地图不吻合'
    g.guard_armed = True
    g._publish_guard_ready = lambda ready: None
    return g


def test_latched_guard_never_reports_ready_even_when_healthy():
    g = _latched_guard()
    # 调用方误传 ready=True（传感器确实恢复了）
    g._publish_guard_state(True, None)
    assert g.guard_status_pub.last.startswith('FAULT_LATCHED')


def test_latched_guard_keeps_pause_while_a_node_is_alive():
    g = object.__new__(_WD_CLS)
    g.fault_latched = True
    g.guard_period = 5.0
    g.guard_command = 'pause'
    g.last_guard = 0.0
    g.latch_actions = 0
    g.latch_last_probe = 1e9
    g.nav_live_nodes = 1              # 还有 active 节点
    g.nav_confirmed_inactive = False
    g._cancel_all_goals = lambda: 2
    fired = []
    g._request_navigation_stop = lambda: fired.append(True) or object()
    g._refresh_nav_liveness = lambda: None
    logs = []
    g.get_logger = lambda: type('L', (), {
        'error': lambda _s, m: logs.append(m)})()
    g._guard_hold_fault(100.0)
    assert fired, '仍有 active 节点时必须重申 PAUSE'
    assert any('重新请求 lifecycle' in m for m in logs), logs
