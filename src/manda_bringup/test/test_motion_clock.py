#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""motion_guard 运动区间 / 旋转反馈的回归测试（2026-12-02 第二轮）。

现场事故（18:34）
================
目标 (1.263, 2.309) yaw 85.24°：
  · 18:34:38 航点器按“XY≤10cm 且 |yaw|>3° + 亚下限圆弧”提前接管；
  · 18:34:42→44 协调器用 0x04 原地转了约 14.5°；
  · 18:34:46 motion_guard 报
        [BAD] 位姿质量  中位残差 0 mm  <0.10m 占比 82.5%
                         [5帧 静止80% 漂移 0.014 m / 15.9°]
    ⇒ 锁存 → lifecycle PAUSE 整个导航栈；
  · 随后航点按 3cm 复测 3.3cm，发起蟹行微调，因局部代价图停发而失败。

根因不是“定位漂了”，而是**统计窗口把运动样本当成了静止样本**：
位姿采样 2 s 一次、旋转 2.3 s，采样恰好落在旋转结束后，
瞬时速度已经归零，但位姿已经转了 14.5°。

本测试锁四件事
==============
  ① 正常受控旋转（含旋转刚结束的 settling）不得判漂移；
  ② 真静止时的缓慢漂移/跳变必须判异常（保护不能被削弱）；
  ③ 已命令 0x04 但所有物理反馈都没有角速度 ⇒ 判“旋转反馈异常”，
     且不得把它当成 AMCL 漂移；
  ④ AMCL 在运动收尾时的一次性修正跳变 → 重新采样，不计入静止漂移。
"""

import importlib.util
import math
import os

_ROOT = os.path.abspath(os.path.join(
    os.path.dirname(os.path.realpath(__file__)), '..', '..', '..'))
_WD = os.path.join(_ROOT, 'tools', 'localization_watchdog.py')


def _load():
    spec = importlib.util.spec_from_file_location('manda_wd_clock', _WD)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_MOD = _load()
MotionClock = _MOD.MotionClock
_WD_CLS = next(getattr(_MOD, n) for n in dir(_MOD) if n.startswith('Watchdog'))


class _Guard:
    """只绑定 _pose_stats / _pose_verdict 的轻量壳。"""

    def __init__(self):
        self.pose_hist = []

    def add(self, x, y, yaw, static, med=0.03, hit=0.87, out=0.03,
            aligned=True, align_ms=0.0):
        self.pose_hist.append((0.0, med, hit, out, x, y, yaw, static,
                               aligned, align_ms))


def _g():
    g = _Guard()
    g._pose_stats = _WD_CLS._pose_stats.__get__(g)
    g._pose_verdict = _WD_CLS._pose_verdict.__get__(g)
    return g


# ============================================================
# 一、MotionClock 区间语义
# ============================================================

def test_controlled_rotation_marks_motion_then_settles():
    """0x04 旋转期间必须是“运动中”，结束后要等 settle 才恢复静止。"""
    c = MotionClock(settle_sec=1.0, source_max_age=0.6)
    # 0.0~2.3 s 旋转：odom/imu/ekf 都看到 0.14 rad/s
    t = 0.0
    c.note_rotation_active(t, True)
    while t <= 2.3:
        c.observe(t, 'odom', 0.0, 0.14)
        c.observe(t, 'imu', 0.0, 0.14)
        c.observe(t, 'ekf', 0.0, 0.14)
        assert c.static_at(t) is False
        t += 0.1
    # 立刻停：settle 内不得算静止
    c.note_rotation_active(2.4, False)
    for tt in (2.4, 2.6, 3.0, 3.2):
        c.observe(tt, 'odom', 0.0, 0.0)
        c.observe(tt, 'imu', 0.0, 0.0)
        c.observe(tt, 'ekf', 0.0, 0.0)
        assert c.static_at(tt) is False, tt
    # 安鲁时长达到 settle 且持续安静 ⇒ 恢复静止（此处 2.3→3.4 已 >1.0 s）
    c.observe(3.6, 'odom', 0.0, 0.0)
    c.observe(3.6, 'imu', 0.0, 0.0)
    c.observe(3.6, 'ekf', 0.0, 0.0)
    assert c.static_at(3.6) is True


def test_sample_right_after_rotation_is_not_static():
    """正是 18:34 的形态：采样落在旋转结束后第一帧。"""
    c = MotionClock(settle_sec=1.0, source_max_age=0.6)
    c.note_rotation_active(0.0, True)
    for t, w in ((0.0, 0.14), (0.5, 0.14), (1.0, 0.14), (1.5, 0.14),
                 (2.0, 0.14), (2.3, 0.0)):
        c.observe(t, 'odom', 0.0, w)
    c.note_rotation_active(2.3, False)
    # 2.4 s 的样本：瞬时速度 0，但 0.1 s 前还在转
    c.observe(2.4, 'odom', 0.0, 0.0)
    assert c.static_at(2.4) is False
    # 位姿已经转了 14.5° 也不能当“静止漂移”
    g = _g()
    for i in range(5):
        g.add(0.0, 0.0, math.radians(14.5 * i / 4), False)
    assert not g._pose_verdict()[2]


def test_no_motion_data_is_unknown():
    c = MotionClock()
    assert c.static_at(10.0) is None


def test_long_quiet_then_creep_is_real_drift():
    """真静止：连续安静 10 s，位姿缓慢漂 0.25 m / 8° ⇒ 必须 BAD。"""
    g = _g()
    for i in range(5):
        g.add(0.0625 * i, 0.0, math.radians(2 * i), True)
    ok, frac, bad, why, st = g._pose_verdict()
    assert bad, why
    assert '漂移' in why


def test_single_jump_without_recent_motion_is_bad():
    """没有近期运动却突然跳 15° ⇒ 这是真定位跳变，不能豁免。"""
    g = _g()
    g.add(0.0, 0.0, 0.0, True)
    g.add(0.0, 0.0, 0.0, True)
    g.add(0.0, 0.0, math.radians(15.0), True)
    ok, frac, bad, why, st = g._pose_verdict()
    assert bad, why


# ============================================================
# 二、旋转反馈异常（不是 AMCL 漂移）
# ============================================================

def test_rotation_feedback_missing_detected():
    """已命令 0x04 3 s，但 odom/imu/ekf 一直 0 ⇒ 判反馈异常。"""
    c = MotionClock(settle_sec=1.0)
    t = 0.0
    c.note_rotation_active(t, True)
    while t <= 3.0:
        c.observe(t, 'odom', 0.0, 0.0)
        c.observe(t, 'imu', 0.0, 0.0)
        c.observe(t, 'ekf', 0.0, 0.0)
        t += 0.1
    assert c.rotation_feedback_missing(3.0), \
        '命令 0x04 超时且无任何物理反馈 ⇒ 必须识别为反馈异常'
    # 该帧必须“无法判断”，绝不能被拿去算静止漂移
    assert c.static_at(3.0) is None


def test_rotation_feedback_present_is_not_anomaly():
    c = MotionClock(settle_sec=1.0)
    t = 0.0
    c.note_rotation_active(t, True)
    while t <= 3.0:
        c.observe(t, 'odom', 0.0, 0.14)
        c.observe(t, 'imu', 0.0, 0.14)
        c.observe(t, 'ekf', 0.0, 0.14)
        t += 0.1
    assert not c.rotation_feedback_missing(3.0)


def test_rotation_anomaly_not_blamed_on_amcl():
    """旋转反馈异常时，样本设为未知 ⇒ 不得产出“AMCL 漂移”结论。"""
    g = _g()
    for i in range(5):
        g.add(0.0, 0.0, math.radians(4.0 * i), None)
    ok, frac, bad, why, st = g._pose_verdict()
    assert not bad, why
    assert st['xy_span'] is None and st['yaw_span'] is None


# ============================================================
# 三、运动后一次性修正（AMCL 收尾跳变）⇒ 重新采样
# ============================================================

def test_post_motion_jump_resample_excludes_correction():
    """运动刚结束的一次性跳变：本轮样本不算静止 ⇒ 不进入漂移窗口。

    这里直接验证 _pose_stats 的“尾部连续静止”语义：
    跳变样本 static=False，之前的静止样本不会被跨越拼接。
    """
    g = _g()
    g.add(0.0, 0.0, 0.0, True)
    g.add(0.0, 0.0, 0.0, True)
    g.add(0.0, 0.0, math.radians(15.9), False)   # 运动后修正 → 重新采样
    g.add(0.0, 0.0, math.radians(15.9), True)
    ok, frac, bad, why, st = g._pose_verdict()
    assert not bad, why
    assert st['n_static'] == 1, st
    assert st['yaw_span'] is None, st


def test_after_resample_new_drift_is_still_caught():
    """重新采样后若真的持续漂移，仍必须判 BAD（不能变成永久豁免）。"""
    g = _g()
    g.add(0.0, 0.0, 0.0, False)                  # 运动
    g.add(0.0, 0.0, math.radians(15.9), False)   # 修正跳变
    for i in range(3):
        g.add(0.05 * i, 0.0, math.radians(15.9 + 5 * i), True)
    ok, frac, bad, why, st = g._pose_verdict()
    assert bad, why
    assert '漂移' in why


# ============================================================
# 四、统计口径：未对齐样本不得污染残差/贴合率
#    ★ 2026-12-03 修正：以前是"只用静止样本"，现在改为"只用**已按扫描
#      时刻对齐**的样本"—— 运动中只要位姿已对齐，定位质量仍要检查。
# ============================================================

def test_unaligned_samples_never_pollute_residual():
    g = _g()
    # 未对齐（旧实现用"最新位姿"配历史扫描）⇒ 残差被车速放大
    g.add(0.0, 0.0, 0.0, False, med=0.40, hit=0.30, out=0.30, aligned=False)
    g.add(0.0, 0.0, 0.0, False, med=0.40, hit=0.30, out=0.30, aligned=False)
    for _ in range(3):
        g.add(0.0, 0.0, 0.0, True, med=0.02, hit=0.90, out=0.02)
    ok, frac, bad, why, st = g._pose_verdict()
    assert st['basis'] == 'aligned'
    assert st['n_basis'] == 3
    assert ok < 0.10 and frac > 0.80
    assert not bad, why


def test_aligned_motion_samples_are_still_judged():
    """运动期间的对齐样本仍参与判定（不能因为"在动"就放弃检查）。"""
    g = _g()
    for i in range(4):
        g.add(0.10 * i, 0.0, 0.0, False, med=0.15, hit=0.45)
    ok, frac, bad, why, st = g._pose_verdict()
    assert bad, why


if __name__ == '__main__':
    import sys
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith('test_') and callable(fn):
            try:
                fn()
                print('  [PASS] %s' % name)
            except AssertionError as e:      # noqa: BLE001
                failed += 1
                print('  [FAIL] %s: %s' % (name, e))
    sys.exit(1 if failed else 0)
