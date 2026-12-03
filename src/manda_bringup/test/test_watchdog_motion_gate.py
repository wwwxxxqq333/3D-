#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""motion_guard 位姿质量：静止稳定性不得误触发（2026-12-02）。

为什么必须锁这条
================
`tools/localization_watchdog.py` 的位姿质量段有一个"静止稳定性"判据
（窗口内位姿漂移 > 0.10 m 或 > 6° ⇒ BAD）。一旦误触发，
motion_guard 会撤销运动许可并经 lifecycle manager PAUSE 整个导航栈，
真机表现为"车突然停住且再也发不出目标"。所以必须证明：

  · 正常行驶    ⇒ 不判漂移（位移本来就该变）
  · 原地旋转    ⇒ 不判漂移（平移≈0，但航向在变）
  · 旋转刚结束  ⇒ 静止样本不足时不判
  · 运动状态未知 ⇒ 不判（宁可漏判也不误停）
  · 真静止漂移  ⇒ 必须判 BAD
  · 真错位      ⇒ 必须判 BAD（残差/贴合率）

历史缺陷（本轮修掉）
====================
原实现只用 EKF TF 的**平移**速度判"是否静止"。原地旋转（0x04）时
平移≈0 ⇒ 被判成静止 ⇒ 0.20 rad/s × 8 s 窗口 = 91.7° >> 6° 阈值
⇒ 每次 MandaSafeRotate 都误报 BAD。修法：同时看角速度
（/odom_wheel 的 wz 与 EKF 输出的偏航角速度），并且只对
"连续静止样本"计算漂移。
"""

import importlib.util
import math
import os
import sys

_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)),
                                     '..', '..', '..'))
_WD = os.path.join(_ROOT, 'tools', 'localization_watchdog.py')


def _load():
    spec = importlib.util.spec_from_file_location('manda_wd_motion', _WD)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_MOD = _load()
_WD_CLS = next(getattr(_MOD, n) for n in dir(_MOD) if n.startswith('Watchdog'))


class _Guard:
    """只拿到 _pose_stats / _pose_verdict 两个纯方法的轻量壳。"""

    def __init__(self):
        self.pose_hist = []
        self.h = type('H', (), {'motion_estimate': lambda _self: None})()

    def add(self, x, y, yaw, static, med=0.03, hit=0.87, out=0.03):
        self.pose_hist.append((0.0, med, hit, out, x, y, yaw, static))


def _g():
    """构造带 _pose_stats/_pose_verdict 绑定的壳（绑定到类方法，供内部互相调用）。"""
    g = _Guard()
    g._pose_stats = _WD_CLS._pose_stats.__get__(g)
    g._pose_verdict = _WD_CLS._pose_verdict.__get__(g)
    return g


def _win(g, n, fn):
    for i in range(n):
        g.add(*fn(i))


# ------------------------------------------------------------ 不得误报
def test_driving_does_not_trigger():
    g = _g()
    _win(g, 5, lambda i: (0.15 * i, 0.0, 0.0, False))
    assert not g._pose_verdict()[2], g._pose_verdict()[3]


def test_rotation_92deg_does_not_trigger():
    """0x04 原地旋转 92°（0.2 rad/s × 8 s）不得判为漂移。"""
    g = _g()
    _win(g, 5, lambda i: (0.0, 0.0, math.radians(23 * i), False))
    assert not g._pose_verdict()[2], g._pose_verdict()[3]


def test_rotation_10deg_does_not_trigger():
    g = _g()
    _win(g, 5, lambda i: (0.0, 0.0, math.radians(2.5 * i), False))
    assert not g._pose_verdict()[2], g._pose_verdict()[3]


def test_just_after_rotation_not_enough_static_samples():
    """旋转刚结束，窗口里只有 2 帧静止 ⇒ 不判漂移。"""
    g = _g()
    g.add(0.0, 0.0, 0.0, False)
    g.add(0.0, 0.0, math.radians(60), False)
    g.add(0.0, 0.0, math.radians(60), True)
    g.add(0.0, 0.0, math.radians(60), True)
    assert not g._pose_verdict()[2], g._pose_verdict()[3]


def test_unknown_motion_does_not_trigger():
    """odom/EKF 都不新鲜 ⇒ 运动状态未知 ⇒ 不判漂移（另行由新鲜度检查报）。"""
    g = _g()
    _win(g, 5, lambda i: (0.07 * i, 0.0, 0.0, None))
    assert not g._pose_verdict()[2], g._pose_verdict()[3]


def test_normal_jitter_does_not_trigger():
    g = _g()
    _win(g, 5, lambda i: (0.005 * i, 0.0, math.radians(0.5 * i), True))
    assert not g._pose_verdict()[2], g._pose_verdict()[3]


# ------------------------------------------------------------ 必须判 BAD
def test_real_static_drift_is_bad():
    """真静止但 AMCL 漂 0.25 m / 8° ⇒ 必须 BAD。"""
    g = _g()
    _win(g, 5, lambda i: (0.0625 * i, 0.0, math.radians(2 * i), True))
    v = g._pose_verdict()
    assert v[2], '应判 BAD'
    assert '漂移' in v[3]


def test_wrong_pose_is_bad():
    """残差 0.150 m / 贴合 34% ⇒ 必须 BAD。"""
    g = _g()
    for i in range(5):
        g.add(0.0, 0.0, 0.0, True, med=0.15, hit=0.34)
    v = g._pose_verdict()
    assert v[2], '应判 BAD'


def test_yaw_span_is_full_width():
    """±180° 附近的全宽极差必须是 1.5°（不是 359.5°，也不是 0.75°）。

    样本：179.0 / -179.5 / 180.0 / -180.0 / 179.5（度）
    按圆周展开相当于 179.0 与 180.5 两端的差 ⇒ 1.5°
    """
    g = _g()
    for yaw in (179.0, -179.5, 180.0, -180.0, 179.5):
        g.add(0.0, 0.0, math.radians(yaw), True)
    st = g._pose_stats()
    assert abs(math.degrees(st['yaw_span']) - 1.5) < 0.2, st['yaw_span']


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
