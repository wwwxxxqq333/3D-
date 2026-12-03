#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""定位准入判定的纯逻辑测试（2026-12-02）。

背景
====
本轮把导航准入从"中位残差<0.06 且 贴合>=80% 且 占据占比>=50%"三条硬阈值，
改成"逐帧硬门 + 多帧稳定性 + 多指标一致 + 明显错误一票否决"。

改判据必须可回归，否则只是把误拒绝换成了误放行。本测试直接对
`summarize_pose_frames()` / `decide_pose_admission()` 这两个纯函数喂
**已知正确 / 已知错误**的样本，锁定两类行为：

  · 单看某一项百分比不达标（例如地图稀疏导致占据占比 45%）
    ⇒ **不得**拒绝（减少误拒绝）；
  · 位姿整体错、车体压墙、静止漂移、残差明显偏大
    ⇒ **必须**拒绝（防止放行错误定位）。

样本取自现场实测量级：
  正确位姿   中位 0.026 m / 贴合 84.6% / 占据占比 59% / 图外 7.1%
  错误位姿   中位 0.150 m / 贴合 34.4% / 图外 28.9%  （2026-12-01 事故）
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)),
                                '..', 'scripts'))

import manda_3d_gate as G  # noqa: E402


def frame(x, y, yaw_deg, median, hit, corners=0, n_valid=710, n_occ=420,
          out_ratio=0.07):
    return {
        'pose': (x, y, yaw_deg),
        'all_median': median,
        'all_hit_tol_ratio': hit,
        'corners_in_wall': corners,
        'n_valid': n_valid,
        'n_occupied': n_occ,
        'n_out_of_map': int(n_valid * out_ratio),
    }


def same(n, **kw):
    return [frame(**kw) for _ in range(n)]


def verdict(frames):
    return G.decide_pose_admission(G.summarize_pose_frames(frames))


# ---------------------------------------------------------------- 必须通过
def test_good_pose_passes():
    v = verdict(same(5, x=0.037, y=0.033, yaw_deg=1.9, median=0.026, hit=0.846))
    assert v['ok'], v['reason']
    assert v['indicators_bad'] == 0


def test_sparse_map_low_occupancy_alone_does_not_reject():
    """已知占据占比 42%（<50%）但其它都正常 ⇒ 只算 1 项诊断，仍通过。

    这是本轮的核心诉求：地图稀疏本身不是"定位不可信"。
    """
    v = verdict(same(5, x=1.0, y=-2.0, yaw_deg=30.0, median=0.030, hit=0.84,
                     n_valid=700, n_occ=294))
    assert v['indicators_bad'] == 1, v['diagnostics']
    assert v['ok'], v['reason']


def test_slightly_low_hit_ratio_alone_does_not_reject():
    """贴合率 76%（<80%）但残差与稳定性正常 ⇒ 仍通过。"""
    v = verdict(same(5, x=0.0, y=0.0, yaw_deg=0.0, median=0.035, hit=0.76,
                     n_occ=500))
    assert v['indicators_bad'] == 1
    assert v['ok'], v['reason']


def test_small_jitter_passes():
    """正常 AMCL 抖动（<0.1 m / <6°）不得判为不稳定。"""
    frames = [frame(0.0 + 0.02 * i, 0.01 * i, 1.0 * i, 0.03, 0.86)
              for i in range(5)]
    v = verdict(frames)
    assert v['ok'], v['reason']


# ---------------------------------------------------------------- 必须拒绝
def test_wrong_pose_is_rejected():
    """2026-12-01 事故位姿：中位 0.150 m / 贴合 34% ⇒ 必须拒绝。"""
    v = verdict(same(5, x=-1.324, y=-0.232, yaw_deg=-10.3, median=0.150,
                     hit=0.344, n_occ=84, out_ratio=0.289))
    assert not v['ok']
    assert v['reject_signals'], v['reason']


def test_two_indicators_bad_is_rejected():
    """两个诊断指标同时不达标（贴合 70% + 占据 40%）⇒ 拒绝。"""
    v = verdict(same(5, x=0.2, y=0.0, yaw_deg=0.0, median=0.050, hit=0.70,
                     n_occ=280))
    assert v['indicators_bad'] >= 2
    assert not v['ok'], v['reason']


def test_corner_in_wall_is_rejected():
    """车体角点落在占据格内 ⇒ 物理不可能位置，必须拒绝。"""
    v = verdict(same(5, x=0.0, y=0.0, yaw_deg=0.0, median=0.02, hit=0.90,
                     corners=1))
    assert not v['ok']
    assert any('角' in h for h in v['hard'])


def test_static_drift_is_rejected():
    """静止采样期间位姿漂移 0.2 m ⇒ AMCL 未收敛，拒绝。"""
    frames = [frame(0.05 * i, 0.0, 0.0, 0.03, 0.86) for i in range(5)]
    v = verdict(frames)
    assert not v['ok']
    assert any('漂移' in h for h in v['hard'])


def test_yaw_drift_is_rejected():
    """静止采样期间航向漂移 12° ⇒ 拒绝。"""
    frames = [frame(0.0, 0.0, 3.0 * i, 0.03, 0.86) for i in range(5)]
    v = verdict(frames)
    assert not v['ok']
    assert any('航向' in h for h in v['hard'])


def test_too_few_rays_is_rejected():
    v = verdict(same(5, x=0.0, y=0.0, yaw_deg=0.0, median=0.02, hit=0.90,
                     n_valid=20, n_occ=12))
    assert not v['ok']


def test_no_overlap_with_map_is_rejected():
    """落在已知占据格的射线只有 5 条 ⇒ 与地图没有实质重叠，拒绝。"""
    v = verdict(same(5, x=0.0, y=0.0, yaw_deg=0.0, median=0.02, hit=0.90,
                     n_occ=5))
    assert not v['ok']


def test_frames_with_errors_only_is_rejected():
    v = verdict([{'error': 'TF map->laser_link 在该帧时刻不可达'} for _ in range(5)])
    assert not v['ok']
    assert v['hard']


# ---------------------------------------------------------------- 统计细节
def test_yaw_span_handles_pi_wrap():
    """±180° 附近的航向极差必须按圆周算，不能算成 359°。"""
    frames = []
    for yaw in (179.0, -179.5, 180.0, -180.0, 179.5):
        frames.append(frame(0.0, 0.0, yaw, 0.03, 0.86))
    v = verdict(frames)
    assert v['ok'], v['reason']


def test_median_is_robust_to_one_spike():
    """5 帧里 1 帧残差偏大：中位数不应被单帧尖峰带偏。"""
    frames = [frame(0.0, 0.0, 0.0, 0.03, 0.86) for _ in range(4)]
    frames.append(frame(0.0, 0.0, 0.0, 0.30, 0.20))
    st = G.summarize_pose_frames(frames)
    assert abs(st['median_residual'] - 0.03) < 1e-9
    assert abs(st['max_residual'] - 0.30) < 1e-9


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
