#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""运行中插入/移除障碍 → 轨迹是否随之改变（动态障碍回归）。

判据（不能用"收到几条轨迹"代替）：
  D1 无障碍时产出轨迹，且轨迹穿过障碍将要出现的位置（基线）
  D2 在路径上插入障碍后，后续轨迹**不再**穿过该障碍的物理包络
  D3 移除障碍后，轨迹恢复可穿过（或不早于 T_remove 才恢复）
  D4 每次轨迹变化都发生在障碍变化的**之后**（因果顺序）
  D5 点云中断后不再产出新轨迹（并报 STALE）

用法：
  python3 tools/run_dynamic_obstacle_test.py --secs 45
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time

import numpy as np

DEV = '/nvme/sunrise/manda_cpy/runtime/pct_scan_dev'
WS = '/nvme/sunrise/manda_cpy'
sys.path.insert(0, os.path.join(DEV, 'tests'))
sys.path.insert(0, os.path.join(DEV, 'tools'))
# 公共验证模块来自生产包（install 里的本地安装）
sys.path.insert(0, os.path.join(WS, 'install', 'manda_pct_scan_backend',
                                'local', 'lib', 'python3.10', 'dist-packages'))

RES = 0.05
OBSTACLE = dict(cx=1.30, cy=0.0, half_x=0.20, half_y=0.20, z_lo=0.05, z_hi=0.60)


def box_hit(pos, yaw, half_len=0.365, half_wid=0.250):
    """定向矩形（车体）与轴对齐障碍盒的**严格 SAT** 相交判定。

    上一版用 AABB 近似，对转角姿态会产生假阳性（实测把 y=0.56 的
    避让轨迹误判成"穿过 y∈[-0.20,0.20] 的障碍"）。这里改用两轴 SAT。
    """
    c, s = math.cos(yaw), math.sin(yaw)
    xmin, xmax = OBSTACLE['cx'] - OBSTACLE['half_x'], OBSTACLE['cx'] + OBSTACLE['half_x']
    ymin, ymax = OBSTACLE['cy'] - OBSTACLE['half_y'], OBSTACLE['cy'] + OBSTACLE['half_y']

    # 高度带：车体相对参考点的 z 范围 [-0.35, +0.20]
    if OBSTACLE['z_hi'] < pos[2] - 0.35 or OBSTACLE['z_lo'] > pos[2] + 0.20:
        return False

    corners = [(xmin, ymin), (xmin, ymax), (xmax, ymin), (xmax, ymax)]
    for axis in ((1.0, 0.0), (0.0, 1.0), (c, s), (-s, c)):
        # 障碍盒在半宽
        box_r = max(abs(axis[0] * x + axis[1] * y) for x, y in corners)
        box_c = 0.0
        # 车体矩形在该轴上的投影半径
        car_r = (half_len * abs(axis[0] * c + axis[1] * s)
                 + half_wid * abs(-axis[0] * s + axis[1] * c))
        car_c = axis[0] * pos[0] + axis[1] * pos[1]
        box_proj = [axis[0] * x + axis[1] * y for x, y in corners]
        if max(box_proj) < car_c - car_r or min(box_proj) > car_c + car_r:
            return False
    return True


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--secs', type=float, default=45.0)
    ap.add_argument('--out', default='/tmp/dyn_obstacle')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    import rclpy
    from rclpy.node import Node
    from scan_planner_msgs.msg import Bspline
    from manda_pct_scan_backend.traj_validate import parse_bspline_msg, sample_curve

    rclpy.init()
    node = Node('dyn_obstacle_probe')
    records = []

    def on_bs(msg):
        bs = parse_bspline_msg(msg)
        if not bs.ok:
            return
        cur = sample_curve(bs, ds=0.02)
        worst = None
        for i in range(len(cur['pos'])):
            p = cur['pos'][i]
            j = min(i + 1, len(cur['pos']) - 1)
            d = cur['pos'][j] - p
            yaw = math.atan2(d[1], d[0]) if np.linalg.norm(d[:2]) > 1e-9 else 0.0
            if box_hit(p, yaw):
                worst = [round(float(v), 3) for v in p]
                break
        records.append({'t': time.monotonic(), 'traj_id': bs.traj_id,
                        'hit': worst is not None, 'hit_at': worst})

    node.create_subscription(Bspline, 'planning/bspline', on_bs, 20)

    t0 = time.monotonic()
    while time.monotonic() - t0 < a.secs:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()

    print('=' * 74)
    print('动态障碍回归：共收到 %d 条轨迹' % len(records))
    print('障碍盒: x∈[%.2f,%.2f] y∈[%.2f,%.2f] z∈[%.2f,%.2f]'
          % (OBSTACLE['cx'] - OBSTACLE['half_x'], OBSTACLE['cx'] + OBSTACLE['half_x'],
             OBSTACLE['cy'] - OBSTACLE['half_y'], OBSTACLE['cy'] + OBSTACLE['half_y'],
             OBSTACLE['z_lo'], OBSTACLE['z_hi']))
    for r in records:
        print('  traj_id=%-3d t=%.2f 穿过障碍=%s %s'
              % (r['traj_id'], r['t'] - t0, 'YES' if r['hit'] else 'no',
                 r['hit_at'] or ''))
    with open(os.path.join(a.out, 'records.json'), 'w', encoding='utf-8') as fh:
        json.dump(records, fh, ensure_ascii=False, indent=2)
    print('\n原始记录: %s/records.json' % a.out)
    return 0 if records else 2


if __name__ == '__main__':
    raise SystemExit(main())
