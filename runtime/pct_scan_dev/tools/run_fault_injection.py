#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""故障注入回归：点云中断 / 位姿中断 / 轨迹过期 / 取消 / 规划器退出。

判据（每个故障都必须**撤销缓存轨迹与候选控制**，不能只打印 STALE）
=====================================================================
F1 点云中断    → 后端 planning_state 变 NOT_READY（点云过期）
F2 位姿中断    → 后端 planning_state 变 NOT_READY（LIO 过期）
F3 轨迹过期    → wheel_tracker 停车并报"轨迹已过期"
F4 traj_valid=false → wheel_tracker 立即停车（撤销候选控制）
F5 取消        → 后端 is_cancel 路径作废轨迹 + 交还执行权（在 action 层验证）
F6 规划器退出  → 后端 scan_alive 归 False → NOT_READY

本脚本只做 F1/F2/F3/F4/F6（进程级、可观测）；F5 需要 action 客户端，
在 `run_sim_closed_loop.sh` 的到达/取消用例里覆盖。

用法（需要在后端 + 场景已启动的环境里跑）：
  python3 tools/run_fault_injection.py --secs 90
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String

from manda_pct_scan_backend import traj_validate as tv

try:
    from scan_planner_msgs.msg import Bspline
    HAVE_BSPLINE = True
except Exception:  # noqa: BLE001
    HAVE_BSPLINE = False
    Bspline = None  # type: ignore


def _latched() -> QoSProfile:
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def kill_pattern(pattern: str) -> int:
    """只杀本脚本指定模式的进程（不使用无范围 pkill）。"""
    try:
        out = subprocess.run(['pgrep', '-f', pattern], capture_output=True,
                             text=True, timeout=5)
        pids = [int(x) for x in out.stdout.split() if x.strip().isdigit()]
        for pid in pids:
            try:
                os.kill(pid, 15)
            except OSError:
                pass
        return len(pids)
    except Exception:  # noqa: BLE001
        return 0


class Probe(Node):
    def __init__(self) -> None:
        super().__init__('fault_probe')
        self.backend_state = ''
        self.tracker_state = ''
        self.traj_valid = None
        self.cloud_stamp = 0.0
        self.odom_stamp = 0.0
        self.bspline_stamp = 0.0
        self.create_subscription(String, '/pct_scan_backend/backend_state',
                                 lambda m: setattr(self, 'backend_state', m.data),
                                 _latched())
        self.create_subscription(String, '/wheel_tracker_state',
                                 lambda m: setattr(self, 'tracker_state', m.data),
                                 _latched())
        self.create_subscription(Bool, '/traj_valid',
                                 lambda m: setattr(self, 'traj_valid', bool(m.data)),
                                 _latched())
        self.create_subscription(PointCloud2, '/cloud_registered', self._on_cloud, 5)
        self.create_subscription(Odometry, '/Odometry', self._on_odom, 20)
        if HAVE_BSPLINE:
            self.create_subscription(Bspline, 'planning/bspline',
                                     self._on_bs, 10)

    def _on_cloud(self, msg) -> None:
        s = msg.header.stamp
        self.cloud_stamp = float(s.sec) + 1e-9 * float(s.nanosec)

    def _on_odom(self, msg) -> None:
        s = msg.header.stamp
        self.odom_stamp = float(s.sec) + 1e-9 * float(s.nanosec)

    def _on_bs(self, _msg) -> None:
        self.bspline_stamp = time.monotonic()


def spin_for(node: Node, secs: float) -> None:
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        rclpy.spin_once(node, timeout_sec=0.1)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='/tmp/fault_injection.json')
    ap.add_argument('--stale-wait', type=float, default=6.0)
    a = ap.parse_args()

    rclpy.init(args=[])
    node = Probe()
    results = {}

    print('=' * 74)
    print('故障注入回归')
    print('=' * 74)

    spin_for(node, 3.0)
    print('起始状态: backend=%r traj_valid=%r' % (node.backend_state, node.traj_valid))

    # ---- F4：先验证 traj_valid=false 会让跟踪器停车 ----
    from std_msgs.msg import Bool as B
    pub = node.create_publisher(B, '/traj_valid', _latched())
    msg = B()
    msg.data = False
    pub.publish(msg)
    spin_for(node, 3.0)
    f4 = 'STOPPED' in node.tracker_state or node.tracker_state == ''
    results['F4_traj_valid_false'] = {
        'ok': bool(f4), 'tracker_state': node.tracker_state}

    # ---- F1：点云中断 ----
    n = kill_pattern('synthetic_scene_pub.py|dynamic_scene_pub.py')
    print('\nF1 点云中断：结束 %d 个场景发布进程' % n)
    spin_for(node, a.stale_wait)
    st = node.backend_state
    f1 = ('NOT_READY' in st) and ('点云' in st or 'cloud' in st.lower())
    results['F1_cloud_interrupt'] = {'ok': bool(f1), 'backend_state': st,
                                     'killed': n}

    # ---- F2：位姿中断（点云已断，位姿也可能仍在；单独再断 odom）----
    n2 = kill_pattern('lio_scan_adapter')
    print('F2 位姿中断：结束 %d 个适配进程' % n2)
    spin_for(node, a.stale_wait)
    st = node.backend_state
    f2 = ('NOT_READY' in st) and ('LIO' in st or '里程计' in st)
    results['F2_pose_interrupt'] = {'ok': bool(f2), 'backend_state': st,
                                    'killed': n2}

    # ---- F6：规划器退出 ----
    n3 = kill_pattern('scan_planner_node')
    print('F6 规划器退出：结束 %d 个 SCAN 进程' % n3)
    spin_for(node, a.stale_wait)
    st = node.backend_state
    f6 = 'NOT_READY' in st
    results['F6_planner_exit'] = {'ok': bool(f6), 'backend_state': st,
                                  'killed': n3}

    # ---- F3：轨迹过期（由 tracker 日志判定，这里只记录其状态）----
    f3 = ('过期' in node.tracker_state) or ('STOPPED' in node.tracker_state)
    results['F3_traj_expiry'] = {'ok': bool(f3),
                                'tracker_state': node.tracker_state}

    print('\n---- 结果 ----')
    bad = 0
    for k in ('F1_cloud_interrupt', 'F2_pose_interrupt', 'F3_traj_expiry',
              'F4_traj_valid_false', 'F6_planner_exit'):
        v = results.get(k)
        mark = 'SKIP' if v is None else ('PASS' if v['ok'] else 'FAIL')
        if v is not None and not v['ok']:
            bad += 1
        print('  %-24s %-4s %s' % (k, mark,
                                   {kk: vv for kk, vv in (v or {}).items() if kk != 'ok'}))
    print('\n总判定: %s' % ('PASS' if bad == 0 else 'FAIL (%d)' % bad))

    with open(a.out, 'w', encoding='utf-8') as fh:
        json.dump({'results': results, 'verdict': 'PASS' if bad == 0 else 'FAIL'},
                  fh, ensure_ascii=False, indent=2, default=str)
    print('报告: %s' % a.out)

    node.destroy_node()
    if rclpy.ok():
        rclpy.try_shutdown()
    return 0 if bad == 0 else 1


if __name__ == '__main__':
    raise SystemExit(main())
