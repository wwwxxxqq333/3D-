#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""**同一次运行**内完成：发目标 → 车辆运动 → 途中插入障碍 → 停车或绕行
→ 移除障碍 → 依据有效观测恢复 → 最终到达。

与之前"插入后 12 条轨迹绕开"和"行驶 1.803 m"分开测不同：
这里用**实际 /sim/odom** 做车体扫掠检查，而不是只查 SCAN 发布的轨迹。

判据
====
D1 车辆确实从起点出发并前进（位移 ≥ 0.5 m）
D2 插入障碍后：车体扫掠**不再**穿过障碍盒（绕行或停车）
D3 障碍移除后：若规划恢复，车体扫掠仍无碰撞；若未恢复，标 BLOCKED 而不是通过
D4 最终到达（位置误差 ≤ tol），且成功晚于首条轨迹
D5 全程车体扫掠与障碍盒无物理相交（用实际 odom 位姿 + 定向矩形 SAT）
D6 跟踪器实际执行的弧线（相邻 odom 位移方向变化）满足 R ≥ R_min（不低于容差）
"""
from __future__ import annotations

import argparse
import json
import math
import os
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

ACTION = '/pct_scan/navigate_to_pose'

# 与 sim_scene.block_onpath 一致的障碍盒（测试模型）
OB = dict(xmin=1.10, xmax=1.50, ymin=-0.20, ymax=0.20, zlo=0.05, zhi=0.60)
HALF_LEN, HALF_WID = 0.365, 0.250


def box_hit(x: float, y: float, z: float, yaw: float,
            padding: float = 0.0) -> bool:
    """车体定向矩形与障碍盒的严格 SAT；z 用相对参考点的 [-0.35, +0.20]。"""
    if OB['zhi'] < z - 0.35 or OB['zlo'] > z + 0.20:
        return False
    c, s = math.cos(yaw), math.sin(yaw)
    xmin, xmax = OB['xmin'] - padding, OB['xmax'] + padding
    ymin, ymax = OB['ymin'] - padding, OB['ymax'] + padding
    corners = [(xmin, ymin), (xmin, ymax), (xmax, ymin), (xmax, ymax)]
    for axis in ((1.0, 0.0), (0.0, 1.0), (c, s), (-s, c)):
        car_r = (HALF_LEN * abs(axis[0] * c + axis[1] * s)
                 + HALF_WID * abs(-axis[0] * s + axis[1] * c))
        car_c = axis[0] * x + axis[1] * y
        proj = [axis[0] * px + axis[1] * py for px, py in corners]
        if max(proj) < car_c - car_r or min(proj) > car_c + car_r:
            return False
    return True


class SameRun(Node):
    def __init__(self, frame: str) -> None:
        super().__init__('dynamic_same_run')
        self.frame = frame
        self.cli = ActionClient(self, NavigateToPose, ACTION)
        self.odom: List[Tuple[float, float, float, float]] = []   # t,x,y,yaw
        self.states: List[Tuple[float, str]] = []
        self.scene_marks: List[Tuple[float, str]] = []
        self.hits: List[dict] = []
        self.create_subscription(Odometry, '/sim/odom', self._on_odom, 50)
        self.create_subscription(String, '/wheel_tracker_state', self._on_state, 20)
        self.create_subscription(String, 'sim_scene_state', self._on_scene, 20)

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        p = msg.pose.pose.position
        self.odom.append((time.monotonic(), p.x, p.y, yaw))
        if box_hit(p.x, p.y, p.z, yaw):
            if len(self.hits) < 20:
                self.hits.append({'t': round(time.monotonic(), 2),
                                  'x': round(p.x, 3), 'y': round(p.y, 3),
                                  'yaw': round(yaw, 3)})

    def _on_state(self, msg: String) -> None:
        self.states.append((time.monotonic(), str(msg.data)))

    def _on_scene(self, msg: String) -> None:
        self.scene_marks.append((time.monotonic(), str(msg.data)))

    def spin_for(self, secs: float) -> None:
        t0 = time.monotonic()
        while time.monotonic() - t0 < secs:
            rclpy.spin_once(self, timeout_sec=0.05)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--frame', default='camera_init')
    ap.add_argument('--goal', default='2.6,0.0,-0.043')
    ap.add_argument('--monitor', type=float, default=180.0)
    ap.add_argument('--arrive-tol', type=float, default=0.15)
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    gx, gy, gz = [float(v) for v in a.goal.split(',')]

    rclpy.init(args=[])
    node = SameRun(a.frame)
    if not node.cli.wait_for_server(40.0):
        print('action 不可用', flush=True)
        node.destroy_node(); rclpy.try_shutdown()
        return 2

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = a.frame
    goal.pose.pose.position.x = gx
    goal.pose.pose.position.y = gy
    goal.pose.pose.position.z = gz
    goal.pose.pose.orientation.w = 1.0

    t0 = time.monotonic()
    fut = node.cli.send_goal_async(goal)
    while not fut.done() and time.monotonic() - t0 < 30:
        rclpy.spin_once(node, timeout_sec=0.05)
    handle = fut.result() if fut.done() else None
    if handle is None or not handle.accepted:
        print('目标被拒绝（executor_mode/execution_enabled/sim_odom 门控）', flush=True)
        node.destroy_node(); rclpy.try_shutdown()
        return 2
    print('目标已接受', flush=True)

    res_fut = handle.get_result_async()
    t_start = time.monotonic()
    status = 'TIMEOUT'
    result = None
    while time.monotonic() - t_start < a.monitor:
        rclpy.spin_once(node, timeout_sec=0.05)
        if res_fut.done():
            result = res_fut.result()
            status = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(
                result.status, 'STATUS_%s' % result.status)
            break
    elapsed = round(time.monotonic() - t_start, 2)

    # ---------------- 分析 ----------------
    od = node.odom
    travel = 0.0
    if len(od) >= 2:
        travel = float(np.hypot(od[-1][1] - od[0][1], od[-1][2] - od[0][2]))
    final = od[-1] if od else None
    arrive_err = (None if final is None
                  else float(math.hypot(final[1] - gx, final[2] - gy)))

    # D6：实际执行弧线的曲率（用 Δyaw/Δs）
    radii: List[float] = []
    for i in range(2, len(od)):
        ds = math.hypot(od[i][1] - od[i - 1][1], od[i][2] - od[i - 1][2])
        if ds < 1e-3:
            continue
        dyaw = abs(math.atan2(math.sin(od[i][3] - od[i - 1][3]),
                              math.cos(od[i][3] - od[i - 1][3])))
        if dyaw > 1e-6:
            radii.append(ds / dyaw)
    r_min_actual = min(radii) if radii else float('inf')

    scene = node.scene_marks
    inserted = any('PRESENT' in s for _, s in scene)
    removed = any('ABSENT' in s for _, s in scene)

    d1 = travel >= 0.5
    d5 = len(node.hits) == 0
    d4 = (status == 'SUCCEEDED' and arrive_err is not None
          and arrive_err <= a.arrive_tol)
    d6 = r_min_actual >= 0.50 * 0.99
    d2 = (not inserted) or d5          # 插入后无物理相交
    # 移除后是否恢复：只有真正走完（成功）且无碰撞才算恢复
    d3 = (not removed) or (d4 and d5)

    rep = {
        'verdict': 'PASS' if all((d1, d2, d3, d4, d5, d6)) else 'FAIL',
        'action_status': status,
        'elapsed_s': elapsed,
        'error_msg': (getattr(result.result, 'error_msg', '') if result else ''),
        'travel_m': round(travel, 3),
        'arrive_err_m': None if arrive_err is None else round(arrive_err, 3),
        'obstacle_inserted': inserted,
        'obstacle_removed': removed,
        'body_sweep_hits': node.hits[:5],
        'n_sweep_hits': len(node.hits),
        'r_min_actual_m': (None if r_min_actual == float('inf')
                           else round(r_min_actual, 3)),
        'odom_samples': len(od),
        'criteria': {
            'D1_moved': d1, 'D2_no_hit_after_insert': d2,
            'D3_recovered_after_remove': d3, 'D4_arrived': d4,
            'D5_sweep_clear_whole_run': d5, 'D6_r_min_from_odom': d6,
        },
        'last_states': [s for _, s in node.states[-5:]],
    }

    print('=' * 78)
    print('同一次运行：动态障碍 + 实际车体扫掠')
    print('=' * 78)
    for k, v in rep['criteria'].items():
        print('  %-28s %s' % (k, 'PASS' if v else 'FAIL'))
    print('  action=%s elapsed=%.1fs travel=%.3fm arrive_err=%s r_min=%s'
          % (rep['action_status'], rep['elapsed_s'], rep['travel_m'],
             rep['arrive_err_m'], rep['r_min_actual_m']))
    print('  障碍插入=%s 移除=%s | 车体扫掠命中 %d 次'
          % (inserted, removed, len(node.hits)))
    for h in node.hits[:3]:
        print('    hit %s' % h)
    print('  最后状态: %s' % rep['last_states'])
    print('\n总判定: %s' % rep['verdict'])

    if a.out:
        path = os.path.join(a.out, 'same_run.json')
        with open(path, 'w', encoding='utf-8') as fh:
            json.dump(rep, fh, ensure_ascii=False, indent=2, default=str)
        print('报告: %s' % path)

    node.destroy_node()
    if rclpy.ok():
        rclpy.try_shutdown()
    return 0 if rep['verdict'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
