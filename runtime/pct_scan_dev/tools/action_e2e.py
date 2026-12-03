#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""NavigateToPose 端到端测试（真实 action 客户端）。A5 已拆成 a/b/c。

A1 正常到达          ：SUCCEEDED 且只在到达后成功
A2 行驶中取消        ：先确认已运动，再取消；CANCELED
A3 规划等待期间取消  ：CANCELED（等 PCT 阶段就取消）
A4 目标不可达        ：ABORTED（PCT out_of_map），不得成功
A5a 取消后的新任务   ：两个**不同且前向可达**的目标；第二个独立到达
A5b 阿克曼前进掉头   ：足够宽场地 + 明确 yaw；记录位姿/PCT/许可/失败原因
A5c 空间不足且禁倒车 ：必须明确回报"无可执行路径"(code 10) 且有界返回

用法（栈已由原 launch 起来后）：
  python3 tools/action_e2e.py [--out /tmp/action_e2e.json]
"""
from __future__ import annotations

import argparse
import json
import math
import time
from typing import Dict, List, Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

try:
    from manda_motion_interfaces.msg import TrajPermit
    HAVE_PERMIT = True
except Exception:  # noqa: BLE001
    TrajPermit = None  # type: ignore
    HAVE_PERMIT = False

ACTION_NAME = '/pct_scan/navigate_to_pose'


def pose(frame: str, x: float, y: float, yaw: float = 0.0,
         z: float = -0.043) -> PoseStamped:
    ps = PoseStamped()
    ps.header.frame_id = frame
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    ps.pose.position.z = float(z)
    ps.pose.orientation.z = math.sin(yaw / 2.0)
    ps.pose.orientation.w = math.cos(yaw / 2.0)
    return ps


def _poly_len(pts) -> float:
    if not pts or len(pts) < 2:
        return 0.0
    return float(sum(math.hypot(pts[i + 1][0] - pts[i][0],
                                pts[i + 1][1] - pts[i][1])
                     for i in range(len(pts) - 1)))


class E2E(Node):
    def __init__(self) -> None:
        super().__init__('action_e2e')
        self.cli = ActionClient(self, NavigateToPose, ACTION_NAME)
        self.tracker_state = ''
        self.backend_state = ''
        self.feedbacks: List[float] = []
        self.outcome: Dict[str, object] = {}
        self.permit = None
        self.pct_path: List[List[float]] = []
        self.pose = None
        self.create_subscription(String, '/wheel_tracker_state',
                                 self._on_state, 20)
        latched = QoSProfile(depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/pct_scan/last_outcome',
                                 self._on_outcome, latched)
        self.create_subscription(String, '/pct_scan/backend_state',
                                 self._on_backend, latched)
        self.create_subscription(Path, '/pct_path', self._on_pct, 5)
        self.create_subscription(Odometry, '/sim/odom', self._on_odom, 20)
        if HAVE_PERMIT:
            self.create_subscription(TrajPermit, '/pct_scan/traj_permit',
                                     self._on_permit, QoSProfile(depth=1))

    def _on_state(self, msg: String) -> None:
        self.tracker_state = str(msg.data)

    def _on_backend(self, msg: String) -> None:
        self.backend_state = str(msg.data)

    def _on_outcome(self, msg: String) -> None:
        try:
            self.outcome = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            self.outcome = {'raw': msg.data}

    def _on_pct(self, msg: Path) -> None:
        self.pct_path = [[p.pose.position.x, p.pose.position.y,
                          p.pose.position.z] for p in msg.poses]

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (float(p.x), float(p.y), yaw)

    def _on_permit(self, msg) -> None:
        self.permit = msg

    def _on_fb(self, msg) -> None:
        try:
            self.feedbacks.append(float(msg.feedback.distance_remaining))
        except Exception:  # noqa: BLE001
            pass

    def _wait(self, secs: float) -> None:
        t0 = time.monotonic()
        while time.monotonic() - t0 < secs:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_server(self, timeout: float = 30.0) -> bool:
        return self.cli.wait_for_server(timeout_sec=timeout)

    def evidence(self) -> Dict[str, object]:
        st = self.pose if self.pose is not None else (None, None, None)
        pct = self.pct_path
        pr = None
        if self.permit is not None:
            pr = {'goal_uuid': self.permit.goal_uuid,
                  'traj_id': self.permit.traj_id,
                  'geom': self.permit.geometry_hash,
                  'seq': int(self.permit.permit_seq),
                  'exec': bool(self.permit.executor_allowed),
                  'col': bool(self.permit.collision_checked),
                  'reason': self.permit.reason}
        return {'pose': {'x': st[0], 'y': st[1], 'yaw': st[2]},
                'pct_n': len(pct),
                'pct_head': pct[0] if pct else None,
                'pct_tail': pct[-1] if pct else None,
                'pct_len': round(_poly_len(pct), 3),
                'tracker': self.tracker_state,
                'backend': self.backend_state,
                'permit': pr}

    def send(self, goal_pose: PoseStamped, monitor: float,
             cancel_after: Optional[float] = None,
             cancel_before_accept: bool = False,
             require_motion_before_cancel: bool = False) -> Dict[str, object]:
        goal = NavigateToPose.Goal()
        goal.pose = goal_pose
        self.feedbacks = []
        self.outcome = {}
        init_pose = self.pose
        send_fut = self.cli.send_goal_async(goal, feedback_callback=self._on_fb)
        t0 = time.monotonic()
        while not send_fut.done() and time.monotonic() - t0 < monitor:
            rclpy.spin_once(self, timeout_sec=0.02)
        if not send_fut.done():
            return {'status': 'NO_GOAL_HANDLE',
                    'elapsed': round(time.monotonic() - t0, 3)}
        handle = send_fut.result()
        if handle is None or not handle.accepted:
            return {'status': 'REJECTED',
                    'elapsed': round(time.monotonic() - t0, 3)}
        if cancel_before_accept:
            cancel_after = 0.0

        cancelled_at = None
        motion_seen = False
        moved_max = 0.0
        result_fut = handle.get_result_async()
        while time.monotonic() - t0 < monitor:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if init_pose is not None and self.pose is not None:
                moved = math.hypot(self.pose[0] - init_pose[0],
                                   self.pose[1] - init_pose[1])
                moved_max = max(moved_max, moved)
                if moved > 0.05:
                    motion_seen = True
            if (cancel_after is not None and cancelled_at is None
                    and now - t0 >= cancel_after):
                # 等"已开始运动"再取消，但必须有界：25 s 内没动就照常取消，
                # 并如实记录 motion_seen=False（不能靠无限等待把用例挂死）。
                if (require_motion_before_cancel and not motion_seen
                        and now - t0 < cancel_after + 25.0):
                    pass
                else:
                    handle.cancel_goal_async()
                    cancelled_at = round(now - t0, 3)
            if result_fut.done():
                res = result_fut.result()
                status = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(
                    res.status, 'STATUS_%s' % res.status)
                return {
                    'status': status,
                    'elapsed': round(time.monotonic() - t0, 3),
                    'cancelled_at': cancelled_at,
                    'error_code': (self.outcome or {}).get('code'),
                    'error_msg': (self.outcome or {}).get('msg', ''),
                    'feedback_n': len(self.feedbacks),
                    'feedback_last': (self.feedbacks[-1] if self.feedbacks else None),
                    'feedback_nan': any(math.isnan(v) for v in self.feedbacks),
                    'feedback_monotonic': all(
                        self.feedbacks[i] >= self.feedbacks[i + 1] - 1e-6
                        for i in range(len(self.feedbacks) - 1)),
                    'tracker_state': self.tracker_state,
                    'pose_moved_m': round(moved_max, 3),
                    'motion_seen': motion_seen,
                }
        return {'status': 'TIMEOUT', 'elapsed': round(time.monotonic() - t0, 3),
                'cancelled_at': cancelled_at, 'tracker_state': self.tracker_state,
                'pose_moved_m': round(moved_max, 3), 'motion_seen': motion_seen}


def summarize(results: Dict[str, Dict[str, object]]) -> int:
    print('=' * 78)
    print('NavigateToPose 端到端结果（A5 拆分为 a/b/c）')
    print('=' * 78)
    a5c = results.get('A5c') or {}
    checks = {
        'A1_normal_arrive': (
            results['A1']['status'] == 'SUCCEEDED'
            and 'SIMULATED' in str(results['A1'].get('error_msg', ''))
            and not results['A1'].get('feedback_nan', False)
            and results['A1'].get('feedback_monotonic', True)),
        'A2_cancel_tracking': (
            results['A2']['status'] == 'CANCELED'
            and results['A2'].get('cancelled_at') is not None
            and results['A2'].get('motion_seen', False)),
        'A3_cancel_planning': results['A3']['status'] == 'CANCELED',
        'A4_abort_no_false_success': (
            results['A4']['status'] in ('ABORTED', 'TIMEOUT', 'REJECTED')
            and results['A4']['status'] != 'SUCCEEDED'),
        'A5a_new_task_after_cancel': (
            results['A5a']['status'] == 'SUCCEEDED'
            and results['A5a'].get('motion_seen', False)
            and 'SIMULATED' in str(results['A5a'].get('error_msg', ''))),
        'A5b_forward_uturn_arc': (
            results['A5b']['status'] == 'SUCCEEDED'
            and 'SIMULATED' in str(results['A5b'].get('error_msg', ''))),
        'A5c_no_path_reported': (
            a5c.get('status') == 'ABORTED'
            and a5c.get('error_code') == 10
            and float(a5c.get('elapsed') or 1e9) < 45.0),
        'A5_stale_isolated': results.get('stale_ok', False),
    }
    for name in ('A1', 'A2', 'A3', 'A4', 'A5a', 'A5b', 'A5c'):
        r = results.get(name) or {}
        print('  %-4s %s' % (name, {k: r.get(k) for k in (
            'status', 'elapsed', 'cancelled_at', 'error_code',
            'feedback_n', 'feedback_last', 'feedback_monotonic',
            'pose_moved_m')}))
        if r.get('error_msg'):
            print('       msg: %s' % str(r['error_msg'])[:170])
    print('-' * 78)
    bad = 0
    for name, ok in checks.items():
        print('  %-30s %s' % (name, 'PASS' if ok else 'FAIL'))
        bad += 0 if ok else 1
    print('\n总判定: %s' % ('PASS' if bad == 0 else 'FAIL (%d)' % bad))
    return 0 if bad == 0 else 1


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--frame', default='camera_init')
    ap.add_argument('--monitor', type=float, default=150.0)
    ap.add_argument('--goal-x', type=float, default=2.6)
    ap.add_argument('--goal-y', type=float, default=0.0)
    ap.add_argument('--goal-z', type=float, default=-0.043)
    ap.add_argument('--out', default='')
    a = ap.parse_args()

    rclpy.init()
    node = E2E()
    results: Dict[str, Dict[str, object]] = {}
    try:
        if not node.wait_server(30.0):
            print('action 不可用: %s' % ACTION_NAME)
            return 2
        print('action 可用: %s' % ACTION_NAME, flush=True)
        node._wait(3.0)
        gx, gy, gz = a.goal_x, a.goal_y, a.goal_z

        print('\n--- A1 正常到达 ---', flush=True)
        results['A1'] = node.send(pose(a.frame, gx, gy, 0.0, gz), a.monitor)
        print('  %s' % results['A1'], flush=True)
        print('  证据: %s' % node.evidence(), flush=True)

        print('\n--- A2 行驶中取消（先确认已运动再取消）---', flush=True)
        results['A2'] = node.send(pose(a.frame, 0.0, 0.0, math.pi, gz),
                                  a.monitor, cancel_after=1.0,
                                  require_motion_before_cancel=True)
        print('  %s' % results['A2'], flush=True)

        print('\n--- A3 规划等待期间取消（接受即取消）---', flush=True)
        results['A3'] = node.send(pose(a.frame, gx, gy, 0.0, gz), 40.0,
                                  cancel_before_accept=True)
        print('  %s' % results['A3'], flush=True)

        print('\n--- A4 不可达目标（应 ABORTED/REJECTED，不能成功）---', flush=True)
        results['A4'] = node.send(pose(a.frame, 9.0, 9.0, 0.0, gz), 40.0)
        print('  %s' % results['A4'], flush=True)

        print('\n--- A5a 取消后的新任务（两个不同、前向可达的目标）---', flush=True)
        node._wait(2.0)
        print('  起点位姿: %s' % (node.pose,), flush=True)
        r_cancel = node.send(pose(a.frame, gx, gy, 0.0, gz), 60.0,
                             cancel_after=1.0,
                             require_motion_before_cancel=True)
        print('  被取消的任务: %s' % r_cancel, flush=True)
        t_stop = time.monotonic()
        while time.monotonic() - t_stop < 10.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not node.tracker_state.startswith('TRACKING'):
                break
        stop_delay = round(time.monotonic() - t_stop, 3)
        print('  取消→停稳观测延迟 %.3f s，状态=%s'
              % (stop_delay, node.tracker_state[:40]), flush=True)
        results['A5a'] = node.send(pose(a.frame, gx, 1.2, 0.0, gz), a.monitor)
        results['A5a']['cancel_stop_delay_s'] = stop_delay
        results['A5a']['cancelled_task'] = r_cancel.get('status')
        print('  %s' % results['A5a'], flush=True)

        print('\n--- A5b 阿克曼前进掉头（足够宽场地、明确 yaw）---', flush=True)
        ev = node.evidence()
        print('  发起前位姿=%s PCT=%d 点/%.2f m'
              % (ev['pose'], ev['pct_n'], ev['pct_len']), flush=True)
        results['A5b'] = node.send(pose(a.frame, 0.0, 0.0, math.pi, gz),
                                   a.monitor)
        results['A5b']['evidence'] = node.evidence()
        print('  %s' % results['A5b'], flush=True)
        print('  证据: %s' % results['A5b']['evidence'], flush=True)

        print('\n--- A5c 空间不足且禁止倒车（应明确回报无解）---', flush=True)
        cur = node.pose or (0.0, 0.0, 0.0)
        back_x = cur[0] - 0.55 * math.cos(cur[2])
        back_y = cur[1] - 0.55 * math.sin(cur[2])
        print('  当前位姿=%s 目标=(%.2f,%.2f) yaw=%.2f'
              % (cur, back_x, back_y, cur[2]), flush=True)
        results['A5c'] = node.send(pose(a.frame, back_x, back_y, cur[2], gz),
                                   60.0)
        print('  %s' % results['A5c'], flush=True)

        results['stale_ok'] = (
            results['A2']['status'] != 'SUCCEEDED'
            and results['A3']['status'] != 'SUCCEEDED'
            and results['A4']['status'] != 'SUCCEEDED'
            and (results.get('A5c') or {}).get('status') != 'SUCCEEDED')

        rc = summarize(results)
        if a.out:
            with open(a.out, 'w', encoding='utf-8') as fh:
                json.dump(results, fh, ensure_ascii=False, indent=1,
                          default=str)
            print('结果已写入 %s' % a.out)
        return rc
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
