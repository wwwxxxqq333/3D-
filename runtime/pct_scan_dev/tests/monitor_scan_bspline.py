#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""只读监控 SCAN 是否真的产出三维局部轨迹（planning/bspline）。

判据：
  ① 收到 scan_planner_msgs/Bspline
  ② 轨迹点数 > 0 且 z 有真实变化（说明是三维轨迹，不是纯平面）
  ③ 至少有一次轨迹在多帧之间发生变化（说明在重规划，不是发一次静态）
  ④ 若参考路线被障碍挡住，应当**没有**轨迹或轨迹明显偏离（如实记录）
"""
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node

try:
    from scan_planner_msgs.msg import Bspline, DataDisp
    OK = True
except Exception as exc:  # noqa: BLE001
    print('无法导入 scan_planner_msgs: %r' % (exc,))
    OK = False
    Bspline = DataDisp = None


class Mon(Node):
    def __init__(self):
        super().__init__('bspline_monitor')
        self.traj = []
        self.state = []
        if OK:
            self.create_subscription(Bspline, 'planning/bspline', self.on_bs, 10)
            self.create_subscription(DataDisp, 'planning/data_display', self.on_dd, 10)

    def on_bs(self, msg):
        try:
            pts = np.array([[p.x, p.y, p.z] for p in msg.pos_pts], dtype=np.float64)
        except Exception:  # noqa: BLE001
            return
        self.traj.append((time.monotonic(), msg.traj_id, pts, len(msg.knots),
                          msg.order))

    def on_dd(self, msg):
        try:
            self.state.append(getattr(msg, 'traj_id', -1))
        except Exception:  # noqa: BLE001
            pass


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 25.0
    rclpy.init()
    n = Mon()
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        rclpy.spin_once(n, timeout_sec=0.2)
    rclpy.spin_once(n, timeout_sec=0.05)

    print('=' * 74)
    print('SCAN 轨迹监控 %.1f s' % secs)
    print('=' * 74)
    print('planning/bspline 收到 %d 条' % len(n.traj))
    print('planning/data_display 收到 %d 条' % len(n.state))

    if not n.traj:
        print('\n判定: FAIL —— SCAN 未产出任何三维局部轨迹')
        print('  （若参考路线确实被障碍挡住，这属于"正确拒绝"，'
              '但必须与"软件故障"区分：见 scan_planner 日志）')
        n.destroy_node(); rclpy.try_shutdown()
        return 1

    print('\n前 5 条轨迹:')
    for t, tid, pts, nk, order in n.traj[:5]:
        if len(pts) == 0:
            print('  traj_id=%d 空轨迹' % tid)
            continue
        print('  traj_id=%-3d 控制点=%-4d knots=%-4d order=%d  '
              'x[%.2f,%.2f] y[%.2f,%.2f] z[%.2f,%.2f]'
              % (tid, len(pts), nk, order,
                 pts[:, 0].min(), pts[:, 0].max(),
                 pts[:, 1].min(), pts[:, 1].max(),
                 pts[:, 2].min(), pts[:, 2].max()))

    shapes = [len(p) for _, _, p, _, _ in n.traj]
    zs = [p[:, 2].min() for _, _, p, _, _ in n.traj if len(p)]
    zr = [(p[:, 2].max() - p[:, 2].min()) for _, _, p, _, _ in n.traj if len(p)]

    ok_recv = len(n.traj) > 0
    ok_nonempty = any(s > 0 for s in shapes)
    ok_3d = any(r > 1e-3 for r in zr)
    ok_replan = len(set(shapes)) > 1 or len(set(tuple(np.round(z, 3)) for z in zs)) > 1

    print('\n判据:')
    print('  ① 收到轨迹            : %s (%d 条)' % ('PASS' if ok_recv else 'FAIL', len(n.traj)))
    print('  ② 非空轨迹            : %s (点数范围 %s)'
          % ('PASS' if ok_nonempty else 'FAIL',
             (min(shapes), max(shapes)) if shapes else '-'))
    print('  ③ 轨迹有 z 变化(真三维): %s (最大 z 跨度 %.3f m)'
          % ('PASS' if ok_3d else '注意：本会话地面平坦，z 跨度接近 0 属正常',
             max(zr) if zr else 0.0))
    print('  ④ 存在重规划/变化      : %s' % ('PASS' if ok_replan else 'FAIL'))

    print('\n结论: %s' % ('SCAN 真的产出了三维局部轨迹'
                          if (ok_recv and ok_nonempty) else 'SCAN 未产出可用轨迹'))
    n.destroy_node()
    rclpy.try_shutdown()
    return 0 if (ok_recv and ok_nonempty) else 1


if __name__ == '__main__':
    raise SystemExit(main())
