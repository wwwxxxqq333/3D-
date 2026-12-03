#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""轨迹时钟取证探针（只读，不发任何命令）。

记录每条 planning/bspline 的：
  traj_id / start_time（原始 sec,nsec）/ knots 时域（t0,t1,duration）
  / 收到时刻的 ROS 时钟与单调时钟 / 节点 use_sim_time / 是否收到 /clock

用途：查明"start_time 与执行端 now 相差一百多秒"的具体原因，
而不是凭时间差猜测。不修改任何状态，可安全在运行中的仿真栈旁边跑。
"""
from __future__ import annotations

import json
import time
from typing import List

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

try:
    from scan_planner_msgs.msg import Bspline
    HAVE_BSPLINE = True
except Exception:  # noqa: BLE001
    HAVE_BSPLINE = False
    Bspline = None  # type: ignore


class TrajClockProbe(Node):
    def __init__(self) -> None:
        super().__init__('traj_clock_probe')
        self.declare_parameter('bspline_topic', 'planning/bspline')
        self.declare_parameter('json_out', '')
        self.records: List[dict] = []
        self.clock_seen = 0
        self.clock_last = None
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.pub = self.create_publisher(String, 'traj_clock_probe/report', 5)
        if HAVE_BSPLINE:
            qos = QoSProfile(depth=10,
                             reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST,
                             durability=DurabilityPolicy.VOLATILE)
            self.create_subscription(
                Bspline, str(self.get_parameter('bspline_topic').value),
                self.on_bspline, qos)
        else:
            self.get_logger().error('scan_planner_msgs 不可用')

    def on_clock(self, msg: Clock) -> None:
        self.clock_seen += 1
        self.clock_last = float(msg.clock.sec) + 1e-9 * float(msg.clock.nanosec)

    def on_bspline(self, msg) -> None:
        order = int(msg.order)
        knots = [float(k) for k in msg.knots]
        st = msg.start_time
        start = float(st.sec) + 1e-9 * float(st.nanosec)
        t0 = knots[order] if len(knots) > order else float('nan')
        t1 = knots[len(knots) - 1 - order] if len(knots) > order else float('nan')
        now_ros = self.get_clock().now().nanoseconds * 1e-9
        rec = {
            'traj_id': int(msg.traj_id),
            'n_pos_pts': len(msg.pos_pts),
            'n_knots': len(knots),
            'start_time_raw': {'sec': int(st.sec), 'nanosec': int(st.nanosec)},
            'start_time': start,
            'knot_t0': t0,
            'knot_t1': t1,
            'knots_span': t1 - t0,
            'knots_head': knots[:3],
            'knots_tail': knots[-3:],
            'yaw_dt': float(getattr(msg, 'yaw_dt', 0.0)),
            'n_yaw_pts': len(getattr(msg, 'yaw_pts', []) or []),
            'recv_ros_now': now_ros,
            'recv_wall_mono': time.monotonic(),
            'recv_wall_epoch': time.time(),
            'delta_start_minus_now': start - now_ros,
            'use_sim_time': bool(self.get_parameter('use_sim_time').value),
            'clock_msgs_seen': self.clock_seen,
            'clock_last': self.clock_last,
            'node_clock_type': str(self.get_clock().clock_type),
        }
        self.records.append(rec)
        self.get_logger().warn('[probe] %s' % json.dumps(rec, ensure_ascii=False))
        m = String()
        m.data = json.dumps(rec, ensure_ascii=False)
        self.pub.publish(m)
        out = str(self.get_parameter('json_out').value)
        if out:
            try:
                with open(out, 'w', encoding='utf-8') as fh:
                    json.dump(self.records, fh, ensure_ascii=False, indent=1)
            except OSError as exc:
                self.get_logger().error('写 json 失败：%r' % (exc,))


def main() -> None:
    rclpy.init()
    node = TrajClockProbe()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
