#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""发布一条参考路线（/pct_path），供 SCAN 的 navi_mode=3 消费。

用途：
  * 验证 SCAN 真的按参考路线做三维局部规划（能产出 planning/bspline）
  * 验证路径被障碍挡住时 SCAN 会拒绝（A* 失败 / 不产出轨迹）

**只发 Path，不发任何速度指令。**
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


class PathPublisher(Node):
    def __init__(self, pts, frame, period=2.0):
        super().__init__('ref_path_publisher')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Path, '/pct_path', qos)
        self.pts = pts
        self.frame = frame
        self.period = period
        self.n = 0
        self.create_timer(period, self.tick)

    def tick(self):
        msg = Path()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for (x, y, z) in self.pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = float(z)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.pub.publish(msg)
        self.n += 1


def main():
    # 用法: ref_path_publisher.py "frame" "x,y,z;x,y,z;..." [hold_sec]
    frame = sys.argv[1] if len(sys.argv) > 1 else 'camera_init'
    spec = sys.argv[2] if len(sys.argv) > 2 else '-0.26,0,-0.043;2.0,1.0,-0.043'
    hold = float(sys.argv[3]) if len(sys.argv) > 3 else 30.0
    pts = []
    for seg in spec.split(';'):
        if not seg.strip():
            continue
        v = [float(x) for x in seg.split(',')]
        pts.append((v[0], v[1], v[2] if len(v) > 2 else 0.0))

    rclpy.init()
    node = PathPublisher(pts, frame)
    t0 = time.monotonic()
    while time.monotonic() - t0 < hold:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.get_logger().info('已发布 %d 次参考路线（%d 点）' % (node.n, len(pts)))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
