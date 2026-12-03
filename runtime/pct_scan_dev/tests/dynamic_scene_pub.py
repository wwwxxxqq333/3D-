#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""可动态增删障碍的合成场景发布器（用于运行中插入/移除测试）。

与 synthetic_scene_pub 的区别：障碍在运行期间按时序出现/消失，
用于证明"障碍插入后轨迹改变、移除后恢复"。

不发任何速度指令。
"""
from __future__ import annotations

import argparse
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

sys.path.insert(0, '/nvme/sunrise/manda_cpy/runtime/pct_scan_dev/tests')
from synthetic_scene_pub import (GROUND_Z, SENSOR_XYZ, cloud_msg,  # noqa: E402
                                 make_box, make_ground)


class DynamicScene(Node):
    def __init__(self, obstacle, t_insert, t_remove, hz=10.0, frame='camera_init'):
        super().__init__('dynamic_scene_pub')
        self.frame = frame
        self.obstacle = obstacle
        self.t_insert = t_insert
        self.t_remove = t_remove
        self.ground = make_ground()
        self.obs_points = make_box(obstacle['cx'], obstacle['cy'], obstacle['half_x'],
                                   obstacle['z_lo'], obstacle['z_hi'],
                                   half_y=obstacle['half_y']).astype(np.float32)
        self.t0 = time.monotonic()
        self.state = 'absent'
        cloud_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.VOLATILE)
        self.pub_cloud = self.create_publisher(PointCloud2, '/cloud_registered', cloud_qos)
        self.pub_odom = self.create_publisher(Odometry, '/Odometry', 20)
        self.create_timer(1.0 / hz, self.tick)
        self.get_logger().info(
            '障碍 x∈[%.2f,%.2f] y∈[%.2f,%.2f] z∈[%.2f,%.2f]；t=%.1f s 插入，t=%.1f s 移除'
            % (obstacle['cx'] - obstacle['half_x'], obstacle['cx'] + obstacle['half_x'],
               obstacle['cy'] - obstacle['half_y'], obstacle['cy'] + obstacle['half_y'],
               obstacle['z_lo'], obstacle['z_hi'], t_insert, t_remove))

    def tick(self) -> None:
        el = time.monotonic() - self.t0
        want = 'present' if (self.t_insert <= el < self.t_remove) else 'absent'
        if want != self.state:
            self.state = want
            self.get_logger().warn('t=%.2f s 障碍 %s' % (el, want.upper()))
        now = self.get_clock().now().to_msg()

        od = Odometry()
        od.header.stamp = now
        od.header.frame_id = self.frame
        od.child_frame_id = 'lio_body'
        od.pose.pose.position.x = SENSOR_XYZ[0]
        od.pose.pose.position.y = SENSOR_XYZ[1]
        od.pose.pose.position.z = SENSOR_XYZ[2]
        od.pose.pose.orientation.w = 1.0
        self.pub_odom.publish(od)

        pts = self.ground if self.state == 'absent' else np.vstack(
            (self.ground, self.obs_points))
        msg = cloud_msg(pts, self.frame)
        msg.header.stamp = now
        self.pub_cloud.publish(msg)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--hold', type=float, default=50.0)
    ap.add_argument('--insert', type=float, default=12.0)
    ap.add_argument('--remove', type=float, default=30.0)
    ap.add_argument('--cx', type=float, default=1.30)
    ap.add_argument('--cy', type=float, default=0.0)
    ap.add_argument('--frame', default='camera_init')
    a = ap.parse_args()

    obstacle = dict(cx=a.cx, cy=a.cy, half_x=0.20, half_y=0.20, z_lo=0.05, z_hi=0.60)
    rclpy.init()
    node = DynamicScene(obstacle, a.insert, a.remove, frame=a.frame)
    t0 = time.monotonic()
    while time.monotonic() - t0 < a.hold:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
