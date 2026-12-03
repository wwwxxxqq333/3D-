#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""给 PCT planner_node 发起点/终点（/initialpose、/goal_pose）。

只发位姿，不发速度。用于 PCT→SCAN 全链路测试：
  PCT 自己规划出 /pct_path → adapter 转成 initial_path → SCAN 局部规划。

用法：
  python3 tests/publish_pct_endpoints.py camera_init 0,0,-0.043 2.6,0,-0.043
"""
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped


def parse(spec):
    v = [float(x) for x in spec.split(',')]
    while len(v) < 3:
        v.append(0.0)
    return v


class EndpointPub(Node):
    def __init__(self, frame, start, goal, repeat=3.0):
        super().__init__('pct_endpoint_publisher')
        self.pub_start = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.pub_goal = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.frame = frame
        self.start = start
        self.goal = goal
        self.repeat = repeat
        self.t0 = time.monotonic()
        self.n = 0
        self.create_timer(0.5, self.tick)

    def tick(self):
        now = self.get_clock().now().to_msg()
        s = PoseWithCovarianceStamped()
        s.header.stamp = now
        s.header.frame_id = self.frame
        s.pose.pose.position.x = float(self.start[0])
        s.pose.pose.position.y = float(self.start[1])
        s.pose.pose.position.z = float(self.start[2])
        s.pose.pose.orientation.w = 1.0
        self.pub_start.publish(s)

        if time.monotonic() - self.t0 >= 1.0:
            g = PoseStamped()
            g.header.stamp = now
            g.header.frame_id = self.frame
            g.pose.position.x = float(self.goal[0])
            g.pose.position.y = float(self.goal[1])
            g.pose.position.z = float(self.goal[2])
            g.pose.orientation.w = 1.0
            self.pub_goal.publish(g)
        self.n += 1


def main():
    frame = sys.argv[1] if len(sys.argv) > 1 else 'camera_init'
    start = parse(sys.argv[2] if len(sys.argv) > 2 else '0,0,-0.043')
    goal = parse(sys.argv[3] if len(sys.argv) > 3 else '2.6,0,-0.043')
    hold = float(sys.argv[4]) if len(sys.argv) > 4 else 20.0

    rclpy.init()
    node = EndpointPub(frame, start, goal)
    t0 = time.monotonic()
    while time.monotonic() - t0 < hold:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.get_logger().info('已发送 %d 轮起终点' % node.n)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
