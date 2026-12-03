#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
wait_topics.py — 等待定位所需的三个话题都有数据（rclpy 直连，不依赖 CLI）

为什么不用 `ros2 topic echo /map --once`：
    /map 是 TRANSIENT_LOCAL(latched)，命令行工具在部分环境下会一直等不到
    已发布的消息（实测会挂住直到 timeout）。本工具直接用 rclpy 订阅，
    行为与 map_server/AMCL 一致，稳定可靠。

检查项：
    /scan           sensor_msgs/LaserScan      BEST_EFFORT
    /odom_combined  nav_msgs/Odometry          BEST_EFFORT
    /map            nav_msgs/OccupancyGrid     TRANSIENT_LOCAL + RELIABLE

退出码：0 全部就绪 / 1 超时 / 3 检测到重复发布者（阻断启动）
"""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)

from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan


def sensor_qos():
    qos = QoSProfile(depth=10)
    qos.reliability = ReliabilityPolicy.BEST_EFFORT
    qos.history = HistoryPolicy.KEEP_LAST
    return qos


def latched_qos():
    qos = QoSProfile(depth=1)
    qos.reliability = ReliabilityPolicy.RELIABLE
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    qos.history = HistoryPolicy.KEEP_LAST
    return qos


class Probe(Node):
    def __init__(self):
        super().__init__('wait_topics_probe')
        self.seen = {'scan': 0, 'odom': 0, 'map': 0}
        self.map_info = None
        self.create_subscription(LaserScan, '/scan', self.on_scan, sensor_qos())
        self.create_subscription(Odometry, '/odom_combined', self.on_odom, sensor_qos())
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched_qos())

    def on_scan(self, _msg):
        self.seen['scan'] += 1

    def on_odom(self, _msg):
        self.seen['odom'] += 1

    def on_map(self, msg):
        self.seen['map'] = 1
        self.map_info = msg.info


def main(argv=None):
    parser = argparse.ArgumentParser(add_help=True)
    parser.add_argument('--timeout', type=float, default=90.0)
    args, _ = parser.parse_known_args(argv)

    rclpy.init()
    node = Probe()
    deadline = time.monotonic() + args.timeout
    last_report = 0.0
    while time.monotonic() < deadline and not all(node.seen.values()):
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        if now - last_report >= 10.0:
            last_report = now
            missing = [k for k, v in node.seen.items() if not v]
            print('等待中… 仍缺少: %s' % ' '.join(missing), flush=True)

    missing = [name for name, key in (('scan', 'scan'), ('odom', 'odom'), ('map', 'map'))
               if not node.seen[key]]
    map_info = node.map_info

    if missing:
        rclpy.shutdown()
        print('❌ 以下话题没有数据: %s' % ' '.join(missing), flush=True)
        return 1

    # 重复发布者检测：同域内若有仿真（Gazebo 等）或第二套驱动，
    # /scan、/odom_combined 会同时有多个发布者 → AMCL/pose_memory 时间戳错乱。
    # DDS 发现比进程退出滞后，模式切换后可能短暂看到旧发布者，
    # 因此连续观察 3 秒，只有持续存在才算重复。
    duplicates = []
    stable_deadline = time.monotonic() + 3.0
    while time.monotonic() < stable_deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        duplicates = [
            '%s 有 %d 个发布者' % (topic, node.count_publishers(topic))
            for topic in ('/scan', '/odom_combined')
            if node.count_publishers(topic) > 1
        ]
        if not duplicates:
            break
        time.sleep(0.2)
    rclpy.shutdown()

    if duplicates:
        # 必须阻断：同域内第二个 /scan 或 /odom_combined 发布者会让 AMCL 的
        # 时间戳/TF 语义错乱（典型来源：Gazebo 仿真、第二套雷达驱动、
        # rosbag 回放）。上层 manda_modes.wait_topics 把退出码 3 当作失败，
        # 并提示用户停掉仿真或改用独立 ROS_DOMAIN_ID。
        print('❌ 检测到重复发布者（同 ROS 域内可能有 Gazebo 仿真或第二套驱动）:',
              flush=True)
        for item in duplicates:
            print('   - ' + item, flush=True)
        print('   处理: 停掉仿真（gzserver/gazebo）或让仿真使用其他 ROS_DOMAIN_ID；'
              '若本机重复驱动，请 bash kill_all.sh', flush=True)
        return 3

    print('✅ /scan /odom_combined /map 均有数据（map=%dx%d res=%.3f）'
          % (map_info.width, map_info.height, map_info.resolution), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
