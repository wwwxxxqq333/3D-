#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
check_tf_conflict.py — 检测同 ROS 域内的 TF / 话题冲突（仿真 vs 实车）

为什么需要
==========
2026-10-21 现场现象：
  · 终端被 TF_OLD_DATA 警告刷屏，滚得看不清导航日志
  · RViz RobotModel 报 Status: Error
      No transform from [left_wheel_link] to [map]
  · /scan 有 2 个发布者

根因：另一台机器（或同一台机器的 Gazebo 仿真）跑着 fishbot 仿真，
与实车共用同一个 ROS_DOMAIN_ID（历史默认是 0）：
  1) 仿真的 fishbot_diff_drive_controller 用**仿真时钟**（几千秒）发布
     odom -> base_footprint，频率约 40Hz；
  2) 实车 EKF 用**墙钟**（17 亿秒）发布 odom_combined -> base_footprint。
  tf2 的时间缓存是**按子帧名**建立的（每个 child frame 一个 TimeCache），
  两个发布者写同一个 child frame `base_footprint` → 仿真帧永远被判为
  "过去的数据" → 每个持 TF 监听的节点都逐条打印 TF_OLD_DATA。
  3) 两个 robot_state_publisher 同时发布 /robot_description
     （实车 manda.urdf 与仿真 fishbot.urdf），RViz 只保留其一，
     拿到仿真 URDF 时就会去找 left_wheel_link/right_wheel_link，
     而实车 TF 树里没有这两个帧 → RobotModel 报错。

本工具只读，不发布任何消息，不会让车运动。

退出码
======
  0  干净
  1  检测到冲突
"""

import sys
import time
from collections import defaultdict

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)

from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

# 与墙钟相差超过这个值就认为是"别的时钟"（仿真/rosbag）
CLOCK_TOLERANCE_S = 3600.0


def latched():
    qos = QoSProfile(depth=5)
    qos.reliability = ReliabilityPolicy.RELIABLE
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    qos.history = HistoryPolicy.KEEP_LAST
    return qos


def sensor():
    qos = QoSProfile(depth=10)
    qos.reliability = ReliabilityPolicy.BEST_EFFORT
    qos.history = HistoryPolicy.KEEP_LAST
    return qos


class Probe(Node):
    def __init__(self):
        super().__init__('check_tf_conflict')
        self.frames = defaultdict(list)
        self.descriptions = []
        self.scan_count = 0
        self.create_subscription(TFMessage, '/tf', self.on_tf, 300)
        self.create_subscription(String, '/robot_description', self.on_desc, latched())
        self.create_subscription(LaserScan, '/scan', self.on_scan, sensor())

    def on_tf(self, msg):
        for tr in msg.transforms:
            key = (tr.header.frame_id.lstrip('/'), tr.child_frame_id.lstrip('/'))
            self.frames[key].append(
                tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9)

    def on_desc(self, msg):
        self.descriptions.append(msg.data)

    def on_scan(self, _msg):
        self.scan_count += 1


def links_of(urdf):
    return {line.split('"')[1] for line in urdf.splitlines()
            if '<link name=' in line}


def main(argv=None):
    duration = 10.0
    if argv:
        try:
            duration = float(argv[0])
        except ValueError:
            pass

    rclpy.init()
    node = Probe()
    now_wall = time.time()
    t0 = time.monotonic()
    while time.monotonic() - t0 < duration:
        rclpy.spin_once(node, timeout_sec=0.05)
    elapsed = time.monotonic() - t0

    print('=' * 68)
    print(' TF / 话题冲突检测（采样 %.0f 秒）' % elapsed)
    print('=' * 68)

    problems = []

    # ---- 1) 同一 child frame 被两个不同时钟的发布者写入 ----
    print('\n[1] TF 时钟一致性')
    bad_frames = []
    for (parent, child), stamps in sorted(node.frames.items(),
                                          key=lambda item: -len(item[1])):
        rate = len(stamps) / elapsed
        wall = sum(1 for s in stamps if abs(s - now_wall) <= CLOCK_TOLERANCE_S)
        other = len(stamps) - wall
        if other and wall:
            bad_frames.append((parent, child, rate, wall, other))
            print('  ❌ %s -> %s  共 %.1fHz：墙钟 %.1fHz / 非墙钟 %.1fHz'
                  % (parent, child, rate, wall / elapsed, other / elapsed))
        elif other:
            print('  ⚠️  %s -> %s  %.1fHz 全部为非墙钟时间戳（仿真/回放）'
                  % (parent, child, rate))
        else:
            print('  ✅ %s -> %s  %.1fHz（墙钟）' % (parent, child, rate))

    if bad_frames:
        problems.append(
            '有 %d 个坐标系同时被「墙钟」与「仿真时钟」两个发布者写入'
            % len(bad_frames))
    sim_only = [k for k, v in node.frames.items()
                if v and all(abs(s - now_wall) > CLOCK_TOLERANCE_S for s in v)]
    if sim_only:
        problems.append('检测到 %d 个纯仿真时间戳的 TF 边（说明有仿真在跑）'
                        % len(sim_only))

    # ---- 2) /robot_description 数量 ----
    print('\n[2] /robot_description 发布者')
    unique = []
    for urdf in node.descriptions:
        if urdf not in unique:
            unique.append(urdf)
    print('  收到 %d 条，去重后 %d 种 URDF'
          % (len(node.descriptions), len(unique)))
    if len(unique) > 1:
        for index, urdf in enumerate(unique, 1):
            links = links_of(urdf)
            marker = ''
            if 'left_wheel_link' in links:
                marker = '  ← 仿真（fishbot）URDF'
            elif 'front_left_wheel_rotor' in links:
                marker = '  ← 实车（manda）URDF'
            print('    %d) %d 个 link%s' % (index, len(links), marker))
        problems.append(
            '有 %d 个 robot_state_publisher 在同一个 /robot_description 上互相覆盖，'
            'RViz RobotModel 可能显示成仿真的机器人' % len(unique))
    elif unique:
        print('  ✅ 只有 1 种 URDF')
    else:
        print('  ⚠️  没有收到（robot_state_publisher 未运行？）')

    # ---- 3) /scan 发布者 ----
    print('\n[3] /scan 发布者')
    publishers = node.count_publishers('/scan')
    print('  发布者数量: %d，本节点 %.1fHz 收到'
          % (publishers, node.scan_count / elapsed))
    if publishers > 1:
        problems.append('/scan 有 %d 个发布者（实车雷达 + 仿真 laserscan）'
                        % publishers)

    rclpy.shutdown()

    # ---- 结论 ----
    print('\n' + '=' * 68)
    if problems:
        print(' 结论：检测到 %d 类冲突' % len(problems))
        for item in problems:
            print('   · ' + item)
        print('\n 为什么终端刷屏：')
        print('   仿真以约 40Hz 用仿真时钟发布 odom->base_footprint，')
        print('   tf2 的缓存按「子帧名」建立，实车 EKF 已用墙钟写入同一个')
        print('   base_footprint，于是每一帧仿真数据都被判为「过去的数据」，')
        print('   每个持有 TF 监听的节点（EKF/slam_toolbox/AMCL/costmap/')
        print('   json_waypoint_navigator…）都会逐条打印 TF_OLD_DATA。')
        print('\n 处理办法（任选其一，推荐第 1 条）：')
        print('   1) 停掉仿真：在跑 Gazebo 的那台机器上关闭 gzserver/gazebo 窗口')
        print('      或执行: pkill -f gzserver; pkill -f gazebo')
        print('   2) 让仿真换域启动：在仿真终端先 export ROS_DOMAIN_ID=7')
        print('      再启动仿真，实车继续用域 0，两边互不可见')
        print('=' * 68)
        return 1

    print(' ✅ 未检测到冲突')
    print('=' * 68)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
