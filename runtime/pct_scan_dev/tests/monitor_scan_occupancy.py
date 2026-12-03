#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""只读监控：确认 SCAN 的占据栅格**真的**接收并更新了点云。

判据（缺一不可）：
  1. /grid_map/occupancy 有消息（帧数 > 0）
  2. 相邻两帧的点集不同（不是同一帧被重复发布）
  3. 点数随时间变化（说明在逐帧融合，而不是发一个静态地图）
  4. body_pose / sensor_pose 真实到达（驱动 grid_map 的 extrinsic 路径）

本脚本只订阅，不发布任何东西。
"""
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry


def pc2_xyz(msg):
    if msg.point_step == 0 or msg.width * msg.height == 0:
        return np.zeros((0, 3), dtype=np.float32)
    names = [f.name for f in msg.fields]
    have = [n for n in ('x', 'y', 'z') if n in names]
    if len(have) != 3:
        return np.zeros((0, 3), dtype=np.float32)
    off = {n: msg.fields[names.index(n)].offset for n in ('x', 'y', 'z')}
    n = msg.width * msg.height
    row = np.frombuffer(bytes(msg.data[:n * msg.point_step]),
                        dtype=np.uint8).reshape(n, msg.point_step)
    return np.stack([row[:, off[k]:off[k] + 4].copy().view('<f4').reshape(-1)
                     for k in ('x', 'y', 'z')], axis=1)


class Monitor(Node):
    def __init__(self, seconds):
        super().__init__('scan_occ_monitor')
        self.t_end = time.monotonic() + seconds
        self.occ = []          # [(t, npts, hash, bbox)]
        self.body = 0
        self.sens = 0
        self.body_z = []
        self.sens_frames = set()

        qos = QoSProfile(depth=5,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(PointCloud2, '/grid_map/occupancy', self.on_occ, qos)
        self.create_subscription(PointCloud2, '/grid_map/occupancy_inflate',
                                 self.on_occ_inf, qos)
        self.create_subscription(Odometry, 'body_pose', self.on_body, 20)
        self.create_subscription(Odometry, 'sensor_pose', self.on_sens, 20)
        self.n_inf = 0

    def on_occ(self, msg):
        xyz = pc2_xyz(msg)
        h = 0
        if len(xyz):
            # 用少量样本做稳定指纹，避免全量 hash 太慢
            sub = xyz[::max(1, len(xyz) // 200)]
            h = int(np.floor(sub * 100).astype(np.int64).sum() % (2 ** 31))
        bbox = ([float(xyz[:, 0].min()), float(xyz[:, 0].max()),
                 float(xyz[:, 1].min()), float(xyz[:, 1].max()),
                 float(xyz[:, 2].min()), float(xyz[:, 2].max())]
                if len(xyz) else None)
        self.occ.append((time.monotonic(), len(xyz), h, bbox, msg.header.frame_id))

    def on_occ_inf(self, msg):
        self.n_inf += 1

    def on_body(self, msg):
        self.body += 1
        s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.sens_frames.add((msg.header.frame_id, msg.child_frame_id))
        self.body_z.append(msg.pose.pose.position.z)

    def on_sens(self, msg):
        self.sens += 1


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 25.0
    rclpy.init()
    node = Monitor(secs)
    while time.monotonic() < node.t_end:
        rclpy.spin_once(node, timeout_sec=0.2)
    rclpy.spin_once(node, timeout_sec=0.05)

    print('=' * 74)
    print('监控 %.1f s 结果' % secs)
    print('=' * 74)
    print('body_pose 收到 %d 条   sensor_pose 收到 %d 条' % (node.body, node.sens))
    print('  body_pose 的 (parent,child) = %s' % (node.sens_frames or '无'))
    if node.body_z:
        print('  body_pose z 范围 [%.3f, %.3f]（应≈雷达高度 0.3716）'
              % (min(node.body_z), max(node.body_z)))
    print('/grid_map/occupancy_inflate 收到 %d 条' % node.n_inf)
    print('/grid_map/occupancy 收到 %d 帧' % len(node.occ))

    if not node.occ:
        print('\n判定: FAIL —— 占据栅格**从未**发布 → 碰撞地图没有接收点云')
        return 1

    frames = node.occ
    print('\n前 8 帧与后 8 帧（点数 / 指纹前 6 位 / 包围盒）:')
    show = frames[:8] + ([('...',)] if len(frames) > 16 else []) + frames[-8:]
    for f in show:
        if len(f) == 1:
            print('  ...')
            continue
        t, n, h, bb, fid = f
        bbs = ('x[%.2f,%.2f] y[%.2f,%.2f] z[%.2f,%.2f]'
               % tuple(bb)) if bb else '空'
        print('  n=%6d  hash=%08x  %s  frame=%s' % (n, h & 0xffffffff, bbs, fid))

    counts = [f[1] for f in frames]
    hashes = [f[2] for f in frames]
    uniq_hash = len(set(hashes))
    nonzero = [c for c in counts if c > 0]

    ok_msg = len(frames) > 0
    ok_nonzero = len(nonzero) > 0
    ok_change = uniq_hash > 1
    ok_counts = (len(set(nonzero)) > 1) if nonzero else False

    print('\n判据:')
    print('  ① 有消息                : %s (%d 帧)' % ('PASS' if ok_msg else 'FAIL', len(frames)))
    print('  ② 非空帧                : %s (最大 %d 点)'
          % ('PASS' if ok_nonzero else 'FAIL', max(counts) if counts else 0))
    print('  ③ 帧内容不同(指纹)      : %s (不同指纹 %d / 共 %d 帧)'
          % ('PASS' if ok_change else 'FAIL', uniq_hash, len(frames)))
    print('  ④ 点数随时间变化        : %s (不同点数取值 %d 种)'
          % ('PASS' if ok_counts else 'FAIL', len(set(nonzero))))
    print('  ⑤ body/sensor pose 到达 : %s (body=%d, sensor=%d)'
          % ('PASS' if (node.body > 0 and node.sens > 0) else 'FAIL',
             node.body, node.sens))

    allok = ok_msg and ok_nonzero and ok_change and ok_counts and node.body > 0
    print('\n总计: %s' % ('PASS —— 碰撞地图实际接收并更新了实时点云'
                          if allok else 'FAIL'))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if allok else 1


if __name__ == '__main__':
    raise SystemExit(main())
