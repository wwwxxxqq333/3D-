#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""诊断：障碍移除后占据为什么不清除。

做法：在障碍中心连续调用 SCAN 的 check_footprint，观察 occupancy 随时间变化，
同时记录点云/位姿是否仍在更新。这样能区分三种可能：
  A) 点云没更新（传感器停） → cloud_updates 不涨
  B) 点云更新了但射线没穿过该体素（几何原因）
  C) log-odds 累积太慢（参数原因）

用法（在动态障碍场景运行时调用）：
  python3 tools/probe_occupancy_clear.py --secs 60 --probe 1.30,0.0,0.357
"""
from __future__ import annotations

import argparse
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node

try:
    from scan_planner_msgs.srv import CheckFootprint
    HAVE_SRV = True
except Exception:  # noqa: BLE001
    HAVE_SRV = False


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--secs', type=float, default=60.0)
    ap.add_argument('--probe', default='1.30,0.0,0.357', help='x,y,z')
    ap.add_argument('--hz', type=float, default=2.0)
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    if not HAVE_SRV:
        print('scan_planner_msgs/srv/CheckFootprint 不可用', flush=True)
        return 2

    p = [float(v) for v in a.probe.split(',')]
    rclpy.init(args=[])
    node = Node('occupancy_clear_probe')
    cli = node.create_client(CheckFootprint, 'check_footprint')
    if not cli.wait_for_service(timeout_sec=10.0):
        print('check_footprint 服务不存在（SCAN 未运行？）', flush=True)
        node.destroy_node(); rclpy.try_shutdown()
        return 2

    print('探针位置 (%.3f, %.3f, %.3f)，%.1f Hz' % (p[0], p[1], p[2], a.hz),
          flush=True)
    records = []
    t0 = time.monotonic()
    period = 1.0 / max(a.hz, 0.1)
    while time.monotonic() - t0 < a.secs:
        req = CheckFootprint.Request()
        req.position = Point(x=p[0], y=p[1], z=p[2])
        req.yaw = 0.0
        fut = cli.call_async(req)
        # ★ 必须 spin，否则 call_async 的 future 永远不完成（实测 0 采样）
        rclpy.spin_until_future_complete(node, fut, timeout_sec=1.0)
        if fut.done() and fut.result() is not None:
            r = fut.result()
            rec = {'t': round(time.monotonic() - t0, 2),
                   'occ': int(r.occupancy), 'model': r.model,
                   'hit': None}
            if r.hit_voxel_valid:
                rec['hit'] = [round(r.hit_voxel_world.x, 3),
                              round(r.hit_voxel_world.y, 3),
                              round(r.hit_voxel_world.z, 3)]
            records.append(rec)
            print('  t=%6.2f occ=%2d model=%s hit=%s'
                  % (rec['t'], rec['occ'], rec['model'], rec['hit']), flush=True)
        time.sleep(period)

    node.destroy_node()
    if rclpy.ok():
        rclpy.try_shutdown()

    if records:
        occ = [r['occ'] for r in records]
        changes = [(records[i]['t'], occ[i - 1], occ[i])
                   for i in range(1, len(occ)) if occ[i] != occ[i - 1]]
        print('\n采样 %d 次，occ 取值集合 %s' % (len(records), sorted(set(occ))))
        print('状态变化: %s' % (changes if changes else '无'))
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as fh:
            json.dump(records, fh, ensure_ascii=False, indent=2)
        print('记录: %s' % a.out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
