#!/usr/bin/env python3
"""定位准入评估（与门控共用同一套计算函数）。

★ 2026-11-11 五轮重写
--------------------
上一轮出过"探针 429 点 / 门控 364 点"的对照不一致：两套代码各自订阅、
各自取帧、各自定义分母。本脚本改成：

    from manda_3d_gate import evaluate_scan_fit, format_scan_fit

即**校验逻辑唯一**，本脚本只是"取一帧、打印、给分布"的外壳。
取帧口径与门控完全一致（先取 /map，再取新鲜 /scan，TF 用 scan 自身时戳）。

旧的 5 假设归因脚本保留为 diag_loc_residual_5hyp.py.bak_20261111。

用法：
  python3 tools/airy/diag_loc_residual.py
  python3 tools/airy/diag_loc_residual.py --frames 5
只读，不发布任何消息（不设位姿、不发运动指令）。
"""
import argparse
import os
import sys
import time

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
WORKSPACE = os.path.abspath(os.path.join(SCRIPT_DIR, '..', '..'))
GATE_DIR = os.path.join(WORKSPACE, 'src', 'manda_bringup', 'scripts')

import rclpy                       # noqa: E402
from rclpy.node import Node        # noqa: E402
from rclpy.time import Time  # noqa: E402,F401 （已不再使用：禁止最新 TF 回退）
from rclpy.qos import (            # noqa: E402
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy)
from nav_msgs.msg import OccupancyGrid   # noqa: E402
from sensor_msgs.msg import LaserScan    # noqa: E402
import tf2_ros                     # noqa: E402


def _load_gate():
    """优先用安装目录那份（与门控同一个文件），退回源码目录。"""
    cands = [GATE_DIR]
    try:
        from ament_index_python.packages import get_package_share_directory
        cands.insert(0, get_package_share_directory('manda_bringup'))
    except Exception:  # noqa: BLE001
        pass
    for path in cands:
        if os.path.isfile(os.path.join(path, 'manda_3d_gate.py')):
            if path not in sys.path:
                sys.path.insert(0, path)
            break
    import manda_3d_gate  # noqa: WPS433
    return manda_3d_gate


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--frames', type=int, default=1, help='连续评估多少帧')
    args = ap.parse_args()

    gate = _load_gate()

    rclpy.init()
    node = Node('diag_loc_residual')
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)

    RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                          history=HistoryPolicy.KEEP_LAST)
    LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST)

    box = {'scan': None, 'n': 0}

    def cb_scan(m):
        box['scan'] = m
        box['n'] += 1

    node.create_subscription(LaserScan, '/scan', cb_scan, RELIABLE)
    node.create_subscription(OccupancyGrid, '/map',
                             lambda m: box.setdefault('map', m), LATCHED)

    # 与门控同序：先 /map（TRANSIENT_LOCAL 可能慢），再 /scan
    t0 = time.time()
    while time.time() - t0 < 10 and 'map' not in box:
        rclpy.spin_once(node, timeout_sec=0.2)
    if 'map' not in box:
        print('❌ 收不到 /map：定位服务没起，或 ROS_DOMAIN_ID 不一致')
        rclpy.shutdown()
        return 2
    t0 = time.time()
    while time.time() - t0 < 10 and box['scan'] is None:
        rclpy.spin_once(node, timeout_sec=0.2)
    if box['scan'] is None:
        print('❌ 收不到 /scan')
        rclpy.shutdown()
        return 2

    # TF 缓冲预热，避免用 scan 时戳查询时报 extrapolation
    t0 = time.time()
    while time.time() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.2)

    print('共用评估函数：%s' % os.path.realpath(gate.__file__))
    print('阈值：占据点中位 < %.3f m，贴合率 >= %.0f%%，已知占据占比 >= %.0f%%'
          % (gate.POSE_MEDIAN_MAX, gate.POSE_GOOD_RATIO_MIN * 100,
             gate.POSE_OCC_COVERAGE_MIN * 100))

    last = None
    for i in range(max(1, args.frames)):
        # 等一帧新的 scan：保证每轮都是不同帧，且与门控取帧方式一致
        want = box['n'] + 1
        t0 = time.time()
        while time.time() - t0 < 5 and box['n'] < want:
            rclpy.spin_once(node, timeout_sec=0.05)
        scan = box['scan']
        tr = None
        err = ''
        for _ in range(15):
            try:
                tr = buf.lookup_transform('map', scan.header.frame_id,
                                          scan.header.stamp)
                break
            except Exception as exc:  # noqa: BLE001
                err = str(exc)[:70]
                rclpy.spin_once(node, timeout_sec=0.1)
        print('\n--- 第 %d 帧 ---' % (i + 1))
        if tr is None:
            print('  TF map->%s @scan_stamp 不可用：%s'
                  % (scan.header.frame_id, err))
            print('  常见原因：AMCL 未收敛 / 未设初始位姿 / 时戳早于 TF 缓存')
            continue
        # 车体角点要用 base_footprint（激光光心 != 车体中心，相差 0.262 m）
        # ★ 2026-11-24：只用对应时刻 TF，不回退 Time()（最新）。
        #   查不到就跳过本帧并明确报错，避免用错误位姿给出虚假结论。
        base_tr = None
        try:
            base_tr = buf.lookup_transform('map', 'base_footprint',
                                           scan.header.stamp)
        except Exception as exc:  # noqa: BLE001
            print('  ⚠ TF map->base_footprint @scan_stamp 不可用：%s'
                  % str(exc)[:70])
            print('  → 跳过本帧（不得用激光光心位姿代替车体中心）')
            continue
        st = gate.evaluate_scan_fit(scan, box['map'], tr, base_tr=base_tr)
        for line in gate.format_scan_fit(st):
            print('  ' + line)
        last = st

    if last is None:
        rclpy.shutdown()
        return 3

    if 'all_median' in last:
        print('\n=== 残差分布（分母 = 全部有效射线，含未知/图外）===')
        print('  中位 %.3f m   贴合(<=%.2f m) %.1f%%'
              % (last['all_median'], gate.SCAN_FIT_SLICE_TOL,
                 last['all_hit_tol_ratio'] * 100))
    if 'occ_median' in last:
        print('=== 残差分布（分母 = 落在已知占据格的射线）===')
        print('  中位 %.3f m   p90 %.3f m   max %.3f m   贴合 %.1f%%（%d 点）'
              % (last['occ_median'], last['occ_p90'], last['occ_max'],
                 last['occ_hit_tol_ratio'] * 100, last['n_occupied']))
    print('\n判定口径说明：')
    print('  · "已知占据占比" = 落在已知占据格的射线 / 全部有效射线。')
    print('    它低说明【地图覆盖不足】或【位姿偏离】，不是"少算几个点"。')
    print('  · 只在占据格上得到 0 残差 **不能** 说明定位通过：')
    print('    那是"用自己采的点匹配自己建的图"，只证明自洽。')

    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
