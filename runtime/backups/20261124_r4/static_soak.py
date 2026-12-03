#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""static_soak.py — 定位 + 导航栈「静止长测」

用法：
    python3 tools/static_soak.py 300        # 跑 300 s
    python3 tools/static_soak.py 300 --window 30

设计要点（2026-11-24 重写）
--------------------------------------------------------------------------
1) **绝不订阅 PointCloud2。**
   实测：纯 Python 节点以 BEST_EFFORT/depth=20 订阅 /rslidar_points_be，
   只能拿到 5.07 Hz、最大到达间隔 1.100 s；而同一时刻 C++ 的
   pointcloud_to_laserscan 稳定 9.4~9.6 Hz。
   ⇒ rclpy 反序列化 1.4 MB 的 86400 点云跟不上 10 Hz。长测脚本若自己
     订阅点云，测出来的就是"测量工具自己的瓶颈"，还会把整机负载推高。
   点云真实帧率请看 cloud_qos_relay 的 C++ 日志
   （每 50 帧打印 avg=..Hz gap_max=..s），那是订阅端为 C++ reliable 的量。
2) **用 /scan 判点云链路存活。**
   /scan 由 pointcloud_to_laserscan 逐帧消费点云产出，是点云的下游；
   点云一停，scan 在 0.1 s 内跟着停。LaserScan 只有 720 个浮点，
   Python 处理毫无压力（实测稳 9.5 Hz）。
3) 帧率用**累计计数差分**，不在窗口里清空列表（旧版先 clear 再拿累计值
   相减，导致出现负频率）。
4) 位姿必须按 T_map_base = T_map_odom × T_odom_base 合成后再比首末，
   不能直接比 map->odom 的平移量。
5) 判"是否误锁存"看的是可观测后果：导航各 lifecycle 节点是否仍是 active。

本脚本**只读**：不发布 /cmd_vel，不调用任何动作接口，不发运动指令。
"""
import math
import subprocess
import sys
import threading
import time

import rclpy
import tf2_ros
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import Imu, LaserScan

DURATION = 300.0
WINDOW = 30.0
ARGS = [a for a in sys.argv[1:]]
if ARGS and not ARGS[0].startswith('-'):
    DURATION = float(ARGS[0])
if '--window' in ARGS:
    WINDOW = float(ARGS[ARGS.index('--window') + 1])

SCAN_MAX_GAP_OK = 0.35      # 10 Hz 正常应 ~0.10 s；>0.35 s 说明丢帧
TF_MAX_GAP_OK = 0.35        # map->odom 由 AMCL 以 ~10 Hz 更新
DRIFT_OK = 0.05             # 静止 5 min 位姿漂移上限（米）

NAV_NODES = ('/controller_server', '/planner_server', '/bt_navigator',
             '/behavior_server', '/velocity_smoother', '/smoother_server')


def lifecycle_states():
    out = {}
    try:
        r = subprocess.run(['ros2', 'lifecycle', 'get', '/controller_server'],
                           capture_output=True, text=True, timeout=10)
        out['/controller_server'] = (r.stdout or r.stderr).strip() or '?'
    except Exception:  # noqa: BLE001
        out['/controller_server'] = 'timeout'
    # 其余节点批量查询（ros2 lifecycle 一次只能查一个）
    for n in NAV_NODES[1:]:
        try:
            r = subprocess.run(['ros2', 'lifecycle', 'get', n],
                               capture_output=True, text=True, timeout=10)
            out[n] = (r.stdout or r.stderr).strip() or '?'
        except Exception:  # noqa: BLE001
            out[n] = 'timeout'
    return out


def qyaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(mo, ob):
    """T_map_base = T_map_odom × T_odom_base（只用到平面量）。"""
    y1 = qyaw(mo.transform.rotation)
    y2 = qyaw(ob.transform.rotation)
    c, s = math.cos(y1), math.sin(y1)
    x = (mo.transform.translation.x
         + c * ob.transform.translation.x
         - s * ob.transform.translation.y)
    y = (mo.transform.translation.y
         + s * ob.transform.translation.x
         + c * ob.transform.translation.y)
    return (x, y, math.atan2(math.sin(y1 + y2), math.cos(y1 + y2)))


def main():
    rclpy.init()

    # ★ 2026-11-24：消息计数与 TF 采样必须**分线程**。
    #   旧版把两者放在同一个单线程 executor 里：主循环调 lookup_transform
    #   期间 /scan 的回调得不到执行，回调队列一满就丢帧，于是测出来
    #   “/scan 偶尔 0.7 s 空档”——那是测量工具自己造的假象（同时 C++ 的
    #   cloud_qos_relay 日志显示点云稳 10.1 Hz、gap_max 0.11 s）。
    count_node = Node('static_soak_count')
    tf_node = Node('static_soak_tf')

    cnt = {'scan': 0, 'imu': 0}      # 累计计数（差分求速率，绝不清零）
    gap = {'scan': 0.0, 'imu': 0.0}  # 本窗口内最大到达间隔
    last = {'scan': None, 'imu': None}

    def on_scan(_m):
        now = time.monotonic()
        cnt['scan'] += 1
        if last['scan'] is not None:
            gap['scan'] = max(gap['scan'], now - last['scan'])
        last['scan'] = now

    def on_imu(_m):
        now = time.monotonic()
        cnt['imu'] += 1
        if last['imu'] is not None:
            gap['imu'] = max(gap['imu'], now - last['imu'])
        last['imu'] = now

    q_be = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.VOLATILE,
                      history=HistoryPolicy.KEEP_LAST)
    count_node.create_subscription(LaserScan, '/scan', on_scan, q_be)
    count_node.create_subscription(Imu, '/imu/data_raw', on_imu, q_be)

    count_exec = SingleThreadedExecutor()
    count_exec.add_node(count_node)
    stop = threading.Event()

    def spin_counts():
        while not stop.is_set():
            count_exec.spin_once(timeout_sec=0.02)

    th = threading.Thread(target=spin_counts, daemon=True)
    th.start()

    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, tf_node)
    tf_exec = SingleThreadedExecutor()
    tf_exec.add_node(tf_node)

    def tf_ready():
        """预热到两条 TF 都能查到为止（最多 30 s）。"""
        t_end = time.monotonic() + 30.0
        while time.monotonic() < t_end:
            tf_exec.spin_once(timeout_sec=0.02)
            try:
                buf.lookup_transform('map', 'odom_combined', rclpy.time.Time())
                buf.lookup_transform('odom_combined', 'base_footprint',
                                     rclpy.time.Time())
                return True
            except Exception:  # noqa: BLE001
                continue
        return False

    if not tf_ready():
        print('✗ TF 预热 30 s 仍未就绪（map->odom_combined 或 '
              'odom_combined->base_footprint 缺失），不开始长测', flush=True)
        stop.set()
        rclpy.shutdown()
        return 2
    # 预热期收到的消息不计入统计
    base_cnt = dict(cnt)
    gap['scan'] = 0.0
    gap['imu'] = 0.0

    print('静止长测 %.0f s（窗口 %.0f s）｜只读，不发送任何运动指令'
          % (DURATION, WINDOW), flush=True)
    print('点云帧率请另行查看 cloud_qos_relay 的 C++ 日志'
          '（本脚本用 /scan 判点云链路存活）', flush=True)
    print('%-7s %7s %7s %8s %7s %7s %8s %8s %8s'
          % ('时间', 'scan', '扫描最大', 'imu', 'TF失败', 'TF>0.35',
             'x', 'y', 'yaw'), flush=True)

    tot = {'tf_fail': 0, 'tf_gap': 0}
    first_pose = None
    last_pose = None
    prev_mo = None
    win_tf_fail = 0
    win_tf_gap = 0

    t_start = time.monotonic()
    next_report = t_start + WINDOW
    prev_cnt = dict(base_cnt)

    while time.monotonic() - t_start < DURATION:
        tick = time.monotonic() + 0.02
        while time.monotonic() < tick:
            tf_exec.spin_once(timeout_sec=0.005)
        try:
            mo = buf.lookup_transform('map', 'odom_combined',
                                      rclpy.time.Time())
            ob = buf.lookup_transform('odom_combined', 'base_footprint',
                                      rclpy.time.Time())
            st = mo.header.stamp.sec + mo.header.stamp.nanosec / 1e9
            if prev_mo is not None and (st - prev_mo) > TF_MAX_GAP_OK:
                win_tf_gap += 1
            prev_mo = st
            pose = compose(mo, ob)
            if first_pose is None:
                first_pose = pose
            last_pose = pose
        except Exception:  # noqa: BLE001
            win_tf_fail += 1

        if time.monotonic() >= next_report:
            next_report += WINDOW
            el = time.monotonic() - t_start
            r_scan = (cnt['scan'] - prev_cnt['scan']) / WINDOW
            r_imu = (cnt['imu'] - prev_cnt['imu']) / WINDOW
            tot['tf_fail'] += win_tf_fail
            tot['tf_gap'] += win_tf_gap
            p = last_pose or (float('nan'),) * 3
            print('%-7.0f %7.2f %7.3f %8.2f %7d %7d %8.3f %8.3f %8.3f'
                  % (el, r_scan, gap['scan'], r_imu, win_tf_fail, win_tf_gap,
                     p[0], p[1], p[2]), flush=True)
            prev_cnt = dict(cnt)
            gap['scan'] = 0.0
            gap['imu'] = 0.0
            win_tf_fail = 0
            win_tf_gap = 0

    print('')
    print('=== 汇总 ===')
    print('TF 查询失败总数       : %d' % tot['tf_fail'])
    print('map->odom >%.2fs 空档 : %d' % (TF_MAX_GAP_OK, tot['tf_gap']))
    drift = 0.0
    dyaw = 0.0
    if first_pose and last_pose:
        drift = math.hypot(last_pose[0] - first_pose[0],
                           last_pose[1] - first_pose[1])
        dyaw = abs(math.atan2(math.sin(last_pose[2] - first_pose[2]),
                              math.cos(last_pose[2] - first_pose[2])))
        print('静止位姿漂移          : %.4f m（应 <%.2f）' % (drift, DRIFT_OK))
        print('静止航向漂移          : %.4f rad' % dyaw)

    states = lifecycle_states()
    bad = []
    for n, s in states.items():
        print('%-22s: %s' % (n, s))
        if 'active' not in s:
            bad.append(n)

    print('')
    ok = (tot['tf_fail'] == 0 and tot['tf_gap'] == 0 and not bad
          and drift < DRIFT_OK)
    print('长测结论: %s' % ('通过 ✅' if ok else '未通过 ❌'))
    if bad:
        print('  未 active 的节点: %s（很可能被 motion_guard 误锁存）'
              % ', '.join(bad))
    stop.set()
    th.join(timeout=2.0)
    tf_exec.shutdown()
    count_exec.shutdown()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
