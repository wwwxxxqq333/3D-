#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
wait_ready.py — 导航前就绪门控（rclpy 直连，不依赖 ros2 CLI / daemon）

为什么不用 ros2 CLI
===================
2026-10-21 事故：`wheeltec_nav2.launch.py` 在 `/amcl` 已 active 的情况下，
等了 90 秒后报 `/amcl 未进入 active` 并中止启动。根因不在 AMCL，而在
`ros2 lifecycle get` 这条 CLI：
  · 它依赖 ros2 daemon 的节点缓存；
  · 当 FastDDS 共享内存端口文件异常（/dev/shm/fastrtps_port* 被删但 _el 残留）
    时，CLI 自己的 DDS 参与者初始化失败 → 服务发现不到 /amcl/get_state
  · 于是 CLI 超时返回非零 → 门控误判 AMCL 未激活 → 导航被无辜拦下
本工具全部用 rclpy 直连（与 wait_topics 一致），不经过 daemon，
因此 SHM/daemon 抖动不会再把"正常状态"误判成"未就绪"。

检查顺序与退出码
================
  1  话题：/scan、/odom_combined、/map 都要有数据
  2  生命周期：/map_server、/amcl 都必须是 ACTIVE(3)
  3  TF：map -> base_footprint 可查询（AMCL 已产出有效位姿）
  4  位姿记忆：/pose_memory/ready == true
  5  定位质量：扫描-地图拟合残差达标（需 --require-pose-quality）
  6  3D 障碍源：点云被代价图订阅且局部代价图持续更新；体素话题可选
     （需 --require-3d-source）
  0  全部通过

第 5/6 段为什么存在（2026-11-11 新增）
======================================
前 4 段只证明"节点都起来了"。它们无法回答下面两个真正决定"能不能动车"的问题：

  ① 定位到底对不对？
     节点 ACTIVE、TF 有值、协方差很小，都可能发生在【AMCL 收敛到错误位姿】时。
     2026-10-29 现场：σx=5 mm、σyaw=0.8°，但扫描端点离墙 0.15 m，
     车体足迹净空 0.05 m（等于贴在墙里）。指标全绿，车不能动车。

  ② 3D 障碍源到底有没有生效？
     "插件写进 YAML" 不等于 "运行时真的订阅了点云且代价图在更新"。
     方案明确禁止把前者当后者。

因此这两段默认【不启用】（保持旧行为兼容），由 `--require-pose-quality` /
`--require-3d-source` 显式开启；3D 模式入口下应当开启。

为什么需要 --skip-tf
====================
初始化（给 /initialpose）之前，AMCL 必然还没有位姿，因此不会有
map -> odom_combined，也就不存在 map -> base_footprint。
这是“先有鸡还是先有蛋”，所以初始化前的门控必须跳过第 3 步，
否则会自己把自己拦住（2026-10-21 换新图后 reset_origin 就踩了这个坑）。

用法
====
  ros2 run manda_bringup wait_ready                       # 导航前完整检查
  ros2 run manda_bringup wait_ready --timeout 120
  ros2 run manda_bringup wait_ready --skip-pose-memory    # 只验证定位链路
  ros2 run manda_bringup wait_ready --topics-only         # 只查传感器
  ros2 run manda_bringup wait_ready --skip-tf --skip-pose-memory  # 初始化前
  ros2 run manda_bringup wait_ready --require-pose-quality --require-3d-source
"""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)
from rclpy.time import Time

from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

EXIT_OK = 0
EXIT_TOPICS = 1
EXIT_LIFECYCLE = 2
EXIT_TF = 3
EXIT_POSE_MEMORY = 4
EXIT_POSE_QUALITY = 5
EXIT_3D_SOURCE = 6
EXIT_MAPPING_ADMISSION = 7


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


class Ready(Node):
    def __init__(self):
        super().__init__('wait_ready')
        self.seen = {'scan': 0, 'odom': 0, 'map': 0}
        self.map_info = None
        self.ready = None
        self.status = None
        self.create_subscription(LaserScan, '/scan',
                                 lambda m: self._bump('scan'), sensor_qos())
        self.create_subscription(Odometry, '/odom_combined',
                                 lambda m: self._bump('odom'), sensor_qos())
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched_qos())
        self.create_subscription(Bool, '/pose_memory/ready', self.on_ready, latched_qos())
        self.create_subscription(String, '/pose_memory/status', self.on_status,
                                 latched_qos())
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def _bump(self, key):
        self.seen[key] += 1

    def on_map(self, msg):
        self.seen['map'] = 1
        self.map_info = msg.info

    def on_ready(self, msg):
        self.ready = bool(msg.data)

    def on_status(self, msg):
        self.status = msg.data


def spin_until(node, predicate, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return True
    return predicate()


def check_topics(node, timeout):
    def done():
        return all(node.seen.values())

    print('[1/4] 等待 /scan、/odom_combined、/map …', flush=True)
    if not spin_until(node, done, timeout):
        missing = [k for k, v in node.seen.items() if not v]
        print('  ❌ 缺少数据: %s' % ' '.join(missing), flush=True)
        return False
    info = node.map_info
    print('  ✅ 三话题就绪（map=%dx%d res=%.3f）'
          % (info.width, info.height, info.resolution), flush=True)
    return True


def query_state(node, name, timeout):
    """用 rclpy 调用 <name>/get_state，返回 State id 或 None。"""
    client = node.create_client(GetState, '%s/get_state' % name)
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(GetState.Request())
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not future.done():
            rclpy.spin_once(node, timeout_sec=0.05)
        if not future.done():
            return None
        return future.result().current_state.id
    finally:
        node.destroy_client(client)


def check_lifecycle(node, timeout):
    print('[2/4] 等待 /map_server、/amcl 进入 ACTIVE …', flush=True)
    wanted = {'/map_server': None, '/amcl': None}
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        changed = False
        for name in wanted:
            if wanted[name] == State.PRIMARY_STATE_ACTIVE:
                continue
            state = query_state(node, name, 5.0)
            if state != wanted[name]:
                changed = True
            wanted[name] = state
        if all(v == State.PRIMARY_STATE_ACTIVE for v in wanted.values()):
            print('  ✅ map_server / amcl 均 ACTIVE', flush=True)
            return True
        if not changed:
            time.sleep(1.0)
        else:
            for name, state in wanted.items():
                if state != State.PRIMARY_STATE_ACTIVE:
                    label = {None: '无响应'}.get(
                        state, 'state=%d' % state if state is not None else '无响应')
                    print('  等待 %s … %s' % (name, label), flush=True)
    print('  ❌ 生命周期未就绪: %s'
          % ', '.join('%s=%s' % (n, 'ACTIVE' if s == State.PRIMARY_STATE_ACTIVE
                                 else ('无响应' if s is None else 'state=%d' % s))
                      for n, s in wanted.items()), flush=True)
    return False


def check_tf(node, timeout):
    print('[3/4] 等待 TF map -> base_footprint …', flush=True)

    def done():
        try:
            node.tf.lookup_transform('map', 'base_footprint', Time())
            return True
        except Exception:
            return False

    if spin_until(node, done, timeout):
        print('  ✅ map -> base_footprint 可用（AMCL 已产出有效位姿）', flush=True)
        return True
    print('  ❌ map -> base_footprint 不可用：AMCL 还没有有效位姿', flush=True)
    return False


def check_pose_memory(node, timeout):
    print('[4/4] 等待 /pose_memory/ready=true …', flush=True)
    if spin_until(node, lambda: node.ready is True, timeout):
        print('  ✅ 位姿记忆 READY', flush=True)
        return True
    state = '未收到' if node.ready is None else str(node.ready)
    status = node.status or '未收到'
    print('  ❌ 位姿记忆未就绪（ready=%s, status=%s）' % (state, status), flush=True)
    return False


def main(argv=None):
    parser = argparse.ArgumentParser(add_help=True)
    parser.add_argument('--timeout', type=float, default=90.0,
                        help='每一阶段的最长等待（秒）')
    parser.add_argument('--topics-only', action='store_true')
    parser.add_argument('--skip-pose-memory', action='store_true')
    parser.add_argument('--skip-tf', action='store_true',
                        help='跳过 map->base_footprint 检查（初始化前使用）')
    parser.add_argument('--require-pose-quality', action='store_true',
                        help='第5段：要求扫描-地图拟合残差达标（导航准入）')
    parser.add_argument('--require-3d-source', action='store_true',
                        help='第6段：要求 3D 点云被代价图订阅且局部代价图持续更新')
    parser.add_argument('--mapping-admission', action='store_true',
                        help='★ 建图准入模式：只查传感器/时间/外参/采集条件，'
                             '**不查**定位质量与 3D 障碍层。'
                             '旧地图 AMCL 不达标 ≠ 不许采新地图')
    parser.add_argument('--fastlio-config', default='',
                        help='建图准入要校验的 FAST-LIO 配置文件路径')
    args, _ = parser.parse_known_args(argv)

    rclpy.init()
    node = Ready()
    try:
        # ---- 建图准入：与导航准入完全独立的一支 ----
        # ★ 2026-11-11 五轮拆分。建图只依赖传感器/时间/外参/采集条件，
        #   不依赖 /map、AMCL、TF map->base_footprint、代价图。
        if args.mapping_admission:
            from manda_3d_gate import check_mapping_admission  # noqa: WPS433
            ok, why = check_mapping_admission(
                node, config_file=args.fastlio_config)
            if not ok:
                print('  ❌ ' + why, flush=True)
                return EXIT_MAPPING_ADMISSION
            print('✅ 建图准入通过：可以开始采集', flush=True)
            return EXIT_OK

        if not check_topics(node, args.timeout):
            return EXIT_TOPICS
        if args.topics_only:
            print('✅ 仅话题检查模式：通过')
            return EXIT_OK
        if not check_lifecycle(node, args.timeout):
            return EXIT_LIFECYCLE
        if args.skip_tf:
            print('[3/6] 跳过 TF 检查（AMCL 尚未给位姿时属正常）', flush=True)
        elif not check_tf(node, args.timeout):
            return EXIT_TF
        if not args.skip_pose_memory and not check_pose_memory(node, args.timeout):
            return EXIT_POSE_MEMORY

        # ---- 第5/6段：3D 模式专用（默认关闭，需显式开启）----
        need_tf_for_pose = not args.skip_tf
        if args.require_pose_quality:
            if not need_tf_for_pose:
                print('[5/6] 跳过定位质量检查（--skip-tf 时无位姿可评）', flush=True)
            else:
                from manda_3d_gate import check_pose_quality  # noqa: WPS433
                ok, why = check_pose_quality(
                    node, node.tf, timeout=max(20.0, args.timeout * 0.3))
                if not ok:
                    print('  ❌ ' + why, flush=True)
                    return EXIT_POSE_QUALITY
        else:
            print('[5/6] 跳过定位质量检查（未指定 --require-pose-quality）', flush=True)

        if args.require_3d_source:
            from manda_3d_gate import check_3d_source  # noqa: WPS433
            ok, why = check_3d_source(node, timeout=args.timeout * 0.2)
            if not ok:
                print('  ❌ ' + why, flush=True)
                return EXIT_3D_SOURCE
        else:
            print('[6/6] 跳过 3D 障碍源检查（未指定 --require-3d-source）', flush=True)

        print('✅ 全部就绪：可以启动导航')
        return EXIT_OK
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
