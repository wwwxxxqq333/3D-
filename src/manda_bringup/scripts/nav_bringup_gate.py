#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""导航栈 bringup 门控：等 7 个节点真的能应答，再触发 lifecycle STARTUP。

为什么需要它
============
nav2_bringup 的 navigation_launch.py 用 autostart=true 时，
lifecycle_manager 与 7 个 nav2 节点是**同时**启动的。lifecycle_manager 的
createLifecycleServiceClients() 只会等"服务出现在图上"：

    while (!get_state_.wait_for_service(2s)) { ... }   // 无限等

一旦服务宣告出来它就开始 configure，但每个节点宣告服务之后还要建 TF 缓冲、
加载插件、创建多个 DDS 端点。更糟的是复核用的 get_state 只有 2 秒超时：

    uint8_t get_state(const std::chrono::seconds timeout = std::chrono::seconds(2));
                                                       // lifecycle_service_client.hpp:54

在 6 核 A78AE 上同时拉起 8 个 nav2 进程 + 定位侧 13 个进程，
SHM 端口竞争（domain 42 → 17911 起）+ CPU 满载，2 秒经常不够，于是：

    Failed to change state for node: smoother_server.
    Exception: smoother_server/get_state service client: async_send_request failed.
    Failed to bring up all requested nodes. Aborting bringup.

而且失败后没有重试，整栈永久停在 inactive/unconfigured：代价地图不更新
（RViz 看不到膨胀层）、/navigate_to_pose 不存在（点导航车不动）。

本节点做的事
============
1. 等 /lifecycle_manager_navigation/manage_nodes 服务可用
2. 对 7 个节点逐个**真实调用** get_state，确认有应答（不只是服务在图上）
   —— 这一步把上一条 2 秒超时的窗口彻底消掉
3. 调 manage_nodes(STARTUP)
4. 失败则 SHUTDOWN → 再 STARTUP 一次（nav2 的 startup 不幂等，
   必须先 cleanup 回 unconfigured 才能重新 configure）
5. 成功打印 Managed nodes are active，失败明确报错并退出非 0

兜底
====
第 2 步超时不会中断流程，只警告后继续 STARTUP——宁可退回旧行为，
也绝不因为本门控自身的问题把导航彻底卡死。
"""

import argparse
import os
import sys
import time

import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes

# manda_3d_gate.py 与本文件同目录安装（install 里是符号链，源码在同一目录），
# 直接把它所在目录加进 sys.path 最可靠（ros2 run 不会自动加）。
_HERE = os.path.dirname(os.path.realpath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

DEFAULT_NODES = (
    "controller_server",
    "smoother_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "velocity_smoother",
)

PROBE_SERVICE_WAIT = 0.3
PROBE_CALL_TIMEOUT = 1.5
STARTUP_TIMEOUT = 120.0

_LOGGER = None


def log(message):
    if _LOGGER is not None:
        _LOGGER.info("[nav-gate] %s" % message)
    else:
        print("[nav-gate] %s" % message, flush=True)


def warn(message):
    if _LOGGER is not None:
        _LOGGER.warning("[nav-gate] %s" % message)
    else:
        print("[nav-gate][WARN] %s" % message, flush=True)


def _check_3d(node, args):
    """C 阶段：STARTUP 之后校验 3D 障碍源。返回 (ok, 说明)。"""
    try:
        from manda_3d_gate import check_post_activate as check_3d_source
        from manda_3d_gate import _node_names
    except Exception as error:  # noqa: BLE001
        return False, ("无法导入 manda_3d_gate（%s）；"
                       "检查 install/manda_bringup/lib/manda_bringup/manda_3d_gate.py"
                       % error)

    clouds = tuple(t.strip() for t in args.cloud_topics.split(",") if t.strip())
    costs = tuple(t.strip() for t in args.costmap_topics.split(",") if t.strip())
    voxels = tuple(t.strip() for t in args.voxel_topics.split(",") if t.strip())

    # ★ 2026-11-24：上游存活检查（原始点云必须仍被过滤节点消费）
    # ------------------------------------------------------------
    # 代价图现在订阅的是【自车滤除后】的 /rslidar_points_nav，
    # 原始 /rslidar_points 必须由 nav_cloud_self_filter 消费。不能把
    # perception_health 自身的订阅当作过滤器输入正常。
    # 若只查下游，一旦过滤节点死掉，下游拿到的是"不再更新的旧点云"，
    # 而本检查反而会通过 —— 所以必须同时确认上游有人订阅。
    upstream = tuple(t.strip() for t in args.upstream_topics.split(",")
                     if t.strip())
    up_bad = []
    for t in upstream:
        subs = _node_names(node, t, 'sub')
        if '/nav_cloud_self_filter' not in subs:
            up_bad.append('%s（nav_cloud_self_filter 未订阅；当前=%s）'
                          % (t, sorted(subs) or '无订阅者'))
    if up_bad:
        return False, ('过滤节点的输入无人订阅：%s。'
                       '请确认 nav_cloud_self_filter 已启动'
                       % '; '.join(up_bad))

    # ★ 2026-11-11 七轮：require_voxel 必须是 False。
    #   /local_costmap/voxel_grid 在 STVL 下是 TRANSIENT_LOCAL 且低频，
    #   后加入的 VOLATILE 订阅者常常收不到样本（实测 0 帧），
    #   而 _check_3d 的判据本该是「点云被代价图订阅 + 代价图在更新」。
    #   把它当硬判据 ⇒ 正常系统被判定"3D 障碍源未就绪" → SHUTDOWN →
    #   导航永远起不来（实测踩到）。manda_3d_gate 里该参数默认就是 False，
    #   这里不该覆盖成 True。
    return check_3d_source(node, cloud_topics=clouds, costmap_topics=costs,
                           voxel_topics=voxels, require_voxel=False,
                           timeout=15.0)


def call(node, client, request, timeout):
    future = client.call_async(request)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not future.done():
        rclpy.spin_once(node, timeout_sec=0.05)
    if not future.done():
        return None
    try:
        return future.result()
    except Exception as error:  # noqa: BLE001 - 服务端异常不该炸掉门控
        warn("服务调用异常: %s" % error)
        return None


def state_of(node, name):
    """真实调用 get_state。返回 (ok, 状态 id, 说明)"""
    client = node.create_client(GetState, "/%s/get_state" % name)
    try:
        if not client.wait_for_service(timeout_sec=PROBE_SERVICE_WAIT):
            return False, None, "服务未出现"
        response = call(node, client, GetState.Request(), PROBE_CALL_TIMEOUT)
        if response is None:
            return False, None, "服务在图上但无应答"
        return True, response.current_state.id, response.current_state.label
    finally:
        node.destroy_client(client)


def wait_nodes_ready(node, nodes, timeout):
    """等 7 个节点都能真实应答 get_state。超时只警告不阻断。"""
    log("等待 %d 个导航节点可应答 get_state（最长 %.0f 秒）…"
        % (len(nodes), timeout))
    deadline = time.monotonic() + timeout
    pending = list(nodes)
    last_report = None
    while True:
        pending = [n for n in pending if not state_of(node, n)[0]]
        if not pending:
            log("全部节点已就绪（get_state 均可应答）✅")
            return True
        report = ", ".join(pending)
        if report != last_report:
            log("  仍在等待: %s" % report)
            last_report = report
        if time.monotonic() >= deadline:
            warn("等待超时，未就绪: %s —— 继续 STARTUP（退回旧行为）" % report)
            return False
        time.sleep(0.5)


def manage(node, client, command, timeout, label):
    log("发送 %s …" % label)
    response = call(node, client, ManageLifecycleNodes.Request(command=command),
                    timeout)
    if response is None:
        warn("%s 无响应" % label)
        return False
    if not response.success:
        warn("%s 返回失败" % label)
        return False
    log("%s 成功 ✅" % label)
    return True


def main():
    global _LOGGER
    parser = argparse.ArgumentParser(
        description="nav2 导航栈 bringup 门控（等节点就绪后再 lifecycle STARTUP）")
    parser.add_argument("--timeout", type=float, default=90.0,
                        help="等待节点就绪的时间（秒），默认 90")
    parser.add_argument("--manager", default="lifecycle_manager_navigation",
                        help="lifecycle_manager 节点名")
    parser.add_argument("--nodes", default=",".join(DEFAULT_NODES),
                        help="逗号分隔的节点名列表")
    parser.add_argument("--retries", type=int, default=1,
                        help="STARTUP 失败后的重试次数，默认 1")
    parser.add_argument("--service-timeout", type=float, default=30.0,
                        help="等 manage_nodes 服务出现的时间（秒），默认 30")
    # ---- C 阶段（2026-11-11 新增）----
    # 为什么放在 STARTUP 之后：代价图节点在 configure 时才开始订阅点云，
    # 在 activate 之后才会真正更新。把"点云被订阅/代价图在更新"放在导航启动
    # 之前检查，逻辑上永远不可能通过（上一版的错误）。
    parser.add_argument("--require-3d-source", action="store_true",
                        help="STARTUP 后校验 3D 点云已被代价图订阅且局部代价图持续更新；"
                             "体素话题仅作可选佐证，不通过则 SHUTDOWN 导航栈")
    parser.add_argument("--cloud-topics", default="/rslidar_points_nav",
                        help="逗号分隔的点云话题（★ 必须是代价图实际订阅的"
                             "那一路：自车滤除后的 /rslidar_points_nav）")
    # ★ 2026-11-24：上游存活检查。代价图改为订阅过滤后点云后，
    #   若只查下游，过滤节点死掉时本门禁仍会通过（下游只是不再更新）。
    parser.add_argument("--upstream-topics", default="/rslidar_points",
                        help="逗号分隔的上游点云话题，必须由 nav_cloud_self_filter 订阅")
    parser.add_argument("--costmap-topics",
                        default="/local_costmap/costmap,/global_costmap/costmap",
                        help="逗号分隔的代价图话题")
    parser.add_argument("--voxel-topics",
                        default="/local_costmap/voxel_grid,/global_costmap/voxel_grid",
                        help="逗号分隔的体素层话题")
    # launch_ros 会自动追加 `--ros-args -r __node:=nav_bringup_gate`，
    # 必须允许未知参数，否则 Node() 里一起就 exit code 2 直接退出。
    args, unknown = parser.parse_known_args()
    if unknown:
        # --ros-args / -r 及其后的映射是本节点自己的参数，不算意外
        unexpected = [a for a in unknown
                      if a not in ("--ros-args", "-r", "--remap")
                      and not a.startswith("__node:=")
                      and not a.startswith("__ns:=")]
        if unexpected:
            warn("忽略未识别参数: %s" % " ".join(unexpected))

    nodes = [n.strip().lstrip("/") for n in args.nodes.split(",") if n.strip()]

    rclpy.init()
    node = Node("manda_nav_bringup_gate")
    _LOGGER = node.get_logger()
    manager_service = "/%s/manage_nodes" % args.manager.lstrip("/")
    client = node.create_client(ManageLifecycleNodes, manager_service)
    try:
        deadline = time.monotonic() + args.service_timeout
        while not client.wait_for_service(timeout_sec=1.0):
            if time.monotonic() >= deadline:
                warn("%s 在 %.0f 秒内未出现，门控放弃（lifecycle_manager 未启动？）"
                     % (manager_service, args.service_timeout))
                return 2
            log("等待 %s …" % manager_service)

        wait_nodes_ready(node, nodes, args.timeout)

        for attempt in range(1, args.retries + 2):
            if manage(node, client, ManageLifecycleNodes.Request.STARTUP,
                      STARTUP_TIMEOUT, "STARTUP（第 %d 次）" % attempt):
                log("导航栈已激活：Managed nodes are active ✅")

                # ---- C 阶段：放行前校验 3D 障碍源 ----
                # 只在 STARTUP 之后做，因为代价图必须先 configure/activate。
                if args.require_3d_source:
                    ok3d, why3d = _check_3d(node, args)
                    if not ok3d:
                        warn("3D 障碍源未就绪，导航栈将被 SHUTDOWN 以阻止动车：")
                        warn("  " + why3d)
                        manage(node, client,
                               ManageLifecycleNodes.Request.SHUTDOWN, 60.0,
                               "SHUTDOWN（3D 障碍源未就绪）")
                        return 3
                    log("3D 障碍源已就绪 ✅")
                else:
                    log("未指定 --require-3d-source，跳过 3D 障碍源校验")

                log("导航栈已放行：定位、点云障碍输入、代价图均已验证")
                return 0
            if attempt > args.retries:
                break
            # nav2 的 startup 不幂等：已 configure 的节点无法再次 configure，
            # 必须先 SHUTDOWN 退回 unconfigured 再重来。
            warn("先 SHUTDOWN 复位，再重试 STARTUP")
            manage(node, client, ManageLifecycleNodes.Request.SHUTDOWN, 60.0,
                   "SHUTDOWN（复位）")
            time.sleep(1.0)

        warn("STARTUP 失败。排查：")
        warn("  1) 上一份导航端点是否已清理："
             "ros2 run manda_bringup wait_nav_services_gone --verbose")
        warn("  2) lifecycle_manager 日志里的 Failed to change state for node")
        warn("  3) 复位后重来：Ctrl+C 本 launch，等 10 秒再 "
             "ros2 run manda_bringup manda nav start")
        return 1
    finally:
        node.destroy_client(client)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
