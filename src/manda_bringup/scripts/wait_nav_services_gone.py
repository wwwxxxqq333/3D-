#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""确认上一份导航的 lifecycle 服务已从 DDS 图中彻底消失。

为什么需要它
============
nav2 的 lifecycle_manager 在换状态后会用 get_state 复核：

    if (!node_map_[node_name]->change_state(transition) ||
        !(node_map_[node_name]->get_state() == ...))     // lifecycle_manager.cpp:217

而 get_state 的默认超时**只有 2 秒**：

    uint8_t get_state(const std::chrono::seconds timeout = std::chrono::seconds(2));
                                                          // lifecycle_service_client.hpp:54

上一份导航刚被 SIGINT/信号打断、进程已经不在，但它的 DDS 端点可能还在
发现图里。此时新 lifecycle_manager 的
    wait_for_service("/smoother_server/get_state")  → 立刻返回 true（看到残留）
    async_send_request(...)                          → 无人应答
    spin_until_future_complete(..., 2s)              → 超时
    throw "smoother_server/get_state service client: async_send_request failed"

结果就是：
    Failed to change state for node: smoother_server.
    Failed to bring up all requested nodes. Aborting bringup.
整栈永久停在 inactive/unconfigured，代价地图不更新（看不到膨胀层）、
/navigate_to_pose 不存在（点导航车不动）。2026-10-23 13:48 事故即此。

判据
====
逐个目标调用 get_state：
  · wait_for_service 失败            → 服务不在图中，干净，通过
  · 服务在、调用返回 response        → 有活着的实例，**残留**
  · 服务在、调用超时无 response      → 僵尸端点，**残留**
三项全部不是"残留"才退出 0；超时退出 1。

用法
====
    ros2 run manda_bringup wait_nav_services_gone --timeout 30
    ros2 run manda_bringup wait_nav_services_gone --timeout 30 --verbose
"""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import GetState

# 与 nav2_bringup/launch/navigation_launch.py 的 lifecycle_nodes 保持一致
DEFAULT_NODES = (
    "controller_server",
    "smoother_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "velocity_smoother",
)

# 单次探测的预算：wait_for_service 短，调用也短。真正要等的是
# Fast DDS 把僵尸端点从发现图里摘掉，靠外层循环反复探测。
PROBE_SERVICE_WAIT = 0.3
PROBE_CALL_TIMEOUT = 1.0


def probe(node, name):
    """返回 (clean: bool, detail: str)"""
    service = "/%s/get_state" % name
    client = node.create_client(GetState, service)
    try:
        if not client.wait_for_service(timeout_sec=PROBE_SERVICE_WAIT):
            return True, "服务不存在（已清理）"

        future = client.call_async(GetState.Request())
        deadline = time.monotonic() + PROBE_CALL_TIMEOUT
        while time.monotonic() < deadline and not future.done():
            rclpy.spin_once(node, timeout_sec=0.05)

        if not future.done():
            return False, "服务在图上但无应答（僵尸端点）"
        response = future.result()
        if response is None:
            return False, "调用失败（僵尸端点）"
        return False, "仍有实例应答（state=%d）" % response.current_state.id
    finally:
        node.destroy_client(client)


def main():
    parser = argparse.ArgumentParser(
        description="等待上一份导航的 nav2 lifecycle 服务从 DDS 图中消失")
    parser.add_argument("--timeout", type=float, default=30.0,
                        help="总等待时间（秒），默认 30")
    parser.add_argument("--interval", type=float, default=0.5,
                        help="探测间隔（秒），默认 0.5")
    parser.add_argument("--nodes", default=",".join(DEFAULT_NODES),
                        help="逗号分隔的节点名列表")
    parser.add_argument("--verbose", action="store_true",
                        help="打印每一轮探测细节")
    # 允许 launch 注入的 `--ros-args -r __node:=...`，语义保持不变。
    args, _ = parser.parse_known_args()

    nodes = [n.strip().lstrip("/") for n in args.nodes.split(",") if n.strip()]
    if not nodes:
        print("[nav-clean] 未指定节点，直接通过", flush=True)
        return 0

    rclpy.init()
    node = Node("manda_wait_nav_services_gone")
    try:
        deadline = time.monotonic() + args.timeout
        attempt = 0
        last_report = ""
        while True:
            attempt += 1
            leftovers = []
            for name in nodes:
                clean, detail = probe(node, name)
                if not clean:
                    leftovers.append((name, detail))
                    if args.verbose:
                        print("  %-18s %s" % (name, detail), flush=True)

            if not leftovers:
                print("[nav-clean] 上一份导航已彻底退出（%d 项检查，第 %d 轮）"
                      % (len(nodes), attempt), flush=True)
                return 0

            summary = ", ".join(name for name, _ in leftovers)
            if summary != last_report:
                print("[nav-clean] 仍有残留：%s" % summary, flush=True)
                last_report = summary

            if time.monotonic() >= deadline:
                print("[nav-clean] ⚠️  %.0f 秒后仍有残留：%s"
                      % (args.timeout, summary), flush=True)
                for name, detail in leftovers:
                    print("  %-18s %s" % (name, detail), flush=True)
                return 1

            time.sleep(args.interval)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
