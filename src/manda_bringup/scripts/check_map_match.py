#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
check_map_match.py — 校验「运行中的 /map」与配置文件指向的地图是否同一张

为什么需要
==========
换图后如果 map_server 还加载着旧图，AMCL 会在错误的地图上定位，
表现为"位姿记忆拒绝恢复 / 导航 costmap 超时 / 车不动"。
只比较宽高不够：两张图可能尺寸相同但内容、分辨率或原点不同。

本工具比对四项：
    1) width / height
    2) resolution
    3) origin (x, y, yaw)
    4) 内容：把 yaml 指向的 pgm 按 nav2 的栅格化规则换算成占据值，
       与 /map 的 data 逐格比对，统计不一致比例

退出码
======
    0  一致
    2  地图文件缺失/无法解析
    3  不一致（内容/分辨率/原点）
    4  等不到 /map

用法
====
    ros2 run manda_bringup check_map_match --map /abs/path/WHEELTEC.yaml
    ros2 run manda_bringup check_map_match --map ... --timeout 60 --tolerance 0.995
"""

import argparse
import math
import os
import re
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from nav_msgs.msg import OccupancyGrid

EXIT_OK = 0
EXIT_MISSING = 2
EXIT_MISMATCH = 3
EXIT_TIMEOUT = 4


def read_yaml(path):
    """极简 yaml 读取（只关心本工具需要的字段），避免额外依赖。"""
    values = {}
    try:
        with open(path, encoding="utf-8") as stream:
            for line in stream:
                line = line.split("#", 1)[0].strip()
                if not line or ":" not in line:
                    continue
                key, value = line.split(":", 1)
                key, value = key.strip(), value.strip().strip('"').strip("'")
                if key == "origin":
                    numbers = re.findall(r"-?[\d.eE+]+", value)
                    if len(numbers) >= 2:
                        values["origin"] = [float(v) for v in numbers[:3]] + [0.0]
                elif key in ("resolution", "occupied_thresh", "free_thresh"):
                    try:
                        values[key] = float(value)
                    except ValueError:
                        pass
                elif key in ("image", "mode"):
                    values[key] = value
                elif key == "negate":
                    try:
                        values[key] = int(float(value))
                    except ValueError:
                        pass
    except OSError:
        return None
    return values


def read_pgm(path):
    """读 P2/P5 灰度图，返回 (h, w, ndarray uint8)。"""
    try:
        with open(path, "rb") as handle:
            tokens = []
            while len(tokens) < 4:
                line = handle.readline()
                if not line:
                    return None
                line = line.split(b"#", 1)[0].strip()
                if line:
                    tokens.extend(line.split())
            magic = tokens[0]
            width, height = int(tokens[1]), int(tokens[2])
            maxval = int(tokens[3])
            if maxval <= 0 or maxval > 65535:
                return None
            if magic == b"P5":
                count = width * height
                dtype = np.uint8 if maxval < 256 else np.dtype(">u2")
                data = np.frombuffer(handle.read(count * (1 if maxval < 256 else 2)),
                                     dtype=dtype)
                if data.size != count:
                    return None
                pixels = data.astype(np.float64)
            elif magic == b"P2":
                numbers = []
                while len(numbers) < width * height:
                    line = handle.readline()
                    if not line:
                        break
                    numbers.extend(int(v) for v in line.split())
                if len(numbers) < width * height:
                    return None
                pixels = np.array(numbers[:width * height], dtype=np.float64)
            else:
                return None
    except OSError:
        return None

    pixels = pixels.reshape(height, width)
    if maxval != 255:
        pixels = pixels * (255.0 / maxval)
    return height, width, pixels


def expected_grid(yaml_values, pgm):
    """
    按 nav2 map_io 的规则把灰度图换算成 OccupancyGrid 语义：
        occ = (255 - pixel) / 255        (negate=0)
        occ > occupied_thresh → 100
        occ < free_thresh     → 0
        else                  → -1
    """
    _, _, pixels = pgm
    occ_ratio = (255.0 - pixels) / 255.0 if yaml_values.get("negate", 0) == 0 else pixels / 255.0
    occupied_thresh = yaml_values.get("occupied_thresh", 0.65)
    free_thresh = yaml_values.get("free_thresh", 0.196)
    grid = np.full(pixels.shape, -1, dtype=np.int8)
    grid[occ_ratio > occupied_thresh] = 100
    grid[occ_ratio < free_thresh] = 0
    return grid


def yaw_from_quaternion(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class MapWaiter(Node):
    def __init__(self):
        super().__init__("check_map_match")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST)
        self.message = None
        self.create_subscription(OccupancyGrid, "/map", self._on_map, qos)

    def _on_map(self, message):
        self.message = message


def main(argv=None):
    parser = argparse.ArgumentParser(add_help=True)
    parser.add_argument("--map", required=True, help="地图 yaml 绝对路径")
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--tolerance", type=float, default=0.995,
                        help="内容一致格子的最低比例（默认 99.5%%）")
    args, _ = parser.parse_known_args(argv)

    map_path = os.path.abspath(args.map)
    if not os.path.isfile(map_path):
        print("地图 yaml 不存在: %s" % map_path)
        return EXIT_MISSING

    yaml_values = read_yaml(map_path)
    if not yaml_values or "image" not in yaml_values:
        print("无法解析地图 yaml（缺 image 字段）: %s" % map_path)
        return EXIT_MISSING

    image = yaml_values["image"]
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(map_path), image)
    pgm = read_pgm(image)
    if pgm is None:
        print("无法读取地图图像: %s" % image)
        return EXIT_MISSING
    pgm_h, pgm_w, _ = pgm
    expected = expected_grid(yaml_values, pgm)

    rclpy.init()
    node = MapWaiter()
    deadline = __import__("time").monotonic() + args.timeout
    while __import__("time").monotonic() < deadline and node.message is None:
        rclpy.spin_once(node, timeout_sec=0.1)
    message = node.message
    rclpy.shutdown()

    if message is None:
        print("在 %.0fs 内没有收到 /map" % args.timeout)
        return EXIT_TIMEOUT

    info = message.info
    got_w, got_h = info.width, info.height
    problems = []

    if (got_w, got_h) != (pgm_w, pgm_h):
        problems.append("尺寸不符: /map=%dx%d 期望=%dx%d" % (got_w, got_h, pgm_w, pgm_h))

    expected_res = yaml_values.get("resolution")
    if expected_res is not None and abs(info.resolution - expected_res) > 1e-6:
        problems.append("分辨率不符: /map=%.6f 期望=%.6f"
                        % (info.resolution, expected_res))

    expected_origin = yaml_values.get("origin")
    if expected_origin:
        got_origin = (info.origin.position.x, info.origin.position.y,
                      yaw_from_quaternion(info.origin.orientation))
        if (abs(got_origin[0] - expected_origin[0]) > 1e-6
                or abs(got_origin[1] - expected_origin[1]) > 1e-6
                or abs(math.sin(got_origin[2] - expected_origin[2])) > 1e-6):
            problems.append("原点不符: /map=(%.3f,%.3f,%.1f°) 期望=(%.3f,%.3f,%.1f°)"
                            % (got_origin[0], got_origin[1], math.degrees(got_origin[2]),
                               expected_origin[0], expected_origin[1],
                               math.degrees(expected_origin[2])))

    match_ratio = None
    if (got_w, got_h) == (pgm_w, pgm_h):
        actual = np.array(message.data, dtype=np.int8).reshape(got_h, got_w)
        # /map 行 0 对应地图最下方（y 最小），pgm 行 0 是图像顶部 → 翻转后比对
        if np.array_equal(actual, expected) or np.array_equal(actual, np.flipud(expected)):
            match_ratio = 1.0
        else:
            flipped = np.flipud(expected)
            match_ratio = max(float(np.mean(actual == expected)),
                              float(np.mean(actual == flipped)))
        if match_ratio < args.tolerance:
            problems.append("内容不符: 一致率 %.2f%% < %.2f%%"
                            % (match_ratio * 100.0, args.tolerance * 100.0))

    if problems:
        for problem in problems:
            print("❌ " + problem)
        return EXIT_MISMATCH

    print("✅ 地图一致: %dx%d res=%.3f origin=(%.3f,%.3f,%.1f°) 内容一致率 %.2f%%"
          % (got_w, got_h, info.resolution, info.origin.position.x,
             info.origin.position.y,
             math.degrees(yaw_from_quaternion(info.origin.orientation)),
             (match_ratio or 1.0) * 100.0))
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
