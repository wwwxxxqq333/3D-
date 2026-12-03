#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
map_scan_match.py — 用当前激光扫描验证"这张地图是不是我所在场地的图"

原理
====
把一帧 /scan 的端点投影到地图的"到最近障碍距离"场里，在所有候选位姿上
搜索最小平均误差：
    误差 ≈ 1 格 (0.05 m)  -> 扫描与地图吻合，这是当前场地的图
    误差 > 2~3 格 (>0.1 m) -> 不吻合，多半是别处的地图

只读操作：只订阅 /scan，不发布任何运动命令。

用法：
  ros2 run manda_bringup map_scan_match
  ros2 run manda_bringup map_scan_match --ros-args \\
      -p maps:="a.yaml,b.yaml"
  # 或直接
  python3 src/manda_bringup/scripts/map_scan_match.py
"""

import math
import os
import sys

import numpy as np

try:
    from scipy.ndimage import distance_transform_edt
except Exception:  # pragma: no cover
    print("需要 scipy: pip install scipy", file=sys.stderr)
    raise

WORKSPACE = "/nvme/sunrise/manda_cpy"
DEFAULT_MAPS = [
    os.path.join(WORKSPACE, "src/wheeltec_robot_nav2/map/WHEELTEC.yaml"),
    os.path.join(WORKSPACE, "src/wheeltec_robot_nav2/map/WHEELTEC.big.yaml"),
]

# laser_link 相对 base_footprint 的平面偏移（manda.urdf laser_joint x）
LASER_X = 0.262


def read_pgm(path):
    data = open(path, "rb").read()
    i = 0
    tokens = []
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while data[i:i + 1] not in (b"\n", b""):
                i += 1
            continue
        start = i
        while not data[i:i + 1].isspace():
            i += 1
        tokens.append(data[start:i])
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w)


def read_yaml_simple(path):
    """避免依赖 yaml 包，只取 image/resolution/origin。"""
    cfg = {}
    for line in open(path, encoding="utf-8"):
        line = line.split("#")[0].strip()
        if not line or ":" not in line:
            continue
        key, value = line.split(":", 1)
        key, value = key.strip(), value.strip()
        if key == "image":
            cfg["image"] = value
        elif key == "resolution":
            cfg["resolution"] = float(value)
        elif key == "origin":
            cfg["origin"] = [float(v) for v in
                             value.strip("[]").split(",")]
    return cfg


def grab_scan(timeout=10.0):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = Node("map_scan_match_probe")
    messages = []
    node.create_subscription(LaserScan, "/scan", lambda m: messages.append(m), 10)

    import time
    deadline = time.time() + timeout
    while time.time() < deadline and rclpy.ok() and not messages:
        rclpy.spin_once(node, timeout_sec=0.1)

    result = None
    if messages:
        m = messages[-1]
        r = np.asarray(m.ranges, dtype=np.float32)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        valid = np.isfinite(r) & (r >= max(m.range_min, 0.15)) & (r <= min(m.range_max, 20.0))
        result = (r[valid], a[valid])

    node.destroy_node()
    rclpy.shutdown()
    return result


def best_match(img, ox, oy, res, lx, ly, coarse_xy=1.0, coarse_yaw=10):
    """先粗搜全图，再在峰值附近细化。返回 (误差m, x, y, yaw°)"""
    H, W = img.shape
    dist = distance_transform_edt(~(img < 65))

    def score_at(gx, gy, yaw_deg, mask_ratio):
        th = math.radians(yaw_deg)
        c, s = math.cos(th), math.sin(th)
        px = lx * c - ly * s
        py = lx * s + ly * c
        rows = (H - 1 - ((gy - oy) / res + py / res)).astype(np.int32)
        cols = ((gx - ox) / res + px / res).astype(np.int32)
        ok = (rows >= 0) & (rows < H) & (cols >= 0) & (cols < W)
        if ok.sum() < mask_ratio * len(cols):
            return None
        return float(np.mean(dist[rows[ok], cols[ok]]))

    best = (1e9, None)
    for yaw_deg in range(-180, 180, coarse_yaw):
        for gy in np.arange(oy + 1.0, oy + (H - 1) * res, coarse_xy):
            for gx in np.arange(ox + 1.0, ox + (W - 1) * res, coarse_xy):
                value = score_at(gx, gy, yaw_deg, 0.6)
                if value is not None and value < best[0]:
                    best = (value, (gx, gy, yaw_deg))

    if best[1] is None:
        return None

    gx0, gy0, yaw0 = best[1]
    for yaw_deg in np.arange(yaw0 - coarse_yaw, yaw0 + coarse_yaw + 1e-6, 2):
        for gy in np.arange(gy0 - coarse_xy, gy0 + coarse_xy + 1e-6, 0.05):
            for gx in np.arange(gx0 - coarse_xy, gx0 + coarse_xy + 1e-6, 0.05):
                value = score_at(gx, gy, yaw_deg, 0.9)
                if value is not None and value < best[0]:
                    best = (value, (gx, gy, yaw_deg))
    return best


def main():
    maps = DEFAULT_MAPS
    for arg in sys.argv[1:]:
        if arg.startswith("--maps="):
            maps = [p for p in arg.split("=", 1)[1].split(",") if p]

    scan = grab_scan()
    if scan is None:
        print("未收到 /scan，请确认基础定位在运行且 ROS_DOMAIN_ID 一致")
        return 1
    r, a = scan
    print("扫描点: %d（frame=laser_link，已按 x=%.3f m 转到 base_footprint）"
          % (len(r), LASER_X))
    lx = r * np.cos(a) + LASER_X
    ly = r * np.sin(a)
    keep = np.arange(0, len(lx), 2)
    lx, ly = lx[keep], ly[keep]

    results = []
    for yaml_path in maps:
        if not os.path.isfile(yaml_path):
            print("%-60s 不存在" % yaml_path)
            continue
        cfg = read_yaml_simple(yaml_path)
        image = cfg.get("image")
        res = cfg.get("resolution", 0.05)
        origin = cfg.get("origin", [0.0, 0.0, 0.0])
        if not image:
            print("%-60s 缺少 image 字段" % yaml_path)
            continue
        pgm = image if os.path.isabs(image) else os.path.join(
            os.path.dirname(yaml_path), image)
        if not os.path.isfile(pgm):
            print("%-60s image 指向的文件不存在: %s" % (yaml_path, pgm))
            continue

        img = read_pgm(pgm)
        match = best_match(img, origin[0], origin[1], res, lx, ly)
        if match is None:
            print("%-60s 无有效匹配" % os.path.basename(yaml_path))
            continue
        err_px, pose = match
        err_m = err_px * res
        results.append((err_m, yaml_path, pose, img.shape, res, origin))

    if not results:
        print("没有可评估的地图")
        return 1

    print()
    print("=" * 78)
    print("匹配结果（平均误差越小越可信；1 格 = %.2f m）" % results[0][4])
    print("=" * 78)
    for err_m, yaml_path, pose, shape, res, origin in sorted(results):
        print("%-26s %dx%d  最佳位姿 (%.2f, %.2f, %.0f°)  误差 %.3f m"
              % (os.path.basename(yaml_path), shape[1], shape[0],
                 pose[0], pose[1], pose[2], err_m))
    best_err, best_yaml, best_pose = sorted(results)[0][:3]
    print()
    if best_err <= 0.075:
        print("✅ 当前场地对应: %s" % os.path.basename(best_yaml))
        print("   建议初始位姿: x=%.2f y=%.2f yaw=%.3f rad"
              % (best_pose[0], best_pose[1], math.radians(best_pose[2])))
    else:
        print("⚠️ 所有地图匹配误差都偏大（最佳 %.3f m），"
              "可能都不属于当前场地，或雷达/地图时间不一致" % best_err)
    return 0


if __name__ == "__main__":
    sys.exit(main())
