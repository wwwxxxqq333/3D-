#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
localization_watchdog.py — 定位链健康守护（只读 + 必要时重播种 AMCL）

为什么需要它（2026-10-29 实测事故）
==================================
现场出现「RViz 里没有小车模型」，排查结果是：

    /dev/imu_usb 指向 ttyUSB1（雷达口）
      → IMU 驱动读不到数据 → /imu/data_raw 空
      → EKF 只有 /odom_wheel 输入
      → EKF 的 TF（odom_combined→base_footprint）最终停摆
      → AMCL 每一帧扫描都需要「扫描时刻」的 TF，全部丢弃
      → AMCL 不再发布 map→odom_combined
      → RViz 找不到 map 帧 → 车模空白、LaserScan 被丢

整个过程 **没有任何节点报错**：AMCL 只是把每帧扫描当 INFO 丢掉，
EKF 也不一定打日志。人从 RViz 上只能看到"没有模型"，
无法区分是 URDF 问题、QoS 问题、还是 TF 停摆。

本工具把这条链的每一段都变成可判定的事实：

    1) 雷达      /scan                    年龄
    2) 底盘轮速  /odom_wheel              年龄
    3) IMU       /imu/data_raw            年龄（EKF 的第二个输入）
    4) EKF TF    odom_combined→base_footprint   年龄  ← 停摆时 AMCL 必然全丢
    5) AMCL TF   map→odom_combined        年龄  ← 它不在，RViz 就没有 map 帧

并把「该修哪一段」直接写成结论，而不是让人对着 RViz 猜。

自动恢复
========
只有一处是安全的自动动作：**AMCL 失去位姿 → 用 pose_memory 上一次保存的位姿
重新播种**（发 /initialpose）。这等价于人手在 RViz 里点 "2D Pose Estimate"。

它不会做的事（故意的）：
  · 不重启任何节点（重启底盘桥会短暂失去 CAN 控制，不在看门狗职责内）
  · 不在 EKF/雷达/IMU 停摆时伪造数据
  · 不发布任何速度、模式、导航目标
EKF 或传感器停摆时只报告，由人决定是否 `systemctl restart manda-localization`。

用法
====
    # 一次性体检（推荐每次上电、每次改完配置先跑）
    python3 tools/localization_watchdog.py --once

    # 常驻守护（默认只报告；加 --reseed 才自动重播种）
    python3 tools/localization_watchdog.py --watch

    # 允许自动重播种（仅当确认车没被搬动过）
    python3 tools/localization_watchdog.py --watch --reseed

退出码（--once）：0 = 全链路正常；1 = 有段落停摆
"""

import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

try:
    from scipy.ndimage import distance_transform_edt
    _HAS_SCIPY = True
except Exception:                                             # noqa: BLE001
    _HAS_SCIPY = False

POSE_MEMORY_FILE = "/nvme/sunrise/manda_cpy/runtime/pose_memory/last_pose.json"

# 判定阈值（秒）。数值都留了余量：实测正常时 /scan≈0.003、EKF TF≈0.02~0.2
SCAN_STALE = 1.0
ODOM_STALE = 1.0
IMU_STALE = 1.0
EKF_TF_STALE = 1.0
AMCL_TF_STALE = 3.0
# ★ 2026-11-11 六轮：三维点云断流检测。
#   STVL 的 RemoveStaleObservations() 在 observation_persistence=0 时
#   「只保留最新一帧、且永不判过期」，UpdatedAtExpectedRate() 在
#   expected_update_rate=0 时恒返回 true —— 也就是说**点云断流后 STVL 会
#   无限复用最后一帧旧点云**，而且不会自报"不新鲜"。
#   因此断流保护必须由本看门狗承担（它是既有保护链路，不新增 cmd_vel 发布者）。
CLOUD_STALE = 1.0
# ★ 2026-11-24：改为 QoS 转发后的话题 /rslidar_points_be
# ------------------------------------------------------------
# 【原缺陷】本看门狗用 SensorDataQoS(best_effort) 订阅 /rslidar_points，
#   而该话题由 rslidar_sdk 以 **RELIABLE** 发布。实测同一时间窗口：
#       RELIABLE 订阅 -> 9.53 Hz
#       BEST_EFFORT 订阅 -> 4.60~7.03 Hz
#   4.6 Hz 的间隔可达 1.2 s，直接越过 CLOUD_STALE(1.0 s) 阈值
#   ⇒ motion_guard 误报"三维点云断流 2757 ms 并锁存"，把整条导航栈停掉。
#   （那次实测中 /scan 与点云同时 STALE，就是这个原因，不是真断流）
# 【修法】订阅 cloud_qos_relay 输出的 /rslidar_points_be：
#   该话题以 BEST_EFFORT 发布，BE->BE 实测 9.97 Hz 零丢失。
#   语义上也更准：这里要判的是"送到导航的点云是否在跳"。
# ------------------------------------------------------------
# ★★ 2026-11-24 第二层根因（换了话题**仍然**误报 1131 ms）：★★
#   换成 /rslidar_points_be 之后 motion_guard 依旧锁存过：
#       [STALE] 三维点云 /rslidar_points_be 1131 ms 帧数=846
#   用**纯 Python** 以 BE/depth=20 订阅同一话题实测 60 s：
#       304 帧 = 5.07 Hz，中位 0.102 s，p95 0.503 s，最大 1.100 s
#   而同一时刻 C++ 的 pointcloud_to_laserscan 稳定 9.4~9.6 Hz。
#   ⇒ 丢失点不在 QoS、不在发布端，而在 **rclpy 反序列化 1.4 MB 的
#     PointCloud2（86400 点 × 16 B）跟不上 10 Hz**。BE 语义下读端来不
#     及就不会有背压，SDK 侧的新帧被直接丢弃，于是出现 >1 s 空档。
#     本看门狗又正好把这个自伤当成"点云断流"去锁存 —— 自己吓自己。
#   结论：**不能**用 Python 直接判定点云存活。改为用 /scan 代判
#   （/scan 由 pointcloud_to_laserscan 逐帧消费点云产出，是点云的下游；
#     720 个浮点对 Python 毫无压力）。CLOUD_STALE 阈值保持 1.0 s 不变。
CLOUD_TOPIC = "/rslidar_points_be"

# 位姿质量阈值（米）：扫描端点到最近占据格的中位距离
POSE_OK_MEDIAN = 0.06
POSE_BAD_MEDIAN = 0.12

EKF_PAIR = ("odom_combined", "base_footprint")
AMCL_PARENT = "map"


def stamp(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MapFit:
    """占据栅格距离场 + 位姿吻合度评分（与 tools/check_scan_map_fit.py 同口径）。

    为什么看门狗要管"位姿对不对"（2026-10-29 事故）：
        数据全新鲜、TF 全可达，但 AMCL 停在一个**错误**位姿上，
        协方差还极小（σx=0.005 m、σyaw=0.8°）—— 完全不报错。
        现场表现就是"点云明显对不上地图"，只能靠人眼看出来。
        所以必须把"扫描端点是否贴在地图墙上"也变成一个可判定的事实。
    """

    def __init__(self, msg: OccupancyGrid):
        self.res = msg.info.resolution
        self.ox = msg.info.origin.position.x
        self.oy = msg.info.origin.position.y
        self.oyaw = yaw_of(msg.info.origin.orientation)
        self.w = msg.info.width
        self.h = msg.info.height
        data = np.asarray(msg.data, dtype=np.int16).reshape(self.h, self.w)
        occ = data >= 65
        self.ok = occ.any()
        if not self.ok:
            return
        self.dist = distance_transform_edt(~occ).astype(np.float32) * self.res

    def to_grid(self, wx, wy):
        dx, dy = wx - self.ox, wy - self.oy
        if abs(self.oyaw) > 1e-9:
            c, s = math.cos(self.oyaw), math.sin(self.oyaw)
            rx, ry = c * dx + s * dy, -s * dx + c * dy
        else:
            rx, ry = dx, dy
        return (np.floor(rx / self.res).astype(np.int32),
                np.floor(ry / self.res).astype(np.int32))

    def residual(self, pts_body, x, y, yaw):
        """返回 (中位残差 m, <0.10m 占比)。None 表示无法判定。"""
        if not self.ok:
            return None
        c, s = math.cos(yaw), math.sin(yaw)
        wx = c * pts_body[:, 0] - s * pts_body[:, 1] + x
        wy = s * pts_body[:, 0] + c * pts_body[:, 1] + y
        ix, iy = self.to_grid(wx, wy)
        inside = (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
        if inside.sum() < 0.25 * wx.size:
            return (9.99, 0.0)
        d = self.dist[iy[inside], ix[inside]]
        return (float(np.median(d)), float((d < 0.10).mean()))


class Health:
    """收集各段链路「最后一次有效数据」的时刻（用消息自带时间戳）。

    light=True（2026-11-24 修订，默认开启）：
        不订阅 /rslidar_points_be。
        【为什么必须这样】实测（2026-11-24，60 s 采样）：
          · 纯 Python 节点用 BEST_EFFORT depth=20 订阅 /rslidar_points_be，
            只能收到 **5.07 Hz**，最大到达间隔 **1.100 s**；
          · 同一时刻 C++ 下游（pointcloud_to_laserscan）却能拿满 9~10 Hz。
        ⇒ 瓶颈不是 QoS、也不是发布端，而是 **rclpy 反序列化 1.4 MB 的
          PointCloud2 跟不上 10 Hz**（86400 点 × 16 B，约 14 MB/s）。
          而 _cloud() 其实只需要 header.stamp，根本不读 data。
        历史后果：motion_guard 把自己拖出的 1.1 s 空档当成"点云断流"，
        锁存并停用 controller_server/behavior_server —— 导航栈永久 inactive。
        2026-11-24 之前实测到的 "2757 ms 断流" 也是同一个自伤。

        改用 /scan 判活：/scan 是点云的下游（pointcloud_to_laserscan 逐帧
        消费点云才产出 scan），scan 在跳就证明点云链路在工作；而 LaserScan
        只有 720 个浮点，Python 处理毫无压力。
        汇总时 cloud 项会明确标成"由 /scan 代判"，不假装是独立检查。
        `--with-cloud` 可强制订阅（仅诊断、或点云已降采样时用）。
    """

    def __init__(self, node: Node, light: bool = False):
        self.n = node
        self.light = light
        self.t = {"scan": None, "odom": None, "imu": None,
                  "ekf_tf": None, "amcl_tf": None, "cloud": None}
        self.count = {k: 0 for k in self.t}
        self.n.create_subscription(LaserScan, "/scan", self._scan, 20)
        # ★ 2026-11-24：/odom_wheel 原本被订阅了**两次**（一次记心跳、
        #   一次给 guard 判停）。合并成一个回调，避免重复反序列化。
        self.n.create_subscription(Odometry, "/odom_wheel", self._odom, 50)
        self.n.create_subscription(Imu, "/imu/data_raw", self._imu, 50)
        self.n.create_subscription(TFMessage, "/tf", self._tf, 100)
        # /cmd_vel 指令流（撤销后是否真的不再有运动指令 —— 最直接的判据）
        self.n.create_subscription(Twist, "/cmd_vel",
                                   self.n._guard_on_cmd, 20)
        if not light:
            # 三维点云（STVL 的输入）。SensorDataQoS：驱动是 best_effort 发布。
            from rclpy.qos import qos_profile_sensor_data
            self.n.create_subscription(PointCloud2, CLOUD_TOPIC, self._cloud,
                                       qos_profile_sensor_data)

    def _cloud(self, m):
        self.t["cloud"] = stamp(m)
        self.count["cloud"] += 1

    def _scan(self, m):
        self.t["scan"] = stamp(m)
        self.count["scan"] += 1

    def _odom(self, m):
        self.t["odom"] = stamp(m)
        self.count["odom"] += 1
        # 合并原第二个 /odom_wheel 订阅的职责（guard 判停）
        self.n._guard_on_odom(m)

    def _imu(self, m):
        self.t["imu"] = stamp(m)
        self.count["imu"] += 1

    def _tf(self, m):
        for tr in m.transforms:
            if (tr.header.frame_id, tr.child_frame_id) == EKF_PAIR:
                self.t["ekf_tf"] = stamp(tr)
                self.count["ekf_tf"] += 1
            elif tr.header.frame_id == AMCL_PARENT:
                self.t["amcl_tf"] = stamp(tr)
                self.count["amcl_tf"] += 1

    # ---- 年龄（None = 从未收到）----
    def age(self, key: str, now: float):
        v = self.t[key]
        return None if v is None else (now - v)


class Watchdog(Node):
    def __init__(self, watch: bool, reseed: bool, max_reseed: int,
                 reseed_period: float, guard_motion: bool = False,
                 guard_period: float = 5.0,
                 node_name: str = "localization_watchdog",
                 with_cloud: bool = False):
        super().__init__(node_name)
        self.watch = watch
        self.guard_motion = guard_motion
        self.guard_period = guard_period
        self.last_guard = 0.0
        self.guard_count = 0
        self._guard_init()
        self.reseed_enabled = reseed
        self.max_reseed = max_reseed
        self.reseed_period = reseed_period
        self.reseeds = 0
        self.last_reseed = 0.0

        # ★ 2026-11-24：light 模式（见 Health 的说明）。
        #   默认 light=True（monitor 与 guard 两种角色都是）：Python 侧实测
        #   根本吃不下 1.4 MB 的点云（5.07 Hz / 最大间隔 1.100 s），
        #   会把自己拖成"点云断流"而被自己误判。
        #   --with-cloud 可强制订阅（仅诊断用，或点云已经降采样时）。
        self.light = not with_cloud
        self.h = Health(self, light=self.light)
        self.pub_init = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10)

        # ---- 位姿质量（扫描-地图吻合度）----
        self.tf = Buffer()
        self.map_msg = None
        self.last_scan = None
        self.fit = None
        self.pose_quality = None      # (中位残差, <0.10m 占比)
        tq = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                        reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, tq)
        self.create_subscription(LaserScan, "/scan", self._on_scan_fit, 10)
        TransformListener(self.tf, self)

        # 启动预热：DDS 发现 + TF 缓冲填充需要 1~2 s。
        # 这段时间内不能判定，否则会满屏 MISSING 误报（实测过）。
        self.start_ns = self.get_clock().now().nanoseconds
        self.warmup_sec = 3.0

        if self.watch:
            self.create_timer(1.0, self.tick)
            # 位姿质量 1 Hz 计算偏重（距离场已在启动时建好，这里只是查表），
            # 但没必要每秒都做；5 s 一次足够发现"悄悄变错"。
            self.create_timer(5.0, self.check_pose_quality)

    # ---- 位姿质量回调 ----
    def _on_map(self, msg):
        if self.map_msg is None and _HAS_SCIPY:
            try:
                self.fit = MapFit(msg)
            except Exception as e:                            # noqa: BLE001
                self.get_logger().warn(f"地图距离场构建失败: {e}")
                self.fit = None
        self.map_msg = msg

    def _on_scan_fit(self, msg):
        self.last_scan = msg

    def check_pose_quality(self):
        """用"扫描端点贴合地图墙壁"的程度独立判断 AMCL 位姿是否可信。"""
        if self.warming_up():
            return
        if not _HAS_SCIPY:
            return
        if self.fit is None or not self.fit.ok or self.last_scan is None:
            return
        scan = self.last_scan
        if (self.get_clock().now().nanoseconds / 1e9 - stamp(scan)) > SCAN_STALE:
            return
        try:
            tr = self.tf.lookup_transform("base_footprint", scan.header.frame_id, Time())
            tr_map = self.tf.lookup_transform("map", "base_footprint", Time())
        except Exception:                                     # noqa: BLE001
            return
        dx = tr.transform.translation.x
        dy = tr.transform.translation.y
        dyaw = yaw_of(tr.transform.rotation)
        # 扫描端点 → 车体系
        a = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
        r = np.asarray(scan.ranges, dtype=np.float64)
        good = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
        a, r = a[good], r[good]
        if r.size < 60:
            return
        idx = np.linspace(0, r.size - 1, 120).astype(int)     # 抽稀到 120 点
        lx, ly = r[idx] * np.cos(a[idx]), r[idx] * np.sin(a[idx])
        c, s = math.cos(dyaw), math.sin(dyaw)
        pts = np.stack([c * lx - s * ly + dx, s * lx + c * ly + dy], axis=1)

        px = tr_map.transform.translation.x
        py = tr_map.transform.translation.y
        pyaw = yaw_of(tr_map.transform.rotation)
        res = self.fit.residual(pts, px, py, pyaw)
        if res is None:
            return
        self.pose_quality = res

    def warming_up(self) -> bool:
        elapsed = (self.get_clock().now().nanoseconds - self.start_ns) / 1e9
        return elapsed < self.warmup_sec

    # ---------------- 诊断 ----------------
    def report(self, now: float):
        rows = [
            ("三维点云 " + CLOUD_TOPIC, "cloud", CLOUD_STALE,
             "Airy 驱动/网口/STVL 输入（断流时 STVL 会无限复用旧点云）"),
            ("雷达 /scan", "scan", SCAN_STALE, "雷达驱动/电机"),
            ("轮速 /odom_wheel", "odom", ODOM_STALE, "底盘桥 manda_can_bridge"),
            ("IMU /imu/data_raw", "imu", IMU_STALE,
             "IMU 串口（/dev/serial/by-id/…-_0001-…，端口错了就没有数据）"),
            ("EKF odom_combined→base_footprint", "ekf_tf", EKF_TF_STALE,
             "ekf_filter_node（看 /odom_wheel 与 imu0 是否都有）"),
            ("AMCL map→odom_combined", "amcl_tf", AMCL_TF_STALE,
             "amcl（TF 停摆时会丢光扫描；需要初始位姿）"),
        ]
        # ★ 2026-11-24：light 模式不订阅点云，不能假装检查过。
        #   这里把 cloud 行换成一行明确标注“由 /scan 代判”的说明，
        #   并直接显示 /scan 的龄期作为点云链路的代理指标。
        #   注意：不能用 C 的 "%~6s"（Python 的 % 格式化不支持 '~'，
        #   会抛 ValueError 直接把进程打挂），这里统一用 f-string。
        if self.h.light:
            rows = [r for r in rows if r[1] != "cloud"]
            scan_age = self.h.age("scan", now)
            shown = ("从未收到" if scan_age is None
                     else f"{scan_age * 1000:7.0f} ms")
            st = ("MISSING" if scan_age is None
                  else ("STALE" if scan_age > SCAN_STALE else "ok*  "))
            label = "三维点云（由 /scan 代判）"
            self.get_logger().info(
                f"  [{st}] {label:34s} {shown:>10s}  {CLOUD_TOPIC}")
        bad = []
        for label, key, limit, owner in rows:
            a = self.h.age(key, now)
            if a is None:
                state, shown = "MISSING", "从未收到"
            elif a > limit:
                state, shown = "STALE", f"{a * 1000:7.0f} ms"
            elif a < -0.05:
                # 负年龄 = 时间戳在未来。AMCL 是**故意**的：
                #   sendMapToOdomTransform(scan_stamp + transform_tolerance_)
                # 它把 map→odom 前推 transform_tolerance(1.0 s)，好让下游插值。
                # 这是正常现象，不能当成故障，只需要标注清楚。
                state, shown = "OK+  ", f"{a * 1000:7.0f} ms"
            else:
                state, shown = "OK   ", f"{a * 1000:7.0f} ms"
            if state in ("MISSING", "STALE"):
                bad.append((label, owner))
            self.get_logger().info(
                f"  [{state}] {label:34s} {shown:>10s}  帧数={self.h.count[key]:6d}")
        # ---- 位姿质量（独立于位姿来源：只看扫描是否贴在墙上）----
        pq = self.pose_quality
        if pq is None:
            self.get_logger().info(
                "  [  --  ] 位姿质量（扫描-地图吻合）             未判定"
                "（等地图/扫描/TF）")
        else:
            med, frac = pq
            if med < POSE_OK_MEDIAN:
                st = "OK   "
            elif med < POSE_BAD_MEDIAN:
                st = "WARN "
            else:
                st = "BAD  "
            self.get_logger().info(
                f"  [{st}] 位姿质量（扫描-地图吻合）  "
                f" 中位残差 {med * 1000:5.0f} mm  <0.10m 占比 "
                f"{frac * 100:4.1f}%")
            if med >= POSE_BAD_MEDIAN:
                bad.append(("位姿质量", "AMCL 收敛到错误位姿（数据全新鲜也会这样）："
                                        "跑 tools/relocalize_by_scan.py --apply"))
        return bad

    def diagnose(self, bad):
        names = [b[0] for b in bad]
        if not bad:
            return "全链路正常：雷达/轮速/IMU/EKF/AMCL 都在刷新，位姿吻地图"
        # 位姿错位比"停更"更隐蔽（数据全新鲜、协方差还很小），优先指出
        if any("位姿质量" in n for n in names):
            return ("AMCL 收敛到了错误位姿：数据全新鲜、协方差也可能很小，"
                    "但扫描端点对不上地图墙壁。直接用地图做全局重定位："
                    "`python3 tools/relocalize_by_scan.py --apply`")
        # TF 停摆是"上游"故障，优先指出
        if any("EKF" in n for n in names):
            if any("IMU" in n for n in names):
                return ("根因在 IMU：/imu/data_raw 无数据 → EKF 只剩 odom 输入。"
                        "先核对 IMU 串口路径（应是 CP2102 serial=0001 那块），"
                        "再看 `ls -l /dev/serial/by-id/`。")
            return ("根因在 EKF：odom_combined→base_footprint 停更。"
                    "先确认 /odom_wheel 有 50 Hz；必要时重启定位服务。")
        if any("AMCL" in n for n in names):
            if any("雷达" in n for n in names):
                return "AMCL 无输出且 /scan 停更：AMCL 没输入可用，先修雷达。"
            return ("AMCL 无 map→odom_combined：扫描与 EKF 都正常，"
                    "通常是「没有初始位姿」或内部丢帧。看门狗会自动重播种；"
                    "若重播种无效，`ros2 lifecycle get /amcl` 检查状态。")
        if any("雷达" in n for n in names):
            return "雷达停更：检查 /dev/lidar_usb（serial=0002）与雷达电机供电。"
        if any("轮速" in n for n in names):
            return "底盘桥停更：检查 CAN 与 manda_can_bridge 进程。"
        return "存在停更段，见上表"

    # ---------------- 重播种 ----------------
    # ------------------------------------------------------------------
    # 断流保护（2026-11-11 七轮重写）
    # ------------------------------------------------------------------
    # 为什么必须存在
    # --------------
    # STVL 的 RemoveStaleObservations() 在 observation_persistence=0 时
    # 只保留最新一帧、且永不判过期；UpdatedAtExpectedRate() 在
    # expected_update_rate=0 时恒返回 true。⇒ 点云断流后 STVL 会无限复用
    # 最后一帧旧点云，代价图看着"还有障碍"，且不自报不新鲜。
    #
    # 为什么不再调用 /pose_memory/prepare_reset_origin
    # ------------------------------------------------
    # 已读过实现（src/pose_memory/pose_memory/node.py:291）：它不只是改状态，
    # 而是 **self.saved = None（丢弃已保存位姿）+ gate.disarm()**，
    # 之后必须重新发 /initialpose 才能恢复 READY。
    # 把它当"健康开关"用 ⇒ 每次传感器抖动都要人工重新初始化，属破坏性操作。
    #
    # 正确的撤销路径（全部是既有控制权链路，不新增 cmd_vel 发布者）
    # ------------------------------------------------------------
    #   ① 取消 /navigate_to_pose 与 /navigate_through_poses 的全部目标
    #      （航点器走的就是 NavigateToPose，见 waypoint_action_publisher）
    #   ② 通过标准 lifecycle change_state 把 controller_server /
    #      behavior_server 置为 inactive ⇒ 它们不再发 cmd_vel
    #   ③ 底盘 manda_can_bridge 自带 watchdog_timeout=0.5s：
    #      cmd_vel 断流后它会把目标速度清零并安全停车（既有硬件级兜底）
    # 全程不发任何速度指令。
    #
    # 恢复策略
    # --------
    # **不自动恢复**。故障消失后 controller_server 仍是 inactive，必须由人
    # 确认现场后重新启动导航。这满足"不得自动继续旧任务"。
    # ------------------------------------------------------------------
    CANCEL_ACTIONS = ('/navigate_to_pose', '/navigate_through_poses')
    # 这四个是"能导致车动"的所有 nav2 端：
    #   controller_server  → 发 cmd_vel_nav（跟随路径）
    #   behavior_server    → 直接发 /cmd_vel（spin/backup/drive_on_heading）
    #   velocity_smoother  → 把 cmd_vel_nav 转成 /cmd_vel，本身也是 /cmd_vel 发布者
    #   bt_navigator       → 派发跟随任务
    # 实测（2026-11-11 七轮）：只停前两个时 /cmd_vel 的发布者里
    # velocity_smoother 仍 active，必须一并停。
    DEACTIVATE_NODES = ('/controller_server', '/behavior_server',
                        '/velocity_smoother', '/bt_navigator')

    def _guard_init(self):
        self.guard_phase = 'idle'          # idle|pending|done
        self.guard_t_fail = None           # 输入失效（最后一次好数据的时刻）
        self.guard_t_detect = None         # 检测到超时的时刻
        self.guard_t_revoke_issued = None  # 发出撤销请求
        self.guard_t_revoke_done = None    # 所有撤销请求返回
        self.guard_t_zero = None           # 底盘反馈速度归零
        self.guard_futures = []            # [(name, future)]
        self.guard_zero_seen = False
        self.guard_log = []
        # ★ 只有在**见到过一次全链路健康**之后才允许撤销运动许可。
        #   否则导航刚启动时（模式切换会停/起驱动）必然有一段点云空窗，
        #   保护会在导航还没就绪时就把 controller_server 打掉。
        #   实测：2026-11-11 七轮第一次联调就是这个误触发。
        self.guard_armed = False
        self.cmd_last = 0.0
        self.guard_t_cmd_stop = None
        # ★ 故障锁存（2026-11-11 九轮）
        #   阶段七只"取消目标 + 停用一次"，但实测 lifecycle_manager_navigation
        #   会把 behavior_server/velocity_smoother/bt_navigator 拉回 active。
        #   只凭"旧目标已取消"不能算保护完成：新目标或航点重试仍可能驱动车。
        #   锁存后的行为：每次 tick 复核，一旦发现又 active 就再停用，
        #   并持续取消新出现的导航目标 —— 直到人工干预。
        self.fault_latched = False
        self.fault_latch_since = None
        self.latch_actions = 0

    def _guard_publish_report(self):
        if self.guard_t_detect is None:
            return
        def d(a, b):
            if a is None or b is None:
                return 'n/a'
            return '%.2f s' % (b - a)
        self.get_logger().error(
            '  [保护时序] 输入失效→检测 %s ｜ 检测→发出撤销 %s ｜ '
            '发出→撤销完成 %s ｜ 撤销完成→/cmd_vel 停发 %s ｜ 撤销完成→轮速归零 %s'
            % (d(self.guard_t_fail, self.guard_t_detect),
               d(self.guard_t_detect, self.guard_t_revoke_issued),
               d(self.guard_t_revoke_issued, self.guard_t_revoke_done),
               d(self.guard_t_revoke_done, self.guard_t_cmd_stop),
               d(self.guard_t_revoke_done, self.guard_t_zero)))

    def _guard_start(self, bad, now: float) -> None:
        """从定时检查路径触发：发出**非阻塞**撤销请求后立即返回。"""
        if self.guard_phase != 'idle':
            return
        if (now - self.last_guard) < self.guard_period:
            return
        self.last_guard = now
        self.guard_count += 1
        self.guard_phase = 'pending'
        self.guard_t_detect = now
        # 输入失效时刻 = 最后一次收到好数据的时间（取各项里最晚的失效点）
        # ★ 2026-11-24：light 模式下 'cloud' 恒为 None（不订阅），必须跳过，
        #   否则 now - None 会抛 TypeError 把整个保护流程打断。
        ages = []
        for k, _lim in (('cloud', CLOUD_STALE), ('scan', SCAN_STALE),
                        ('odom', ODOM_STALE), ('imu', IMU_STALE),
                        ('ekf_tf', EKF_TF_STALE)):
            tv = self.h.t.get(k)
            if tv is None:
                continue
            a = now - tv
            if a == a:
                ages.append(a)
        self.guard_t_fail = (now - max(ages)) if ages else None
        reasons = '；'.join(b[0] for b in bad)
        self.get_logger().error(
            '[保护] 传感器/定位断流：%s  → 取消全部导航目标 + 停用 '
            'controller_server/behavior_server（第 %d 次）'
            % (reasons, self.guard_count))
        self.guard_t_revoke_issued = time.time()
        self.guard_futures = []

        # ① 取消动作目标（异步，不等待）
        try:
            from action_msgs.srv import CancelGoal
            for act in self.CANCEL_ACTIONS:
                svc = act + '/_action/cancel_goal'
                cli = self.create_client(CancelGoal, svc)
                if not cli.service_is_ready():
                    continue
                self.guard_futures.append((svc, cli.call_async(CancelGoal.Request())))
        except Exception as error:  # noqa: BLE001
            self.get_logger().warn('  取消目标请求失败：%s' % str(error)[:90])

        # ② 停用 nav2 生命周期节点（异步）
        try:
            from lifecycle_msgs.msg import Transition
            from lifecycle_msgs.srv import ChangeState
            for node_name in self.DEACTIVATE_NODES:
                svc = node_name + '/change_state'
                cli = self.create_client(ChangeState, svc)
                if not cli.service_is_ready():
                    continue
                req = ChangeState.Request()
                req.transition.id = Transition.TRANSITION_DEACTIVATE
                req.transition.label = 'deactivate'
                self.guard_futures.append((svc, cli.call_async(req)))
        except Exception as error:  # noqa: BLE001
            self.get_logger().warn('  停用 nav2 节点请求失败：%s' % str(error)[:90])

        if not self.guard_futures:
            self.get_logger().warn(
                '  导航未运行：没有可撤销的目标或可停用的节点')
            self.guard_phase = 'done'
            self.guard_t_revoke_done = time.time()

    def _guard_poll(self) -> None:
        """在定时回调里推进保护状态机（不阻塞、不 spin）。"""
        if self.guard_phase != 'pending':
            return
        pending = [(n, f) for n, f in self.guard_futures if not f.done()]
        if pending:
            return
        ok, fail = 0, []
        for name, f in self.guard_futures:
            try:
                res = f.result()
                ok += 1
                if name.endswith('change_state'):
                    if not getattr(res, 'success', True):
                        fail.append(name)
            except Exception as error:  # noqa: BLE001
                fail.append('%s(%s)' % (name, str(error)[:40]))
        self.guard_t_revoke_done = time.time()
        self.guard_phase = 'done'
        if not self.fault_latched:
            self.fault_latched = True
            self.fault_latch_since = self.guard_t_revoke_done
            self.get_logger().error(
                '  故障锁存已生效：此后每 %0.1fs 复核并重新停用 nav2 运动端、'
                '持续取消新目标，直到人工干预（重新 manda nav start）'
                % self.guard_period)
        self.get_logger().error(
            '  撤销完成：成功 %d 次调用%s。导航已停用，**不会自动恢复**；'
            '现场确认后重新 manda nav start'
            % (ok, '' if not fail else '，失败：%s' % fail))
        self._guard_publish_report()

    def _guard_hold_fault(self, now) -> None:
        """故障锁存复核：周期性**无条件**重新停用 nav2 运动端 + 取消新目标。

        为什么需要它
        ------------
        阶段七实测：`change_state(DEACTIVATE)` 成功后，lifecycle_manager_
        navigation 会在数秒内把部分节点重新激活。所以"停用一次"不等于保护
        成立：新目标或航点重试仍可能让车动。这里每个 tick 复核一遍，形成
        **持续锁存**，直到人工干预（重新 manda nav start）。

        为什么"无条件"发 deactivate 而不是先读状态
        ------------------------------------------
        原先想先 `get_state` 判断再决定，但那样必须在 tick 回调里等 future，
        而回调本身占用执行器 ⇒ 阻塞等待会让 future 永远不完成，读到的永远是
        None（实测就是 8 次复核全"重新停用 0 个节点"，而 controller_server
        实际仍是 active）。改成只发不等：对已 inactive 的节点发 deactivate
        是幂等无害的（返回 success=False），对又被拉回 active 的正好压下。
        """
        if not self.fault_latched:
            return
        if (now - self.last_guard) < self.guard_period:
            return
        self.last_guard = now

        fired = 0
        try:
            from lifecycle_msgs.msg import Transition
            from lifecycle_msgs.srv import ChangeState
        except Exception:  # noqa: BLE001
            return
        if not hasattr(self, '_deact_clients'):
            self._deact_clients = {}
        for node_name in self.DEACTIVATE_NODES:
            svc = node_name + '/change_state'
            cli = self._deact_clients.get(svc)
            if cli is None:
                cli = self.create_client(ChangeState, svc)
                self._deact_clients[svc] = cli
            if cli.service_is_ready():      # 只查就绪，不等响应
                req = ChangeState.Request()
                req.transition.id = Transition.TRANSITION_DEACTIVATE
                req.transition.label = 'deactivate'
                cli.call_async(req)         # 异步发一次，不 spin、不 sleep
                fired += 1

        cancelled = self._cancel_all_goals()
        self.latch_actions += 1
        if self.latch_actions <= 3 or self.latch_actions % 10 == 0:
            self.get_logger().error(
                '[锁存] 复核第 %d 次：向 %d 个运动端重发停用、取消 %d 组目标'
                '（故障未确认，禁止动车；恢复请重新 manda nav start）'
                % (self.latch_actions, fired, cancelled))

    def _cancel_all_goals(self):
        """取消所有导航目标（异步）。返回成功发出的组数。"""
        try:
            from action_msgs.srv import CancelGoal
        except Exception:  # noqa: BLE001
            return 0
        if not hasattr(self, '_cancel_clients'):
            self._cancel_clients = {}
        n = 0
        for act in self.CANCEL_ACTIONS:
            svc = act + '/_action/cancel_goal'
            cli = self._cancel_clients.get(svc)
            if cli is None:
                cli = self.create_client(CancelGoal, svc)
                self._cancel_clients[svc] = cli
            if cli.service_is_ready():
                cli.call_async(CancelGoal.Request())
                n += 1
        return n

    def _guard_on_cmd(self, msg) -> None:
        """记录 /cmd_vel 最后一条指令的时刻，并判断撤销后是否已停发。"""
        self.cmd_last = time.time()
        if self.guard_phase != 'done':
            return
        # 撤销完成后超过 1 s 仍无新指令 ⇒ 判定"已停发"
        if (self.guard_t_cmd_stop is None
                and (time.time() - self.guard_t_revoke_done) > 1.0
                and (time.time() - self.cmd_last) > 1.0):
            self.guard_t_cmd_stop = self.cmd_last
            self.get_logger().error('  [保护] /cmd_vel 已停发（最后一条指令在 %.2f s 前）'
                                    % (time.time() - self.cmd_last))
            self._guard_publish_report()

    def _guard_on_odom(self, msg) -> None:
        """记录底盘反馈速度归零的时刻（用于时序链）。"""
        if self.guard_phase != 'done' or self.guard_t_zero is not None:
            return
        v = msg.twist.twist
        speed = abs(v.linear.x) + abs(v.linear.y)
        if speed < 0.01:
            self.guard_t_zero = time.time()
            self._guard_publish_report()

    def reseed_from_memory(self, now: float) -> bool:
        """用 pose_memory 上一次保存的位姿重发 /initialpose。"""
        if not os.path.exists(POSE_MEMORY_FILE):
            self.get_logger().warn(f"重播种跳过：{POSE_MEMORY_FILE} 不存在")
            return False
        try:
            with open(POSE_MEMORY_FILE, encoding="utf-8") as f:
                rec = json.load(f).get("record", {})
            x, y = float(rec["x"]), float(rec["y"])
            yaw = float(rec["yaw"])
        except Exception as e:                                # noqa: BLE001
            self.get_logger().warn(f"重播种跳过：读取位姿失败 {e}")
            return False

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = rec.get("map_frame", "map")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.25      # 位置 σ=0.5 m
        cov[35] = 0.0685            # 航向 σ≈0.26 rad(15°)
        msg.pose.covariance = cov
        self.pub_init.publish(msg)
        self.reseeds += 1
        self.last_reseed = now
        self.get_logger().warn(
            f"已重播种 AMCL 初始位姿 ({x:.3f}, {y:.3f}, "
            f"{math.degrees(yaw):.1f}°) 第 {self.reseeds}/{self.max_reseed} 次")
        return True

    # ---------------- 周期检查 ----------------
    def tick(self):
        if self.warming_up():
            return      # 预热期不判定（见 __init__ 说明）
        now = self.get_clock().now().nanoseconds / 1e9
        bad = self.report(now)
        if self.guard_motion:
            self._guard_poll()
            self._guard_hold_fault(now)
            # ★ 武装判断必须在 `if not bad: return` **之前**。
            #   放在后面会永远走不到（因为 not bad 时已经 return 了），
            #   保护就永远不会武装 —— 2026-11-11 七轮实测踩到过。
            if not self.guard_armed:
                if not bad:
                    self.guard_armed = True
                    self.get_logger().error(
                        '[保护] 全链路首次健康，撤销运动许可已武装'
                        '（此后任何断流都会取消目标并停用 '
                        'controller_server/behavior_server）')
                return
        if not bad:
            return
        verdict = self.diagnose(bad)
        self.get_logger().error(f"  结论: {verdict}")
        if self.guard_motion:
            # ★ 只从**定时检查路径**触发（不是外部直接调函数），
            #   且请求发完立即返回，下一 tick 用 _guard_poll 推进。
            self._guard_start(bad, now)

        # 只对「AMCL 段缺失、且波形上游都正常」这一种情况动手术，
        # 而且必须显式 --reseed（默认关闭）：
        #   车如果被人搬动过，用 pose_memory 里的旧位姿重播种会把 AMCL
        #   拉到错误位置，比“没有 map 帧”更危险。
        upstream_ok = all(
            (self.h.age(k, now) is not None) and (self.h.age(k, now) <= lim)
            for k, lim in (("scan", SCAN_STALE), ("odom", ODOM_STALE),
                           ("ekf_tf", EKF_TF_STALE)))
        amcl_bad = any("AMCL" in b[0] for b in bad)
        if not (self.reseed_enabled and amcl_bad and upstream_ok):
            return
        if self.reseeds >= self.max_reseed:
            self.get_logger().error(
                "  重播种次数已达上限：AMCL 仍未恢复。"
                "建议 `sudo systemctl restart manda-localization`（人工确认后执行）")
            return
        if (now - self.last_reseed) < self.reseed_period:
            return
        self.reseed_from_memory(now)


def once_mode(node: Watchdog, settle: float) -> int:
    """一次性体检：采样 settle 秒后打印结论。"""
    t0 = time.time()
    while time.time() - t0 < settle:
        rclpy.spin_once(node, timeout_sec=0.1)
    # --once 模式没有周期定时器，这里手工算一次位姿质量
    node.check_pose_quality()
    now = node.get_clock().now().nanoseconds / 1e9
    print("\n===== 定位链体检（采样 %.1f s）=====" % settle)
    bad = node.report(now)
    print()
    print("  结论: " + node.diagnose(bad))
    if bad:
        print("  待修: " + "；".join(f"{b[0]} → {b[1]}" for b in bad))
    print()
    return 0 if not bad else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="定位链健康守护")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--once", action="store_true", help="一次性体检后退出")
    g.add_argument("--watch", action="store_true", help="常驻守护（默认）")
    ap.add_argument("--reseed", action="store_true",
                    help="AMCL 失去 map 帧时自动用 pose_memory 的旧位姿重播种。"
                         "默认关闭：车被搬动过时，旧位姿会把 AMCL 拉到错误位置")
    ap.add_argument("--max-reseed", type=int, default=3, help="最多重播种几次（默认 3）")
    ap.add_argument("--reseed-period", type=float, default=10.0,
                    help="两次重播种最小间隔秒（默认 10）")
    ap.add_argument("--guard-motion", action="store_true",
                    help="★ 断流保护：点云/scan/轮速/IMU/EKF/AMCL 任一超时就"
                         "（a）取消全部导航目标（b）撤销导航就绪。"
                         "只用既有 action/服务接口，不发布 cmd_vel。默认关闭")
    ap.add_argument("--guard-period", type=float, default=5.0,
                    help="两次保护动作最小间隔秒（默认 5）")
    ap.add_argument("--lock-file", default="",
                    help="单实例锁文件（默认按 --guard-motion 区分："
                         "/tmp/manda_watchdog_{monitor,guard}.lock）。"
                         "同用途重复启动会直接退出")
    ap.add_argument("--node-name", default="",
                    help="ROS 节点名（默认 monitor=localization_watchdog，"
                         "guard=motion_guard），避免两个实例同名")
    ap.add_argument("--settle", type=float, default=3.0,
                    help="--once 模式的采样时长秒（默认 3）")
    # ★ 2026-11-24：点云订阅开关（CPU 优化）
    # ★ 2026-11-24 修订：**两种角色默认都不订阅点云**。
    #   _cloud() 只取 header.stamp，但 rclpy 收到 PointCloud2 时会完整
    #   反序列化 1.4 MB 的 data 字段。实测（60 s，纯 Python，BE depth 20
    #   订阅 /rslidar_points_be）：只有 5.07 Hz，最大到达间隔 1.100 s，
    #   而同一时刻 C++ 下游能拿满 9~10 Hz。
    #   ⇒ 用 Python 检查点云这件事本身就会制造"点云断流"，
    #     曾导致 motion_guard 锁存、controller_server 永久 inactive。
    #   因此默认改用 /scan 判活（/scan 是点云的下游，逐帧消费点云才出 scan）。
    #   报告里这一行会明确标注"由 /scan 代判"，绝不假装独立检查过点云。
    ap.add_argument("--no-cloud", action="store_true",
                    help="不订阅点云（已是默认，保留以兼容旧调用）")
    ap.add_argument("--with-cloud", action="store_true",
                    help="强制订阅点云（仅诊断，或点云已降采样时）")
    args, ros_args = ap.parse_known_args(argv)

    rclpy.init(args=ros_args)
    # ---- 单实例锁 ----
    # 用 flock 而不是 PID 文件：进程被 SIGKILL 时内核自动释放锁，
    # 不会留下"文件存在但没进程"的假占用。
    import fcntl
    # ---- 锁与节点名按用途区分 ----
    # 为什么要分开：systemd 的 manda-localization-watchdog 常驻跑
    # `--watch`（只报告），而导航 launch 需要一个带 --guard-motion 的实例。
    # 若共用一个全局锁，第二个会被"重复实例"挡掉 ⇒ 保护形同虚设。
    role = "guard" if args.guard_motion else "monitor"
    lock_path = args.lock_file or ("/tmp/manda_watchdog_%s.lock" % role)
    node_name = args.node_name or ("motion_guard" if args.guard_motion
                                   else "localization_watchdog")
    lock_fh = open(lock_path, "w")
    try:
        fcntl.flock(lock_fh, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print("已有同名用途实例在运行（角色=%s，锁文件 %s），本次退出，"
              "避免重复保护实例" % (role, lock_path), flush=True)
        return 0
    lock_fh.write("%d" % os.getpid())
    lock_fh.flush()

    node = Watchdog(watch=not args.once,
                    reseed=args.reseed,
                    max_reseed=args.max_reseed,
                    reseed_period=args.reseed_period,
                    guard_motion=args.guard_motion,
                    guard_period=args.guard_period,
                    node_name=node_name,
                    with_cloud=args.with_cloud)
    rc = 0
    try:
        if args.once:
            rc = once_mode(node, args.settle)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
