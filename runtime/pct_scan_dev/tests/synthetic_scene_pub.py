#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""合成场景发生器：发布 /Odometry + /cloud_registered，用于**行为级**三维碰撞测试。

与 bag 回放的区别：几何完全可控，可以精确把障碍放在指定高度带。
所有尺寸在 SCENES 里显式给出；这些数值**仅用于测试**，不得写入生产参数。

坐标约定（与真实链一致）：
  世界系 = camera_init
  雷达/IMU 体 z = 0.33 m（近似实测 body_pose z）
  base_footprint 在地面（z = -0.043，与真实 bag 的 ground_h 接近）

**不发任何 Twist / 不做任何运动。**
"""
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

SENSOR_Z = 0.33
GROUND_Z = -0.043
SENSOR_XYZ = (0.262, 0.0, SENSOR_Z)   # 与 URDF base_link→rslidar 一致


def make_ground(x0=-5.0, x1=5.0, y0=-5.0, y1=5.0, step=0.04):
    xs = np.arange(x0, x1 + 1e-9, step)
    ys = np.arange(y0, y1 + 1e-9, step)
    X, Y = np.meshgrid(xs, ys)
    return np.column_stack((X.ravel(), Y.ravel(),
                            np.full(X.size, GROUND_Z))).astype(np.float32)


def make_box(cx, cy, half, z_lo, z_hi, step=0.04, half_y=None):
    """一个长方体表面点（6 面）。half 是 x 向半边长，half_y 可单独给出。"""
    half_x = half
    if half_y is None:
        half_y = half
    pts = []
    xs = np.arange(cx - half_x, cx + half_x + 1e-9, step)
    ys = np.arange(cy - half_y, cy + half_y + 1e-9, step)
    zs = np.arange(z_lo, z_hi + 1e-9, step)
    if len(zs) < 2:
        zs = np.array([z_lo, z_hi])
    for x in (xs[0], xs[-1]):
        Y, Z = np.meshgrid(ys, zs)
        pts.append(np.column_stack((np.full(Y.size, x), Y.ravel(), Z.ravel())))
    for y in (ys[0], ys[-1]):
        X, Z = np.meshgrid(xs, zs)
        pts.append(np.column_stack((X.ravel(), np.full(X.size, y), Z.ravel())))
    for z in (zs[0], zs[-1]):
        X, Y = np.meshgrid(xs, ys)
        pts.append(np.column_stack((X.ravel(), Y.ravel(), np.full(X.size, z))))
    return np.concatenate(pts, axis=0).astype(np.float32)


# 场景定义：全部尺寸显式给出
SCENES = {
    'free': dict(
        desc='无障碍（基线）',
        obstacles=[],
    ),
    'low_h010': dict(
        desc='低矮障碍：0.30x0.30 m，z∈[0.00,0.10]（低于车体离地间隙的候选值 0.05 之上）',
        obstacles=[dict(cx=1.5, cy=0.0, half=0.15, z_lo=0.00, z_hi=0.10)],
    ),
    'hover_h035': dict(
        desc='悬空障碍：0.30x0.30 m，z∈[0.30,0.45]（车体高度带内，地面以上）',
        obstacles=[dict(cx=1.5, cy=0.0, half=0.15, z_lo=0.30, z_hi=0.45)],
    ),
    'high_h120': dict(
        desc='高处结构：0.30x0.30 m，z∈[1.10,1.30]（应不阻挡本车）',
        obstacles=[dict(cx=1.5, cy=0.0, half=0.15, z_lo=1.10, z_hi=1.30)],
    ),
    'corner': dict(
        desc='角点障碍：贴在参考路线右侧 0.30 m 处，z∈[0.05,0.40]',
        obstacles=[dict(cx=1.5, cy=0.30, half=0.10, z_lo=0.05, z_hi=0.40)],
    ),
    'blocked': dict(
        desc='完全封堵：x=1.5 处横墙，y∈[-5,5]，z∈[0.05,0.60]（应明确拒绝）',
        obstacles=[dict(cx=1.5, cy=0.0, half=0.10, half_y=5.0,
                        z_lo=0.05, z_hi=0.60)],
    ),
}


def cloud_msg(pts, frame):
    msg = PointCloud2()
    msg.header = Header()
    msg.header.frame_id = frame
    fields = [PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
              PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
              PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1)]
    msg.fields = fields
    msg.point_step = 12
    msg.height = 1
    msg.width = len(pts)
    msg.is_bigendian = False
    msg.is_dense = True
    msg.data = pts.astype(np.float32).tobytes()
    return msg


class ScenePub(Node):
    def __init__(self, scene, frame, hz=10.0):
        super().__init__('synthetic_scene_pub')
        self.frame = frame
        spec = SCENES[scene]
        parts = [make_ground()]
        for ob in spec['obstacles']:
            parts.append(make_box(ob['cx'], ob['cy'], ob['half'],
                                  ob['z_lo'], ob['z_hi'],
                                  half_y=ob.get('half_y')))
        self.pts = np.concatenate(parts, axis=0)
        self.get_logger().info(
            '场景 %s：%s | 点云 %d 点 | z∈[%.3f, %.3f]'
            % (scene, spec['desc'], len(self.pts),
               self.pts[:, 2].min(), self.pts[:, 2].max()))

        cloud_qos = QoSProfile(depth=5,
                               reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.VOLATILE)
        self.pub_cloud = self.create_publisher(PointCloud2, '/cloud_registered', cloud_qos)
        self.pub_odom = self.create_publisher(Odometry, '/Odometry', 20)
        self.create_timer(1.0 / hz, self.tick)

    def tick(self):
        now = self.get_clock().now().to_msg()

        # 先发位姿、再发点云：与真实 LIO 的输出顺序一致，也让 SCAN 的
        # 点云—位姿时间戳匹配能拿到同一时刻的位姿（不再依赖固定频率重发）。
        od = Odometry()
        od.header.stamp = now
        od.header.frame_id = self.frame
        od.child_frame_id = 'lio_body'
        od.pose.pose.position.x = SENSOR_XYZ[0]
        od.pose.pose.position.y = SENSOR_XYZ[1]
        od.pose.pose.position.z = SENSOR_XYZ[2]
        od.pose.pose.orientation.w = 1.0
        self.pub_odom.publish(od)

        c = cloud_msg(self.pts, self.frame)
        c.header.stamp = now
        self.pub_cloud.publish(c)


def main():
    scene = sys.argv[1] if len(sys.argv) > 1 else 'free'
    hold = float(sys.argv[2]) if len(sys.argv) > 2 else 40.0
    frame = sys.argv[3] if len(sys.argv) > 3 else 'camera_init'
    if scene not in SCENES:
        print('可用场景: %s' % ', '.join(SCENES))
        return 2
    rclpy.init()
    n = ScenePub(scene, frame)
    t0 = time.monotonic()
    while time.monotonic() - t0 < hold:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
