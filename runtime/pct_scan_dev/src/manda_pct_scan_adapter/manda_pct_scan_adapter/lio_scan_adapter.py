#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""manda_lio_scan_adapter —— FAST-LIO 输出 → SCAN planner 输入 的最小适配节点。

只做必要转换，不做任何驱动/建图算法改写，不发任何速度指令。

输入（本工程已有）：
  /Odometry          nav_msgs/Odometry   camera_init → lio_body（IMU/雷达体位姿）
  /cloud_registered  PointCloud2         已在 camera_init 世界系
  /pct_path          nav_msgs/Path       PCT 参考路线（可选，有则转成 initial_path）

输出（ROS 2 版 SCAN 需要的话题名）：
  body_pose    nav_msgs/Odometry  camera_init → base_footprint（车体参考点）
  sensor_pose  nav_msgs/Odometry  camera_init → lidar
  initial_path nav_msgs/Path      参考路线（与 body_pose 同系）
  点云直接把 /cloud_registered remap 到 cloud

坐标与合同（重要）：
  * URDF 给出的是 **base_link → rslidar**（父→子），
      xyz=(0.262, 0, 0.3716) rpy=(0,0,0)
    所以 base_link 在雷达坐标系下的位置是它的**逆变换**，不是同一个数。
    本节点用参数 `lidar_from_base_xyz/rpy` 明确表达 URDF 方向，内部求逆；
    旧参数 `body_from_lio_xyz` 已废弃（正号会把车体参考点抬到雷达上方，
    造成轨迹 z 与 odom z 不一致）。
    FAST-LIO 配的是零外参（extrinsic_T/[0,0,0]），即把雷达系当成 IMU 系，
    所以 lio_body 名义上等于 rslidar 系。
    ⇒ 本节点默认参数 `extrinsic_status: nominal_urdf`，**不是安装实测值**。
      现场实测后必须覆盖，否则车体参考点位置有固定偏差。

  * /cloud_registered 已经是世界系，因此 SCAN 侧必须
      grid_map.cloud_is_world = true
      grid_map.need_extrinsic  = false
    否则会被二次施加外参（重复变换）。

  * 时间同步：body_pose/sensor_pose 保留原始消息时间戳。SCAN 侧按点云
    时间戳匹配位姿，超过 grid_map.sensor_pose_time_tolerance 就丢弃该帧。
    本节点不再用固定频率重发"最近位姿"来伪造新鲜度（republish_rate_hz=0）。

  * 本节点不发布任何 map→camera_init 的 TF：单次会话内统一使用该会话的
    camera_init 作为世界系（契约 4）。跨会话重新定位是另一个问题，本轮不做。
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import TransformStamped


def quat_to_mat(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def mat_to_quat(R):
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return x, y, z, w


def rpy_to_mat(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


class LioScanAdapter(Node):
    def __init__(self):
        super().__init__('lio_scan_adapter')

        self.declare_parameter('odom_topic', '/Odometry')
        self.declare_parameter('pct_path_topic', '/pct_path')
        self.declare_parameter('body_pose_topic', 'body_pose')
        self.declare_parameter('sensor_pose_topic', 'sensor_pose')
        self.declare_parameter('initial_path_topic', 'initial_path')
        # URDF 方向：base_link → rslidar。内部求逆得到 base 在雷达系下的位姿。
        self.declare_parameter('lidar_from_base_xyz', [0.262, 0.0, 0.3716])
        self.declare_parameter('lidar_from_base_rpy', [0.0, 0.0, 0.0])
        self.declare_parameter('extrinsic_status', 'nominal_urdf')
        self.declare_parameter('require_calibrated_extrinsic', False)
        # 0 = 不重发。重发同一个旧时间戳不是新测量，SCAN 会按时间差丢弃；
        # 保留该参数只为兼容旧测试脚本，并在 >0 时明确警告。
        self.declare_parameter('republish_rate_hz', 0.0)
        self.declare_parameter('stale_after_s', 1.0)

        gp = self.get_parameter
        # URDF base_link→rslidar，求逆：p_base = p_lidar - R_WL * R_BL^T * t_BL
        self.t_bl = np.array(gp('lidar_from_base_xyz').value, dtype=np.float64)
        self.R_bl = rpy_to_mat(*gp('lidar_from_base_rpy').value)
        self.status = gp('extrinsic_status').value
        self.require_cal = bool(gp('require_calibrated_extrinsic').value)
        self.stale_after = float(gp('stale_after_s').value)

        self.get_logger().warn(
            '外参状态 = %s（URDF 名义值，非安装实测）：URDF base_link→rslidar '
            'xyz=%s rpy=%s；内部按逆变换求 body_pose'
            % (self.status, self.t_bl.tolist(), list(gp('lidar_from_base_rpy').value)))
        if self.require_cal and self.status != 'calibrated':
            self.get_logger().error(
                'require_calibrated_extrinsic=true 但外参未标定 → 本节点不会输出车体位姿')

        self.pub_body = self.create_publisher(Odometry, gp('body_pose_topic').value, 10)
        self.pub_sens = self.create_publisher(Odometry, gp('sensor_pose_topic').value, 10)
        # ★ SCAN 侧 initial_path 是 QoS(1).reliable().transient_local()
        #   （scan_replan_fsm.cpp:98）。发布端必须同耐久度，否则实测
        #   "requesting incompatible QoS ... Last incompatible policy: DURABILITY"，
        #   一个消息都收不到。
        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_path = self.create_publisher(Path, gp('initial_path_topic').value,
                                              path_qos)

        self.create_subscription(Odometry, gp('odom_topic').value, self.on_odom, 20)
        self.create_subscription(Path, gp('pct_path_topic').value, self.on_path, 5)

        self.n_odom = 0
        self.n_path = 0
        self.world_frame = None
        self.last_body = None
        self.last_sens = None
        self.last_measurement_stamp = None
        self.last_measurement_wall = None
        rate = float(gp('republish_rate_hz').value)
        if rate > 0.0:
            self.get_logger().warn(
                'republish_rate_hz=%.1f：重发的是同一个旧时间戳，不是新测量。'
                'SCAN 现在按点云时间戳匹配位姿，重发帧会被当作 stale 丢弃。'
                '不要再把重发当成健康或同步手段。' % rate)
            self.create_timer(1.0 / rate, self._republish)
        self.create_timer(10.0, self.report)

    # -------- /Odometry → body_pose + sensor_pose --------
    def on_odom(self, msg):
        if self.require_cal and self.status != 'calibrated':
            return
        q = msg.pose.pose.orientation
        p = msg.pose.pose.position
        R_W_L = quat_to_mat(q.x, q.y, q.z, q.w)
        t_W_L = np.array([p.x, p.y, p.z])

        if self.world_frame is None:
            self.world_frame = msg.header.frame_id
            self.get_logger().info(
                '世界系 = %s（沿用该会话 camera_init，不新增 map→camera_init TF）'
                % self.world_frame)

        # sensor_pose = 雷达/IMU 体
        sens = Odometry()
        sens.header = msg.header
        sens.child_frame_id = msg.child_frame_id or 'lidar'
        sens.pose = msg.pose
        sens.twist = msg.twist
        self.pub_sens.publish(sens)
        self.last_sens = sens

        # body_pose = T_WL · T_BL^{-1} = T_WB
        # p_WB = p_WL - R_WL * R_BL^T * t_BL ; R_WB = R_WL * R_BL^T
        t_W_B = t_W_L - R_W_L @ (self.R_bl.T @ self.t_bl)
        R_W_B = R_W_L @ self.R_bl.T
        qx, qy, qz, qw = mat_to_quat(R_W_B)

        body = Odometry()
        body.header = msg.header
        body.child_frame_id = 'base_footprint'
        body.pose.pose.position.x = float(t_W_B[0])
        body.pose.pose.position.y = float(t_W_B[1])
        body.pose.pose.position.z = float(t_W_B[2])
        body.pose.pose.orientation.x = qx
        body.pose.pose.orientation.y = qy
        body.pose.pose.orientation.z = qz
        body.pose.pose.orientation.w = qw
        body.pose.covariance = msg.pose.covariance
        body.twist = msg.twist
        self.pub_body.publish(body)
        self.last_body = body
        self.n_odom += 1
        self.last_measurement_stamp = sens.header.stamp
        self.last_measurement_wall = self.get_clock().now()

    def _republish(self):
        """兼容旧脚本：重发最近一次位姿（同一时间戳，不改数值）。

        **这不是新测量**。SCAN 会按点云时间戳匹配，超过容差即丢弃。
        """
        if self.last_sens is not None:
            self.pub_sens.publish(self.last_sens)
        if self.last_body is not None:
            self.pub_body.publish(self.last_body)

    # -------- /pct_path → initial_path --------
    def on_path(self, msg):
        if not msg.poses:
            return
        out = Path()
        out.header = msg.header
        out.poses = msg.poses
        self.pub_path.publish(out)
        self.n_path += 1
        if self.n_path == 1:
            zs = [p.pose.position.z for p in msg.poses]
            self.get_logger().info(
                '收到 PCT 参考路线 %d 点，z∈[%.3f, %.3f]，frame=%s'
                % (len(msg.poses), min(zs), max(zs), msg.header.frame_id))

    def report(self):
        """健康状态以"最后一次真实测量的时间戳"为依据，不用定时器刷新。"""
        age = None
        if self.last_measurement_wall is not None:
            age = (self.get_clock().now() - self.last_measurement_wall).nanoseconds / 1e9
        if age is None or age > self.stale_after:
            self.get_logger().error(
                '[adapter] STALE: 无新测量 %.2f s（阈值 %.2f）| body_pose 累计 %d | '
                'initial_path 累计 %d | 世界系=%s'
                % (age if age is not None else -1.0, self.stale_after,
                   self.n_odom, self.n_path, self.world_frame))
        else:
            self.get_logger().info(
                '[adapter] body_pose 已发 %d 条 | initial_path 已发 %d 条 | '
                '最近测量 %.2f s 前 | 世界系=%s'
                % (self.n_odom, self.n_path, age, self.world_frame))


def main():
    rclpy.init()
    node = LioScanAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
