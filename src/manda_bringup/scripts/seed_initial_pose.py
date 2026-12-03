#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
seed_initial_pose.py — 一次性设定初始位姿（不需要 RViz）

适用场景：小车实际停在已知位置（例如地图原点 0,0），首次使用位姿记忆，
或换图后需要重新给一个初值。

工作方式：
  1) 等待 /amcl 与 /pose_memory 就绪；
  2) 在预热窗口内重复发布 /initialpose（避免单次发布在 DDS 发现完成前丢失）；
  3) 一旦 pose_memory 进入"等待 AMCL 确认"状态就立即停止发布；
     —— 持续发布会不断重置确认计数，导致永远无法凑满 3 次有效更新；
  4) 之后只等待 /pose_memory/ready 连续为 true，不发布任何其他消息。

注意：全程只发初始位姿，不发送速度或导航目标。

用法：
  # 车在地图原点，朝向车头指向 +x（yaw=0）
  ros2 run manda_bringup seed_initial_pose

  # 指定位置与朝向
  ros2 run manda_bringup seed_initial_pose --ros-args \\
      -p x:=1.2 -p y:=-0.5 -p yaw:=1.57

  # 等待更久（默认 60 秒）
  ros2 run manda_bringup seed_initial_pose --ros-args -p timeout:=120.0

  # 显式原点初始化：无视旧 READY，先让 pose_memory 丢弃旧记录再给初值
  # （reset_origin.launch.py 内部就是这样调用的）
  ros2 run manda_bringup seed_initial_pose \\
      --ros-args -p force:=true -p reset:=true
"""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

# pose_memory 收到初值后会进入这些状态；此时必须停止再发 initialpose，
# 否则每次都会重新 arm()，确认计数被清零。
ARMED_STATUSES = {
    "WAIT_FRESH_AMCL_CONFIRMATION",
    "WAIT_VALID_LOCALIZATION",
    "READY",
}


class SeedInitialPose(Node):
    def __init__(self):
        super().__init__("seed_initial_pose")
        self.x = float(self.declare_parameter("x", 0.0).value)
        self.y = float(self.declare_parameter("y", 0.0).value)
        self.yaw = float(self.declare_parameter("yaw", 0.0).value)
        self.frame_id = str(self.declare_parameter("frame_id", "map").value)
        self.period = float(self.declare_parameter("publish_period", 0.2).value)
        self.warmup = float(self.declare_parameter("warmup", 6.0).value)
        self.observe = float(self.declare_parameter("observe", 8.0).value)
        self.timeout = float(self.declare_parameter("timeout", 60.0).value)
        self.ready_grace = float(self.declare_parameter("ready_grace", 1.0).value)
        # force=true: 忽略已有 READY / 正在确认，强制重新给一次初始位姿
        self.force = bool(self.declare_parameter("force", False).value)
        # reset=true: 先调用 /pose_memory/prepare_reset_origin 丢弃旧记录
        self.reset = bool(self.declare_parameter("reset", False).value)
        if self.reset:
            self.force = True

        # 初始位姿协方差：位置 0.5m、朝向 0.26rad（约 15°），与手动 RViz 给点相当
        self.covariance = [0.0] * 36
        self.covariance[0] = 0.25
        self.covariance[7] = 0.25
        self.covariance[35] = 0.0685

        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10)

        durable = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ready = False
        self.status = "UNKNOWN"
        self.create_subscription(Bool, "/pose_memory/ready", self.on_ready, durable)
        self.create_subscription(String, "/pose_memory/status", self.on_status, durable)
        self.reset_client = self.create_client(
            Trigger, "/pose_memory/prepare_reset_origin")

    def on_ready(self, message):
        self.ready = bool(message.data)

    def on_status(self, message):
        self.status = message.data

    def make_message(self):
        message = PoseWithCovarianceStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        message.pose.pose.position.x = self.x
        message.pose.pose.position.y = self.y
        message.pose.pose.position.z = 0.0
        message.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        message.pose.covariance = list(self.covariance)
        return message

    def publish_once(self):
        self.publisher.publish(self.make_message())

    def request_reset(self, deadline):
        """让 pose_memory 丢弃旧记录并撤销旧 READY。返回 (ok, message)。"""
        self.get_logger().info("请求 pose_memory 进入显式原点初始化状态……")
        while rclpy.ok() and time.monotonic() < deadline:
            if self.reset_client.wait_for_service(timeout_sec=0.5):
                break
            rclpy.spin_once(self, timeout_sec=0.05)
        else:
            return False, "等待 /pose_memory/prepare_reset_origin 服务超时"

        future = self.reset_client.call_async(Trigger.Request())
        while rclpy.ok() and time.monotonic() < deadline and not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done():
            return False, "prepare_reset_origin 调用超时"
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001
            return False, "prepare_reset_origin 调用失败: %s" % error
        return bool(response.success), response.message


def main(args=None):
    rclpy.init(args=args)
    node = SeedInitialPose()
    node.get_logger().info(
        "准备设定初始位姿: frame=%s x=%.3f y=%.3f yaw=%.3f rad"
        % (node.frame_id, node.x, node.y, node.yaw))

    deadline = time.monotonic() + node.timeout

    def wait_ready_stable():
        """等 /pose_memory/ready 连续为 true 一段时间。"""
        ready_since = None
        last_report = time.monotonic()
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if node.ready:
                if ready_since is None:
                    ready_since = now
                    node.get_logger().info("已收到 READY，确认状态稳定后退出……")
                elif now - ready_since >= node.ready_grace:
                    return True
            else:
                ready_since = None
            if now - last_report >= 5.0:
                last_report = now
                node.get_logger().info(
                    "等待 READY 中：剩余 %.1fs status=%s ready=%s"
                    % (max(0.0, deadline - now), node.status, node.ready))
        return False

    success = False
    try:
        # ---- 阶段 0：显式原点初始化时，先让 pose_memory 丢弃旧记录 ----
        if node.reset:
            ok, message = node.request_reset(deadline)
            node.get_logger().info("prepare_reset_origin: %s" % message)
            if not ok:
                node.get_logger().error(
                    "无法为显式原点初始化做准备，已中止（不会宣布成功）: %s" % message)
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
                return 1

        # ---- 阶段 A：先观察，不发布 ----
        # pose_memory 的 ready/status 是 transient_local，DDS 发现需要 1~3 秒。
        # 如果已经在 READY 或正在确认，就完全不需要再发初值。
        # force=true（含显式原点初始化）时必须跳过这个捷径，否则旧 READY
        # 会让本次初始化被静默忽略。
        observe = min(node.observe, max(0.0, deadline - time.monotonic()))
        node.get_logger().info(
            "先观察 %.1f 秒，确认是否已经定位就绪（期间不发布任何消息）"
            % observe)
        observe_end = time.monotonic() + observe
        already_ready = False
        armed = False
        while rclpy.ok() and time.monotonic() < observe_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.force:
                continue
            if node.ready:
                already_ready = True
                break
            if node.status in ARMED_STATUSES:
                armed = True
                break

        if already_ready:
            node.get_logger().info("当前已 READY，无需重新给初始位姿")
            success = wait_ready_stable()
        elif armed:
            node.get_logger().info(
                "pose_memory 正在确认（status=%s），不重复发布初值" % node.status)
            success = wait_ready_stable()
        else:
            # ---- 阶段 B：确实没有定位，发布初值 ----
            node.get_logger().info(
                "未检测到就绪定位（status=%s），开始发布初始位姿" % node.status)
            publish_end = time.monotonic() + node.warmup
            next_publish = time.monotonic()
            while rclpy.ok() and time.monotonic() < publish_end:
                rclpy.spin_once(node, timeout_sec=0.05)
                now = time.monotonic()
                if node.status in ARMED_STATUSES:
                    node.get_logger().info(
                        "pose_memory 已收到初值（status=%s），停止发布" % node.status)
                    break
                if node.ready and not node.force:
                    node.get_logger().info("已 READY，立即停止发布 initialpose")
                    break
                if now >= next_publish:
                    node.publish_once()
                    next_publish = now + node.period
            else:
                node.get_logger().warn(
                    "发布窗口结束仍未确认，继续等待；"
                    "若超时可加大 -p warmup / -p timeout")

            success = wait_ready_stable()
    except KeyboardInterrupt:
        node.get_logger().warn("用户中断")
    finally:
        if success:
            node.get_logger().info(
                "成功：定位已就绪，pose_memory 状态=%s。"
                " 之后可用 ros2 topic echo /pose_memory/status 复核" % node.status)
        else:
            node.get_logger().error(
                "未在 %.1f 秒内进入 READY（最后 status=%s）。"
                " 请检查 /amcl 是否激活、/scan 是否有数据、地图是否已加载。"
                % (node.timeout, node.status))

        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
