#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
单段近距离验证入口（只发一段 /execute_leg，不改动任何航点文件）.

用途
====
在跑完整五点任务之前，先验证**一段**近距离动作链是否真的按设计执行：

    原地对准目标朝向  →  停稳  →  进入 0x02
      →  保持车头朝向平移  →  到位停稳  →  恢复 0x01

它复用生产链路，不另建一套实现：
    · 起点用**实时 TF**（map→base_footprint），不接受手工伪造起点；
    · 决策/扫掠/能力闸门全在 multimode_leg_executor 里；
    · 位姿控制由 crab_to_pose 负责；
    · 0x401/0x402 由底盘桥负责。
本工具只做"选目标 + 发目标 + 逐条打印结果"。

为什么不改航点文件
==================
航点文件里的 x/y/yaw 是**最终投喂位姿**，是任务语义，不能为了测试去改。
本工具只读不写。

两种取目标方式
==============
1) 直接给坐标（最常用）:
       ros2 run waypoint_action_publisher near_leg_test \
           --ros-args -p target_x:=6.805 -p target_y:=4.993 -p target_yaw_deg:=-92.2

2) 只读地取某个航点文件里的第 N 个点（从 1 开始）:
       ros2 run waypoint_action_publisher near_leg_test \
           --ros-args -p waypoints_file:=/abs/current_position.json -p index:=4

安全
====
· 只发一个动作目标，结束后打印完整结果码与原因；
· 不启动/重启任何节点，不修改任何配置；
· 不支持伪造起点（只认实时 TF），避免"用假起点规划、在真位置动车"。
"""

import math
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped

from manda_motion_interfaces.action import ExecuteLeg


# ExecuteLeg.Result 常量（与 action 定义一致）
RESULT_NAMES = {
    0: 'SUCCESS 成功',
    1: 'ERR_INVALID_GOAL 目标非法',
    2: 'ERR_NO_CANDIDATE 无可行候选',
    3: 'ERR_NAV_FAILED 阿克曼导航失败',
    4: 'ERR_CRAB_FAILED 横移失败',
    5: 'ERR_ROTATE_FAILED 旋转失败',
    6: 'ERR_TIMEOUT 超时',
    7: 'ERR_CANCELED 已取消',
    8: 'ERR_ESTOP 急停/人工接管',
    9: 'ERR_START_UNPLANNABLE 起点不可用',
    10: 'ERR_NAV_STALLED 阿克曼途中卡住',
}


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class NearLegTest(Node):
    def __init__(self):
        super().__init__('near_leg_test')

        self.target_x = float(self.declare_parameter('target_x', 0.0).value)
        self.target_y = float(self.declare_parameter('target_y', 0.0).value)
        self.target_yaw_deg = float(
            self.declare_parameter('target_yaw_deg', 0.0).value)
        self.target_yaw_rad = float(self.declare_parameter('target_yaw', 0.0).value)
        self.waypoints_file = str(
            self.declare_parameter('waypoints_file', '').value)
        self.index = int(self.declare_parameter('index', 0).value)
        self.frame_id = str(self.declare_parameter('frame_id', 'map').value)
        self.action_name = str(
            self.declare_parameter('action_name', 'execute_leg').value)
        self.allow_crab = bool(self.declare_parameter('allow_crab', True).value)
        self.timeout_sec = float(
            self.declare_parameter('timeout_sec', 240.0).value)

        self.client = ActionClient(self, ExecuteLeg, self.action_name)

    # ---------------- 日志（rclpy 不支持 printf 风格，severity 按调用点缓存）----------------
    @staticmethod
    def _fmt(fmt, args):
        if not args:
            return str(fmt)
        try:
            return fmt % args
        except (TypeError, ValueError):
            return ' '.join([str(fmt)] + [str(a) for a in args])

    def info(self, fmt, *args):
        self.get_logger().info(self._fmt(fmt, args))

    def warn(self, fmt, *args):
        self.get_logger().warn(self._fmt(fmt, args))

    def error(self, fmt, *args):
        self.get_logger().error(self._fmt(fmt, args))

    # ---------------- 目标 ----------------
    def resolve_target(self):
        """确定目标位置与任务朝向。两种方式互斥，都只读不写。"""
        if self.waypoints_file and self.index > 0:
            import json
            try:
                with open(self.waypoints_file, 'r', encoding='utf-8') as f:
                    data = json.load(f)
            except Exception as exc:                      # noqa: BLE001
                self.error('读航点文件失败: %s', exc)
                return None
            pts = data.get('position') or []
            if self.index > len(pts):
                self.error('index=%d 超出范围（文件只有 %d 个点）',
                           self.index, len(pts))
                return None
            p = pts[self.index - 1]
            self.info('目标来自航点文件第 %d 个点（只读，未修改文件）', self.index)
            return (float(p['x']), float(p['y']), float(p.get('yaw', 0.0)))

        if self.target_x == 0.0 and self.target_y == 0.0 and \
                self.target_yaw_deg == 0.0 and self.target_yaw_rad == 0.0:
            self.error(
                '未给目标。请用以下任一方式指定：\n'
                '  -p target_x:=.. -p target_y:=.. -p target_yaw_deg:=..\n'
                '  -p waypoints_file:=/abs/*.json -p index:=4')
            return None

        yaw = self.target_yaw_rad if self.target_yaw_rad != 0.0 else \
            math.radians(self.target_yaw_deg)
        return (self.target_x, self.target_y, yaw)

    # ---------------- 主流程 ----------------
    def run(self) -> int:
        target = self.resolve_target()
        if target is None:
            return 2
        tx, ty, tyaw = target

        self.info('=' * 68)
        self.info('单段近距离验证')
        self.info('=' * 68)
        self.info('目标: (%.3f, %.3f)  task_yaw=%.2f°', tx, ty, math.degrees(tyaw))
        self.info('起点: 实时 TF（map→base_footprint），不接受伪造起点')
        self.info('动作: %s   allow_crab=%s   timeout=%.0fs',
                  self.action_name, self.allow_crab, self.timeout_sec)

        # rclpy 的 ActionClient 用 wait_for_server（C++ 才是 wait_for_action_server）
        if not self.client.wait_for_server(timeout_sec=15.0):
            self.error(
                '动作 %s 不可用 ⇒ 请先启动航点导航（它会一并拉起协调器）：\n'
                '  ros2 launch waypoint_action_publisher waypoint_navigator.launch.py',
                self.action_name)
            return 2

        goal = ExecuteLeg.Goal()
        goal.target.header.frame_id = self.frame_id
        goal.target.header.stamp = self.get_clock().now().to_msg()
        goal.target.pose.position.x = tx
        goal.target.pose.position.y = ty
        qx, qy, qz, qw = yaw_to_quat(tyaw)
        goal.target.pose.orientation.x = qx
        goal.target.pose.orientation.y = qy
        goal.target.pose.orientation.z = qz
        goal.target.pose.orientation.w = qw
        goal.task_yaw = tyaw
        goal.max_speed = 0.0            # 用协调器默认（参数化）
        goal.timeout_sec = self.timeout_sec
        goal.allow_crab = self.allow_crab
        # 必须为 false：真机执行时起点必须是实时位姿
        goal.use_start = False

        send_fut = self.client.send_goal_async(
            goal, feedback_callback=self._on_feedback)
        rclpy.spin_until_future_complete(self, send_fut, timeout_sec=15.0)
        handle = send_fut.result()
        if handle is None or not handle.accepted:
            self.error('目标被拒绝（协调器忙或目标非法）')
            return 2
        self.info('目标已被接受，开始执行…')

        result_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_fut, timeout_sec=self.timeout_sec + 60.0)
        wrapped = result_fut.result()
        if wrapped is None:
            self.error('等待结果超时（%.0fs）', self.timeout_sec + 60.0)
            return 1

        res = wrapped.result
        code = res.result_code
        self.info('=' * 68)
        self.info('结果: code=%d  %s', code, RESULT_NAMES.get(code, '未知'))
        self.info('候选: #%d', res.candidate_id)
        self.info('消息: %s', res.message)
        fp = res.final_pose.pose
        fyaw = math.atan2(
            2.0 * (fp.orientation.w * fp.orientation.z +
                   fp.orientation.x * fp.orientation.y),
            1.0 - 2.0 * (fp.orientation.y ** 2 + fp.orientation.z ** 2))
        perr = math.hypot(fp.position.x - tx, fp.position.y - ty)
        yerr = abs(math.degrees(
            math.atan2(math.sin(fyaw - tyaw), math.cos(fyaw - tyaw))))
        self.info('末位姿: (%.3f, %.3f, %.2f°)', fp.position.x, fp.position.y,
                  math.degrees(fyaw))
        self.info('误差: 位置 %.3f m  朝向 %.2f°', perr, yerr)
        self.info('=' * 68)

        if code == 0:
            self.info(
                '验收：位置 %.3f m / 朝向 %.2f° —— 由协调器内部 pos_tol/yaw_tol'
                ' 与实测轮速停稳判定，本处仅复述', perr, yerr)
            return 0
        if code in (7, 8):
            self.warn('取消/急停/接管：不触发任何重新导航，请人工确认现场')
            return 1
        self.error('执行失败：请查看协调器日志 [LEG]/[CRAB-READY]/[近距离失败]')
        return 1

    def _on_feedback(self, fb_msg):
        fb = fb_msg.feedback
        self.info('  [%3.0f%%] %s | 候选#%d | 动作 %d/%d | %s',
                  fb.progress * 100.0, fb.phase, fb.candidate_id,
                  fb.actions_done, fb.actions_total, fb.action_sequence)


def main(args=None):
    rclpy.init(args=args)
    node = NearLegTest()
    code = 1
    try:
        code = node.run()
    except KeyboardInterrupt:
        node.warn('收到 Ctrl+C；协调器会自行取消并停车')
        code = 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
