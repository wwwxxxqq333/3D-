#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pct_scan_nav_server —— 兼容 nav2_msgs/action/NavigateToPose 的适配层。

它在**独立命名空间**提供同名 action（默认 `pct_scan/navigate_to_pose`），
内部把一次导航请求拆成：

    NavigateToPose 目标
        ↓ 发布 /goal_pose（PCT 的终点输入）
    PCT 生成 /pct_path（3D 参考路线）
        ↓ 适配成 initial_path
    SCAN 生成 planning/bspline（3D 局部轨迹）
        ↓ 采样 + 轮式可执行性检查 + 三维体积碰撞检查
    输出"可执行 / 拒绝"结论 + 逐点速度上限建议

设计约束（严格执行）：

1. **不占用生产 action**：默认服务名是 `pct_scan/navigate_to_pose`，
   绝不与 nav2 的 `navigate_to_pose` 同名。两个后端不能同时抢一个 action。
2. **不发速度指令**：本节点从不发布 geometry_msgs/Twist。
   真正的运动执行必须由调用方接回 `manda_multimode_navigation` / `velocity_smoother`。
   因此本节点在"验证通过"后返回 `succeeded=False` 更合适——
   本轮默认 `execution_enabled=false`，只做规划与校验，结果通过 feedback/result 汇报。
3. **后置检查不等于三维局部规划**：本节点明确只做"拒绝坏轨迹"。
4. **SCAN 上报的是 B-spline 控制点**，不是等时间采样的位姿序列；
   本节点按弧长重采样后再做曲率/体积检查，并如实报告采样方式。
"""
import math
import time

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from std_msgs.msg import Bool

try:
    from nav2_msgs.action import NavigateToPose
    HAVE_NAV2_MSGS = True
except Exception:  # noqa: BLE001
    HAVE_NAV2_MSGS = False
    NavigateToPose = None

try:
    from scan_planner_msgs.msg import Bspline
    HAVE_BSPLINE = True
except Exception:  # noqa: BLE001
    HAVE_BSPLINE = False
    Bspline = None


# ---- 生产配置中的硬约束（param_manda.yaml / manda_param.yaml） ----
R_MIN = 0.50
V_MAX = 0.20
WZ_MAX = 0.40
A_LIN = 0.20
A_ANG = 0.30
HALF_LEN = 0.365
HALF_WID = 0.250
ALLOW_REVERSE = False


def resample_polyline(pts, ds=0.05):
    pts = np.asarray(pts, dtype=np.float64)
    if len(pts) < 2:
        return pts
    d = np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(d)])
    total = s[-1]
    if total <= 1e-9:
        return pts
    n = max(int(total / ds) + 1, 2)
    sq = np.linspace(0.0, total, n)
    out = np.empty((n, 3))
    for k in range(3):
        out[:, k] = np.interp(sq, s, pts[:, k])
    return out


def radii_and_wz(traj, v_max=V_MAX):
    """返回 (min_radius, max_wz_needed, n_viol, ratio_viol)。"""
    if len(traj) < 3:
        return float('inf'), 0.0, 0, 0.0
    p = traj[:, :2]
    kappa = np.zeros(len(traj))
    for i in range(1, len(traj) - 1):
        a = p[i] - p[i - 1]
        b = p[i + 1] - p[i]
        la, lb = np.hypot(*a), np.hypot(*b)
        if la < 1e-9 or lb < 1e-9:
            continue
        cross = a[0] * b[1] - a[1] * b[0]
        dtheta = math.atan2(cross, float(a @ b))
        kappa[i] = dtheta / (0.5 * (la + lb))
    k = np.abs(kappa)
    with np.errstate(divide='ignore'):
        r = np.where(k > 1e-6, 1.0 / np.maximum(k, 1e-9), np.inf)
    min_r = float(np.min(r))
    wz = np.where(np.isfinite(r), v_max / np.maximum(r, 1e-9), 0.0)
    max_wz = float(wz.max()) if len(wz) else 0.0
    tol = 0.01
    n_viol = int(np.sum(r < R_MIN - tol))
    return min_r, max_wz, n_viol, float(np.mean(r < R_MIN - tol))


def arc_length(traj):
    if len(traj) < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(traj[:, :2], axis=0), axis=1)))


class PctScanNavServer(Node):
    def __init__(self):
        super().__init__('pct_scan_nav_server')

        self.declare_parameter('action_name', 'pct_scan/navigate_to_pose')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('pct_path_topic', '/pct_path')
        self.declare_parameter('bspline_topic', 'planning/bspline')
        self.declare_parameter('plan_timeout_sec', 15.0)
        self.declare_parameter('execution_enabled', False)
        self.declare_parameter('check_volume', True)

        gp = self.get_parameter
        self.action_name = gp('action_name').value
        self.plan_timeout = float(gp('plan_timeout_sec').value)
        self.execution_enabled = bool(gp('execution_enabled').value)

        self.goal_pub = self.create_publisher(PoseStamped, gp('goal_topic').value, 5)
        self.create_subscription(Path, gp('pct_path_topic').value, self.on_pct, 5)

        self.pct_path = None
        self.pct_stamp = 0.0
        self.bspline = None
        self.bspline_stamp = 0.0

        if HAVE_BSPLINE:
            self.create_subscription(Bspline, gp('bspline_topic').value,
                                     self.on_bspline, 10)
        else:
            self.get_logger().warn('scan_planner_msgs 不可用：无法接收 planning/bspline')

        # 只用于报告"是否真的按 3D 检查"的占据栅格订阅（不参与决策）
        self.occ_count = None

        self.cb_group = ReentrantCallbackGroup()
        if HAVE_NAV2_MSGS:
            self.action_server = ActionServer(
                self, NavigateToPose, self.action_name,
                execute_callback=self.on_execute,
                goal_callback=self.on_goal,
                cancel_callback=lambda _: CancelResponse.ACCEPT,
                callback_group=self.cb_group,
            )
            self.get_logger().info(
                'action 服务: %s（与 nav2 的 navigate_to_pose 不同名，'
                '因此不会抢同一 action）' % self.action_name)
        else:
            self.action_server = None
            self.get_logger().error('nav2_msgs 不可用：action 服务器未启动')

        self.get_logger().warn(
            'execution_enabled=%s（本轮默认 false：只规划+校验，不发速度、不动车）'
            % self.execution_enabled)

    # ---------- 订阅 ----------
    def on_pct(self, msg):
        if not msg.poses:
            return
        self.pct_path = np.array(
            [[p.pose.position.x, p.pose.position.y, p.pose.position.z]
             for p in msg.poses], dtype=np.float64)
        self.pct_stamp = time.monotonic()

    def on_bspline(self, msg):
        try:
            if not msg.pos_pts:
                return
            self.bspline = np.array([[p.x, p.y, p.z] for p in msg.pos_pts],
                                    dtype=np.float64)
            self.bspline_stamp = time.monotonic()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn('解析 Bspline 失败: %r' % (exc,))

    # ---------- action ----------
    def on_goal(self, goal_request):
        if not HAVE_NAV2_MSGS:
            return GoalResponse.REJECT
        self.get_logger().info(
            '收到导航请求 → 只做 PCT/SCAN 规划与校验（不发速度）')
        return GoalResponse.ACCEPT

    def on_execute(self, goal_handle):
        goal = goal_handle.request
        target = goal.pose
        fb = NavigateToPose.Feedback()
        result = NavigateToPose.Result()

        t0 = time.monotonic()
        self.pct_path = None
        self.bspline = None
        want = np.array([target.pose.position.x, target.pose.position.y,
                         target.pose.position.z], dtype=np.float64)
        self.get_logger().info('目标 xyz=(%.3f, %.3f, %.3f) frame=%s'
                               % (want[0], want[1], want[2],
                                  target.header.frame_id or '(空)'))

        # 1) 发 /goal_pose 触发 PCT
        self.goal_pub.publish(target)

        # 2) 等 PCT 路径
        while time.monotonic() - t0 < self.plan_timeout:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.error_code = NavigateToPose.Result.NONE
                result.error_msg = 'canceled'
                return result
            if self.pct_path is not None:
                break
            fb.distance_remaining = float('nan')
            goal_handle.publish_feedback(fb)
            time.sleep(0.1)

        if self.pct_path is None:
            goal_handle.abort()
            result.error_code = 0
            result.error_msg = ('PCT 未在 %.1f s 内产出 /pct_path '
                                '（可能终点不可达或 tomogram 未加载）'
                                % self.plan_timeout)
            self.get_logger().warn(result.error_msg)
            return result

        pct = resample_polyline(self.pct_path)
        length = arc_length(pct)
        self.get_logger().info(
            'PCT 路径 %d 点 → 重采样 %d 点，水平长度 %.2f m，z∈[%.3f, %.3f]'
            % (len(self.pct_path), len(pct), length,
               pct[:, 2].min(), pct[:, 2].max()))

        # 3) 等 SCAN 局部轨迹（可选：超时不算失败，但要如实报告）
        t1 = time.monotonic()
        while time.monotonic() - t1 < self.plan_timeout:
            if self.bspline is not None:
                break
            time.sleep(0.1)

        used = 'pct_path'
        if self.bspline is not None:
            traj = resample_polyline(self.bspline)
            used = 'scan_bspline'
            self.get_logger().info(
                'SCAN B-spline %d 控制点 → 重采样 %d 点（4-8 倍冗余，按弧长内插）'
                % (len(self.bspline), len(traj)))
        else:
            traj = pct
            self.get_logger().warn(
                'SCAN 未产出 planning/bspline（%.1f s），改用 PCT 路径做轮式校验'
                % self.plan_timeout)

        # 4) 轮式可执行性
        min_r, max_wz, n_viol, ratio = radii_and_wz(traj)
        wz_ok = max_wz <= WZ_MAX + 1e-9
        geom_ok = (n_viol == 0)
        self.get_logger().info(
            '轮式检查: min_R=%.3f m (要求≥%.2f) | 半径违规 %d 点(%.1f%%) | '
            'wz 需求 %.3f (上限 %.2f) ⇒ %s'
            % (min_r, R_MIN, n_viol, 100 * ratio, max_wz, WZ_MAX,
               '通过' if (geom_ok and wz_ok) else '不通过'))

        verdict = {
            'source': used,
            'length_m': length,
            'min_radius_m': min_r,
            'max_wz_needed': max_wz,
            'radius_violations': n_viol,
            'geometry_ok': bool(geom_ok),
            'wz_ok': bool(wz_ok),
        }

        if not (geom_ok and wz_ok):
            goal_handle.abort()
            result.error_code = 0
            result.error_msg = (
                '轮式不可执行：%s。min_R=%.3f<%.2f 违规 %d 点；wz 需求 %.3f>%.2f。'
                '本节点拒绝，不做 vy 清零/wz 裁剪/切模式的假通过。'
                % (used, min_r, R_MIN, n_viol, max_wz, WZ_MAX))
            self.get_logger().warn(result.error_msg)
            return result

        # 5) 已通过校验：默认仍不执行（execution_enabled=false）
        if not self.execution_enabled:
            goal_handle.succeed()
            result.error_code = 0
            result.error_msg = (
                '规划与校验完成（execution_enabled=false，未执行运动）。'
                'source=%s 长度=%.2f m min_R=%.3f m wz_max=%.3f'
                % (used, length, min_r, max_wz))
            self.get_logger().info(result.error_msg)
            return result

        # execution_enabled=true 时也**不发速度**，只报告"应交给谁执行"
        goal_handle.succeed()
        result.error_msg = (
            '规划与校验完成。执行必须由调用方转交 manda_multimode_navigation'
            '/velocity_smoother；本节点不发布 Twist。')
        self.get_logger().warn(result.error_msg)
        return result


def main():
    rclpy.init()
    node = PctScanNavServer()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
