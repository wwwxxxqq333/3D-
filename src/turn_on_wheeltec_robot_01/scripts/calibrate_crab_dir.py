#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
0x02 蟹形四轮转角与起步时序的标定入口.

为什么需要单独一个入口
======================
`crab_dir_verified_deg` 必须是**实车实测值**，不能拿协议声明的 90° 来填。
而实测必须在受控条件下进行：
    · 低速（默认 0.02 m/s，是正常蟹行速度的 40%）
    · 短距（默认 0.15 m，走完立即停）
    · 限时（默认 8 秒硬超时）
    · 全程有急停/遥控接管的优先权（桥本身就有该保护）

本工具不修改任何持久化配置，只做测量并给出建议值。
标定通过后需要人工把同一个数值填进三处（见最后打印）。

前置条件
=========
1) turn_on_wheeltec_robot_01/config/manda_param.yaml
       enable_crab_mode: true             ← 已默认
       crab_allow_unverified_start: false ← 保持 false（正式配置永远保持）
   本工具**不会**让你去改这个文件：
   它会在运行时用 `set_parameters` 把 crab_allow_unverified_start 临时置 true，
   标定完成后**无条件恢复原值**并回读核对。
   参数服务器上的临时值不落盘，重启后自然回到文件里的 false。

2) 为什么需要临时开放（鸡生蛋问题）：
   未标定时 crab_dir_verified_deg=0 ⇒ 有效轮角上限=0
   ⇒ crabDirAllowed() 恒 false ⇒ 任何非零 0x02 速度向量被整条拒绝。
   而标定本身必须先让车动 0.15 m 才能测出轮角。
   “允许未验证起步”就是为这个场景准备的：它只放开**方向锥**，
   不写入任何标定值，用完立即恢复。

3) 0x102 轮角到位仍是硬条件：
   桥在 ACTIVE_02 里会等 0x102 四轮到位后才发非零速度。
   只要 VCU 真的先转向，轮角在 1.5 s 内到位，速度就会下发 ——
   这本身就是“先转向后驱动”的现场验证。
   若 VCU 是先驱动后转向，轮角超时 → 桥自动停车并报错，
   本工具会把这一情况如实记录为失败。
   ⇒ 标定同时回答两个问题：实际轮角多少、起步时序对不对。

用法
====
    # 纯检查，不动车（推荐先跑一次）
    ros2 run turn_on_wheeltec_robot_01 calibrate_crab_dir \
        --ros-args -p dry_run:=true

    # 正横移 0.15 m（车体 +y，即车身左侧，＝轮角 90°）
    ros2 run turn_on_wheeltec_robot_01 calibrate_crab_dir

    # ★ 按指定轮角测（推荐用法）★
    #   四轮不必固定 90°。平移时四轮滚动方向平行、车头不变，
    #   轮角就等于运动方向相对车头的夹角。
    ros2 run turn_on_wheeltec_robot_01 calibrate_crab_dir \
        --ros-args -p axis_deg:=45
    ros2 run turn_on_wheeltec_robot_01 calibrate_crab_dir \
        --ros-args -p axis_deg:=70
    ros2 run turn_on_wheeltec_robot_01 calibrate_crab_dir \
        --ros-args -p axis_deg:=84
    ros2 run turn_on_wheeltec_robot_01 calibrate_crab_dir \
        --ros-args -p axis_deg:=90
    # 从小到大逐档试，第一档失败的前一档就是真实上限。
    # 直接上 90° 而 VCU 实际只能到 84° 时，轮角永远到不了，
    # 桥会在 1.5 s 后自动停车并报错 —— 那条失败记录就是上限证据。

    # 旧写法（等价于 axis_deg=90 / ±45 / 0）
    ros2 run turn_on_wheeltec_robot_01 calibrate_crab_dir \
        --ros-args -p axis:=xy -p max_travel_m:=0.12

    # 反向斜移（仅当 crab_allow_reverse_vx=true 时才允许）
    ros2 run turn_on_wheeltec_robot_01 calibrate_crab_dir \
        --ros-args -p axis_deg:=-84

安全说明
========
· 仅在空旷区、遥控器/硬件急停在手时运行；
· 任何异常（Ctrl+C、服务失败、超时、桥报故障）都会先发零速再释放执行权；
· 结束一定显式回 0x01 并等确认，不会把车留在 0x02。
"""

import math
import sys
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters

from manda_motion_interfaces.msg import MotionState
from manda_motion_interfaces.srv import (
    AcquireMotionOwner,
    ReleaseMotionOwner,
    RequestMotionMode,
)


# 与 MotionState.msg 保持一致
STAGE_ACTIVE_01 = 3
STAGE_ACTIVE_02 = 13
STAGE_STOP_TIMEOUT = 6      # 注意：msg 里 STOP_TIMEOUT 不在公开常量中，
                            # 用 fault_flags/reason 判定即可，这里仅作参考
OWNER_NONE = 0

# 视为"没有在动"的速度阈值（m/s）
STILL_EPS = 0.004

AXIS_VECTORS = {
    "y": (0.0, 1.0),     # 车体 +y：车身左侧横移
    "-y": (0.0, -1.0),
    "x": (1.0, 0.0),
    "-x": (-1.0, 0.0),
    "xy": (0.70710678, 0.70710678),    # 斜移 45°
    "-xy": (-0.70710678, -0.70710678),
}


def yaw_from_quat(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_deg(d: float) -> float:
    while d > 180.0:
        d -= 360.0
    while d <= -180.0:
        d += 360.0
    return d


class CrabCalibrator(Node):
    def __init__(self):
        super().__init__('calibrate_crab_dir')

        self.axis = self.declare_parameter('axis', 'y').value
        # 2026-10-28: 指定【轮角】直接测（度，车体系，正=左转/左倾）
        #   为什么需要：四轮不必固定 90°，真实上限可能就是 84°。
        #   若只会测 90°，而 VCU 到不了 90°，就永远测不出真实值。
        #   axis_deg 与 axis 互斥：本值有效时优先用它。
        #   用 -999 作“未指定”哨兵（合法范围为 [-90, 90]）。
        #   类型取 INTEGER：轮角标定只需要整数度（建议值本就向下取整），
        #   且 `-p axis_deg:=84` 这种自然写法不会被当成 DOUBLE 而报类型错。
        self.axis_deg = float(self.declare_parameter('axis_deg', -999).value)
        self.speed = float(self.declare_parameter('speed', 0.02).value)
        self.max_travel_m = float(
            self.declare_parameter('max_travel_m', 0.15).value)
        self.timeout_sec = float(self.declare_parameter('timeout_sec', 8.0).value)
        self.owner_lease_sec = float(
            self.declare_parameter('owner_lease_sec', 30.0).value)
        self.mode_ready_timeout_sec = float(
            self.declare_parameter('mode_ready_timeout_sec', 6.0).value)
        self.release_timeout_sec = float(
            self.declare_parameter('release_timeout_sec', 8.0).value)
        self.dry_run = bool(self.declare_parameter('dry_run', False).value)
        self.chassis_node = str(
            self.declare_parameter('chassis_node_name', '/chassis_bridge_node').value)

        self.state = None
        self.odom = None
        self.odom_seq = 0

        self.create_subscription(
            MotionState, '/chassis/motion_state', self._on_state, 10)
        self.create_subscription(
            Odometry, '/odom_wheel', self._on_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_crab', 10)

        self.acq_cli = self.create_client(
            AcquireMotionOwner, '/chassis/acquire_motion_owner')
        self.rel_cli = self.create_client(
            ReleaseMotionOwner, '/chassis/release_motion_owner')
        self.mode_cli = self.create_client(
            RequestMotionMode, '/chassis/request_motion_mode')
        self.param_cli = self.create_client(
            GetParameters, f'{self.chassis_node}/get_parameters')
        self.param_set_cli = self.create_client(
            SetParameters, f'{self.chassis_node}/set_parameters')

        # 临时开放前的原值（用于无条件恢复）
        self._orig_unverified_start = None
        self._temporarily_opened = False

    # ---------------- 日志（rclpy 不支持 printf 风格）----------------
    # 两处 rclpy 限制必须同时绕开：
    #   ① RcutilsLogger.info(message, **kwargs) 只接受一个位置参数，
    #      传 ('fmt %s', arg) 会抛 TypeError ⇒ 格式化在调用侧完成；
    #   ② rcutils_logger 按【调用点的 file:line】缓存 severity，
    #      同一个调用点先后用 info/error 会抛
    #      "Logger severity cannot be changed between calls"
    #      ⇒ 三个级别必须各自有**独立的调用行**，不能用统一的 _log(level, ...)。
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

    # ---------------- 回调 ----------------
    def _on_state(self, msg: MotionState):
        self.state = msg

    def _on_odom(self, msg: Odometry):
        self.odom = msg
        self.odom_seq += 1

    # ---------------- 基础设施 ----------------
    def spin_for(self, seconds: float):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def spin_until(self, pred, timeout: float, tick=None) -> bool:
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if tick is not None:
                tick()
            if pred():
                return True
        return False

    def _call(self, cli, req, timeout: float = 5.0, attempts: int = 3):
        """调用服务，失败重试。

        2026-10-28 真机缺陷：节点刚创建时 DDS 发现尚未完成，
        首次 wait_for_service(3s) 会偶发返回 False ⇒ 前置检查误报
        “读不到 enable_crab_mode”而拒绝运行（车根本没动，但白跑一次）。
        实际服务一直在，`ros2 param get` 三次全正常。
        ⇒ 加退避重试，并把缺省窗口拉长；重试仍失败才算真错。
        """
        for i in range(max(1, attempts)):
            if cli.wait_for_service(timeout_sec=timeout):
                fut = cli.call_async(req)
                rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
                res = fut.result()
                if res is not None:
                    return res
            if i + 1 < attempts:
                self.spin_for(0.4)
        return None

    def publish_cmd(self, vx: float, vy: float):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = 0.0
        self.cmd_pub.publish(msg)

    def publish_zero_for(self, seconds: float):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            self.publish_cmd(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)

    def read_bool_param(self, name: str):
        req = GetParameters.Request()
        req.names = [name]
        res = self._call(self.param_cli, req, timeout=6.0, attempts=3)
        if res is None or not res.values:
            return None
        v = res.values[0]
        if v.type != ParameterType.PARAMETER_BOOL:
            return None
        return bool(v.bool_value)

    def read_double_param(self, name: str):
        req = GetParameters.Request()
        req.names = [name]
        res = self._call(self.param_cli, req, timeout=6.0, attempts=3)
        if res is None or not res.values:
            return None
        v = res.values[0]
        if v.type == ParameterType.PARAMETER_DOUBLE:
            return float(v.double_value)
        if v.type == ParameterType.PARAMETER_INTEGER:
            return float(v.integer_value)
        return None

    def set_bool_param(self, name: str, value: bool) -> bool:
        # 写入布尔参数并回读核对；失败返回 False（绝不假装成功）。
        #
        # 2026-10-28 真机缺陷：SetParameters.Request.parameters 的元素类型是
        # rcl_interfaces/msg/Parameter（含 name + value），不是 ParameterValue。
        # 旧写法直接塞 ParameterValue 会在赋值的 assert 处抛 AssertionError，
        # 导致标定在“临时开放”这一步就崩掉（车未动）。
        req = SetParameters.Request()
        p = Parameter()
        p.name = name
        p.value.type = ParameterType.PARAMETER_BOOL
        p.value.bool_value = bool(value)
        req.parameters = [p]
        res = self._call(self.param_set_cli, req, timeout=6.0, attempts=3)
        if res is None or not res.results or not res.results[0].successful:
            self.error('设置 %s=%s 被拒绝: %s', name, value,
                       res.results[0].reason if res and res.results else '无响应')
            return False
        self.spin_for(0.15)      # 让参数事件传播
        back = self.read_bool_param(name)
        if back != bool(value):
            self.error('设置 %s=%s 但回读得到 %s ⇒ 未生效', name, value, back)
            return False
        self.info('%s = %s（已回读确认）', name, value)
        return True

    def effective_crab_dir_deg(self):
        # 按与桥完全相同的公式算有效轮角上限。
        #   verified > 0        => min(protocol, verified)
        #   未标定 + 允许未验证  => protocol
        #   未标定 + 不允许      => 0（拒绝一切横移）
        # 与 manda_motion::effectiveCrabDirDeg() 保持一致。
        protocol = self.read_double_param('crab_max_dir_deg')
        verified = self.read_double_param('crab_dir_verified_deg')
        allow_unv = self.read_bool_param('crab_allow_unverified_start')
        if protocol is None or verified is None or allow_unv is None:
            return None
        proto = max(0.0, protocol)
        if verified > 0.0:
            return min(proto, verified)
        return proto if allow_unv else 0.0

    # ---------------- 临时开放 / 恢复 ----------------
    def open_unverified_temporarily(self) -> bool:
        # 把 crab_allow_unverified_start 临时置 true，使方向锥不再为 0。
        # 合法性：这是桥内置的"未验证起步"开关，只放开方向锥，
        # 不写入 crab_dir_verified_deg，不改变任何验收语义；
        # 用完立刻恢复（见 restore_unverified）。
        orig = self.read_bool_param('crab_allow_unverified_start')
        if orig is None:
            self.error('读不到 crab_allow_unverified_start ⇒ 无法安全开放')
            return False
        self._orig_unverified_start = orig

        # 2026-10-28 修正：必须区分【两个不同的门】。
        #   ① 方向锥 max_dir_deg：由 crab_dir_verified_deg / allow_unverified 决定
        #   ② 起步门控：由 crab_require_wheel_ready / allow_unverified_start 决定
        # verified>0 只放开 ①，**不**放开 ②。
        # 实测（15:17:22）：verified=90 时方向锥已开，但 ② 仍关闭
        #   ⇒ 桥只发零速 ⇒ 零向量没有方向 ⇒ VCU 不摆轮 ⇒ 0x102 恒 0
        #   ⇒ wheels_verified 永假 ⇒ 1.5 s 后停车报错。车一步没动。
        # 所以标定必须临时打开 ②，否则物理上无法测得轮角。
        if orig:
            self.info(
                'crab_allow_unverified_start 本来就是 true（无需重复设置）')
        else:
            self.warn(
                '临时开放 crab_allow_unverified_start=true —— '
                '这是让桥在轮角未验证时也能下发非零速度（否则零向量无法让 VCU 摆轮）；'
                '仅为本次标定，结束后无条件恢复为 false')
            if not self.set_bool_param('crab_allow_unverified_start', True):
                return False
            self._temporarily_opened = True

        # 桥只在下发速度/服务回调里刷新能力，这里触发一次申请执行权前的刷新：
        # 用 get_parameters 已经拿到新值，但桥内部缓存需要一次回调。
        # 最小成本做法：等它自己的 20 Hz 命令回调；本工具随后发第一帧零速，
        # 就已触发 refreshCrabCapability()。
        eff = self.effective_crab_dir_deg()
        if eff is not None:
            self.info('参数侧有效轮角上限 = %.1f°', eff)
        return True

    def restore_unverified(self) -> bool:
        # 无条件把 crab_allow_unverified_start 恢复为原值，并回读核对。
        # 必须在 finally 里调用：即使标定失败、Ctrl+C、服务超时，
        # 也不能把桥留在"允许未验证起步"的状态。
        # 若本次根本没有临时开放（方向锥本来就开着），原值即为当前值，
        # 下面第一步就会直接返回 True。
        if self._orig_unverified_start is None:
            return True
        target = bool(self._orig_unverified_start)
        cur = self.read_bool_param('crab_allow_unverified_start')
        if cur == target:
            self.info('crab_allow_unverified_start 已是 %s，无需恢复', target)
            return True

        self.warn('恢复 crab_allow_unverified_start=%s（标定结束）', target)
        if not self.set_bool_param('crab_allow_unverified_start', target):
            self.error(
                '⚠ 恢复失败！请立即手动执行：\n'
                '    ros2 param set %s crab_allow_unverified_start %s\n'
                '  或重启底盘桥（文件里是 false，重启即回到安全状态）',
                self.chassis_node, str(target).lower())
            return False
        backup = self.read_bool_param('crab_allow_unverified_start')
        if backup != target:
            self.error('⚠ 恢复后回读为 %s，与目标 %s 不符，请人工确认',
                       backup, target)
            return False
        self.info('已恢复并回读确认：crab_allow_unverified_start=%s ✅', target)
        return True

    # ---------------- 前置检查 ----------------
    def preflight(self) -> bool:
        ok = True
        self.info('=' * 68)
        self.info('0x02 蟹形转角标定 —— 前置检查')
        self.info('=' * 68)

        if self.axis_deg > -900.0:
            # axis_deg 优先：任意轮角，范围由方向锥本身决定（下面 preflight 再核）
            if not (-90.0 <= self.axis_deg <= 90.0):
                self.error(
                    'axis_deg=%.1f 超出 [-90, 90]；超过 90° 的方向需要 Vx<0，'
                    '而默认 crab_allow_reverse_vx=false 不允许', self.axis_deg)
                return False
            self.info('使用 axis_deg=%.1f° 直接指定轮角（不做 axis 映射）',
                      self.axis_deg)
        elif self.axis not in AXIS_VECTORS:
            self.error(
                'axis=%s 非法，可选: %s（或用 axis_deg 指定度数）',
                self.axis, list(AXIS_VECTORS))
            return False

        # 1) 桥参数（必须是运行值，不是 yaml 期望值）
        enabled = self.read_bool_param('enable_crab_mode')
        if enabled is None:
            self.error(
                '读不到 %s 的 enable_crab_mode（节点名不对/桥未启动？'
                '用 ros2 node list 核对）', self.chassis_node)
            return False
        if not enabled:
            self.error(
                '运行值 enable_crab_mode=false ⇒ 桥会拒绝 0x02。\n'
                '  ⚠ 该参数是构造时读取，ros2 param set 不会更新桥内部缓存。\n'
                '  请修改 turn_on_wheeltec_robot_01/config/manda_param.yaml\n'
                '     enable_crab_mode: true\n'
                '  然后重启底盘桥进程（或重启定位服务）再运行本工具。')
            ok = False
        else:
            self.info('enable_crab_mode = true ✅')

        unverified_start = self.read_bool_param('crab_allow_unverified_start')
        verified_dir = self.read_double_param('crab_dir_verified_deg')
        self.info(
            'crab_allow_unverified_start = %s', unverified_start)
        self.info(
            'crab_dir_verified_deg = %s°（当前运行值；标定后会给出新值）',
            verified_dir)

        # 1b) 方向锥是否已开放 —— 未开放时车一步都动不了
        eff = self.effective_crab_dir_deg()
        if eff is None:
            self.error('读不全 crab_* 能力参数 ⇒ 无法判定方向锥')
            ok = False
        elif eff <= 0.0:
            # 这不是错误：本工具会在 run() 里临时开放。
            self.warn(
                '当前有效轮角上限=0°（未标定且不允许未验证起步）⇒ '
                '任何非零横移速度都会被桥整条拒绝。\n'
                '  本工具会自动临时开放 crab_allow_unverified_start，'
                '标定结束后无条件恢复。dry_run 下不开放。')
        else:
            self.info('当前有效轮角上限 = %.1f°（方向锥已开放）', eff)

        # 2) 状态反馈
        if not self.spin_until(lambda: self.state is not None, 5.0):
            self.error(
                '5 秒内没收到 /chassis/motion_state ⇒ 无法确认底盘状态，拒绝运行')
            return False

        st = self.state
        self.info(
            '当前状态: mode=0x%02X stage=%d owner=%d estop=%d remote=%d '
            'fb_age=%.2fs reason="%s"',
            st.actual_mode, st.stage, st.owner, st.estop,
            st.remote_override, st.fb_age_sec, st.reason)

        if st.estop:
            self.error('硬件急停/故障位有效 (fault_flags=%d)', st.fault_flags)
            ok = False
        if st.remote_override:
            self.error('遥控/人工接管中，拒绝运行')
            ok = False
        if st.owner != OWNER_NONE:
            self.error(
                '执行权已被占用 (owner=%d)，请先停止 Nav2 / 航点任务', st.owner)
            ok = False
        if st.fb_age_sec > 1.0:
            self.error(
                'CAN 反馈不新鲜 (fb_age=%.2fs > 1.0s)，拒绝运行', st.fb_age_sec)
            ok = False
        if st.stage != STAGE_ACTIVE_01:
            self.warn(
                'stage=%d 不是 ACTIVE_01(3)；工具会请求 0x02，'
                '但建议先让底盘处于 0x01 稳定状态', st.stage)

        # 3) odom
        if not self.spin_until(lambda: self.odom is not None, 3.0):
            self.error('/odom_wheel 无数据，无法闭环计位移')
            ok = False

        # 4) 速度上限核对：不许超过桥的 crab_max_speed
        crab_max_speed = self.read_double_param('crab_max_speed')
        if crab_max_speed is not None and self.speed > crab_max_speed:
            self.error(
                'speed=%.3f 超过桥 crab_max_speed=%.3f，请降低 speed',
                self.speed, crab_max_speed)
            ok = False

        self.info('-' * 68)
        if self.axis_deg > -900.0:
            self.info('本次标定参数: 轮角 %.1f°（axis_deg 直接指定）',
                      self.axis_deg)
        else:
            self.info('本次标定参数: axis=%s', self.axis)
        self.info(
            'speed=%.3f m/s max_travel=%.3f m timeout=%.1f s dry_run=%s',
            self.speed, self.max_travel_m, self.timeout_sec, self.dry_run)
        self.info('=' * 68)
        return ok

    # ---------------- 主流程 ----------------
    def run(self) -> int:
        if not self.preflight():
            self.error('前置检查未通过，未发送任何运动指令')
            return 2

        if self.dry_run:
            self.info(
                'dry_run=true ⇒ 只做检查，未发送任何模式/速度指令')
            eff = self.effective_crab_dir_deg()
            if eff is not None and eff <= 0.0:
                self.warn(
                    '若现在直接实跑，会因方向锥=0° 而一步都动不了；'
                    '真实标定时本工具会自动临时开放并在结束时恢复。')
            return 0

        # ============================================================
        # 临时开放方向锥（鸡生蛋：不开放就一步也动不了）
        # ------------------------------------------------------------
        # 用桥内置的 crab_allow_unverified_start，不写任何标定值；
        # 不开放就不可能测出轮角，也就永远无法产生 verified 值。
        # 恢复在 finally 里无条件执行。
        # ============================================================
        if not self.open_unverified_temporarily():
            self.error('无法临时开放方向锥，未发送任何运动指令')
            self.restore_unverified()
            return 2

        # 方向向量：axis_deg 优先（任意轮角），否则用 axis 的预设
        if self.axis_deg > -900.0:
            rad = math.radians(self.axis_deg)
            ux, uy = math.cos(rad), math.sin(rad)
        else:
            ux, uy = AXIS_VECTORS[self.axis]
        cmd_vx = ux * self.speed
        cmd_vy = uy * self.speed
        cmd_phi_deg = math.degrees(math.atan2(cmd_vy, cmd_vx))

        token = 0
        released = False
        code = 1
        try:
            # ---- 1) 申请执行权（requested_mode=2 会直接进入 PREPARE_02）----
            acq = AcquireMotionOwner.Request()
            acq.owner_name = 'crab_calibration'
            acq.requested_mode = 2
            acq.lease_sec = self.owner_lease_sec
            res = self._call(self.acq_cli, acq)
            if res is None or not res.success:
                self.error(
                    '申请执行权失败: %s', res.message if res else '服务无响应')
                return 1
            token = res.token
            self.info('执行权已授予 token=%u', token)

            # ---- 2) 显式请求 0x02（幂等，用于设置 require_wheel_ready）----
            mreq = RequestMotionMode.Request()
            mreq.token = token
            mreq.requested_mode = 2
            mreq.require_wheel_ready = True
            mreq.speed_ref = self.speed
            mres = self._call(self.mode_cli, mreq)
            if mres is None:
                self.error('RequestMotionMode 无响应')
                return 1
            self.info(
                '模式请求: success=%s confirmed=0x%02X stage=%d msg=%s',
                mres.success, mres.confirmed_mode, mres.stage, mres.message)
            if not mres.success:
                self.error('桥拒绝 0x02：%s', mres.message)
                return 1

            # ---- 3) 等模式确认（0x104 反馈）----
            def mode_ready():
                st = self.state
                return (st is not None and st.mode_ready and
                        st.actual_mode == 2 and st.stage == STAGE_ACTIVE_02)

            if not self.spin_until(mode_ready, self.mode_ready_timeout_sec):
                st = self.state
                self.error(
                    '%.1f 秒内未确认 0x02 就绪：mode=0x%02X stage=%d '
                    'switch_in_progress=%d reason="%s"',
                    self.mode_ready_timeout_sec,
                    st.actual_mode if st else -1,
                    st.stage if st else -1,
                    st.switch_in_progress if st else -1,
                    st.reason if st else '')
                return 1
            self.info(
                '0x02 已确认（stage=%d），开始低速短距标定', self.state.stage)

            # ---- 4) 记录起点 ----
            p0 = self.odom.pose.pose
            x0, y0, yaw0 = p0.position.x, p0.position.y, yaw_from_quat(p0.orientation)
            self.info(
                '起始位姿: (%.3f, %.3f, %.1f°) | 指令方向 φ=%.1f° '
                '(Vx=%.3f, Vy=%.3f)',
                x0, y0, math.degrees(yaw0), cmd_phi_deg, cmd_vx, cmd_vy)

            # ---- 5) 闭环发速度 ----
            turned_ts = None
            motion_ts = None
            max_steer = 0.0
            steer_samples = []
            t_start = time.monotonic()
            travelled = 0.0
            last_pub = 0.0
            last_check = 0.0

            while rclpy.ok():
                now_t = time.monotonic()
                rclpy.spin_once(self, timeout_sec=0.02)

                st = self.state
                if st is not None:
                    if not st.mode_ready or st.actual_mode != 2:
                        self.error(
                            '标定途中模式失效 (mode=0x%02X stage=%d reason="%s") '
                            '⇒ 立即停止', st.actual_mode, st.stage, st.reason)
                        break
                    if st.estop or st.remote_override:
                        self.error(
                            '急停/人工接管 (estop=%d remote=%d) ⇒ 立即停止',
                            st.estop, st.remote_override)
                        break

                    # 记录"四轮转角到位"与"车体开始运动"的先后
                    if turned_ts is None and st.wheel_angle_verified:
                        turned_ts = time.monotonic() - t_start
                        self.info(
                            't=%.2fs 四轮转角已到位 (0x102 判定通过)', turned_ts)
                    if motion_ts is None and (
                            abs(st.vx) > STILL_EPS or abs(st.vy) > STILL_EPS):
                        motion_ts = time.monotonic() - t_start
                        self.info(
                            't=%.2fs 车体开始运动 (Vx=%.4f Vy=%.4f)',
                            motion_ts, st.vx, st.vy)

                    if len(st.steer_angle) >= 4 and turned_ts is not None:
                        ang = [abs(wrap_deg(a)) for a in st.steer_angle]
                        steer_samples.append(ang)
                        max_steer = max(max_steer, max(ang))

                # 20 Hz 持续下发（桥有 0.5s 断流超时）
                if now_t - last_pub >= 0.05:
                    self.publish_cmd(cmd_vx, cmd_vy)
                    last_pub = now_t

                # 10 Hz 计位移
                if now_t - last_check >= 0.1 and self.odom is not None:
                    last_check = now_t
                    p = self.odom.pose.pose
                    dxw = p.position.x - x0
                    dyw = p.position.y - y0
                    travelled = math.hypot(dxw, dyw)
                    if travelled >= self.max_travel_m:
                        self.info(
                            '已走 %.3f m >= 上限 %.3f m ⇒ 停止',
                            travelled, self.max_travel_m)
                        break

                if now_t - t_start > self.timeout_sec:
                    self.warn(
                        '达到时间上限 %.1f s（已走 %.3f m）⇒ 停止',
                        self.timeout_sec, travelled)
                    break

            # ---- 6) 停车并确认停稳 ----
            self.info('开始停车…')
            self.publish_zero_for(0.4)

            def still():
                st = self.state
                return (st is not None and
                        abs(st.vx) < STILL_EPS and abs(st.vy) < STILL_EPS)

            stop_ok = self.spin_until(still, 3.0)
            self.info(
                '停稳确认: %s (Vx=%.4f Vy=%.4f)',
                '通过' if stop_ok else '未通过（仍继续释放流程）',
                self.state.vx if self.state else 0.0,
                self.state.vy if self.state else 0.0)

            # ---- 7) 结果统计 ----
            p1 = self.odom.pose.pose
            dxw = p1.position.x - x0
            dyw = p1.position.y - y0
            dist = math.hypot(dxw, dyw)
            # 世界位移 → 起始车身系
            dxb = math.cos(yaw0) * dxw + math.sin(yaw0) * dyw
            dyb = -math.sin(yaw0) * dxw + math.cos(yaw0) * dyw
            actual_phi = math.degrees(math.atan2(dyb, dxb)) if dist > 1e-4 else 0.0

            mean_steer = 0.0
            if steer_samples:
                # 每个采样先对四轮取均值，再对所有采样取均值
                mean_steer = sum(
                    sum(s) / len(s) for s in steer_samples) / len(steer_samples)

            self.report(
                cmd_phi_deg=cmd_phi_deg,
                dist=dist, dxb=dxb, dyb=dyb, actual_phi=actual_phi,
                mean_steer=mean_steer, max_steer=max_steer,
                turned_ts=turned_ts, motion_ts=motion_ts,
                travelled=travelled, stop_ok=stop_ok)

            code = 0 if (dist >= 0.6 * self.max_travel_m and stop_ok) else 1

        finally:
            # ---- 8) 无论如何：零速 → 释放执行权 → 回 0x01 → 恢复方向锥 ----
            self.publish_zero_for(0.3)
            if token:
                rreq = ReleaseMotionOwner.Request()
                rreq.token = token
                rreq.return_to_mode_01 = True
                rres = self._call(self.rel_cli, rreq, timeout=5.0)
                if rres is None:
                    self.error(
                        '释放执行权无响应 —— 请手动确认底盘已停并回 0x01')
                else:
                    self.info('释放执行权: %s', rres.message)

                def back_to_01():
                    st = self.state
                    return (st is not None and st.owner == OWNER_NONE and
                            st.stage == STAGE_ACTIVE_01)

                if self.spin_until(back_to_01, self.release_timeout_sec):
                    self.info('已确认回到 0x01 且执行权为空 ✅')
                    released = True
                else:
                    st = self.state
                    self.error(
                        '未在 %.1f s 内确认回到 0x01：stage=%d owner=%d '
                        'mode=0x%02X reason="%s"',
                        self.release_timeout_sec,
                        st.stage if st else -1,
                        st.owner if st else -1,
                        st.actual_mode if st else -1,
                        st.reason if st else '')

            # ---- 8b) 强制恢复 0x01（2026-10-28 新增）----
            # 真机实测：桥在轮角超时后走 STOP_TIMEOUT（stage=16，mode 仍为 0x02），
            # 并且 **主动 clearOwner** ⇒ 上面的 release 会因 "token 不匹配" 失败，
            # 底盘就一直停在 0x02（零速、有故障位），必须人工救。
            # 这里补一条独立恢复通道：重新申请执行权 → 请求 0x01 → 释放。
            if not released:
                released = self.forceReturnTo01()

            # ---- 9) 恢复方向锥（无条件，且回读核对）----
            # 让桥收到一帧零速，触发 refreshCrabCapability() 读到恢复后的值
            self.publish_zero_for(0.2)
            restore_ok = self.restore_unverified()
            if not restore_ok:
                self.error(
                    '方向锥未能恢复 ⇒ 底盘处于"允许未验证起步"状态，'
                    '请立即人工确认后再继续任何任务')
                code = 1

        if code == 0 and released:
            self.info('标定数据有效，见上面的建议值。')
        return code

    def forceReturnTo01(self) -> bool:
        """重新申请执行权并请求 0x01，用于桥已 clearOwner 的失败场景。

        为什么需要：桥在 abortCrabWithFault 里主动回收执行权，
        此时用旧 token 调 ReleaseMotionOwner 必然失败，
        工具若不补救就会把底盘留在 0x02 + 故障位。
        本函数只做"恢复到安全模式"，不发送任何速度。
        """
        st = self.state
        if st is not None and st.stage == STAGE_ACTIVE_01 and st.owner == OWNER_NONE:
            self.info('无需恢复：已在 0x01 且执行权为空')
            return True

        self.warn('尝试强制恢复到 0x01（前一次失败可能已回收执行权）…')
        acq = AcquireMotionOwner.Request()
        acq.owner_name = 'crab_calibration_recover'
        acq.requested_mode = 1
        acq.lease_sec = 20.0
        r = self._call(self.acq_cli, acq, timeout=6.0, attempts=3)
        if r is None or not r.success:
            self.error(
                '强制恢复失败：申请执行权被拒（%s）⇒ 请人工执行\n'
                '    ros2 param get %s enable_crab_mode\n'
                '  或重启底盘桥（sudo systemctl restart manda-localization）',
                r.message if r else '无响应', self.chassis_node)
            return False

        token = r.token
        mreq = RequestMotionMode.Request()
        mreq.token = token
        mreq.requested_mode = 1
        mreq.require_wheel_ready = False
        mreq.speed_ref = 0.0
        mr = self._call(self.mode_cli, mreq, timeout=6.0, attempts=2)
        self.info('请求 0x01: %s %s',
                  'success' if (mr and mr.success) else 'FAIL',
                  mr.message if mr else '无响应')

        def back():
            s = self.state
            return (s is not None and s.stage == STAGE_ACTIVE_01 and
                    s.actual_mode == 1)

        ok = self.spin_until(back, max(6.0, self.release_timeout_sec))
        if ok:
            self.info('已恢复到 0x01 ✅')
        else:
            s = self.state
            self.error(
                '仍未回到 0x01：stage=%d mode=0x%02X reason="%s" ⇒ 请人工检查',
                s.stage if s else -1, s.actual_mode if s else -1,
                s.reason if s else '')

        # 尽力交还执行权（失败不算致命：租约会自然过期）
        rq = ReleaseMotionOwner.Request()
        rq.token = token
        rq.return_to_mode_01 = True
        rr = self._call(self.rel_cli, rq, timeout=5.0, attempts=1)
        if rr is None:
            self.warn('释放执行权无响应（租约会自动过期）')
        else:
            self.info('释放执行权: %s', rr.message)
        return ok

    # ---------------- 报告 ----------------
    def report(self, *, cmd_phi_deg, dist, dxb, dyb, actual_phi,
               mean_steer, max_steer, turned_ts, motion_ts,
               travelled, stop_ok):
        self.info('=' * 68)
        self.info('标定结果')
        self.info('=' * 68)
        self.info('指令方向 φ          : %+.1f°', cmd_phi_deg)
        self.info('实测位移            : %.3f m  (车体 dx=%+.3f, dy=%+.3f)',
                 dist, dxb, dyb)
        self.info('实测运动方向 φ      : %+.1f°  (与指令差 %+.1f°)',
                 actual_phi, wrap_deg(actual_phi - cmd_phi_deg))
        self.info('四轮实测转角 均值   : %.1f°', mean_steer)
        self.info('四轮实测转角 最大   : %.1f°', max_steer)
        self.info('四轮转角到位时刻     : %s',
                 f'{turned_ts:.2f}s' if turned_ts is not None else '未观测到')
        self.info('车体开始运动时刻     : %s',
                 f'{motion_ts:.2f}s' if motion_ts is not None else '未观测到')
        self.info('走行距离             : %.3f m (上限 %.3f)', travelled,
                 self.max_travel_m)
        self.info('停稳确认             : %s', '通过' if stop_ok else '未通过')
        self.info('-' * 68)

        # 先转向后驱动判定
        if turned_ts is not None and motion_ts is not None:
            if turned_ts <= motion_ts + 0.05:
                self.info('起步时序: 先转向后驱动 ✅（轮角 %.2fs / 运动 %.2fs）',
                         turned_ts, motion_ts)
            else:
                self.error(
                    '起步时序: 车体先动、四轮后到位 ❌（轮角 %.2fs / 运动 %.2fs）'
                    ' —— 轮胎会侧滑。请勿把该模式用于正式任务，'
                    '联系厂商确认固件行为。', turned_ts, motion_ts)
        elif turned_ts is None:
            self.error('未观测到 wheel_angle_verified=true：'
                      '要么 VCU 不上报 0x102 有效转角，要么轮角一直未到位。'
                      '此结果不能用于标定。')

        # 方向一致性
        if dist > 1e-3:
            diff = abs(wrap_deg(actual_phi - cmd_phi_deg))
            if diff > 15.0:
                self.error(
                    '运动方向偏差 %.1f° > 15°：本车实际不沿指令方向纯平移，'
                    '不能直接使用蟹行，需先查机械零位/轮角标定。', diff)
            else:
                self.info('运动方向与指令一致（偏差 %.1f° <= 15°）✅', diff)

        # 建议值
        self.info('-' * 68)
        if mean_steer >= 5.0 and turned_ts is not None:
            suggest = math.floor(min(mean_steer, 90.0))
            # 2026-10-28: 本档轮角是否真的达成 —— 决定能否作为上限证据
            #   用 axis_deg 逐档试时，成功档的最小值就是可用上限；
            #   失败档（轮角未到位/桥报错）说明该角度不可达。
            if self.axis_deg > -900.0:
                cmd_abs = abs(self.axis_deg)
                # 与桥的 crab_steer_tol_deg 默认 5° 一致
                achieved = max_steer >= cmd_abs - 5.0
                if achieved:
                    self.info(
                        '本档结论: 轮角 %.1f° 可达 ✅（实测最大 %.1f°）'
                        ' ⇒ 可继续试更大角度', cmd_abs, max_steer)
                else:
                    self.error(
                        '本档结论: 轮角 %.1f° 不可达 ❌（实测最大仅 %.1f°）'
                        ' ⇒ 真实上限在 %.1f° 以下，请回退到上一档成功值',
                        cmd_abs, max_steer, cmd_abs)
            self.info('建议 crab_dir_verified_deg = %.0f', suggest)
            self.info(
                '（取四轮实测转角均值向下取整；单段方向锥即 ±%.0f°。'
                '若现场只在这一侧验证过，建议再跑一次反向后再取两者较小值。）',
                suggest)
            self.warn(
                '请把同一个数值写进以下三处，然后重启底盘桥与航点进程：\n'
                '  1) turn_on_wheeltec_robot_01/config/manda_param.yaml\n'
                '       crab_dir_verified_deg: %.0f\n'
                '  2) manda_multimode_navigation/config/multimode.yaml\n'
                '       crab_to_pose:            crab_dir_verified_deg: %.0f\n'
                '       multimode_leg_executor: crab_dir_verified_deg: %.0f\n'
                '  三处必须完全一致，否则闸门判 CONFLICT 并拒绝执行。\n'
                '  crab_allow_unverified_start 保持 false —— 标定值才是执行许可。',
                suggest, suggest, suggest)
        else:
            self.error(
                '未能取得可信的实测轮角（均值 %.1f°，轮角到位=%s）⇒ '
                '不给出建议值。请排查 0x102 是否上报有效转角后再试。',
                mean_steer, turned_ts is not None)
            if self.axis_deg > -900.0:
                self.error(
                    '提示: axis_deg=%.1f 这一档未通过。若小角度能通过，'
                    '说明该角度超出机械/固件能力，请用更小的 axis_deg 重试。',
                    abs(self.axis_deg))
        self.info('=' * 68)


def main(args=None):
    rclpy.init(args=args)
    node = CrabCalibrator()
    code = 1
    try:
        code = node.run()
    except KeyboardInterrupt:
        node.get_logger().warn('收到 Ctrl+C，正在停车并释放执行权…')
        try:
            node.publish_zero_for(0.3)
        except Exception:
            pass
        code = 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
