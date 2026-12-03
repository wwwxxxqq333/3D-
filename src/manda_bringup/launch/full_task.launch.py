#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
full_task.launch.py — 一条命令启动「导航栈 + 航点任务」

等价于以前在两个终端分别执行：
    终端一: ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py
    终端二: ros2 launch waypoint_action_publisher waypoint_navigator.launch.py

用法
====
    # 日常：一条命令跑完整条航线
    ros2 launch manda_bringup full_task.launch.py

    # 指定路线文件
    ros2 launch manda_bringup full_task.launch.py \\
        waypoints_file:=/nvme/sunrise/manda_cpy/src/waypoint_action_publisher/waypoints/current_position.json

    # 只起导航，不跑航点（等同模块⑤，方便只调导航）
    ros2 launch manda_bringup full_task.launch.py start_waypoints:=false

    # 只看多模式候选，绝不发速度（调试近距离分支）
    ros2 launch manda_bringup full_task.launch.py multimode_dry_run:=true

    # 临时关掉近距离分流，完全走原导航流程
    ros2 launch manda_bringup full_task.launch.py near_crab_enable:=false

    # 换地图 / 换参数文件
    ros2 launch manda_bringup full_task.launch.py \\
        map:=/abs/WHEELTEC.yaml params:=/abs/param_manda.yaml

启动顺序与就绪门控（不是"同时拉起所有节点"）
============================================
  1) force_domain_actions()  → 与常驻定位同域（manda.env，默认 42）

  2) wheeltec_nav2.launch.py 内部按顺序执行并且**阻塞等待**：
       模式切换（停建图 / 确保 manda-localization 在跑 / 清重复导航）
       → wait_topics(90)   等 /scan /odom_combined /map /amcl(active) TF
       → verify_map(60)    校验 map_server 实际加载的图与配置一致
       → wait_ready(90)    等 AMCL active + TF + /pose_memory/ready
       → 启动 nav2 的 7 个节点（autostart:=false）
       → nav_bringup_gate  等 7 个节点都能真实应答 get_state 后 STARTUP
     任何一关失败都抛错并中止整个 launch —— 航点层不会空转。

  3) waypoint_navigator.launch.py 先等两件事才发第一个目标：
       /pose_memory/ready == true   （wait_for_pose_memory）
       /navigate_to_pose 动作服务器出现（nav_server_wait_sec）

  由于 launch 按顺序 visit 动作，第 3 步的节点实际上是在第 2 步四道门
  全部通过之后才被启动；剩下的"nav2 节点还没 active"的窗口由
  nav_server_wait_sec 兜住。

为什么本文件把 nav_server_wait_sec 默认放大到 480
==================================================
导航侧最坏耗时 ≈ 模式切换(几秒) + 90 + 60 + 90 + nav_bringup_gate(90×2 重试)
≈ 420 s。航点节点自身默认只等 120 s，统一启动时正好会撞上
"导航服务器在 120 秒内不可用"（2026-10-21 现场故障的同一形态）。
正常情况 20~30 s 就绪——480 是上限，不是延迟。

近距离蟹行（默认继承，本文件不改行为）
======================================
  · 距目标 > 1 m                    → 原导航流程（过门 / 离站对齐 / 阿克曼 / 原地旋转）
  · 距目标 ≤ 1 m 且 |Δyaw| ≤ 3°     → 保持当前朝向直接蟹行
  · 距目标 ≤ 1 m 且 |Δyaw| >  3°     → 先转到任务朝向、停稳，再蟹行
  · 近距方案不可行                   → 打印原因并回退原流程（不终止任务）

★ 1 m 只是「是否进入近距离模块」的判据，**不是可行驶距离上限**；
  绕行后的实际路程由协调器自己的超时/长度参数约束。
★ 底盘侧仍受「未验证即拒绝」保护：crab_dir_verified_deg=0 且
  crab_allow_unverified_start=false 时，协调器会在发出任何速度**之前**拒绝。

★ 本文件只做启动编排，不改变任何运动能力。
  「检测到障碍后停车」不等于「自动绕障」；行走中的绕障路径规划与
  路径跟踪尚未实现，相关能力要另外开发和验证。

参数透传约定
============
除 start_waypoints / nav_server_wait_sec 外，本文件声明的所有透传参数
默认值为空串，含义是"不覆盖，使用被包含 launch 自己的默认值"。
这样 waypoint_navigator.launch.py / wheeltec_nav2.launch.py 调整默认值时，
不会在这里产生第二份真相（前一版工程吃过"两套默认值相反"的亏）。
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions.substitution_failure import SubstitutionFailure

# ---------------------------------------------------------------
# ROS_DOMAIN_ID 强制对齐（沿用导航/航点 launch 的同一份逻辑）
# ---------------------------------------------------------------
_NAV_LAUNCH_DIR = os.path.join(
    get_package_share_directory("wheeltec_nav2"), "launch")
if _NAV_LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _NAV_LAUNCH_DIR)
from _manda_env import force_domain_actions  # noqa: E402


CURRENT_POSITION_FILE = (
    "/nvme/sunrise/manda_cpy/src/waypoint_action_publisher/"
    "waypoints/current_position.json"
)

# 透传给 wheeltec_nav2.launch.py 的参数（留空 = 用它自己的默认值）
NAV_PASSTHROUGH = (
    "map",
    "params",
    "use_sim_time",
    "enable_waypoint_cycle",
)

# 透传给 waypoint_navigator.launch.py 的参数（留空 = 用它自己的默认值）
WP_PASSTHROUGH = (
    "waypoints_file",
    "frame_id",
    "robot_base_frame",
    # 到点阈值 / 精修
    "position_tolerance_m",
    "yaw_tolerance_rad",
    "enable_pose_refine",
    "refine_max_attempts",
    "refine_timeout_sec",
    "nav_timeout_sec",
    "wait_between_points",
    # 定位就绪门控
    "wait_for_pose_memory",
    "pose_memory_ready_topic",
    "pose_memory_ready_timeout_sec",
    "pose_memory_ready_stale_sec",
    # 多模式 / 近距离蟹行
    "multimode_enable",
    "multimode_dry_run",
    "multimode_allow_crab",
    "multimode_near_branch_only",
    "multimode_action_name",
    "multimode_timeout_sec",
    "multimode_require_wheel_ready",
    "multimode_params_file",
    "near_crab_enable",
    "near_crab_max_dist_m",
    "near_crab_yaw_tol_deg",
    "near_crab_pos_tol_m",
    # 末端两阶段精修（2026-12-02）
    "terminal_max_position_adjustments",
    "terminal_max_yaw_adjustments",
    "terminal_crab_timeout_sec",
    "terminal_handoff_timeout_sec",
    # 临时 TF 断流的同航点重试（2026-12-03）
    "terminal_crab_retry_max",
    "terminal_tf_recover_sec",
    "terminal_tf_fresh_sec",
    # 导航中 1m 近距接管（2026-12-02）
    "near_takeover_while_navigating",
    "near_takeover_stall_sec",
    "near_takeover_min_speed_mps",
    "near_takeover_xy_ready_m",
)


def _passthrough_declarations(names, source):
    """生成"留空即不覆盖"的透传参数声明。"""
    return [
        DeclareLaunchArgument(
            name,
            default_value="",
            description="留空 = 使用 %s 的默认值（不做覆盖）" % source)
        for name in names
    ]


def _value(context, name):
    """读一个 launch 参数；未声明或未赋值都返回空串。

    LaunchConfiguration.perform() 对"未声明"的参数是抛 SubstitutionFailure
    而不是返回空串，所以这里必须吃掉这个异常——否则少一个声明就会让
    整个 launch 在构造阶段崩掉，而不是静默降级到被包含文件的默认值。
    """
    try:
        return LaunchConfiguration(name).perform(context).strip()
    except SubstitutionFailure:
        return ""


def _collect(context, names):
    """只收集被显式赋值的参数（空串视为"未指定"）。"""
    forwarded = {}
    for name in names:
        value = _value(context, name)
        if value:
            forwarded[name] = value
    return forwarded


def _build_actions(context, *args, **kwargs):
    del args, kwargs

    nav_share = get_package_share_directory("wheeltec_nav2")
    wp_share = get_package_share_directory("waypoint_action_publisher")

    nav_args = _collect(context, NAV_PASSTHROUGH)
    wp_args = _collect(context, WP_PASSTHROUGH)

    # nav_server_wait_sec 始终下发（本文件的默认值为 480，见文件头说明）
    nav_server_wait = _value(context, "nav_server_wait_sec")
    if nav_server_wait:
        wp_args["nav_server_wait_sec"] = nav_server_wait

    waypoints_file = wp_args.get("waypoints_file", CURRENT_POSITION_FILE)

    actions = [
        *force_domain_actions(),
        LogInfo(msg=(
            "[full] 一条命令启动：导航栈 → 就绪门控 → 航点任务\n"
            "[full] 航点文件: %s\n"
            "[full] 航点层等待上限: %s s（覆盖导航侧最坏启动耗时）"
            % (waypoints_file, nav_server_wait or "节点默认")),
        ),
        # ② 导航栈（内部四道门全部通过后才继续往下走）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_share, "launch",
                             "wheeltec_nav2.launch.py")),
            launch_arguments=nav_args.items(),
        ),
        # ③ 航点任务（在导航四道门之后才被启动；仍会自行等 action 服务器）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(wp_share, "launch",
                             "waypoint_navigator.launch.py")),
            launch_arguments=wp_args.items(),
            condition=IfCondition(LaunchConfiguration("start_waypoints")),
        ),
        LogInfo(msg=(
            "[full] 全部航点跑完后航点节点会自行退出，本 launch 保持运行"
            "（导航与定位继续可用）。Ctrl+C 只停导航，后台定位不受影响。")),
    ]
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            "start_waypoints", default_value="true",
            description="是否在导航就绪后自动启动航点任务（false = 只起导航）"),
        DeclareLaunchArgument(
            "nav_server_wait_sec", default_value="480",
            description=(
                "航点节点等待 /navigate_to_pose 动作服务器的最长秒数。"
                "本文件默认 480，用于覆盖导航侧最坏启动耗时"
                "（模式切换 + 90 + 60 + 90 + 门控 90×2 ≈ 420s）；"
                "正常情况 20~30s 就绪，这是上限而非延迟")),
    ]
    args += _passthrough_declarations(
        NAV_PASSTHROUGH, "wheeltec_nav2.launch.py")
    args += _passthrough_declarations(
        WP_PASSTHROUGH, "waypoint_navigator.launch.py")

    return LaunchDescription(args + [OpaqueFunction(function=_build_actions)])
