#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
waypoint_recorder.launch.py — 位姿采点

启动 position_recorder，订阅定位话题，把当前底盘位姿追加保存为 JSON 航点。

用法:
  ros2 launch waypoint_action_publisher waypoint_recorder.launch.py
  ros2 launch waypoint_action_publisher waypoint_recorder.launch.py \\
      topic_type:=odom topic_name:=/odom

保存方式（任选）:
  1) ros2 service call /save_position std_srvs/srv/Trigger
  2) 在运行本 launch 的终端输入 r 并回车
  3) auto_save:=true auto_save_interval:=10.0

输出位置:
  默认写到 /nvme/sunrise/manda_cpy/src/waypoint_action_publisher/waypoints/current_position.json。
  要改路径就显式传 save_directory 和 output_file。

到点精修标记:
  新保存的点位默认 enable_refine=true（可用 enable_refine:=false 关闭）。
  导航端对该点超差时会重新发送目标，最多重试 2 次，仍超差则终止后续航点。

前置条件:
  - 底盘 + EKF 已启动
  - 定位已启动（amcl_pose 模式下需要 AMCL 在跑，否则收不到 /amcl_pose）
  - ROS_DOMAIN_ID 与其他终端一致（本工程 bringup.sh 默认 42）
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ---------------------------------------------------------------
# ROS_DOMAIN_ID 强制对齐（与 wheeltec_nav2.launch.py 同一套逻辑）
# 采点必须收到与定位同一域里的 /amcl_pose，否则
#   终端在域 0、定位在域 42 → 采点节点永远收不到位姿，按 r 无反应。
# ---------------------------------------------------------------
import os
import sys

from ament_index_python.packages import get_package_share_directory

_NAV_LAUNCH_DIR = os.path.join(
    get_package_share_directory("wheeltec_nav2"), "launch")
if _NAV_LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _NAV_LAUNCH_DIR)
from _manda_env import force_domain_actions  # noqa: E402


CURRENT_POSITION_FILE = (
    "/nvme/sunrise/manda_cpy/src/waypoint_action_publisher/"
    "waypoints/current_position.json"
)
CURRENT_POSITION_DIR = (
    "/nvme/sunrise/manda_cpy/src/waypoint_action_publisher/waypoints"
)


def _make_node(context):
    params = {
        "topic_type": LaunchConfiguration("topic_type").perform(context),
        "topic_name": LaunchConfiguration("topic_name").perform(context),
        "output_file": LaunchConfiguration("output_file").perform(context),
        "save_directory": LaunchConfiguration("save_directory").perform(context),
        "auto_save": LaunchConfiguration(
            "auto_save").perform(context).lower() == "true",
        "auto_save_interval": float(
            LaunchConfiguration("auto_save_interval").perform(context)),
        "enable_refine": LaunchConfiguration(
            "enable_refine").perform(context).lower() == "true",
        # ★ 不用交互终端采点时，唯一能清空的途径就是它。
        #   之前 launch 没暴露这个参数，只能手按 c 或改源文件。
        "append_mode": LaunchConfiguration(
            "append_mode").perform(context).lower() == "true",
    }

    return [
        Node(
            package="waypoint_action_publisher",
            executable="position_recorder",
            name="position_recorder",
            output="screen",
            emulate_tty=True,      # 让"输入 r 保存"的终端交互可用
            parameters=[params],
        )
    ]


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            "topic_type", default_value="amcl_pose",
            description="定位话题类型: amcl_pose / odom / pose_stamped"),
        DeclareLaunchArgument(
            "topic_name", default_value="/amcl_pose",
            description="定位话题名"),
        DeclareLaunchArgument(
            "output_file", default_value="current_position.json",
            description=f"输出文件名（默认写入 {CURRENT_POSITION_FILE}）"),
        DeclareLaunchArgument(
            "save_directory", default_value=CURRENT_POSITION_DIR,
            description="输出目录绝对路径"),
        DeclareLaunchArgument(
            "auto_save", default_value="false",
            description="是否定时自动保存"),
        DeclareLaunchArgument(
            "auto_save_interval", default_value="5.0",
            description="自动保存间隔（秒）"),
        DeclareLaunchArgument(
            "enable_refine", default_value="true",
            description="新保存点位的到点精修标记（true=超差会重试，false=超差直接判失败）"),
        DeclareLaunchArgument(
            "append_mode", default_value="true",
            description="true=保留旧航点往后追加；"
                        "false=先清空再写（等价于在终端按 c）"),
    ]

    return LaunchDescription(
        force_domain_actions() + args + [OpaqueFunction(function=_make_node)])
