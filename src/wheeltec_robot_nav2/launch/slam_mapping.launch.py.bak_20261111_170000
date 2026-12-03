#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
slam_mapping.launch.py — 建图模式入口（替代直接跑 online_async_launch.py）

为什么需要它
============
原始命令:
  ros2 launch wheeltec_slam_toolbox online_async_launch.py

该文件内部会再启动一套 turn_on_wheeltec_robot_01 + wheeltec_lidar，
也就是第二次启动 chassis_bridge_node / ekf_filter_node / ltslidar 驱动。
在"基础定位常驻"之后直接跑它会出现：
  - 2 个 chassis_bridge_node 抢 can0
  - 2 个 ekf_filter_node 同时发布 odom -> base_footprint TF
  - 2 个 lslidar 驱动抢串口
  - AMCL 与 slam_toolbox 同时发布 map -> odom

本文件复用同一套硬件底座（robot_base.launch.py），只额外启动 slam_toolbox，
因此硬件只起一份；同时基础定位服务必须先停掉（见 manda-mapping.sh 或
systemd 的 Conflicts 配置），保证 map -> odom 只有 slam_toolbox 一个发布者。

启动的节点:
  robot_base.launch.py : 底盘/里程计 + IMU + EKF + 机器人 TF + 雷达(/scan)
  slam_toolbox         : async_slam_toolbox_node（config 内 odom_frame=odom_combined）

不启动:
  map_server / AMCL / pose_memory / 规划 / 控制 / RViz

用法:
  # 推荐：一次切换（自动停基础定位，退出后自动恢复）
  sudo systemctl start manda-mapping

  # 手工（先停基础定位）
  sudo systemctl stop manda-localization
  ros2 launch wheeltec_nav2 slam_mapping.launch.py

  # 建好图后保存（另开终端）
  ros2 launch wheeltec_nav2 save_map.launch.py

  # 结束建图，恢复定位
  sudo systemctl start manda-localization
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory

# 同目录辅助模块（--symlink-install 下需 realpath 才能找到源码）
_LAUNCH_DIR = os.path.dirname(os.path.realpath(__file__))
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)
from _manda_env import force_domain_actions  # noqa: E402
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    use_imu = LaunchConfiguration("use_imu").perform(context)
    slam_params = LaunchConfiguration("slam_params").perform(context)

    if not os.path.isfile(slam_params):
        raise RuntimeError(f"slam_toolbox 参数文件不存在: {slam_params}")

    robot_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("wheeltec_nav2"),
                "launch", "robot_base.launch.py")),
        launch_arguments={"use_imu": use_imu}.items(),
    )

    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_params],
    )

    return [
        LogInfo(msg=f"[manda_mapping] slam_toolbox 参数={slam_params}"),
        LogInfo(msg="[manda_mapping] 复用 robot_base：底盘/里程计 + IMU + EKF + TF + /scan"),
        robot_base,
        slam_toolbox,
    ]


def generate_launch_description():
    default_slam_params = os.path.join(
        get_package_share_directory("wheeltec_slam_toolbox"),
        "config", "mapper_params_online_async.yaml")

    return LaunchDescription([
        *force_domain_actions(),
        DeclareLaunchArgument(
            "slam_params", default_value=default_slam_params,
            description="slam_toolbox 参数文件"),
        DeclareLaunchArgument(
            "use_imu", default_value="true",
            description="EKF 是否融合 IMU"),
        OpaqueFunction(function=_launch_setup),
    ])
