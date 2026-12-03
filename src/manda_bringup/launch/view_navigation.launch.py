#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
view_navigation.launch.py — 打开 RViz 查看定位与导航状态

为什么要单独的 launch
=====================
直接 `rviz2` 有两个常见坑，都会表现为"打开什么都没有"：

1. ROS_DOMAIN_ID 不一致
   常驻定位在 manda.env 指定的域（默认 0，即 ROS 默认域）。若在别的终端
   `export ROS_DOMAIN_ID=40` 再开 rviz2，就完全看不到 /map、/tf。

2. Map 显示的 QoS
   map_server 以 TRANSIENT_LOCAL(latched) 发布 /map。
   如果 RViz 的 Map 显示用默认 Volatile，订阅后收不到已发布的地图，
   界面就是空白。本 launch 自带的 manda_nav.rviz 已把
   Map 设为 Transient Local、LaserScan 设为 Best Effort。

本 launch 只启动 RViz，不启动任何定位/导航节点，也不会让车运动。

用法:
  ros2 launch manda_bringup view_navigation.launch.py
  ros2 launch manda_bringup view_navigation.launch.py config:=/abs/path.rviz
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 与 wheeltec_robot_nav2/launch/_manda_env.py 保持一致的配置逻辑
MANDA_ENV_FILE = os.environ.get(
    "MANDA_ENV_FILE",
    "/nvme/sunrise/manda_cpy/src/manda_bringup/config/manda.env")


def _read_domain():
    configured = ""
    try:
        with open(MANDA_ENV_FILE, encoding="utf-8") as stream:
            for line in stream:
                line = line.split("#", 1)[0].strip()
                if line.startswith("ROS_DOMAIN_ID="):
                    configured = line.split("=", 1)[1].strip().strip('"').strip("'")
    except OSError:
        pass
    return configured or os.environ.get("ROS_DOMAIN_ID", "").strip() or "42"


def generate_launch_description():
    domain = _read_domain()
    terminal = os.environ.get("ROS_DOMAIN_ID", "").strip()

    default_rviz = os.path.join(
        get_package_share_directory("manda_bringup"), "rviz", "manda_nav.rviz")

    actions = [
        # 强制与常驻定位使用同一域，避免 RViz 看不到地图和 TF
        SetEnvironmentVariable("ROS_DOMAIN_ID", domain),
    ]
    if terminal and terminal != domain:
        actions.append(LogInfo(msg=(
            "[manda] 终端 ROS_DOMAIN_ID=%s 与工程配置 %s 不一致，"
            "RViz 已强制使用 %s" % (terminal, domain, domain))))
    else:
        actions.append(LogInfo(msg="[manda] RViz 使用 ROS_DOMAIN_ID=%s" % domain))

    actions += [
        DeclareLaunchArgument(
            "config", default_value=default_rviz,
            description="RViz 配置文件（已预置 Map/LaserScan 的正确 QoS）"),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", LaunchConfiguration("config")],
        ),
    ]
    return LaunchDescription(actions)
