#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""打开 RViz2 查看 2D 建图与小车模型。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


MANDA_ENV_FILE = os.environ.get(
    "MANDA_ENV_FILE",
    "/nvme/sunrise/manda_cpy/src/manda_bringup/config/manda.env")


def _read_domain():
    try:
        with open(MANDA_ENV_FILE, encoding="utf-8") as stream:
            for line in stream:
                line = line.split("#", 1)[0].strip()
                if line.startswith("ROS_DOMAIN_ID="):
                    return line.split("=", 1)[1].strip().strip('"').strip("'")
    except OSError:
        pass
    return os.environ.get("ROS_DOMAIN_ID", "").strip() or "42"


def generate_launch_description():
    domain = _read_domain()
    default_rviz = os.path.join(
        get_package_share_directory("manda_bringup"),
        "rviz", "manda_mapping.rviz")

    return LaunchDescription([
        SetEnvironmentVariable("ROS_DOMAIN_ID", domain),
        DeclareLaunchArgument(
            "config", default_value=default_rviz,
            description="2D 建图 RViz 配置"),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", LaunchConfiguration("config")],
        ),
    ])
