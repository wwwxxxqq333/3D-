#!/usr/bin/env python3
# ============================================================
# 多模式导航节点启动（不含底盘/雷达/定位/Nav2 —— 那些由原入口启动）
# ------------------------------------------------------------
# 用法（dry-run，默认）：
#   ros2 launch manda_multimode_navigation multimode.launch.py
# 真正执行横移（现场验证过 0x02 起步行为之后）：
#   ros2 launch manda_multimode_navigation multimode.launch.py \
#       dry_run:=false allow_crab:=true execute:=true
# 注意：enable_crab_mode 是【底盘桥】的参数，必须同时打开：
#   ros2 param set /manda_can_bridge enable_crab_mode true
# ============================================================
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('manda_multimode_navigation')
    default_params = os.path.join(pkg_share, 'config', 'multimode.yaml')

    params_file = LaunchConfiguration('params_file')
    dry_run = LaunchConfiguration('dry_run')
    allow_crab = LaunchConfiguration('allow_crab')
    execute = LaunchConfiguration('execute')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='多模式参数文件'),
        DeclareLaunchArgument(
            'dry_run', default_value='true',
            description='true = 只评估候选，绝不发模式/速度'),
        DeclareLaunchArgument(
            'allow_crab', default_value='false',
            description='是否允许 0x02 横移参与候选决策'),
        DeclareLaunchArgument(
            'execute', default_value='false',
            description='false = 不启动 CrabToPose / 协调器（只做离线评估时用）'),

        Node(
            package='manda_multimode_navigation',
            executable='crab_to_pose_node',
            name='crab_to_pose',
            output='screen',
            parameters=[params_file],
            condition=IfCondition(execute),
        ),

        Node(
            package='manda_multimode_navigation',
            executable='multimode_leg_executor',
            name='multimode_leg_executor',
            output='screen',
            parameters=[params_file, {
                'dry_run': dry_run,
                'allow_crab': allow_crab,
            }],
        ),
    ])
