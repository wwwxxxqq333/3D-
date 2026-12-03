#!/usr/bin/env python3
"""启动 airy_to_lio 适配节点（独立包，不影响现有导航/定位）。

用法：
  ros2 launch manda_3d_perception airy_to_lio.launch.py
  ros2 launch manda_3d_perception airy_to_lio.launch.py dry_run:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('manda_3d_perception')
    default_params = os.path.join(share, 'config', 'airy_to_lio.yaml')

    params_file = LaunchConfiguration('params_file')
    dry_run = LaunchConfiguration('dry_run')
    stamp_mode = LaunchConfiguration('stamp_mode')
    input_topic = LaunchConfiguration('input_topic')
    output_topic = LaunchConfiguration('output_topic')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='只统计不发布'),
        DeclareLaunchArgument('stamp_mode', default_value='lidar',
                              description='lidar=t0 / host=now()'),
        DeclareLaunchArgument('input_topic', default_value='/rslidar_points'),
        DeclareLaunchArgument('output_topic', default_value='/airy_points_for_lio'),

        Node(
            package='manda_3d_perception',
            executable='airy_to_lio_node',
            name='airy_to_lio',
            output='screen',
            parameters=[
                params_file,
                {
                    'dry_run': dry_run,
                    'stamp_mode': stamp_mode,
                    'input_topic': input_topic,
                    'output_topic': output_topic,
                },
            ],
        ),
    ])
