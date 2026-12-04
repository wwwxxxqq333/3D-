#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
robot_base.launch.py — 机器人底层硬件与里程计（内部复用入口）

只启动定位与建图共用的"硬件底座"，不含 map_server / AMCL / SLAM：

  1) chassis_bridge_node   底盘 CAN 反馈 + 轮式里程计 /odom_wheel
  2) ekf_filter_node       /odom_wheel + IMU -> /odom_combined + odom TF
  3) wit_ros2_imu          /imu/data_raw
  4) robot_state_publisher URDF + 静态 TF（base_link/laser_link/imu_link）
  5) base_to_radar         静态 TF（radar 帧，URDF 中没有）
  6) 雷达（二选一，见下）

雷达选择（2026-11-11 起）：
  use_airy=true（默认）  -> RoboSense Airy 3D 雷达（网口）
                            /rslidar_points --[pointcloud_to_laserscan]--> /scan
                            frame 仍是 laser_link，下游一行不改
  use_x10_lidar=true      -> 原 LSLIDAR X10（串口，已从车上拆除）
  二者不可同时为 true：都会发布 /scan 与同名 frame。

上层用法（不要直接用本文件，避免重复启动）：
  base_localization.launch.py  = 本文件 + map_server + AMCL + pose_memory
  slam_mapping.launch.py       = 本文件 + slam_toolbox

本文件不发送任何运动命令。
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _load_yaml(path):
    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def generate_launch_description():
    robot_share = get_package_share_directory("turn_on_wheeltec_robot_01")
    robot_launch_dir = os.path.join(robot_share, "launch")

    cfg = _load_yaml(os.path.join(robot_share, "config", "wheeltec_param.yaml"))
    car_mode = cfg["car_mode"]

    chassis_and_sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robot_launch_dir, "turn_on_wheeltec_robot_01.launch.py")),
        launch_arguments={"use_imu": LaunchConfiguration("use_imu")}.items(),
    )

    # 原 LSLIDAR X10（串口）。设备已于 2026-11 从车上拆除，
    # 默认关闭：否则驱动每 3 s 刷一次 "Unable to open serial port" 与
    # "Waiting for at least 1 matching subscription(s)"。
    lidar_x10 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robot_launch_dir, "wheeltec_lidar.launch.py")),
        condition=IfCondition(LaunchConfiguration("use_x10_lidar")),
    )

    # RoboSense Airy 3D 雷达感知链（2026-11-11 接入）。
    # 内部：rslidar_sdk -> /rslidar_points -> pointcloud_to_laserscan -> /scan
    #       frame 仍为 laser_link，因此 AMCL / slam_toolbox / costmap 无需改动。
    lidar_airy = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("manda_3d_perception"),
            "launch", "airy_sensors.launch.py")),
        condition=IfCondition(LaunchConfiguration("use_airy")),
        launch_arguments={
            "enable_scan": LaunchConfiguration("airy_enable_scan"),
            "enable_lio_adapter": LaunchConfiguration("airy_enable_lio_adapter"),
            "scan_min_height": LaunchConfiguration("airy_scan_min_height"),
            "scan_max_height": LaunchConfiguration("airy_scan_max_height"),
            "radar_config": LaunchConfiguration("airy_radar_config"),
            # ★ 2026-12-04：cloud_to_scan 订阅端 QoS（发布端不变）
            "scan_sub_reliable": LaunchConfiguration("airy_scan_sub_reliable"),
            "scan_sub_depth": LaunchConfiguration("airy_scan_sub_depth"),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_imu", default_value="true",
            description="EKF 是否融合 IMU（true=轮速+IMU，false=仅轮速）"),
        DeclareLaunchArgument(
            "car_mode", default_value=car_mode,
            description="车型（只用于日志，实际由 wheeltec_param.yaml 决定）"),

        # ---- 雷达选择（2026-11-11 车况：X10 已拆，Airy 在装）----
        DeclareLaunchArgument(
            "use_airy", default_value="true",
            description="使用 RoboSense Airy 3D 雷达（网口）发布 /scan"),
        DeclareLaunchArgument(
            "use_x10_lidar", default_value="false",
            description="使用原 LSLIDAR X10（串口，已拆除）。禁止与 use_airy 同时为 true"),
        DeclareLaunchArgument(
            "airy_enable_scan", default_value="true",
            description="Airy 点云生成 /scan（AMCL 与 2D 障碍层）"),
        DeclareLaunchArgument(
            "airy_enable_lio_adapter", default_value="false",
            description="启动 FAST-LIO2 适配节点（FAST-LIO2 未上线时保持 false）"),
        # ★★ 这里才是切片高度带的**唯一权威值** ★★
        # robot_base 是 airy_sensors 的父 launch，且下方 launch_arguments
        # 显式把本值传下去，因此 airy_sensors.launch.py 里的同名默认值
        # 永远被覆盖。改高度带只改这里（或命令行 airy_scan_min_height:=x）。
        # 2026-11-24 当前工程方向：
        #   下界 -0.10 m，上界 0.90 m。
        #   保持和 Airy 三维雷达的低层障碍与地面附近回波对齐，
        #   不再使用旧 ±0.10 的窄带默认值。
        DeclareLaunchArgument(
            "airy_scan_min_height", default_value="-0.10",
            description="切片下界（相对 laser_link，米）★ 唯一权威值，随雷达姿态变化"),
        DeclareLaunchArgument(
            "airy_scan_max_height", default_value="0.90",
            description="切片上界（相对 laser_link，米）★ 唯一权威值，随雷达姿态变化"),
        # ★ 2026-12-04：只影响 cloud_to_scan 的订阅端 QoS。
        #   默认值与改造前一致（RELIABLE、深度=queue_depth），便于 A/B 与回退。
        DeclareLaunchArgument(
            "airy_scan_sub_reliable", default_value="true",
            description="/rslidar_points 订阅端是否用 RELIABLE（发布端始终 RELIABLE）"),
        DeclareLaunchArgument(
            "airy_scan_sub_depth", default_value="0",
            description="cloud_to_scan 订阅队列深度；0 = 沿用 queue_depth(10)"),
        DeclareLaunchArgument(
            "airy_radar_config",
            default_value=os.path.join(
                get_package_share_directory("manda_3d_perception"),
                "config", "rslidar_airy.yaml"),
            description="rslidar_sdk 配置（本包副本，use_lidar_clock=false）"),

        chassis_and_sensors,
        lidar_x10,
        lidar_airy,
    ])
