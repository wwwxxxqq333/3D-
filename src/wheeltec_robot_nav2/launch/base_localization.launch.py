#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
base_localization.launch.py — 常驻基础定位（不含规划/控制）

组成（全部复用工程已有节点，不重复启动驱动）:
  1) robot_base.launch.py
       ├── chassis_bridge_node      底盘 CAN 反馈 + /odom_wheel
       ├── ekf_filter_node          /odom_wheel + IMU -> /odom_combined + TF
       ├── wit_ros2_imu             /imu/data_raw
       ├── robot_state_publisher    URDF + 静态 TF（base_link/laser_link/imu_link）
       ├── base_to_radar            静态 TF（radar）
       └── lslidar_driver_node      /scan（laser_link）
  2) nav2_bringup/localization_launch.py
       ├── map_server               加载实际地图
       ├── amcl                     map -> odom_combined，持续定位
       └── lifecycle_manager_localization
  3) pose_memory
       └── 0.5 秒保存有效位姿，启动时恢复上次位姿

本文件不启动 planner/controller/bt_navigator，也不发送任何运动命令。
导航由 wheeltec_nav2.launch.py 单独启动，可随时启停而不影响本进程组。
建图请用 slam_mapping.launch.py（或 systemctl start manda-mapping），
二者互斥：slam_toolbox 与 AMCL 不能同时发布 map -> odom。

用法:
  ros2 launch wheeltec_nav2 base_localization.launch.py
  ros2 launch wheeltec_nav2 base_localization.launch.py map:=/abs/path/map.yaml
  ros2 launch wheeltec_nav2 base_localization.launch.py use_imu:=false
"""

import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory

# 同目录辅助模块（--symlink-install 下需 realpath 才能找到源码）
_LAUNCH_DIR = os.path.dirname(os.path.realpath(__file__))
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)
from _manda_env import force_domain_actions  # noqa: E402
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _load_yaml(path):
    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def generate_launch_description():
    nav_share = get_package_share_directory("wheeltec_nav2")
    robot_share = get_package_share_directory("turn_on_wheeltec_robot_01")
    nav2_share = get_package_share_directory("nav2_bringup")

    wheeltec_nav_launch_dir = os.path.join(nav_share, "launch")
    nav2_launch_dir = os.path.join(nav2_share, "launch")

    cfg = _load_yaml(os.path.join(robot_share, "config", "wheeltec_param.yaml"))
    car_mode = cfg["car_mode"]

    # 地图选择优先级：环境变量 MANDA_MAP_FILE > 默认 WHEELTEC.big.yaml
    # 统一在 src/manda_bringup/config/manda.env 中配置，改完重启服务生效。
    env_map = os.environ.get("MANDA_MAP_FILE", "").strip()
    default_map = env_map or os.path.join(nav_share, "map", "WHEELTEC.big.yaml")
    default_params = os.path.join(
        nav_share, "param", "wheeltec_params", f"param_{car_mode}.yaml")

    if not os.path.isfile(default_map):
        raise RuntimeError(
            "默认地图不存在: %s。请用 map:=/abs/path/map.yaml 指定实际地图。"
            % default_map)

    # 同时校验参数文件与地图图像，避免"启动成功但 AMCL 没地图"的假象。
    if not os.path.isfile(default_params):
        raise RuntimeError(
            "AMCL/Nav2 参数文件不存在: %s。请用 params:=/abs/path/param.yaml 指定。"
            % default_params)
    map_image = _load_yaml(default_map).get("image", "")
    if map_image and not os.path.isabs(map_image):
        map_image = os.path.join(os.path.dirname(default_map), map_image)
    if map_image and not os.path.isfile(map_image):
        raise RuntimeError(
            "地图 yaml 指向的 pgm 不存在: %s（检查 %s 的 image 字段）"
            % (map_image, default_map))

    map_file = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_imu = LaunchConfiguration("use_imu")
    # ★ 2026-12-04：cloud_to_scan 订阅端 QoS（默认=改造前行为）
    airy_scan_sub_reliable = LaunchConfiguration("airy_scan_sub_reliable")
    airy_scan_sub_depth = LaunchConfiguration("airy_scan_sub_depth")
    autostart = LaunchConfiguration("autostart")
    state_directory = LaunchConfiguration("state_directory")
    save_period = LaunchConfiguration("save_period")
    cleanup_period = LaunchConfiguration("cleanup_period")

    chassis_and_sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(wheeltec_nav_launch_dir, "robot_base.launch.py")),
        launch_arguments={
            "use_imu": use_imu,
            # ★ 2026-12-04：cloud_to_scan 订阅端 QoS（默认=改造前行为）
            "airy_scan_sub_reliable": airy_scan_sub_reliable,
            "airy_scan_sub_depth": airy_scan_sub_depth,
        }.items(),
    )

    # map_server + amcl + lifecycle_manager_localization。
    # use_composition=False：各节点独立进程，导航启停不会连带影响定位。
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_launch_dir, "localization_launch.py")),
        launch_arguments={
            "map": map_file,
            "params_file": params_file,
            "use_sim_time": use_sim_time,
            "autostart": autostart,
            "use_composition": "False",
            "use_respawn": "False",
        }.items(),
    )

    # 直接以 Node 启动（而不是 include pose_memory.launch.py），
    # 以便开启 respawn：记忆节点崩溃后单独重启，不影响 AMCL / EKF。
    pose_memory = Node(
        package="pose_memory",
        executable="pose_memory",
        name="pose_memory",
        output="screen",
        respawn=True,
        respawn_delay=2.0,
        parameters=[{
            "state_directory": state_directory,
            "save_period": ParameterValue(save_period, value_type=float),
            "cleanup_period": ParameterValue(cleanup_period, value_type=float),
            "amcl_node": "/amcl",
            "pose_topic": "/amcl_pose",
            "initialpose_topic": "/initialpose",
            "scan_topic": "/scan",
            "map_topic": "/map",
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
        }],
    )

    return LaunchDescription([
        # 强制使用配置源的 ROS_DOMAIN_ID
        *force_domain_actions(),
        DeclareLaunchArgument(
            "map", default_value=default_map,
            description="实际加载的地图 yaml（默认由 MANDA_MAP_FILE 指定，否则 WHEELTEC.big.yaml）"),
        DeclareLaunchArgument(
            "params", default_value=default_params,
            description="实际 AMCL/map_server 参数文件"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="仿真时钟开关（实车 false）"),
        DeclareLaunchArgument(
            "use_imu", default_value="true",
            description="EKF 是否融合 IMU（true=轮速+IMU，false=仅轮速）"),
        DeclareLaunchArgument(
            "airy_scan_sub_reliable", default_value="true",
            description="cloud_to_scan 的 /rslidar_points 订阅端是否用 RELIABLE"
                        "（默认=改造前行为；对照试验用 false）"),
        DeclareLaunchArgument(
            "airy_scan_sub_depth", default_value="0",
            description="cloud_to_scan 订阅队列深度；0 = 沿用 queue_depth(10)"),
        DeclareLaunchArgument(
            "autostart", default_value="true",
            description="自动激活 map_server 与 amcl 生命周期节点"),
        DeclareLaunchArgument(
            "state_directory",
            default_value="/nvme/sunrise/manda_cpy/runtime/pose_memory",
            description="pose_memory 数据目录"),
        DeclareLaunchArgument(
            "save_period", default_value="0.5",
            description="定位有效时写盘的目标间隔（秒）"),
        DeclareLaunchArgument(
            "cleanup_period", default_value="60.0",
            description="清理本程序遗留临时文件的间隔（秒）"),
        chassis_and_sensors,
        localization,
        pose_memory,
    ])
