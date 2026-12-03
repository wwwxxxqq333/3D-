#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PCT + SCAN 离线/在线联合启动（隔离验证用）。

安全边界（硬性）：
  * **永不启动 closed_loop_controller** —— 它是唯一会向 /cmd_vel 发速度的 SCAN 组件。
    本文件里没有它的任何 Node 项。没有它，整条链就只是"算路径"，不动车。
  * 不启动任何底盘/驱动节点；只消费已有话题（或 bag 回放）。
  * 默认 ROS_DOMAIN_ID 由调用方通过 env.sh 设为 77。

按**实际源码**配置的模式编号（combo commit 1cf45a1c）：
  NAVI_MODE: 1=MANUAL_TARGET  2=PRESET_TARGET  3=REFERENCE_PATH
  订阅 initial_path 的是 **3**，不是 2。
  （README 里 navi_mode:=2 走的是 fsm.waypoints 预设点，与本链无关。）
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(v):
    return str(v).lower() in ('1', 'true', 'yes', 'on')


def _setup(context, **kwargs):
    del kwargs
    g = LaunchConfiguration

    world_frame = g('world_frame').perform(context)
    cloud_topic = g('cloud_topic').perform(context)
    odom_topic = g('odom_topic').perform(context)
    pct_path_topic = g('pct_path_topic').perform(context)
    tomogram_path = g('tomogram_path').perform(context)
    rsg_root = g('rsg_root').perform(context)
    frame_id = g('pct_frame_id').perform(context)
    scan_yaml = g('scan_config').perform(context)
    max_vel = g('scan_max_vel').perform(context)
    max_acc = g('scan_max_acc').perform(context)
    ground_height = g('scan_ground_height').perform(context)
    map_size_z = g('scan_map_size_z').perform(context)
    local_range_z = g('scan_local_range_z').perform(context)
    adapter_xyz = g('adapter_body_xyz').perform(context)
    adapter_rpy = g('adapter_body_rpy').perform(context)
    extrinsic_status = g('extrinsic_status').perform(context)

    start_pct = _as_bool(g('start_pct').perform(context))
    start_adapter = _as_bool(g('start_adapter').perform(context))
    start_scan = _as_bool(g('start_scan').perform(context))

    if not os.path.isfile(scan_yaml):
        raise RuntimeError('SCAN 参数文件不存在: %s' % scan_yaml)

    xyz = [float(v) for v in adapter_xyz.split(',')]
    rpy = [float(v) for v in adapter_rpy.split(',')]
    if len(xyz) != 3 or len(rpy) != 3:
        raise RuntimeError('adapter_body_xyz / adapter_body_rpy 必须是 3 个数')

    actions = [
        LogInfo(msg='===== pct_scan 联合启动（不含 closed_loop_controller）====='),
        LogInfo(msg='  世界系=%s  点云=%s  里程计=%s' % (world_frame, cloud_topic, odom_topic)),
        LogInfo(msg='  PCT 参考路线=%s  SCAN 模式=3(REFERENCE_PATH)' % pct_path_topic),
        LogInfo(msg='  适配节点外参状态=%s xyz=%s rpy=%s' % (extrinsic_status, xyz, rpy)),
        LogInfo(msg='  ⚠ 本 launch 不启动 closed_loop_controller：不会向 /cmd_vel 发速度'),
    ]

    if start_pct:
        actions.append(Node(
            package='pct_planner',
            executable='pct_planner_node',
            name='pct_planner',
            output='screen',
            parameters=[{
                'rsg_root': rsg_root,
                'scene_name': 'custom',
                'tomogram_path': tomogram_path,
                'frame_id': frame_id,
                'path_topic': pct_path_topic,
                'start_topic': '/initialpose',
                'goal_topic': '/goal_pose',
                'publish_tomogram': True,
                'tomogram_topic': '/pct_tomogram',
                'snap_to_traversable_layer': True,
                'snap_search_radius_cells': 10,
                'plan_on_startup': False,
                'enable_interactive_markers': True,
            }],
        ))

    if start_adapter:
        actions.append(Node(
            package='manda_pct_scan_adapter',
            executable='lio_scan_adapter',
            name='lio_scan_adapter',
            output='screen',
            parameters=[{
                'odom_topic': odom_topic,
                'pct_path_topic': pct_path_topic,
                'body_pose_topic': 'body_pose',
                'sensor_pose_topic': 'sensor_pose',
                'initial_path_topic': 'initial_path',
                'body_from_lio_xyz': xyz,
                'body_from_lio_rpy': rpy,
                'extrinsic_status': extrinsic_status,
                'require_calibrated_extrinsic': False,
            }],
        ))

    if start_scan:
        # 注意：这里刻意只起 scan_planner_node，不起 closed_loop_controller
        actions.append(Node(
            package='scan_planner',
            executable='scan_planner_node',
            name='scan_planner_node',
            output='screen',
            parameters=[
                scan_yaml,
                {
                    'use_sim_time': False,
                    'fsm.navi_mode': 3,              # ← REFERENCE_PATH（源码实测）
                    'fsm.planning_horizon': 7.5,
                    'grid_map.frame_id': world_frame,
                    'grid_map.sliding_map_frame_id': 'sliding_map',
                    'grid_map.cloud_is_world': True,  # /cloud_registered 已在世界系
                    'grid_map.need_extrinsic': False, # 禁止二次施加外参
                    'grid_map.sensor_type': 'lidar',
                    'grid_map.map_sliding_en': True,
                    # ★ ground_height 必须是「机器人脚下地面」在**世界系**中的 z。
                    #   默认 0.0 会把 base_footprint z=-0.043 以下的点全部裁掉
                    #   （实测 z 范围被压到 [-0.03, 0.22]）。
                    'grid_map.ground_height': float(ground_height),
                    'grid_map.sliding_map_size_z': float(map_size_z),
                    'grid_map.local_update_range_z': float(local_range_z),
                    'manager.max_vel': float(max_vel),
                    'manager.max_acc': float(max_acc),
                    'optimization.max_vel': float(max_vel),
                    'optimization.max_acc': float(max_acc),
                },
            ],
            remappings=[
                ('body_pose', 'body_pose'),
                ('sensor_pose', 'sensor_pose'),
                ('cloud', cloud_topic),
                ('initial_path', 'initial_path'),
                ('move_base_simple/goal', '/move_base_simple/goal'),
            ],
        ))

    return actions


def generate_launch_description():
    dev = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    default_scan_yaml = os.path.join(dev, 'src', 'plan_manage', 'config', 'planner.yaml')
    default_tomo = os.path.join(dev, 'cartography', 'airy_20261111_211625', 'tomogram.pickle')

    return LaunchDescription([
        DeclareLaunchArgument('world_frame', default_value='camera_init',
                              description='本会话统一使用的世界系（不新增 map→camera_init）'),
        DeclareLaunchArgument('cloud_topic', default_value='/cloud_registered'),
        DeclareLaunchArgument('odom_topic', default_value='/Odometry'),
        DeclareLaunchArgument('pct_path_topic', default_value='/pct_path'),
        DeclareLaunchArgument('pct_frame_id', default_value='camera_init'),
        DeclareLaunchArgument('tomogram_path', default_value=default_tomo),
        DeclareLaunchArgument('rsg_root', default_value=dev),
        DeclareLaunchArgument('scan_config', default_value=default_scan_yaml),
        DeclareLaunchArgument('scan_max_vel', default_value='0.20',
                              description='本车 v_max（不是 SCAN 默认 0.75）'),
        DeclareLaunchArgument('scan_max_acc', default_value='0.20',
                              description='本车 a_lin（不是 SCAN 默认 0.5）'),
        DeclareLaunchArgument('scan_ground_height', default_value='-0.20',
                              description='世界系中机器人脚下地面的 z；'
                                          '0.0 会把 base_footprint 以下的点裁掉'),
        DeclareLaunchArgument('scan_map_size_z', default_value='5.0'),
        DeclareLaunchArgument('scan_local_range_z', default_value='2.5'),
        DeclareLaunchArgument('adapter_body_xyz', default_value='0.262,0.0,0.3716',
                              description='URDF 名义值，非实测'),
        DeclareLaunchArgument('adapter_body_rpy', default_value='0.0,0.0,0.0'),
        DeclareLaunchArgument('extrinsic_status', default_value='nominal_urdf'),
        DeclareLaunchArgument('start_pct', default_value='true'),
        DeclareLaunchArgument('start_adapter', default_value='true'),
        DeclareLaunchArgument('start_scan', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
