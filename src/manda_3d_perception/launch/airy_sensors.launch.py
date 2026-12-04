#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""airy_sensors.launch.py — 3D 雷达感知链（接入 robot_base 的正式入口）

组成（2026-11-24 四轮定稿）：
  1) rslidar_sdk_node           /rslidar_points（Airy，10 Hz，96 线，RELIABLE）
  2) static TF                  laser_link -> rslidar（雷达装在原 2D 位置）
  3) cloud_to_scan_node         /rslidar_points -> /scan（frame=laser_link）
                                算法与 Humble pointcloud_to_laserscan 逐行一致，
                                只把 QoS 改成 RELIABLE 进 / RELIABLE 出
  4) nav_cloud_self_filter      /rslidar_points -> /rslidar_points_nav
  5) perception_health_node     /perception_health（C++ 侧真实数据健康）
  6) airy_to_lio_node           /rslidar_points -> /airy_points_for_lio（给 FAST-LIO2）

为什么需要 2)、3)：
  现有 AMCL / slam_toolbox / local_costmap 全部消费 `/scan`，且要求
  frame_id = laser_link（URDF 里已有的帧）。原 X10 已拆，`/scan` 无人发布
  ⇒ AMCL 无输入、map→odom 不发布、导航起不来。
  本文件用 Airy 点云的水平切片补上这条链，**下游一行不用改**。

安全边界：
  - 不发布 /imu/data_raw、不发布 odom、不接管任何定位 TF
  - 不改 /scan 以外的任何现有话题
  - 参数 `enable_scan:=false` 可只用 3D 点云进代价图、不碰 /scan

用法（一般不直接用，由 robot_base.launch.py 调起）：
  ros2 launch manda_3d_perception airy_sensors.launch.py
  ros2 launch manda_3d_perception airy_sensors.launch.py enable_scan:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('manda_3d_perception')

    enable_scan = LaunchConfiguration('enable_scan')
    enable_lio_adapter = LaunchConfiguration('enable_lio_adapter')
    enable_nav_filter = LaunchConfiguration('enable_nav_filter')
    radar_config = LaunchConfiguration('radar_config')
    scan_min_height = LaunchConfiguration('scan_min_height')
    scan_max_height = LaunchConfiguration('scan_max_height')
    scan_range_min = LaunchConfiguration('scan_range_min')
    scan_range_max = LaunchConfiguration('scan_range_max')
    # ★ 2026-12-04：/rslidar_points 订阅端 QoS（发布端不变）
    scan_sub_reliable = LaunchConfiguration('scan_sub_reliable')
    scan_sub_depth = LaunchConfiguration('scan_sub_depth')

    # 用本包自带的雷达配置（关键差异：use_lidar_clock=false）。
    # 原工程那份 src/rslidar-workspace/.../config.yaml 仍是 use_lidar_clock=true，
    # 用它会让 AMCL 因时间戳对不上 TF 缓存而丢光所有扫描（实测已复现）。
    default_radar_config = os.path.join(share, 'config', 'rslidar_airy.yaml')

    # ------------------------------------------------------------------
    # 1) 3D 雷达驱动
    # ------------------------------------------------------------------
    radar = Node(
        package='rslidar_sdk',
        executable='rslidar_sdk_node',
        name='rslidar_sdk_node',
        output='screen',
        parameters=[{'config_path': radar_config}],
    )

    # ------------------------------------------------------------------
    # 2) 静态 TF：laser_link -> rslidar
    #
    # Airy 坐标原点在「底部安装面中心」，+X 与出线方向相反，+Z 向上。
    # 装在原 X10 支架位置时，两者光心几乎重合，故先取 0。
    # ★ 待实测：装好支架后用卷尺量 x/y/z 偏差，改这里的默认值。
    #   本阶段用 0 不会引入"拍脑袋"误差，因为两个雷达本来就装在同一个点；
    #   若支架有偏移，只需改这 3 个数（一处集中）。
    # ------------------------------------------------------------------
    tf_laser_to_radar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='laser_link_to_rslidar',
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.0',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'laser_link',
            '--child-frame-id', 'rslidar',
        ],
        output='screen',
    )

    # ------------------------------------------------------------------
    # 3) 3D 点云 -> 2D /scan
    #
    # target_frame = laser_link：输出 header.frame_id 就是 laser_link，
    # 下游（AMCL / slam_toolbox / costmap）无需任何改动。
    #
    # ★ QoS 历史（2026-11-24 已定论，不要再改回去）：
    #   旧方案是 pointcloud_to_laserscan(BE 发) -> /scan_be
    #            -> scan_qos_relay(RELIABLE 发) -> /scan
    #   目的是迁就「原有工具链按 RELIABLE 订阅 /scan」。但中间有两个
    #   有损 hop，实测 /scan 只有 8.3~9.7 Hz 且伴随 0.35 s 以上空档。
    #   现在由 cloud_to_scan_node 一步完成：RELIABLE 进、RELIABLE 出，
    #   两个中转节点与一次 1.4 MB 拷贝都省掉了。
    #
    # 高度带说明（★ 与雷达姿态强相关，改姿态后必须重调）：
    #   实测 Airy 垂直视场 0.37°~88.57°（朝上）。
    #   旧地图是 LSLIDAR X10 在 z_abs=0.3716 m 单平面建的；Airy 原点（底部安装
    #   面中心）就装在同一位置，故 laser_link 的 z≈0 就是原扫描平面。
    #   因此高度带必须**窄**（±4 cm），否则会把桌面/货架顶部当成墙，
    #   实测：带宽 [-0.10,+0.35] 时全局重定位最佳残差 0.141 m（贴不上），
    #   而窄带才会回到"同一截平面"。
    #   代价：Airy 朝上，z≈0 附近回波偏少（实测 421 点/帧），
    #   但 /scan 实测仍有 600+ 有效射线，足够 AMCL。
    #   ★ 2026-11-11 实测（同一帧 86400 点，距离场 EDT 无界，
    #     map=654x831 res=0.05，位姿 (-0.34,-4.61)）：
    #       z[-0.04,+0.04] 参与点 337  中位残差 0.559 m  <0.10m 占 10.4%
    #       z[-0.10,+0.10] 参与点 788  中位残差 0.250 m  <0.10m 占 14.2%
    #       z[-0.15,+0.15] 参与点 1235 中位残差 0.269 m  <0.10m 占 13.8%
    #       z[-0.10,+0.35] 参与点 3200 中位残差 0.255 m  <0.10m 占 21.6%
    #   当前工程统一使用 [-0.10, +0.90]，用于保留低层障碍与地面附近扫描；
    #   更窄的带宽仍可通过 launch 参数临时标定。
    #   注意：放宽带宽只是缓解，仍达不到 0.06 m 判据——根因是现有地图
    #   （2026-06-05，未知区 63.9%）与当前环境不一致，需用 3D 建图重建。
    # ------------------------------------------------------------------
    # ------------------------------------------------------------------
    # 3a) 点云 QoS 转发：/rslidar_points(RELIABLE) -> /rslidar_points_be(BE)
    #
    #   ★ 2026-11-24 实测（同一时间窗口、同一话题）：
    #       RELIABLE     depth=20   ->  9.53 Hz（满帧率）
    #       BEST_EFFORT  depth=10   ->  7.03 Hz
    #       BEST_EFFORT  depth=5    ->  7.03 Hz
    #       独立进程只用 BEST_EFFORT -> 4.60 Hz
    #   纯计数进程不存在处理不过来 ⇒ 是 QoS 语义导致的丢帧：
    #   RELIABLE 写入端只对 RELIABLE 读取端保证交付。
    #   反向验证：RELIABLE 订 + BE 发的中继，下游 BE 订阅 9.97 Hz 零丢失
    #   ⇒ BE 写入 -> BE 读取 完全可靠。
    #
    #   受影响的三个 BEST_EFFORT 消费者（全部改为从本节点取数）：
    #       pointcloud_to_laserscan  -> /scan 被压到 4.3~8.6 Hz
    #       nav_cloud_self_filter    -> /rslidar_points_nav 同样缺帧
    #       motion_guard/watchdog    -> 误报"点云断流 2757 ms"
    #   本节点只搬 QoS：frame_id / stamp / XYZIRT 全原样保留，不降采样。
    #   原始 /rslidar_points 保持不变供 RELIABLE 订阅方（FAST-LIO/建图）使用。
    # ------------------------------------------------------------------
    to_scan = Node(
        package='manda_3d_perception',
        executable='cloud_to_scan_node',
        name='cloud_to_scan',
        output='screen',
        condition=IfCondition(enable_scan),
        # ★ 2026-11-24 四轮：取代 stock pointcloud_to_laserscan。
        #   stock 节点在 /opt/ros/humble 里是二进制，订阅 QoS 写死为
        #   SensorDataQoS(best_effort)；而雷达 RELIABLE 发布 ⇒
        #   ① RELIABLE 写 -> BE 读 丢样本（9.53 vs 7.03 Hz）
        #   ② 再经 scan_qos_relay 的 BE 读 -> RELIABLE 发，又多一次拷贝
        #   实测 /scan 只有 8.3~9.7 Hz 且出现 0.35 s 以上空档。
        #   新节点算法与 Humble 版逐行对齐（已用 155 帧 / 111600 条射线
        #   逐射线比对：0 差异、最大绝对差 0.000000000 m），
        #   只把 QoS 改成 RELIABLE 进 / RELIABLE 出，直接输出 /scan。
        parameters=[{
            'input_topic': '/rslidar_points',
            'output_topic': '/scan',
            'target_frame': 'laser_link',
            'min_height': scan_min_height,
            'max_height': scan_max_height,
            'angle_min': -3.14159265,
            'angle_max': 3.14159265,
            'angle_increment': 0.00872665,   # 0.5°
            'scan_time': 0.1,
            'range_min': scan_range_min,
            'range_max': scan_range_max,
            'use_inf': True,
            'inf_epsilon': 1.0,
            'transform_tolerance': 0.05,
            'queue_depth': 10,
            # ★ 2026-12-04：订阅端 QoS 可 A/B（发布端保持 RELIABLE 不变）。
            #   默认 = 改造前行为（reliable, depth 同 queue_depth）。
            #   对照试验：scan_sub_reliable:=false scan_sub_depth:=1
            'subscribe_reliable': scan_sub_reliable,
            'subscribe_depth': scan_sub_depth,
        }],
    )

    # ------------------------------------------------------------------
    # 3b) 导航专用自车点云过滤：/rslidar_points -> /rslidar_points_nav
    #
    #   实测 2026-11-24：车体包络（|前后|<=0.365, |左右|<=0.25）
    #   在 z∈[0.40,0.50] 每帧仍有 ~34 个回波点，局部代价图对应出现
    #   3 个 z=0.425 的体素就在车体中心。STVL 的 min_z/max_z 是视锥距离，
    #   挡不住它们 ⇒ 只在导航障碍输入侧剔除，原始点云保持不变。
    #
    # ★ QoS（2026-11-24 四轮）：
    #   输入直连 /rslidar_points 并**用 RELIABLE 订阅**（发布方就是 RELIABLE，
    #   只有 RELIABLE 读取端能拿满帧率）—— 这样 cloud_qos_relay 这个额外
    #   进程就可以撤掉，少一次 1.4 MB 拷贝与一次进程间交付。
    #   输出默认 **BEST_EFFORT**：实测 STVL(global_costmap/local_costmap) 以
    #   BEST_EFFORT 订阅；原来 RELIABLE 发就是同一个有损组合。
    # ------------------------------------------------------------------
    nav_self_filter = Node(
        package='manda_3d_perception',
        executable='nav_cloud_self_filter_node',
        name='nav_cloud_self_filter',
        output='screen',
        condition=IfCondition(enable_nav_filter),
        parameters=[{
            'input_topic': '/rslidar_points',
            'output_topic': '/rslidar_points_nav',
            'subscribe_reliable': True,
            'publish_reliable': False,
            'vehicle_frame': 'base_footprint',
            'half_length': 0.365,
            'half_width': 0.250,
            'z_min': -0.10,
            'z_max': 0.50,
        }],
    )

    # ------------------------------------------------------------------
    # 3c) 感知链健康汇总（C++，给 Python 看门狗喂小消息）
    #   看门狗不再自己订阅 1.4 MB 点云（实测纯 Python 只能 5.07 Hz、
    #   最大到达间隔 1.100 s，会把自己拖出的空档当成断流去锁存），
    #   也不只用 /scan 代判（自车滤除挂了 /scan 仍然正常）。
    #   这个节点用真实 header.stamp 统计各环节龄期/帧数，不发心跳。
    # ------------------------------------------------------------------
    health = Node(
        package='manda_3d_perception',
        executable='perception_health_node',
        name='perception_health',
        output='screen',
        parameters=[{
            'cloud_topic': '/rslidar_points',
            'scan_topic': '/scan',
            'nav_cloud_topic': '/rslidar_points_nav',
            'odom_topic': '/odom_wheel',
            'publish_period': 0.5,
            # ★ 2026-11-30：stale_age 1.0 -> 2.0
            #   实测本机 6 核负载下 /rslidar_points_nav 会出现 1.08~1.18 s 的
            #   偶发间隔（cloud_to_scan 的 callback_gap_max 同值），
            #   1.0 s 阈值会把这种抖动判成"断流"，进而让 motion_guard
            #   关闭整个导航栈。真断流 2 s 才判故障；底盘 watchdog 0.5 s
            #   仍会在 cmd_vel 断流时独立停车，安全边界不变。
            'warn_age': 0.35,
            'stale_age': 2.0,
        }],
    )

    # ------------------------------------------------------------------
    # 4) FAST-LIO2 适配（输出 /airy_points_for_lio）
    #    FAST-LIO2 尚未编译上线，默认关闭以省 CPU；闸 2 时打开。
    # ------------------------------------------------------------------
    lio_adapter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'airy_to_lio.launch.py')),
        condition=IfCondition(enable_lio_adapter),
        launch_arguments={
            'input_topic': '/rslidar_points',
            'output_topic': '/airy_points_for_lio',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_scan', default_value='true',
            description='用 Airy 点云生成 /scan（AMCL 与 2D 障碍层用）'),
        DeclareLaunchArgument(
            'enable_lio_adapter', default_value='false',
            description='启动 FAST-LIO2 适配节点（FAST-LIO2 未上线时保持 false）'),
        DeclareLaunchArgument(
            'radar_config', default_value=default_radar_config,
            description='rslidar_sdk 配置路径（只读，不修改原文件）'),
        DeclareLaunchArgument(
            'scan_min_height', default_value='-0.10',
            description='切片下界（相对 laser_link，米）★ 随雷达姿态变化'),
        DeclareLaunchArgument(
            'scan_max_height', default_value='0.90',
            description='切片上界（相对 laser_link，米）★ 随姿态变化'),
        # ★ 0.30 不是随手取的：Airy 安装件在 laser_link 系
        #   z=+0.05~+0.09、半径 0.206~0.28 m 有固定自回波（2026-11-24 实测
        #   /scan 在 -176°~-170° 出现 11 个 0.22~0.28 m 的点）。
        #   它是**车体的一部分**，会随车移动，留在 /scan 里会让 SLAM 沿轨迹
        #   刷出一条 0.25 m 的鬼影墙。车体 footprint 半长 0.365 m，
        #   0.30 m 以内的真实障碍已经在碰撞区内，不损失导航信息。
        DeclareLaunchArgument(
            'scan_range_min', default_value='0.30',
            description='最小距离（滤掉雷达安装件自回波，见上方说明）'),
        DeclareLaunchArgument(
            'scan_range_max', default_value='25.0',
            description='最大距离（slam_toolbox max_laser_range=25）'),
        # ★ 2026-12-04 新增：只影响 cloud_to_scan 的**订阅端** QoS。
        #   默认 true/0（= 沿用 queue_depth）与改造前完全一致，便于回退。
        #   对照试验用：scan_sub_reliable:=false scan_sub_depth:=1
        DeclareLaunchArgument(
            'scan_sub_reliable', default_value='true',
            description='/rslidar_points 订阅端是否用 RELIABLE（发布端始终 RELIABLE）'),
        DeclareLaunchArgument(
            'scan_sub_depth', default_value='0',
            description='订阅队列深度；0 = 沿用 queue_depth'),
        DeclareLaunchArgument(
            'enable_nav_filter', default_value='true',
            description='启动导航专用自车点云过滤'
                        '（/rslidar_points -> /rslidar_points_nav）'),

        LogInfo(msg='[airy] 3D 雷达感知链启动：/rslidar_points'
                     ' -> /scan（frame=laser_link，RELIABLE 直出）'
                     ' + 自车点云滤除 -> /rslidar_points_nav'),
        radar,
        tf_laser_to_radar,
        to_scan,
        nav_self_filter,
        health,
        lio_adapter,
    ])
