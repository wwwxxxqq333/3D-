#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
online_async_launch.py — 手工建图入口（保持原有命令不变）

    ros2 launch wheeltec_slam_toolbox online_async_launch.py

行为（模式切换在节点图之前完成）
================================
1. 停后台导航服务 + 结束残留导航进程
2. 停后台建图服务（避免它停止时 ExecStopPost 又拉起定位）
3. 停后台定位服务 manda-localization.service
   → AMCL / map_server / pose_memory 一并退出：SLAM 不会与 AMCL 争用
     map->odom，旧地图位姿记录也不会被继续覆盖
4. 清理任何残留驱动（手工跑过 base_localization 的情况）
5. 确认车辆停稳
6. 硬校验：底盘/雷达/EKF/AMCL/map_server 必须全部为零 → 再启动本文件的节点图

即：不需要先手工 `systemctl stop manda-localization`，也不会重复启动驱动。
若你确实已手工停过定位，本文件检测到服务已 inactive，不会做多余动作。

退出时（Ctrl+C）
================
如果本文件是「停掉了原本在运行的定位服务」才进入建图的，关闭时会自动
`systemctl start manda-localization.service`，恢复到定位基线。

不要与 manda-mapping 服务同时使用：服务已经起了一整套驱动，再跑本文件
会被步骤 6 的硬校验拦下（这是有意的保护）。
"""

import os
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory

_LAUNCH_DIR = os.path.dirname(os.path.realpath(__file__))
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)

# _manda_env.py 由 wheeltec_nav2 提供（域配置逻辑只有一份）
_NAV_LAUNCH_DIR = os.path.join(
    get_package_share_directory('wheeltec_nav2'), 'launch')
if _NAV_LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _NAV_LAUNCH_DIR)
from _manda_env import force_domain_actions  # noqa: E402

from launch import LaunchDescription  # noqa: E402
from launch.actions import (  # noqa: E402
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
    OpaqueFunction, RegisterEventHandler,
)
from launch.conditions import IfCondition  # noqa: E402
from launch.event_handlers import OnShutdown  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402
from launch_ros.actions import Node  # noqa: E402


def _load_modes():
    """从 manda_bringup 安装目录导入公共模式库。"""
    share = get_package_share_directory("manda_bringup")
    python_dir = os.path.join(share, "python")
    if python_dir not in sys.path:
        sys.path.insert(0, python_dir)
    import manda_modes
    return manda_modes


# 本次是否由我们停掉了原本在运行的定位服务（决定退出时是否恢复）
WORKSPACE = os.environ.get("WORKSPACE", "/nvme/sunrise/manda_cpy")

# 供看门狗构造子进程环境
_modes = None


def _prepare_mapping(context, *args, **kwargs):
    global RESTORE_LOCALIZATION
    del args, kwargs

    global _modes
    modes = _load_modes()
    _modes = modes

    mode = LaunchConfiguration("mapping_mode").perform(context).strip().lower()
    is_3d = mode in ("3d", "3")

    was_active = modes.unit_state(modes.UNIT_LOCALIZATION) in (
        "active", "activating", "reloading")
    RESTORE_LOCALIZATION = was_active

    # ==================================================================
    # 模式切换只做**一次**：外层做完，内层 lio_mapping 用 switch_mode:=false
    # ==================================================================
    # 之前担心的问题（用户已指出）：外层 launch 与内层 lio_mapping.launch.py
    # 若各跑一次 switch_to_mapping()，会重复停定位/清驱动；各跑一次恢复，
    # 又会让定位被启动两次。
    # 现在的分工：
    #   外层（本文件）：switch_to_mapping() × 1 + 退出恢复 × 1（看门狗）
    #   内层 lio_mapping：switch_mode:=false ⇒ 既不切换、也不恢复
    #     （_restore["need"] 保持 False，其 OnShutdown 直接 return）
    try:
        modes.switch_to_mapping()
    except Exception as error:
        raise RuntimeError(
            "进入建图模式失败：%s\n"
            "  处理建议：\n"
            "    bash /nvme/sunrise/manda_cpy/kill_all.sh\n"
            "    ros2 launch wheeltec_slam_toolbox online_async_launch.py"
            % error) from error

    if is_3d:
        return _prepare_3d(context, modes, was_active, mode)

    use_imu = LaunchConfiguration("use_imu")

    # ★ 2026-11-24：二维分支也必须走 robot_base（Airy 3D 雷达）。
    #   原来这里 include turn_on_wheeltec_robot_01 + wheeltec_lidar，
    #   而 wheeltec_lidar 是**已从车上拆除**的 LSLIDAR X10 串口驱动：
    #     · 驱动打不开 /dev/wheeltec_lidar ⇒ 无 /scan 发布者
    #     · 只剩 ros2 topic pub 在刷
    #       "Waiting for at least 1 matching subscription(s)"
    #     · slam_toolbox / AMCL / costmap 全部收不到扫描
    #   robot_base 默认 use_airy:=true、use_x10_lidar:=false，
    #   由 airy_sensors.launch.py 把 /rslidar_points 切片成 /scan
    #   （frame 仍是 laser_link，下游一行不用改）。
    robot_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("wheeltec_nav2"),
                         "launch", "robot_base.launch.py")),
        launch_arguments={
            "use_imu": use_imu,
            "use_airy": "true",
            "use_x10_lidar": "false",
        }.items(),
    )

    # 雷达 TF 对齐（老 2D 配置的 RViz/TF 兼容项，零偏移，不影响 Airy 链）。
    tf_laser_link_to_laser = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="laser_link_to_laser",
        arguments=["0", "0", "0", "0", "0", "0", "laser_link", "laser"],
        condition=IfCondition(LaunchConfiguration("bridge_laser_frames")),
    )

    slam = Node(
        parameters=[LaunchConfiguration("slam_params")],
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        remappings=[("odom", "odom_combined")],
    )

    actions = [
        LogInfo(msg="[mapping] 模式切换完成：只有一套驱动，AMCL/map_server/pose_memory 已停"),
        LogInfo(msg="[mapping] 建图中…… 保存地图: "
                    "ros2 launch wheeltec_nav2 save_map.launch.py"),
        LogInfo(msg="[mapping] 退出(Ctrl+C)后基础定位会自动恢复"),
        robot_base,
        tf_laser_link_to_laser,
        slam,
    ]

    if RESTORE_LOCALIZATION:
        # 用「脱离会话的看门狗」恢复定位，而不是 OnShutdown 动作：
        # launch 退出时会向自己启动的子进程发信号，OnShutdown 里 exec
        # systemctl 会被打断（实测定位没起来）。这里在启动建图时就派一个
        # start_new_session=True 的守护进程，它轮询本 launch 进程是否还活着，
        # 一旦退出就 systemctl start 定位——不受 launch 关闭流程影响。
        watchdog = (
            "while kill -0 {pid} 2>/dev/null; do sleep 2; done; sleep 3; "
            "sudo -n systemctl start manda-localization.service"
        ).format(pid=os.getpid())
        subprocess.Popen(
            ["bash", "-c", watchdog],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            start_new_session=True, env=_modes.child_env(),
        )
        actions.append(LogInfo(
            msg="[mapping] 已启动看门狗：本进程退出后会自动执行 "
                "systemctl start manda-localization"))

    return actions


def _spawn_restore_watchdog(modes):
    """派一个脱离 launch 会话的守护进程：本 launch 退出后恢复后台定位。

    为什么不用 OnShutdown：launch 退出时会向自己启动的子进程发信号，
    OnShutdown 里 exec systemctl 会被打断（实测定位没起来）。
    ★ 恢复只做一次：三维模式下内层 lio_mapping 的恢复已被 switch_mode:=false
      关掉，所以这个看门狗是唯一的恢复者。
    """
    watchdog = (
        "while kill -0 {pid} 2>/dev/null; do sleep 2; done; sleep 3; "
        "sudo -n systemctl start manda-localization.service; "
        "sleep 5; echo '[mapping] 后台定位已恢复：'; "
        "sudo -n systemctl show -p ActiveState --value "
        "manda-localization.service"
    ).format(pid=os.getpid())
    subprocess.Popen(
        ["bash", "-c", watchdog],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True, env=modes.child_env())


def _prepare_3d(context, modes, was_active, mode):
    """三维建图分支：复用已有 FAST-LIO 实现，不启动 slam_toolbox。

    由本文件负责的就是"原入口"这一层：
      · 模式切换（上面已做，只一次）
      · 退出恢复（看门狗，只一次）
      · 把 record / pcd / bag 等参数透传给内部实现
    传感器链（底盘 + Airy + 适配器 + IMU）与 FAST-LIO 由内部
    lio_mapping.launch.py 的 robot_base 统一拉起，本文件**不再**单独
    include turn_on_wheeltec_robot_01 / wheeltec_lidar，避免重复驱动。
    """
    use_imu = LaunchConfiguration("use_imu")
    pcd = LaunchConfiguration("pcd_path").perform(context).strip()
    bag = LaunchConfiguration("bag_dir").perform(context).strip()
    record = LaunchConfiguration("record").perform(context)
    config = LaunchConfiguration("lio_config").perform(context).strip()

    # ★ 空 pcd_path 必须补默认值。
    #   实测踩到：空串传给 lio_mapping 会让它算成
    #     bag_dir = os.path.splitext("")[0] + "_bag" = "_bag"
    #   于是逐帧录制落到**当前工作目录**（工作区根）的 ./_bag，
    #   会话指针也跟着写到 ./.current_session.json ——
    #   save_map --3d 在 runtime/airy_maps 下永远找不到本次会话。
    if not pcd:
        import datetime
        stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        pcd = os.path.join(WORKSPACE, "runtime", "airy_maps",
                           "lio_%s.pcd" % stamp)
        os.makedirs(os.path.dirname(pcd), exist_ok=True)

    perc_share = get_package_share_directory("manda_3d_perception")
    if not config:
        config = os.path.join(perc_share, "config", "fastlio_airy.yaml")

    lio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perc_share, "launch", "lio_mapping.launch.py")),
        launch_arguments={
            "switch_mode": "false",     # ★ 外层已切换/恢复，内层不重复
            "record": record,
            "pcd_path": pcd,
            "bag_dir": bag,
            "config_file": config,
            "use_imu": use_imu,
        }.items(),
    )

    actions = [
        LogInfo(msg="[mapping] 模式：3D（FAST-LIO2）。slam_toolbox 不启动"),
        LogInfo(msg="[mapping] 模式切换完成：只有一套驱动，"
                    "AMCL/map_server/pose_memory 已停"),
        LogInfo(msg="[mapping] 保存：ros2 launch wheeltec_nav2 "
                    "save_map.launch.py mapping_mode:=3d"),
        LogInfo(msg="[mapping] 退出(Ctrl+C)后基础定位会自动恢复（只恢复一次）"),
        lio,
    ]
    if was_active:
        _spawn_restore_watchdog(modes)
        actions.append(LogInfo(
            msg="[mapping] 已启动看门狗：本进程退出后会自动执行 "
                "systemctl start manda-localization（一次）"))
    return actions


def generate_launch_description():
    default_slam_params = os.path.join(
        get_package_share_directory("wheeltec_slam_toolbox"),
        "config", "mapper_params_online_async.yaml")

    return LaunchDescription([
        *force_domain_actions(),
        DeclareLaunchArgument("use_imu", default_value="true",
                              description="EKF 是否融合 IMU"),
        DeclareLaunchArgument("slam_params", default_value=default_slam_params,
                              description="slam_toolbox 参数文件"),
        DeclareLaunchArgument(
            "bridge_laser_frames", default_value="true",
            description="是否发布 laser_link->laser 零偏移静态 TF（老行为，保持兼容）"),

        # ------------------------------------------------------------------
        # 建图模式（2026-11-11 九轮新增）
        # ------------------------------------------------------------------
        DeclareLaunchArgument(
            "mapping_mode", default_value="2d",
            description="2d=slam_toolbox（原行为）；3d=FAST-LIO2（复用已有"
                        "三维建图实现，不启动 slam_toolbox）"),
        DeclareLaunchArgument(
            "pcd_path", default_value="",
            description="3d：三维地图输出路径（空=runtime/airy_maps/lio_<时间>.pcd）"),
        DeclareLaunchArgument(
            "bag_dir", default_value="",
            description="3d：逐帧录制目录（空=<pcd路径>_bag）"),
        DeclareLaunchArgument(
            "record", default_value="true",
            description="3d：是否用 rosbag2 逐帧录制（save_map --3d 需要它）"),
        DeclareLaunchArgument(
            "lio_config", default_value="",
            description="3d：FAST-LIO2 参数文件（空=包内 fastlio_airy.yaml）"),
        OpaqueFunction(function=_prepare_mapping),
    ])
