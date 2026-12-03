#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""lio_mapping.launch.py — 三维建图（FAST-LIO2），统一模式入口

与既有 2D 建图（slam_mapping.launch.py / online_async_launch.py）并列：

  2D : ros2 launch wheeltec_slam_toolbox online_async_launch.py
  3D : ros2 launch manda_3d_perception lio_mapping.launch.py
       manda map start --3d          ← 框架入口（推荐）

本文件自己完成"进入建图模式"，与 online_async_launch.py 同一套逻辑：
  1) 停后台定位服务（释放 CAN / 串口 / map→odom）
  2) 清理残留驱动（手工跑过 base_localization 的情况）
  3) 用同一套硬件底座启动（robot_base：底盘 + EKF + IMU + Airy 感知链）
  4) 额外启动 FAST-LIO2
  退出时（Ctrl+C / systemctl stop）自动恢复定位 —— 由 manda-mapping.service
  的 ExecStopPost 负责；手工前台运行时由本文件注册的退出钩子恢复。

TF 发布者（建图阶段，必须唯一）
  odom_combined → base_footprint : EKF
  camera_init → body             : FAST-LIO2
  map                            : 建图阶段不发布（没有全局地图）
  ⇒ 两棵独立树，互不覆盖，因此**不停 EKF**，也不重命名 frame 冒充转换。
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
    OpaqueFunction, RegisterEventHandler, TimerAction,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _write_session_manifest(bag_dir, pcd_path, config_file, use_imu):
    """写 session.json：配置快照 + 起始位姿推导所需的全部输入。

    只做记录，不做任何"猜"：外参、URDF 安装尺寸、point_filter_num 都原样抄，
    起始位姿在 save 阶段由 airymap_bag.derive_start_pose() 从实测数据推导。
    """
    import json
    import shutil
    try:
        # ★ 只建父目录：ros2 bag record -o 要求目标目录「不存在」，
        #   这里若把 bag_dir 建出来，record 会立刻报
        #   "Output folder already exists" 并 exit 1。
        os.makedirs(os.path.dirname(bag_dir) or ".", exist_ok=True)
        cfg_copy = bag_dir + ".fastlio_config.yaml"
        if os.path.isfile(config_file):
            shutil.copy2(config_file, cfg_copy)
        import yaml
        ext_t, ext_r, ext_status, pfn = ([0.0, 0.0, 0.0],
                                        [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0],
                                        "未标注", 0)
        if os.path.isfile(config_file):
            with open(config_file, encoding="utf-8") as fh:
                cfg = yaml.safe_load(fh) or {}
            common = cfg.get("common", {}) or {}
            pre = cfg.get("preprocess", {}) or {}
            ext_t = [float(v) for v in common.get("extrinsic_T",
                                                  [0.0, 0.0, 0.0])]
            ext_r = [float(v) for v in common.get("extrinsic_R",
                                                  [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0])]
            ext_status = str(common.get("extrinsic_status", "未标注"))
            pfn = int(pre.get("point_filter_num", 0))
        manifest = {
            "format": "manda-lio-session/v1",
            "created": __import__("datetime").datetime.now().isoformat(
                timespec="seconds"),
            "fastlio_config": os.path.abspath(config_file),
            "config_snapshot": os.path.basename(bag_dir) + ".fastlio_config.yaml",
            "pcd_path": os.path.abspath(pcd_path),
            "use_imu": use_imu,
            "extrinsic_T_L_I": ext_t,
            "extrinsic_R_L_I": ext_r,
            "extrinsic_status": ext_status,
            "point_filter_num": pfn,
            "recorded_topics": ["/cloud_registered", "/Odometry",
                                "/tf", "/tf_static", "/path"],
            "pose_semantics": (
                "Odometry 的 pose 是 IMU(body) 位姿；雷达光心 = pos + R*T_L_I。"
                "cloud_registered 的点已经是 camera_init 世界坐标。"),
        }
        # 清单放在 bag 目录同级，避免与 ros2 bag record 抢目录
        with open(bag_dir + ".session.json", "w", encoding="utf-8") as fh:
            json.dump(manifest, fh, ensure_ascii=False, indent=2)
        # ---- 当前会话指针：save_map --3d 靠它锁定"本次会话" ----
        # ★ 不能按文件修改时间猜历史 bag：现场可能留着上次没删的目录，
        #   按 mtime 猜会存出错的地图。这里在会话启动时写死唯一指针。
        pointer = os.path.join(os.path.dirname(bag_dir) or ".",
                               ".current_session.json")
        with open(pointer, "w", encoding="utf-8") as fh:
            json.dump({
                "session_id": os.path.basename(bag_dir),
                "bag_dir": os.path.abspath(bag_dir),
                "pcd_path": os.path.abspath(pcd_path),
                "manifest": os.path.abspath(bag_dir + ".session.json"),
                "launch_pid": os.getpid(),
                "started_at": manifest["created"],
                "fastlio_config": manifest["fastlio_config"],
                "extrinsic_status": manifest["extrinsic_status"],
            }, fh, ensure_ascii=False, indent=2)
    except Exception as error:  # noqa: BLE001
        print("[lio_mapping][WARN] 写会话清单失败：%s" % error, flush=True)


def _load_modes():
    """从 manda_bringup 安装目录导入公共模式库（与 online_async_launch 同源）。"""
    share = get_package_share_directory("manda_bringup")
    python_dir = os.path.join(share, "python")
    if python_dir not in sys.path:
        sys.path.insert(0, python_dir)
    if share not in sys.path:
        sys.path.insert(0, share)
    import manda_modes  # noqa: WPS433
    return manda_modes


_restore = {"need": False}


def _on_shutdown(event, context):  # noqa: ARG001
    """退出时恢复后台定位（与 manda-mapping.service 的 ExecStopPost 等价）。"""
    if not _restore["need"]:
        return
    try:
        modes = _load_modes()
        modes.ensure_localization()
        print("[lio_mapping] 已恢复后台定位服务", flush=True)
    except Exception as error:  # noqa: BLE001
        print("[lio_mapping][WARN] 恢复定位失败：%s\n"
              "  手工执行: sudo systemctl start manda-localization" % error,
              flush=True)


def _setup(context, *args, **kwargs):
    # ★ 不能 del context：后面要把 record/bag_dir 的 LaunchConfiguration
    #   在当前 context 上 perform() 求值。
    del args, kwargs

    pcd_path = LaunchConfiguration("pcd_path").perform(context)
    config_file = LaunchConfiguration("config_file").perform(context)
    use_imu = LaunchConfiguration("use_imu").perform(context)
    switch_mode = LaunchConfiguration("switch_mode").perform(context).lower() in (
        "1", "true", "yes")

    if not os.path.isfile(config_file):
        raise RuntimeError("FAST-LIO 参数文件不存在: %s" % config_file)

    # ---- 进入建图模式（与 2D 建图同一套）----
    if switch_mode:
        modes = _load_modes()
        was_active = modes.unit_state(modes.UNIT_LOCALIZATION) in (
            "active", "activating", "reloading")
        _restore["need"] = was_active
        try:
            modes.switch_to_mapping()
        except Exception as error:  # noqa: BLE001
            raise RuntimeError(
                "进入三维建图模式失败：%s\n"
                "  处理建议：\n"
                "    bash /nvme/sunrise/manda_cpy/kill_all.sh\n"
                "    ros2 launch manda_3d_perception lio_mapping.launch.py"
                % error) from error
    else:
        print("[lio_mapping] switch_mode=false：假定调用方已停掉定位服务",
              flush=True)

    os.makedirs(os.path.dirname(pcd_path) or ".", exist_ok=True)

    # ------------------------------------------------------------------
    # 移动建图记录（2026-11-11 六轮）
    # ------------------------------------------------------------------
    # 用 ROS2 自带 rosbag2 记录，不另写采集程序。
    # 记 /cloud_registered（已去畸变、已转到 camera_init 世界系）
    # 与 /Odometry（每帧 IMU 位姿）—— 这两者时间戳同源（lidar_end_time），
    # 保存时按时间戳配对即可还原「逐帧点云 + 该帧雷达光心位姿」。
    # /tf /tf_static 用于事后核对坐标系；/path 是轨迹。
    # 不再另记 /rslidar_points（体积约 22 MB/s，且可从 /cloud_registered 复算）。
    record = LaunchConfiguration("record").perform(context).lower() in (
        "1", "true", "yes")
    bag_dir = LaunchConfiguration("bag_dir").perform(context)
    if not bag_dir:
        bag_dir = os.path.splitext(pcd_path)[0] + "_bag"
    bag_actions = []
    if record:
        # ★ 不要把 bag_dir 本身建出来：ros2 bag record -o 遇到已存在目录会
        #   直接报 "Output folder already exists" 并退出。清单写到同级文件。
        os.makedirs(os.path.dirname(bag_dir) or ".", exist_ok=True)
        _write_session_manifest(bag_dir, pcd_path, config_file, use_imu)
        bag_actions = [ExecuteProcess(
            cmd=["ros2", "bag", "record", "-o", bag_dir, "-s", "sqlite3",
                 "/cloud_registered", "/Odometry", "/tf", "/tf_static",
                 "/path"],
            output="screen",
            name="lio_bag_record",
        )]
        print("[lio_mapping] 建图记录：%s" % bag_dir, flush=True)
    else:
        print("[lio_mapping] record=false：本次不录 bag，"
              "manda map save --3d 将无法生成逐帧地图", flush=True)

    nav_share = get_package_share_directory("wheeltec_nav2")

    # ---- 硬件底座（与定位/2D建图共用；含 Airy 感知链 + LIO 适配节点）----
    robot_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, "launch", "robot_base.launch.py")),
        launch_arguments={
            "use_imu": use_imu,
            "use_airy": "true",
            "use_x10_lidar": "false",
            "airy_enable_scan": "true",
            "airy_enable_lio_adapter": "true",   # ★ 产生 /airy_points_for_lio
        }.items(),
    )

    # ---- FAST-LIO2 ----
    # 延迟 3 s：让 Airy 驱动与适配节点先建好话题，避免起始几帧无点导致
    # IMU 初始化阶段拿到意外数据。
    fastlio = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="fast_lio",
                executable="fastlio_mapping",
                name="fastlio_mapping",
                output="screen",
                parameters=[config_file, {"map_file_path": pcd_path}],
            ),
        ],
    )

    return [
        LogInfo(msg="[lio_mapping] 三维建图：Airy → FAST-LIO2（不启动 2D slam_toolbox）"),
        LogInfo(msg="[lio_mapping] TF：EKF 出 odom_combined→base_footprint；"
                    "FAST-LIO 出 camera_init→body（两棵独立树）"),
        LogInfo(msg="[lio_mapping] PCD 输出：%s" % pcd_path),
        LogInfo(msg="[lio_mapping] ⚠ 外参未实测前不得把结果当合格地图用于导航"),
        RegisterEventHandler(OnShutdown(on_shutdown=[_on_shutdown])),
        robot_base,
        fastlio,
    ] + bag_actions


def generate_launch_description():
    perc_share = get_package_share_directory("manda_3d_perception")
    default_config = os.path.join(perc_share, "config", "fastlio_airy.yaml")
    default_pcd = "/nvme/sunrise/manda_cpy/runtime/airy_maps/lio_last.pcd"

    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=default_config,
                              description="FAST-LIO2 参数文件"),
        DeclareLaunchArgument("pcd_path", default_value=default_pcd,
                              description="三维点云地图保存路径（/map_save 时写盘）"),
        DeclareLaunchArgument("use_imu", default_value="true",
                              description="EKF 是否融合 IMU"),
        DeclareLaunchArgument("switch_mode", default_value="true",
                              description="是否自动停后台定位进入建图模式"),
        DeclareLaunchArgument("record", default_value="true",
                              description="用 rosbag2 记录逐帧点云/位姿/TF（"
                                          "供 manda map save --3d 逐帧建图）"),
        DeclareLaunchArgument("bag_dir", default_value="",
                              description="bag 目录（默认 <pcd路径>_bag）"),
        OpaqueFunction(function=_setup),
    ])
