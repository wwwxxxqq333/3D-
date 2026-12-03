#ros2 run nav2_map_server map_saver_cli -f ~/map
"""
save_map.launch.py — 建图结束后保存地图

保存到 wheeltec_nav2 包目录下的 map 文件夹，文件名固定为 WHEELTEC
（install 为 symlink-install 时 share/map 即源码 src/wheeltec_robot_nav2/map）。

为什么保存后还要备份
====================
2026-10-20 / 10-21 两次：刚保存的 WHEELTEC.yaml / .pgm 被意外删除
（git status 显示 D），新地图直接丢失、只能重新建图。
这两个文件是 git 跟踪文件，任何 git checkout / restore / clean 或误删
都可能把它们带走。所以 map_saver 成功后立刻调用 backup_map.sh，
在不受 git 管理的工作区 runtime/maps/ 下再存一份带时间戳的副本。

备份产物:
  runtime/maps/WHEELTEC_20261021-123700.yaml / .pgm
  （yaml 的 image 字段已改写，可直接 map:= 加载）
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions

WORKSPACE = os.environ.get("WORKSPACE", "/nvme/sunrise/manda_cpy")
BACKUP_SCRIPT = os.path.join(
    WORKSPACE, "src", "manda_bringup", "scripts", "backup_map.sh")
# 三维保存：复用已实现的逐帧地图生成（airymap_bag）+ 校验（airymap_group）
MAP_GROUP_SAVE = os.path.join(
    WORKSPACE, "src", "manda_3d_perception", "scripts", "map_group_save.py")


def _save_2d(context, *args, **kwargs):
    """二维分支（原行为）：map_saver_cli 存 /map 后自动备份。"""
    del context, args, kwargs

    # 保存地图到 wheeltec_nav2 的 map 目录（文件名固定为 WHEELTEC）。
    # 用 get_package_share_directory 动态解析, 兼容 /home 与 /nvme 等多份工作区。
    nav2_share_dir = get_package_share_directory('wheeltec_nav2')
    map_dir = os.path.join(nav2_share_dir, 'map')

    # --symlink-install 下 install/.../map/WHEELTEC.* 是指向源码目录的符号链接。
    # map_saver_cli 若采用“先删除再创建”，会把符号链接替换成 install 下的普通
    # 文件，而 MANDA_MAP_FILE / map_server 读的仍是源码那份 → 新地图实际没生效。
    # 因此这里解析到真实文件所在目录，直接覆盖源码文件。
    existing_yaml = os.path.join(map_dir, 'WHEELTEC.yaml')
    if os.path.islink(existing_yaml):
        map_dir = os.path.dirname(os.path.realpath(existing_yaml))
    map_path = os.path.join(map_dir, 'WHEELTEC')

    map_saver = launch_ros.actions.Node(
        package='nav2_map_server',
        executable='map_saver_cli',
        output='screen',
        arguments=['-f', map_path],
        
        parameters=[{'save_map_timeout': 20000.0},
                    {'free_thresh_default': 0.196}]

        )

    # map_saver 成功退出后再备份，避免把"写了一半"的文件复制出去
    backup = ExecuteProcess(
        cmd=['bash', BACKUP_SCRIPT, map_path],
        output='screen',
        name='backup_map',
    )

    # ★ OpaqueFunction 必须返回 action 列表，不能返回 LaunchDescription，
    #   否则会报 "'LaunchDescription' object is not iterable"。
    return [
        LogInfo(msg=f"[save_map] 保存目标: {map_path}.yaml / .pgm"),
        map_saver,
        RegisterEventHandler(
            OnProcessExit(target_action=map_saver, on_exit=[backup])),
    ]


def _save_3d(context, *args, **kwargs):
    """三维分支：保存**当前建图会话**的完整三维地图组 + 导航二维投影。

    与二维的本质区别：
      · 不是"调 map_saver 存一份旧 /map"，而是用本次会话录下的逐帧
        点云+位姿重新做三维占据，再按碰撞高度带投影成导航图
      · 只结束录制器，**不关闭建图会话、不动定位服务**（那是模块③的事）
      · 生成后立刻校验，全过才报成功
    """
    del args, kwargs
    bag = LaunchConfiguration("bag_dir").perform(context).strip()
    name = LaunchConfiguration("name").perform(context).strip()
    z_min = LaunchConfiguration("z_min").perform(context).strip()
    z_max = LaunchConfiguration("z_max").perform(context).strip()

    cmd = [sys.executable, MAP_GROUP_SAVE,
           "--z-min", z_min, "--z-max", z_max]
    if bag:
        cmd += ["--bag", bag]
    if name:
        cmd += ["--name", name]

    save = ExecuteProcess(cmd=cmd, output="screen", name="save_map_group")
    return [
        LogInfo(msg="[save_map] 模式：3d（保存当前 FAST-LIO 建图会话的完整地图组）"),
        LogInfo(msg="[save_map] 只会结束录制器；"
                    "建图会话与后台定位都不动（关闭会话请用 manda map stop）"),
        save,
    ]


def _dispatch(context, *args, **kwargs):
    mode = LaunchConfiguration("mapping_mode").perform(context).strip().lower()
    if mode in ("3d", "3"):
        return _save_3d(context, *args, **kwargs)
    return _save_2d(context, *args, **kwargs)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "mapping_mode", default_value="2d",
            description="2d=map_saver_cli 存 /map（原行为）；"
                        "3d=保存当前 FAST-LIO 会话的完整三维地图组"),
        DeclareLaunchArgument(
            "bag_dir", default_value="",
            description="3d：指定会话 bag 目录（空=用当前会话指针）"),
        DeclareLaunchArgument(
            "name", default_value="",
            description="3d：地图组名（空=按 bag 目录名+时间自动命名）"),
        DeclareLaunchArgument("z_min", default_value="0.05",
                             description="3d：碰撞高度下界（相对车体，米）"),
        DeclareLaunchArgument("z_max", default_value="0.50",
                             description="3d：碰撞高度上界（相对车体，米）"
                                         "★ 需按实测整车最高点收敛"),
        OpaqueFunction(function=_dispatch),
    ])

 
