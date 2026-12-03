#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
wheeltec_nav2.launch.py — 导航入口（规划/控制/行为树）

    ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py

行为（启动节点图之前先做模式切换与就绪校验）
============================================
1) 自动结束仍在运行的建图（服务 manda-mapping + 手工 launch 的残留）
2) 确保后台定位服务 manda-localization.service 在运行
   - 已在运行 → 直接复用，不重启、不重置坐标
   - 未运行   → 自动启动
3) 校验 map_server 加载的就是 MANDA_MAP_FILE 指向的地图
   （内容 / 分辨率 / 原点，不只是宽高）
4) 等 /scan、/odom_combined、/map、/amcl(active)、map->base_footprint TF
5) 等 /pose_memory/ready=true
   - 若是同一张图、车未移动 → pose_memory 自动恢复上次位姿（READY）
   - 若无法就绪 → 直接失败并提示用 reset_origin / seed / RViz 人工定位
     **绝不自动按 (0,0,0) 兜底**
6) 以上全部通过后才启动导航节点

定位独立于本文件
================
本文件只启动 planner/controller/bt_navigator 等导航节点，不包含底盘、雷达、
EKF、map_server、AMCL、pose_memory。Ctrl+C 只停导航，定位与位姿记录继续运行。

用法
====
    ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py
    ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py enable_waypoint_cycle:=true

显式原点初始化请用（只做一次，不启动导航）:
    ros2 launch manda_bringup reset_origin.launch.py
"""

import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory

_LAUNCH_DIR = os.path.dirname(os.path.realpath(__file__))
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)
from _manda_env import force_domain_actions  # noqa: E402

from launch import LaunchDescription  # noqa: E402
from launch.actions import (  # noqa: E402
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit  # noqa: E402
from launch.conditions import IfCondition  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402
from launch_ros.actions import Node  # noqa: E402


def _manda_env_map(default_path):
    """按 manda.env → shell 环境变量 → 包内默认 的优先级取地图路径。

    ★ 2026-11-11 七轮：systemd 用 EnvironmentFile 加载 manda.env，所以服务里
      地图是对的；但 CLI 直接 `ros2 launch` 时只有 os.environ。
      一旦 shell 里没有（或残留了别的）MANDA_MAP_FILE，launch 就会回退到
      包内 WHEELTEC.yaml（旧的 654x831 整场图），于是与 map_server 实际
      加载的图不一致，门控报「地图内容/分辨率/原点与配置不一致」。
      这里统一以 manda.env 为唯一权威，与 manda_modes.child_env() 保持一致。
    """
    env_file = '/nvme/sunrise/manda_cpy/src/manda_bringup/config/manda.env'
    try:
        with open(env_file, encoding='utf-8') as fh:
            for line in fh:
                line = line.split('#', 1)[0].strip()
                if line.startswith('MANDA_MAP_FILE='):
                    value = line.split('=', 1)[1].strip().strip('"').strip("'")
                    if value and os.path.isfile(value):
                        return value
    except OSError:
        pass
    shell = os.environ.get('MANDA_MAP_FILE', '').strip()
    if shell and os.path.isfile(shell):
        return shell
    return default_path


def _load_yaml(path):
    with open(path, 'r', encoding='utf-8') as stream:
        return yaml.safe_load(stream)


def _load_modes():
    share = get_package_share_directory('manda_bringup')
    python_dir = os.path.join(share, 'python')
    if python_dir not in sys.path:
        sys.path.insert(0, python_dir)
    import manda_modes
    return manda_modes


def _prepare_navigation(context, *args, **kwargs):
    del args, kwargs
    modes = _load_modes()
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    enable_waypoint_cycle = LaunchConfiguration(
        'enable_waypoint_cycle').perform(context)
    enable_multimode = str(LaunchConfiguration(
        'enable_multimode').perform(context)).strip().lower() in (
            '1', 'true', 'yes')
    param_file = LaunchConfiguration('params').perform(context)
    map_file = LaunchConfiguration('map').perform(context)
    strict_3d_gate = LaunchConfiguration('strict_3d_gate').perform(context)
    strict_3d_gate = str(strict_3d_gate).strip().lower() in ('1', 'true', 'yes')

    # ① 停建图 + 停重复导航 + 确保后台定位服务运行
    try:
        modes.switch_to_navigation()
    except Exception as error:
        raise RuntimeError(
            '切换导航模式失败：%s\n'
            '  处理建议: bash /nvme/sunrise/manda_cpy/kill_all.sh 后重试' % error) from error

    # ② 传感器就绪（并检测重复发布者 / 仿真污染）
    ok, reason = modes.wait_topics(90)
    if not ok:
        raise RuntimeError(
            '%s。请检查：\n'
            '  systemctl status %s --no-pager\n'
            '  ros2 run manda_bringup wait_topics --timeout 20\n'
            '  若提示 /scan 有多个发布者，说明同 ROS 域内有 Gazebo 仿真或第二套驱动，'
            '必须先停掉。' % (reason, modes.UNIT_LOCALIZATION))

    # ③ 地图一致性（内容/分辨率/原点）
    ok, detail = modes.verify_map(map_file, 60)
    if not ok:
        raise RuntimeError(
            '运行中的地图与配置不一致：%s\n'
            '  配置: %s\n'
            '  MANDA_MAP_FILE 与 map_server 实际加载的图不同，导航会在错误地图上规划。\n'
            '  换图后的正确处理（会自动重启定位加载新图并重新初始化）：\n'
            '    ros2 launch manda_bringup reset_origin.launch.py\n'
            '  不要用 kill_all.sh 代替初始化——它只重启定位，不会写入新位姿。'
            % (detail, map_file))
    print('[nav] 地图校验: %s' % detail, flush=True)

    # 这里只做校验，绝不重启已在运行的定位：日常启停导航必须复用同一定位实例，
    # 否则每次启动都会丢掉 AMCL 粒子、重新恢复位姿，航点起点会漂移。

    # ④ 生命周期 / TF / 位姿记忆门控（A 阶段：启动前）
    #    全部用 rclpy 探针（wait_ready），不经过 ros2 CLI/daemon：
    #    daemon 的 DDS 参与者在 FastDDS 共享内存端口文件损坏时会初始化失败，
    #    导致 `ros2 lifecycle get /amcl` 超时，把已 ACTIVE 的 AMCL 误判成未就绪
    #    （2026-10-21 导航因此被无辜中止）。探针失败时会明确指出卡在哪一阶段。
    #
    #    ★ 2026-11-11：这里【只】要求定位质量，【不】要求 3D 障碍源。
    #      为什么：代价图节点此时还没被 launch 起来，不可能有点云订阅者，
    #      把 3D 源检查放在这里逻辑上永远不可能通过（上一版的错误）。
    #   3D 源改为在 lifecycle STARTUP 之后由 nav_bringup_gate 校验（C 阶段）。
    #   保护进程提前启动，但在首次全链路健康前保持未武装；这样不会因启动期
    #   costmap 尚未订阅而误停，并能避免导航 ACTIVE 后 waypoint 先于 guard 启动。
    ok, reason = modes.wait_ready(
        90,
        require_pose_quality=strict_3d_gate,
        require_3d_source=False)
    if not ok:
        if '位姿' in reason or 'TF' in reason or 'pose_memory' in reason:
            raise RuntimeError(
                '定位链路未就绪：%s\n'
                '  请选择一种方式初始化后重试：\n'
                '    ① 车在标记原点:   ros2 launch manda_bringup reset_origin.launch.py\n'
                '    ② 车在其他已知位: ros2 run manda_bringup seed_initial_pose '
                '--ros-args -p x:=.. -p y:=.. -p yaw:=..\n'
                '    ③ RViz 里用 2D Pose Estimate 人工给点\n'
                '  本程序不会自动按 (0,0,0) 初始化。\n'
                '  排查: ros2 run manda_bringup wait_ready --timeout 30'
                % reason)
        raise RuntimeError(
            '定位链路未就绪：%s\n'
            '  排查: ros2 run manda_bringup wait_ready --timeout 30\n'
            '  若 FastDDS 反复报 open_and_lock_file failed，执行:\n'
            '    bash /nvme/sunrise/manda_cpy/src/manda_bringup/scripts/'
            'clean_fastrtps_shm.sh\n'
            '    sudo systemctl restart %s' % (reason, modes.UNIT_LOCALIZATION))

    nav2_share = get_package_share_directory('nav2_bringup')

    # autostart 必须为 false，改由 nav_bringup_gate 在「7 个节点都能真实应答
    # get_state」之后再触发 lifecycle STARTUP。
    #
    # 原因：nav2 的 lifecycle_manager 与 7 个 nav2 节点是同时启动的，它只等
    # 服务"出现在图上"就开始 configure，而复核用的 get_state 默认只等 2 秒
    # （nav2_util/lifecycle_service_client.hpp:54）。在本机（6 核 A78AE，同时
    # 还有定位侧 13 个进程）上 2 秒经常不够，于是：
    #   Failed to change state for node: smoother_server.
    #   Exception: .../get_state service client: async_send_request failed.
    #   Failed to bring up all requested nodes. Aborting bringup.
    # 且失败后没有重试，整栈永久停在 inactive/unconfigured —— 代价地图不更新
    # （RViz 看不到膨胀层）、/navigate_to_pose 不存在（点导航车不动）。
    # 2026-10-23 13:48 事故与历史 6 次同类失败都是这个模式。
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'params_file': param_file,
            'use_sim_time': use_sim_time,
            'autostart': 'false',
            'use_composition': 'False',
            'use_respawn': 'False',
        }.items(),
    )

    # 门控：等 7 个节点就绪后调 manage_nodes(STARTUP)，失败自动
    # SHUTDOWN → 重试一次。等超时也会继续 STARTUP（宁可退回旧行为，
    # 也不让门控自己把导航卡死）。
    #
    # ★ C 阶段（2026-11-11）：STARTUP 成功后再校验 3D 障碍源。
    #   不通过则主动 SHUTDOWN 导航栈——这样“导航栈已激活”不再等于“可以动车”，
    #   而是“定位 + 点云障碍输入 + 代价图全部验证过”。
    enable_motion_guard = LaunchConfiguration('enable_motion_guard')
    reseed_ok = False       # --reseed 默认不启用：车被搬动过时旧位姿会害人

    gate_args = ['--timeout', '90', '--retries', '1']
    if strict_3d_gate:
        gate_args.append('--require-3d-source')
    bringup_gate = Node(
        name='nav_bringup_gate',
        package='manda_bringup',
        executable='nav_bringup_gate',
        output='screen',
        arguments=gate_args,
    )

    # ---- 断流保护（2026-11-11 七轮纳入正式流程）----
    # 只在 3D 导航（strict_3d_gate=true）时默认启用：此时 STVL 是实时点云
    # 唯一消费者，而 STVL 在 observation_persistence=0 时会无限复用最后一帧
    # 旧点云且不自报不新鲜 —— 必须由外部监督才能及时撤销运动许可。
    # 单实例由 watchdog 自己的 flock 保证，重复启动会直接退出。
    guard = Node(
        name='motion_guard',
        package='manda_bringup',
        executable='localization_watchdog',
        output='screen',
        arguments=['--watch', '--guard-motion', '--reseed']
        if reseed_ok else ['--watch', '--guard-motion'],
        condition=IfCondition(enable_motion_guard),
    )

    waypoint_cycle = Node(
        name='waypoint_cycle',
        package='nav2_waypoint_cycle',
        executable='nav2_waypoint_cycle',
        condition=IfCondition(enable_waypoint_cycle),
    )

    # ============================================================
    # ★ 2026-12-01：近距离蟹行三件套（/execute_leg + 执行器）
    # ------------------------------------------------------------
    # 为什么要放在导航栈里：
    #   BT 的 MandaNearBranchRouter(route) 现在会对 1m 内的目标调用
    #   /execute_leg。若该动作不存在，route 只能 FAILURE 回退——
    #   于是 RViz 点近处目标仍然走 Smac(DUBIN, R_min=0.50m) 并失败，
    #   "RViz 也能蟹行"这条要求实际落空。
    # 为什么不让它自动发任务：
    #   这里只起**服务端**（协调器 + 横移执行器），不启动任何航点/目标发布者。
    #   它们只在收到 /execute_leg 目标时才动作，静默待命。
    # 为什么默认开启：
    #   它们是纯被动的服务端；不开等于把蟹行能力永久关掉。
    #   需要临时关掉时：enable_multimode:=false。
    # ============================================================
    multimode_params = LaunchConfiguration('multimode_params_file').perform(context)
    multimode_nodes = [
        Node(
            name='crab_to_pose',
            package='manda_multimode_navigation',
            executable='crab_to_pose_node',
            output='screen',
            parameters=[multimode_params, {
                'frame_id': 'map',
                'robot_base_frame': 'base_footprint',
                'require_wheel_ready': False,
                # ★ 2026-12-02：必须与任务层/参数文件统一为 3cm/3°。
                #   这里原来硬编码 0.025 / 0.05，覆盖了 multimode.yaml 的 0.015/0.03，
                #   实测后果（18:34）：协调器按 5cm 报“成功”，航点层按 3cm 复测
                #   3.3cm ⇒ 差 3mm ⇒ 触发一次多余的蟹行微调，恰好撞上锁存。
                #   内层停止容差 = 外层 3cm 的 1/2 = 1.5cm。
                'position_tolerance': 0.015,
            }],
        ),
        Node(
            name='multimode_leg_executor',
            package='manda_multimode_navigation',
            executable='multimode_leg_executor',
            output='screen',
            parameters=[multimode_params, {
                'dry_run': False,
                'allow_crab': True,
                # ★ 受限近距离分支：候选只保留 B（保持朝向）/ C（先转后移）/ R。
                #   这一项同时是**递归的结构性防线**：不生成 ACKERMANN，
                #   协调器就不会去调 /navigate_to_pose（另有代码级硬保护）。
                'near_branch_only': True,                # 阈值与任务层同源，避免"任务层按 3° 选 B、协调器按别的值选 C"
                'crab_preferred_max_dist_m': 1.0,
                'yaw_skip_deg': 3.0,
                # ★ 2026-12-02：最终验收统一 3cm / 3°（与航点任务层一致）。
                #   不允许这里再出现 0.05 / 5.0 之类的旧值。
                'position_tolerance': 0.03,
                'yaw_tolerance_deg': 3.0,
            }],
        ),
    ]

    # 用 IfCondition 包一层，便于 enable_multimode:=false 时完全不起
    multimode_start_actions = [
        LogInfo(msg='[nav] 启动近距离蟹行服务端（/execute_leg 待命，不发任务）'),
        *[node for node in multimode_nodes],
    ] if enable_multimode else []

    def start_runtime_nodes_after_gate(event, _context):
        if event.returncode != 0:
            return [LogInfo(
                msg='[nav] bringup gate failed (%s); waypoint cycle and '
                    'multimode servers were not started' % event.returncode)]
        return [
            LogInfo(msg='[nav] bringup gate passed; starting runtime waypoint nodes'),
            waypoint_cycle,
            LogInfo(msg='[nav] 启动近距离蟹行服务端（/execute_leg 待命，不发任务）'),
            *multimode_start_actions,
        ]

    actions = [
        LogInfo(msg='[nav] 定位已就绪，启动导航（Ctrl+C 只停导航，定位继续运行）'),
        RegisterEventHandler(OnProcessExit(
            target_action=bringup_gate,
            on_exit=start_runtime_nodes_after_gate,
        )),
        guard,
        navigation,
        bringup_gate,
    ]
    return actions


def generate_launch_description():
    wheeltec_nav_dir = get_package_share_directory('wheeltec_nav2')

    cfg_params = _load_yaml(os.path.join(
        get_package_share_directory('turn_on_wheeltec_robot_01'),
        'config', 'wheeltec_param.yaml'))
    car_mode = cfg_params['car_mode']

    map_dir = os.path.join(wheeltec_nav_dir, 'map')
    # 与 save_map.launch.py 的保存目标一致；MANDA_MAP_FILE 优先
    default_map = _manda_env_map(os.path.join(map_dir, 'WHEELTEC.yaml'))

    param_dir = os.path.join(wheeltec_nav_dir, 'param', 'wheeltec_params')
    default_params = os.path.join(param_dir, 'param_%s.yaml' % car_mode)

    # 蟹行三件套参数文件（与 waypoint_navigator.launch.py 同一份，保证阈值同源）
    try:
        default_multimode_params = os.path.join(
            get_package_share_directory('manda_multimode_navigation'),
            'config', 'multimode.yaml')
    except Exception:                                  # noqa: BLE001
        default_multimode_params = ''




    return LaunchDescription([
        # 强制与常驻定位使用同一 ROS_DOMAIN_ID
        *force_domain_actions(),
        DeclareLaunchArgument(
            'map', default_value=default_map,
            description='期望加载的地图 yaml（用于启动前一致性校验）'),
        DeclareLaunchArgument(
            'params', default_value=default_params,
            description='导航与定位共用的参数文件'),
        DeclareLaunchArgument(
            'enable_waypoint_cycle', default_value='false',
            description='启用 RViz 点选航点循环；用 2D Goal Pose 时保持 false'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='仿真时钟开关（实车 false）'),
        DeclareLaunchArgument(
            'start_localization', default_value='false',
            description='兼容旧参数；定位由后台服务管理，内置定位不再启动'),
        DeclareLaunchArgument(
            'strict_3d_gate', default_value='false',
            description=(
                '是否在启动时执行额外的扫描-地图定位质量与 3D 障碍源准入。'
                '默认 false：不以 80% 单项贴合率阻止启动；贴合率仍作为诊断，'
                '明显错误定位、车体压障碍及运行中的链路故障仍由硬门和 motion_guard 拦截。'
                'true=额外启用完整定位质量与 3D 障碍源准入')),
        DeclareLaunchArgument(
            'enable_motion_guard', default_value='true',
            description=(
                '断流保护：点云/scan/轮速/IMU/EKF/AMCL 任一超时就取消全部导航'
                '目标并经 lifecycle_manager_navigation 关闭导航栈（不自动恢复）。'
                '默认 true（3D 导航必需）；排查问题时置 false')),
        DeclareLaunchArgument(
            'enable_multimode', default_value='true',
            description=(
                '启动近距离蟹行服务端（crab_to_pose + multimode_leg_executor，'
                '即使 /execute_leg 待命）。它们是被动服务端，不会自动发任务。'
                '若已用 waypoint_navigator.launch.py 起过同名节点，'
                '这里置 false 以免节点重名')),
        DeclareLaunchArgument(
            'multimode_params_file', default_value=default_multimode_params,
            description='蟹行三件套的参数文件（默认 manda_multimode_navigation/config/multimode.yaml）'),
        OpaqueFunction(function=_prepare_navigation),
    ])
