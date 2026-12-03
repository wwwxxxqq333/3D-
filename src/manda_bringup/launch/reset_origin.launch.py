#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
reset_origin.launch.py — 显式原点初始化（一次性的「我把车放回原点」入口）

    ros2 launch manda_bringup reset_origin.launch.py
    ros2 launch manda_bringup reset_origin.launch.py x:=0.0 y:=0.0 yaw:=0.0
    ros2 launch manda_bringup reset_origin.launch.py x:=-1.03 y:=-0.01 yaw:=-2.339

什么时候用
==========
- 刚建完新图，第一次启用导航
- 车被人为搬动过
- 换了 MANDA_MAP_FILE
（同一张图、车没动过的日常启停**不需要**它，pose_memory 会自动恢复）

它做什么（顺序固定，每步都有硬校验）
====================================
1) 停建图 / 停正在跑的导航 → 确保后台定位服务运行（未运行则自动启动）
2) 等 /scan、/odom_combined、/map 就绪
3) 校验 map_server 加载的地图与 MANDA_MAP_FILE 一致（内容/分辨率/原点）
4) 等 /amcl 进入 active
5) 调用 pose_memory 的 /pose_memory/prepare_reset_origin：
   - 丢弃内存中的旧位姿记录
   - 撤销旧的 READY 状态
   - 禁止自动恢复旧记录
   （因此本次初始化一定覆盖旧位姿记忆，不会与自动恢复竞争）
6) 发布**一次**初始位姿（默认 (0,0,0)，可用 x/y/yaw 指定）
7) 等新的 AMCL 结果连续通过质量检查 → /pose_memory/ready=true
   → pose_memory 才把新位姿写入 last_pose.json
8) 成功则退出（后台定位保持运行）；失败则报错并以非零码退出

不会做的事
==========
- 不修改地图原点、静态 TF 或轮式里程计来「凑零」
- 不启动导航（初始化完成后自己起导航）
- 不发送任何运动指令
"""

import json
import os
import sys
import time

from ament_index_python.packages import get_package_share_directory

_LAUNCH_DIR = os.path.dirname(os.path.realpath(__file__))
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)

# _manda_env.py 由 wheeltec_nav2 提供（两处共享同一份域配置逻辑）
_NAV_LAUNCH_DIR = os.path.join(
    get_package_share_directory('wheeltec_nav2'), 'launch')
if _NAV_LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _NAV_LAUNCH_DIR)
from _manda_env import force_domain_actions  # noqa: E402

from launch import LaunchDescription  # noqa: E402
from launch.actions import (  # noqa: E402
    DeclareLaunchArgument, LogInfo, OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration  # noqa: E402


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


def _load_modes():
    share = get_package_share_directory('manda_bringup')
    python_dir = os.path.join(share, 'python')
    if python_dir not in sys.path:
        sys.path.insert(0, python_dir)
    import manda_modes
    return manda_modes


def _saved_pose_path():
    workspace = os.environ.get('WORKSPACE', '/nvme/sunrise/manda_cpy')
    return os.path.join(workspace, 'runtime', 'pose_memory', 'last_pose.json')


def _read_saved_pose(path):
    """读取 pose_memory 已落盘的最新记录，返回 (record, mtime)。"""
    try:
        mtime = os.path.getmtime(path)
        with open(path, encoding='utf-8') as stream:
            wrapper = json.load(stream)
        record = wrapper['record']
        if not isinstance(record, dict):
            raise ValueError('record 不是对象')
        for key in ('x', 'y', 'yaw'):
            if not isinstance(record.get(key), (int, float)):
                raise ValueError('record.%s 缺失' % key)
        return record, mtime
    except (OSError, ValueError, KeyError, TypeError, json.JSONDecodeError) as error:
        print('[reset-origin] 读取位姿记忆失败: %s (%s)' % (path, error), flush=True)
        return None, 0.0


def _run_reset(context, *args, **kwargs):
    del args, kwargs
    modes = _load_modes()
    started = time.time()

    raw_x = LaunchConfiguration('x').perform(context).strip()
    raw_y = LaunchConfiguration('y').perform(context).strip()
    raw_yaw = LaunchConfiguration('yaw').perform(context).strip()
    from_map_start = LaunchConfiguration('from_map_start').perform(
        context).strip().lower() in ('1', 'true', 'yes')
    timeout = int(float(LaunchConfiguration('timeout').perform(context)))
    map_file = LaunchConfiguration('map').perform(context)

    # ==================================================================
    # 初始位姿来源校验（与 manda init 共用同一实现）
    # ------------------------------------------------------------------
    # ★ 2026-11-11 九轮：这段以前只在 `manda init` 里有，直接 launch
    #   本文件会绕过它、按默认 (0,0,0) 发初始位姿。现在两个入口同源。
    #   x/y/yaw 的默认值改成空串：空 = 用户没给，不再等价于"给 0"。
    # ==================================================================
    try:
        import manda_modes as _mm
    except Exception as error:  # noqa: BLE001
        raise RuntimeError('无法导入 manda_modes（%s）；'
                           '检查 install/manda_bringup/share/manda_bringup/python'
                           % error) from error

    choice = _mm.resolve_initial_pose(
        map_yaml=map_file,
        x=(float(raw_x) if raw_x else None),
        y=(float(raw_y) if raw_y else None),
        yaw=(float(raw_yaw) if raw_yaw else None),
        from_map_start=from_map_start,
        log=lambda m='': print('[reset-origin] %s' % m, flush=True))

    if choice['action'] == 'noop':
        for line in choice['why']:
            print('[reset-origin] %s' % line, flush=True)
        print('[reset-origin] ✅ 本次不需要初始化（未发送任何位姿）', flush=True)
        return [LogInfo(msg='[reset-origin] 跳过：已有可信位姿记忆')]
    if choice['action'] == 'refuse':
        raise RuntimeError('\n'.join('[reset-origin] %s' % line
                                    for line in choice['why']))

    for line in choice['why']:
        print('[reset-origin] %s' % line, flush=True)
    x = float(choice['x'])
    y = float(choice['y'])
    yaw = float(choice['yaw'])

    print('[reset-origin] 目标位姿: x=%.3f y=%.3f yaw=%.3f rad (%.1f°)'
          % (x, y, yaw, yaw * 57.2957795), flush=True)

    # ① 模式切换：停建图/重复导航，确保后台定位在跑
    try:
        modes.switch_to_navigation()
    except Exception as error:
        raise RuntimeError('准备定位环境失败：%s' % error) from error

    # ② 传感器（并检测重复发布者 / 仿真污染）
    ok, reason = modes.wait_topics(90)
    if not ok:
        raise RuntimeError(
            '%s，无法初始化位姿。\n'
            '  检查: systemctl status %s --no-pager\n'
            '        ros2 run manda_bringup wait_topics --timeout 20'
            % (reason, modes.UNIT_LOCALIZATION))

    # ③ 地图一致性
    #    换图后 map_server 可能仍持有旧地图（例如只改了 MANDA_MAP_FILE）。
    #    这里自动重启一次后台定位让它重新加载新图，不需要手工估算等待时间。
    ok, detail = modes.verify_map(map_file, 60)
    if not ok:
        if not os.path.isfile(map_file):
            raise RuntimeError(
                '配置的地图文件不存在：%s\n'
                '  请检查 src/manda_bringup/config/manda.env 的 MANDA_MAP_FILE，'
                '或从 runtime/maps 恢复备份。' % map_file)
        print('[reset-origin] 运行中的地图与配置不一致：%s' % detail, flush=True)
        print('[reset-origin] 自动重启后台定位以加载新地图（只重启这一次）…',
              flush=True)
        try:
            modes.restart_localization(timeout=120)
        except Exception as error:
            raise RuntimeError(
                '重启后台定位失败，新地图无法加载：%s\n'
                '  排查: sudo systemctl status %s --no-pager'
                % (error, modes.UNIT_LOCALIZATION)) from error
        ok, reason = modes.wait_topics(90)
        if not ok:
            raise RuntimeError(
                '重启定位后传感器话题仍无数据：%s\n'
                '  排查: ros2 run manda_bringup wait_topics --timeout 20'
                % reason)
        ok, detail = modes.verify_map(map_file, 60)
        if not ok:
            raise RuntimeError(
                '重启定位后地图仍不一致：%s\n'
                '  配置: %s\n'
                '  请确认 save_map 确实写入了该文件，且 MANDA_MAP_FILE 指向正确。'
                % (detail, map_file))
    print('[reset-origin] 地图校验通过: %s' % detail, flush=True)

    # ④ 生命周期门控（rclpy 探针，不经过 ros2 CLI/daemon）
    #    这里只要 map_server/amcl ACTIVE。
    #    **必须跳过 TF**：换新图后位姿记忆会因地图指纹变化而拒绝恢复，
    #    此时 AMCL 还没有任何位姿，map->base_footprint 必然不存在。
    #    要求它存在等于“先要有位姿才能给位姿”，会把自己拦住。
    #    播种之后由第 ⑦ 步的 wait_ready() 完整确认 TF 已经出现。
    ok, reason = modes.wait_ready(90, skip_pose_memory=True, skip_tf=True)
    if not ok:
        raise RuntimeError(
            '%s，无法初始化位姿。\n'
            '  排查: ros2 run manda_bringup wait_ready --timeout 30 '
            '--skip-pose-memory --skip-tf\n'
            '  若 FastDDS 反复报 open_and_lock_file failed:\n'
            '    bash src/manda_bringup/scripts/clean_fastrtps_shm.sh\n'
            '    sudo systemctl restart %s' % (reason, modes.UNIT_LOCALIZATION))

    # ⑤⑥⑦ 让 pose_memory 丢弃旧记录 → 发布初值 → 等新结果通过检查
    rc, output = modes.run_seed(x, y, yaw, timeout=timeout, force=True, reset=True)
    for line in output.strip().splitlines():
        print('  ' + line, flush=True)
    if rc != 0:
        raise RuntimeError(
            '原点初始化失败（seed_initial_pose exit=%d）。\n'
            '  pose_memory 仍处于未就绪状态，没有写入新位姿。\n'
            '  常见原因：/scan 无数据、车不在该位姿附近、地图与现场不匹配。\n'
            '  排查: bash /nvme/sunrise/manda_cpy/src/manda_bringup/scripts/check_ros.sh'
            % rc)

    # 最终就绪门控必须用 rclpy 直连（wait_ready）：
    # /pose_memory/status 是 TRANSIENT_LOCAL 话题，`ros2 topic echo --once`
    # 可能一订阅就拿到上一帧 WAIT_VALID_LOCALIZATION，造成“刚成功就报失败”。
    # 新图首次播种时 AMCL 要从零收敛，给足 90s。
    ok, reason = modes.wait_ready(90)
    if not ok:
        raise RuntimeError(
            '初始化后最终就绪检查未通过：%s\n'
            '  排查: ros2 run manda_bringup wait_ready --timeout 30' % reason)

    # 硬证据：新位姿必须真的写进了磁盘，而且与本次指定的位姿一致。
    # 只看 READY 不够：旧的 last_pose.json 也可能让状态短暂显示 READY。
    path = _saved_pose_path()
    record, mtime = _read_saved_pose(path)
    if record is None:
        raise RuntimeError(
            '定位已 READY，但读不到新位姿文件：%s\n'
            '  请检查 pose_memory 是否正常（systemctl status %s）'
            % (path, modes.UNIT_LOCALIZATION))
    if mtime < started - 5.0:
        raise RuntimeError(
            '位姿文件没有被本次初始化重新写入（mtime=%s，早于本次启动）\n'
            '  文件: %s\n'
            '  说明旧记录可能仍在生效，请重试或执行 kill_all.sh 后重试。'
            % (time.strftime('%F %T', time.localtime(mtime)), path))

    dx = float(record['x']) - x
    dy = float(record['y']) - y
    distance = (dx * dx + dy * dy) ** 0.5
    dyaw = abs((float(record['yaw']) - yaw + 3.141592653589793)
               % 6.283185307179586 - 3.141592653589793)
    # AMCL 会在一开始用激光把初值修正到最佳匹配，几十厘米的偏移是正常的；
    # 超过 1.5m/86° 才说明放错位置或地图不对，直接判定失败。
    if distance > 1.5 or dyaw > 1.5:
        raise RuntimeError(
            '新位姿虽已保存，但与本次指定值偏差过大，不宣布成功：\n'
            '  指定: x=%.3f y=%.3f yaw=%.1f°\n'
            '  实际: x=%.3f y=%.3f yaw=%.1f°\n'
            '  车是否停在标记起点并对齐车头？地图是否是当前场地？'
            % (x, y, yaw * 57.2957795, record['x'], record['y'],
               float(record['yaw']) * 57.2957795))
    if distance > 0.5 or dyaw > 0.5:
        print('[reset-origin] ⚠️  AMCL 收敛位姿与指定值相差 %.2fm / %.1f°，'
              '请确认车确实停在标记起点。'
              % (distance, dyaw * 57.2957795), flush=True)

    print('[reset-origin] ✅ 初始化完成、定位就绪、新位姿已保存', flush=True)
    print('[reset-origin]    位姿: x=%.3f y=%.3f yaw=%.1f°'
          % (record['x'], record['y'], float(record['yaw']) * 57.2957795),
          flush=True)
    print('[reset-origin]    文件: %s' % path, flush=True)
    print('[reset-origin]    后台定位继续运行，日常启停导航不需要再初始化。', flush=True)
    print('[reset-origin]    现在可以启动导航：', flush=True)
    print('[reset-origin]    ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py', flush=True)
    return [LogInfo(msg='[reset-origin] 完成')]


def generate_launch_description():
    default_map = _manda_env_map(os.path.join(
        get_package_share_directory('wheeltec_nav2'), 'map', 'WHEELTEC.yaml'))

    return LaunchDescription([
        *force_domain_actions(),
        # ★ 默认空串：空 = "用户没给"，不再等价于"给 0"。
        #   一个都不给时由 manda_modes.resolve_initial_pose 决定：
        #   有可信记忆 → 跳过；否则 → 拒绝并列出可选做法。
        DeclareLaunchArgument('x', default_value='',
                              description='原点在地图中的 x（米）。不给则自动判断'),
        DeclareLaunchArgument('y', default_value='',
                              description='原点在地图中的 y（米）。不给则自动判断'),
        DeclareLaunchArgument('yaw', default_value='',
                              description='原点处车头朝向（弧度，0=地图 +x）'),
        DeclareLaunchArgument('from_map_start', default_value='false',
                              description='用地图组元数据记录的建图起始位姿。'
                                          '★ 表示"采集开始时车在哪"，只有确认车'
                                          '停在建图起点时才可用'),
        DeclareLaunchArgument('timeout', default_value='90',
                              description='等待 AMCL 认可新位姿的上限（秒）'),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='用于一致性校验的地图 yaml'),
        OpaqueFunction(function=_run_reset),
    ])
