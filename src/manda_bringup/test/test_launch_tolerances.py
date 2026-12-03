#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""最终验收阈值“单一来源”回归测试（2026-12-02）。

为什么必须锁这条
================
18:34 现场：协调器按 5 cm 报“成功”（位置误差 0.037 ≤ 0.050），
航点层按 3 cm 复测 3.3 cm ⇒ 差 3 mm ⇒ 多发一次蟹行微调，
恰好撞上 motion_guard 锁存，任务判失败。

根因是 `wheeltec_nav2.launch.py` 里硬编码的
    crab_to_pose.position_tolerance = 0.025
    multimode_leg_executor.position_tolerance = 0.05
覆盖了 multimode.yaml 的 0.015 / 0.03 —— 同一目标出现两套验收口径。

本测试直接读**将被部署的文件**（launch + yaml），断言：
  · 最终验收只有 3 cm / 3°；
  · 内层停止容差严格小于外层（1.5 cm < 3 cm）；
  · 旧的 5 cm / 5° / 0.08 m / 5.7° 不再出现在任何最终验收位置。
不启动任何节点。
"""

import os
import re

import yaml

_ROOT = os.path.abspath(os.path.join(
    os.path.dirname(os.path.realpath(__file__)), '..', '..', '..'))
NAV_LAUNCH = os.path.join(
    _ROOT, 'src', 'wheeltec_robot_nav2', 'launch', 'wheeltec_nav2.launch.py')
WP_LAUNCH = os.path.join(
    _ROOT, 'src', 'waypoint_action_publisher', 'launch',
    'waypoint_navigator.launch.py')
MULTIMODE_YAML = os.path.join(
    _ROOT, 'src', 'manda_multimode_navigation', 'config', 'multimode.yaml')
PARAM_YAML = os.path.join(
    _ROOT, 'src', 'wheeltec_robot_nav2', 'param', 'wheeltec_params',
    'param_manda.yaml')


def _read(path):
    with open(path, encoding='utf-8') as f:
        return f.read()

# ------------------------------------------------------------ launch
def test_nav_launch_has_no_stale_overrides():
    text = _read(NAV_LAUNCH)
    # 只看**参数赋值**，不看注释（注释里会提到旧值作为背景说明）。
    values = [float(v) for v in re.findall(
        r"'position_tolerance':\s*([0-9.]+)", text)]
    assert values, "launch 里没有 position_tolerance 覆盖"
    assert 0.025 not in values, (
        "wheeltec_nav2.launch.py 仍硬编码 crab_to_pose.position_tolerance=0.025"
        "（应 0.015，与 3cm 外层一致）")
    assert 0.05 not in values, (
        "wheeltec_nav2.launch.py 仍硬编码 leg_executor.position_tolerance=0.05")
    assert min(values) == 0.015, values
    assert max(values) == 0.03, values
    assert 0.03 in values, "协调器外层验收必须是 3cm"

    # 朝向验收必须显式 3°
    yaw_vals = [float(v) for v in re.findall(
        r"'yaw_tolerance_deg':\s*([0-9.]+)", text)]
    assert yaw_vals == [3.0], yaw_vals


def test_waypoint_launch_defaults_are_3cm_3deg():
    text = _read(WP_LAUNCH)
    assert re.search(r'"position_tolerance_m",\s*default_value="0\.03"', text), \
        "航点位置验收默认值必须是 0.03"
    assert re.search(r'"yaw_tolerance_rad",\s*default_value="0\.05236"', text), \
        "航点朝向验收默认值必须是 3°(0.05236)"
    assert re.search(r'"near_crab_pos_tol_m",\s*default_value="0\.03"', text), \
        "近距位置容差默认值必须是 0.03"
    # 逐项确认旧值不再作为默认值（near_takeover_xy_ready_m=0.10
    # 是“已到位、仅差朝向”的接管包络，不是最终验收阈值，不在此列）。
    stale = {
        'position_tolerance_m': '0.10',
        'yaw_tolerance_rad': '0.60',
        'near_crab_pos_tol_m': '0.05',
    }
    for arg, old in stale.items():
        pat = r'"%s",\s*default_value="%s"' % (re.escape(arg), re.escape(old))
        assert not re.search(pat, text), \
            "航点 launch 仍把旧值 %s 作为 %s 默认值" % (old, arg)
    assert re.search(r'"position_tolerance_m",\s*default_value="0\.10"', text) is None
    assert re.search(r'"yaw_tolerance_rad",\s*default_value="0\.60"', text) is None


# ------------------------------------------------------------ yaml
def test_multimode_yaml_single_tolerance():
    cfg = yaml.safe_load(_read(MULTIMODE_YAML))
    crab = cfg['crab_to_pose']['ros__parameters']
    leg = cfg['multimode_leg_executor']['ros__parameters']
    assert crab['position_tolerance'] == 0.015, crab['position_tolerance']
    assert leg['position_tolerance'] == 0.03, leg['position_tolerance']
    assert leg['yaw_tolerance_deg'] == 3.0, leg['yaw_tolerance_deg']
    # “末段阿克曼放宽到 Nav2 判据”的旧口径必须已删除
    assert 'nav_goal_xy_tolerance' not in leg
    assert 'nav_goal_yaw_tolerance_deg' not in leg


def test_nav2_goal_checker_matches_final_acceptance():
    cfg = yaml.safe_load(_read(PARAM_YAML))
    gc = cfg['controller_server']['ros__parameters']['goal_checker']
    assert gc['xy_goal_tolerance'] == 0.03, gc['xy_goal_tolerance']
    assert abs(gc['yaw_goal_tolerance'] - 0.05236) < 1e-6, \
        gc['yaw_goal_tolerance']
    # Shim 终点旋转必须关闭（终点朝向由安全旋转模块负责）
    fp = cfg['controller_server']['ros__parameters']['FollowPath']
    assert fp['rotate_to_goal_heading'] is False


def test_inner_stop_tolerance_is_half_of_outer():
    cfg = yaml.safe_load(_read(MULTIMODE_YAML))
    inner = cfg['crab_to_pose']['ros__parameters']['position_tolerance']
    outer = cfg['multimode_leg_executor']['ros__parameters'][
        'position_tolerance']
    assert inner < outer, (inner, outer)
    assert abs(inner - outer * 0.5) < 1e-9, (inner, outer)


# ------------------------------------------------------------
# 2026-12-03：临时 TF 断流的同航点重试
# ------------------------------------------------------------
def test_waypoint_launch_declares_terminal_retry_params():
    """重试参数必须可调，且默认值保守（1 次 / 6 s / 0.5 s）。"""
    text = _read(WP_LAUNCH)
    for arg, default in (('terminal_crab_retry_max', '1'),
                         ('terminal_tf_recover_sec', '6.0'),
                         ('terminal_tf_fresh_sec', '0.5')):
        pat = r'"%s",\s*default_value="%s"' % (
            re.escape(arg), re.escape(default))
        assert re.search(pat, text), \
            '航点 launch 缺少 %s（默认 %s）' % (arg, default)
        # 必须真正下发给节点（不只是声明）
        assert '"%s":' % arg in text, \
            '%s 未传给 json_waypoint_navigator' % arg


def test_tf_stale_stop_is_not_relaxed_anywhere():
    """★ 保留 TF 过期立即停车：任何 launch 都不得覆盖 tf_stale_stop_sec。

    要求原文：“保留TF过期立即停车保护，不直接延长运动允许超时时间”。
    这里直接断言两件事：
      ① 导航 launch 不覆盖 crab_to_pose.tf_stale_stop_sec / tf_stall_detect_sec；
      ② multimode.yaml 里仍是 1.0 s。
    """
    nav_text = _read(NAV_LAUNCH)
    for key in ('tf_stale_stop_sec', 'tf_stall_detect_sec'):
        assert "'%s':" % key not in nav_text, (
            "wheeltec_nav2.launch.py 覆盖了 %s —— 这会改变‘TF过期立即停车’，"
            "本轮明确禁止" % key)

    cfg = yaml.safe_load(_read(MULTIMODE_YAML))
    crab = cfg['crab_to_pose']['ros__parameters']
    assert crab['tf_stale_stop_sec'] == 1.0, crab['tf_stale_stop_sec']
    assert crab['tf_stall_detect_sec'] == 1.0, crab['tf_stall_detect_sec']


def test_crab_internal_target_stays_1_5cm():
    """内部蟹行控制目标保持 1.5 cm；3 cm 只是最终验收口径。"""
    cfg = yaml.safe_load(_read(MULTIMODE_YAML))
    assert cfg['crab_to_pose']['ros__parameters']['position_tolerance'] == 0.015
    assert cfg['multimode_leg_executor']['ros__parameters'][
        'position_tolerance'] == 0.03
