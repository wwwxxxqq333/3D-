#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""末端阶段“禁止再发 NavigateToPose”的源码级回归（2026-12-03）。

现场事故（15:18，航点 1/4）
==========================
  15:18:49  Nav2 在本节点按 XY=0.029 m 主动取消（车速还有 0.077 m/s）
  15:18:51  停稳复测 XY=0.049 m（滑行 ~2 cm）
            旧代码判定“位置仍超差” ⇒ 重新发送 NavigateToPose（最多 2 次）
  15:18:54~ Nav2 反复触发恢复（剩余距离 0.00 → 3.09 → 2.80 m）
            底盘出现 R=0.56 m 的圆弧 —— 肉眼看到的“到点后阿克曼绕圈”
  15:19:21  精修超时取消，才终于进入旋转 / 蟹行

根因是**几何不可行**：剩余 4.9 cm，而 SmacPlannerHybrid 是 DUBIN、
minimum_turning_radius=0.50 m ⇒ 规划必然失败 ⇒ behavior_server 的恢复
动作（后退/转向/等待）把车开离目标，越修越远。

因此本轮把旧的“位置精修”分支**删除**（不是加参数关掉）。
本测试做三件事，防止它被重新引入：

  ① 源码里不得再出现那段日志/标签（说明分支确实删掉了）；
  ② sendNavGoalAndWait 的调用点数量受限（只剩“远距导航”与“过门宽松导航”）
     —— 末端阶段不可能再发目标；
  ③ 末端锁存在：terminal_phase_locked_ 必须在 runWaypointFinalAcceptance 里置位，
     且 sendNavGoalAndWait 开头有 terminalPhaseAllowsNavGoal 硬拦截。

纯静态检查，不启动 ROS、不连真车。
"""

import os
import re

_ROOT = os.path.abspath(os.path.join(
    os.path.dirname(os.path.realpath(__file__)), '..', '..', '..'))
SRC = os.path.join(
    _ROOT, 'src', 'waypoint_action_publisher', 'src',
    'json_nav_action_publisher.cpp')
HPP = os.path.join(
    _ROOT, 'src', 'waypoint_action_publisher', 'include',
    'waypoint_action_publisher', 'terminal_precision.hpp')


def _read(path):
    with open(path, encoding='utf-8') as f:
        return f.read()


# ================================================================
# 一、旧的“位置精修”分支必须已删除
# ================================================================

def test_position_refine_branch_is_gone():
    src = _read(SRC)
    assert '重新发送导航目标收敛位置' not in src, (
        '旧的位置精修分支又被加回来了：它就是 15:18 那次“到点后绕圈”的源头')
    assert '(位置精修)' not in src, (
        '仍存在向 Nav2 发送“位置精修”目标的代码路径')


def test_no_refine_loop_left():
    """删除后不应残留“精修次数”循环体特征。"""
    src = _read(SRC)
    assert 'refine_attempt' not in src, '位置精修的 sendNavGoalAndWait 调用残留'
    assert '位置精修 %d/%d' not in src, '位置精修的重试日志残留'


# ================================================================
# 二、sendNavGoalAndWait 只允许出现在“末端之前”的两处
# ================================================================

def test_nav_goal_call_sites_are_limited_to_far_navigation():
    src = _read(SRC)
    # 定义 1 处 + 调用 2 处（远距导航 / 过门宽松导航）
    n = len(re.findall(r'sendNavGoalAndWait\s*\(', src))
    assert n == 3, (
        'sendNavGoalAndWait 出现 %d 次（期望 3：定义 + 远距导航 + 过门）；'
        '末端阶段不允许再发 NavigateToPose' % n)


def test_lenient_gate_navigation_still_exists():
    """过门点是中间点，不是航点末端；它的宽松导航必须保留（远程阿克曼）。"""
    src = _read(SRC)
    assert 'navigateToPoseLenient' in src
    assert '/*terminal_stop_at_xy=*/false' in src, (
        '过门导航不应启用 XY≤3cm 的末端接管')


# ================================================================
# 三、末端阶段硬锁
# ================================================================

def test_terminal_phase_lock_exists():
    src = _read(SRC)
    assert 'bool terminal_phase_locked_ = false;' in src, '缺少末端阶段锁成员'
    # 进入末端状态机必须置位
    assert re.search(
        r'bool runWaypointFinalAcceptance\([\s\S]{0,1200}?terminal_phase_locked_ = true;',
        src), 'runWaypointFinalAcceptance 未置位 terminal_phase_locked_'
    # 发起导航前必须检查
    assert re.search(
        r'NavAttempt sendNavGoalAndWait\([\s\S]{0,1200}?'
        r'terminalPhaseAllowsNavGoal\(terminal_phase_locked_\)',
        src), 'sendNavGoalAndWait 缺少末端锁硬拦截'
    # 每个航点开始时复位
    assert re.search(
        r'bool navigateToPose\([\s\S]{0,900}?terminal_phase_locked_ = false;',
        src), 'navigateToPose 未在每个航点开始时复位末端锁'
    # 航点循环开头也必须复位（过门穿越/离站对齐属于远距导航，
    # 若不复位会被上一条航点留下的锁拒绝）
    assert re.search(
        r'for \(size_t i = 0; i < waypoints_\.size\(\); \+\+i\) '
        r'\{[\s\S]{0,600}?terminal_phase_locked_ = false;', src), (
        '航点循环开头未复位末端锁 ⇒ 过门穿越会被误拒')


def test_pure_logic_locks_nav_goal_in_terminal_phase():
    hpp = _read(HPP)
    assert 'inline bool terminalPhaseAllowsNavGoal' in hpp
    # 纯函数的语义：进入末端阶段即返回 false
    assert re.search(
        r'inline bool terminalPhaseAllowsNavGoal\(bool terminal_phase_entered\)'
        r'\s*\{\s*return !terminal_phase_entered;', hpp), (
        'terminalPhaseAllowsNavGoal 必须“进入末端即禁止发目标”')


def test_terminal_policy_documents_yaw_first():
    hpp = _read(HPP)
    assert 'yaw 优先' in hpp
    # 顺序：yaw 判定必须出现在位置判定之前
    body = hpp[hpp.index('inline TerminalDecision decideTerminalAction'):]
    yaw_at = body.index('ROTATE_YAW')
    crab_at = body.index('CRAB_POSITION')
    assert yaw_at < crab_at, (
        '状态机必须是 yaw 优先：ROTATE_YAW 的分支要写在 CRAB_POSITION 之前')
