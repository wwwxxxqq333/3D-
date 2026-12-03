#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""轮式可执行性 + 三维体积碰撞 的合成测试。

场景尺寸全部显式给出；车体高度/离地间隙用**明确标注为假设值**的参数，
仅用于验证检查器本身工作正常，不得写入生产参数。
"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
import wheel_feasibility as wf


def arc(points=400, radius=0.5, length=3.0, start=(0.0, 0.0), z=0.0):
    """半径 radius 的圆弧，弧长 length。"""
    dtheta = length / radius
    th = np.linspace(0.0, dtheta, points)
    x = start[0] + radius * np.sin(th)
    y = start[1] + radius * (1.0 - np.cos(th))
    return np.column_stack((x, y, np.full(points, z)))


def straight(points=200, length=3.0, z=0.0):
    x = np.linspace(0.0, length, points)
    return np.column_stack((x, np.zeros(points), np.full(points, z)))


def edge_points(traj, half_len, half_wid, z_from, z_to, n=4000, seed=0):
    """在沿轨迹的**边界内部**撒点，用来验证体积检查能抓到碰撞。"""
    rng = np.random.default_rng(seed)
    out = []
    for i in range(0, len(traj) - 1):
        p = traj[i]
        nx = traj[i + 1, 0] - p[0]
        ny = traj[i + 1, 1] - p[1]
        n = math.hypot(nx, ny)
        if n < 1e-9:
            continue
        c, s = nx / n, ny / n
        for _ in range(max(1, n // 100)):
            bx = rng.uniform(-half_len, half_len)
            by = rng.uniform(-half_wid, half_wid)
            tz = rng.uniform(z_from, z_to)
            out.append([p[0] + c * bx - s * by, p[1] + s * bx + c * by, p[2] + tz])
    return np.asarray(out, dtype=np.float64)


def main():
    res = {}

    # ---------- 1. 曲率 ----------
    cases = [('直线', straight(), True),
             ('R=0.60 圆弧（可执行）', arc(radius=0.60), True),
             ('R=0.50 圆弧（临界，允许任一）', arc(radius=0.50), None),
             ('R=0.45 圆弧（<R_min）', arc(radius=0.45), False),
             ('R=0.30 圆弧（明显不可执行）', arc(radius=0.30), False)]
    print('=== 曲率检查 ===')
    for name, traj, expect_ok in cases:
        ok, v, _ = wf.check_kinematics(traj)
        if expect_ok is None:
            verdict = '临界（R≈R_min，wz 需求 = %.3f vs 上限 %.2f）' % (
                v['max_abs_wz_needed'], v['wz_limit'])
        else:
            verdict = 'OK' if ok == expect_ok else '与预期不符!'
        print('  %-26s min_R=%6.3f m 半径违规=%4d (%.1f%%) wz违规=%d wz需求=%.3f  ⇒ %s  [%s]'
              % (name, v['min_radius_m'], v['radius_violations'],
                 100 * v['radius_violation_ratio'], v['wz_violations'],
                 v['max_abs_wz_needed'], '可执行' if ok else '拒绝', verdict))
        res[name] = {'ok': ok, 'expect': expect_ok, 'metrics': v}

    # ---------- 2. 单点速度空间（SCAN 默认输出）----------
    print('\n=== 单点速度空间 ===')
    cmds = [(0.75, 0.0, 0.0), (0.20, 0.0, 0.40), (0.10, 0.05, 0.20),
            (0.20, 0.35, 0.0), (-0.05, 0.0, 0.0), (0.15, 0.0, 0.20)]
    for vx, vy, wz in cmds:
        ok, why = wf.check_scalar_cmd(vx, vy, wz)
        print('  (vx=%.2f, vy=%.2f, wz=%.2f) ⇒ %-6s %s'
              % (vx, vy, wz, '可执行' if ok else '拒绝', '; '.join(why)))
        res['cmd_%.2f_%.2f_%.2f' % (vx, vy, wz)] = {'ok': ok, 'why': why}

    # ---------- 3. 三维体积碰撞 ----------
    # 假设值仅用于验证检查器：车高 0.60 m，离地 0.05 m
    CLR, HGT = 0.05, 0.60
    print('\n=== 体积碰撞（假设车高 %.2f m、离地 %.2f m，仅验证检查器）==='
          % (HGT, CLR))
    tr = straight(length=3.0)
    scenes = {
        '低矮障碍 h=0.10': edge_points(tr, 0.365, 0.25, 0.05, 0.15, n=2000),
        '悬空障碍 h=0.35': edge_points(tr, 0.365, 0.25, 0.30, 0.40, n=2000),
        '高处结构 h=1.20（应不碰）': edge_points(tr, 0.365, 0.25, 1.10, 1.30, n=2000),
        '贴地 0.02（低于离地间隙）': edge_points(tr, 0.365, 0.25, 0.00, 0.03, n=2000),
        '车体角点处障碍': edge_points(tr, 0.365, 0.25, 0.05, 0.55, n=2000),
    }
    for name, pts in scenes.items():
        r = wf.check_volume_collision(tr, pts, clearance=CLR, height=HGT)
        print('  %-26s ⇒ %-4s 碰撞位姿=%3d  最低障碍距地=%s'
              % (name, r['status'], r['colliding_poses'],
                 ('%.3f' % r['min_obstacle_above_ground_m'])
                 if r['min_obstacle_above_ground_m'] is not None else 'n/a'))
        res['vol_' + name] = {k: r[k] for k in
                              ('status', 'colliding_poses',
                               'min_obstacle_above_ground_m')}

    # ---------- 4. 未标定参数时必须 INCOMPLETE ----------
    r = wf.check_volume_collision(tr, scenes['低矮障碍 h=0.10'])
    print('\n=== 未提供车高/离地间隙 ===')
    print('  ⇒ %s（%s）' % (r['status'], r['reason']))
    res['uncalibrated'] = r

    # ---------- 5. 转弯扫掠（车体角点）----------
    # 做法：在某一确定位姿上，把障碍点精确放到车体系 (bx,by)，验证盒体对角点的处理。
    print('\n=== 转弯扫掠角点（把点放到车体系指定位置）===')
    tr = arc(radius=0.60, length=math.pi / 2 * 0.60)
    i = len(tr) // 3
    x, y, z = tr[i]
    yaw = math.atan2(tr[i + 1, 1] - y, tr[i + 1, 0] - x)
    c, s = math.cos(yaw), math.sin(yaw)
    corner_cases = {
        '角点内侧 (0.360,0.249) 应碰': (0.360, 0.249, 'FAIL'),
        '长边外 0.260（单帧不碰但扫掠会碰）': (0.360, 0.260, 'FAIL'),
        '后端中点 (-0.364,0.000) 应碰': (-0.364, 0.000, 'FAIL'),
        '长边外 0.255 在原点附近（单帧与扫掠都不碰）': (0.000, 0.255, 'PASS'),
    }
    for name, (bx, by, expect) in corner_cases.items():
        wx = x + c * bx - s * by
        wy = y + s * bx + c * by
        pts = np.array([[wx, wy, z + 0.20]])
        r = wf.check_volume_collision(tr, pts, clearance=CLR, height=HGT)
        got = 'FAIL' if r['colliding_poses'] else 'PASS'
        print('  %-30s ⇒ %-4s 碰撞位姿=%d  [%s]'
              % (name, got, r['colliding_poses'],
                 'OK' if got == expect else '与预期不符!'))
        res['corner_' + name] = {'got': got, 'expect': expect,
                                 'colliding': r['colliding_poses']}

    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out',
                       'wheel_feasibility.json')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', encoding='utf-8') as fh:
        json.dump(res, fh, ensure_ascii=False, indent=2, default=str)
    print('\n结果已写 %s' % out)


if __name__ == '__main__':
    main()
