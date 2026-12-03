#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""wheel_feasibility —— 轮式可执行性 + 三维体积碰撞检查（离线、只读、不下发速度）。

定位：**后置保护**。它只能"拒绝坏轨迹"，不能把"拒绝"当成"已实现三维局部规划"。

从生产配置读取的硬约束（与本轮审计一致）：
  最小转弯半径 R_min = 0.50 m      （车体中心，三处同值）
  前进上限   v_max  = 0.20 m/s
  倒车上限   v_min  = 0.05 m/s，但 allow_reverse = false ⇒ 本检查要求 vx >= 0
  角速度上限 wz_max = 0.40 rad/s （= v_max / R_min）
  加速度     a_lin  = 0.20 m/s²，a_ang = 0.30 rad/s²
  足迹       0.73 m × 0.50 m（base 系 ±0.365 / ±0.25）

本车三个运动模式的速度空间是**互斥**的：
  0x01 阿克曼 ：只有 vx，且 |wz| <= |vx| / R_min
  0x02 蟹行   ：vx + vy，wz 必须为 0
  0x04 原地转 ：只有 wz
所以任何同时含 vy≠0 与 wz≠0 的指令都无解 —— 本检查直接判不可执行，
不做"把 vy 清零 / 裁剪 wz / 临时切模式"的假可通过。

三维体积碰撞：
  车体高度与离地间隙**未现场实测**时，本检查返回 INCOMPLETE（不是 PASS）。
  只有显式给出 --height / --clearance 才给出 PASS/FAIL，且参数来源会在报告里标注。
"""
import argparse
import json
import math
import sys

import numpy as np

# ---- 生产配置中的硬约束（param_manda.yaml / manda_param.yaml） ----
R_MIN = 0.50
V_MAX = 0.20
WZ_MAX = 0.40
A_LIN = 0.20
A_ANG = 0.30
HALF_LEN = 0.365
HALF_WID = 0.250


# ============================================================
# 1. 胶囊（双圆柱）覆盖性核算
# ============================================================
def capsule_coverage(radius, offset, half_len=HALF_LEN, half_wid=HALF_WID):
    """判断两圆胶囊（圆心 ±offset，半径 radius）是否包住矩形足迹。

    矩形 4 角 = (±half_len, ±half_wid)；最近圆心在 (±offset, 0)。
    另需检查长边中点 (0, ±half_wid)。
    """
    probes = {
        'corner_FL': (half_len, half_wid),
        'corner_FR': (half_len, -half_wid),
        'corner_RL': (-half_len, half_wid),
        'corner_RR': (-half_len, -half_wid),
        'side_mid_L': (0.0, half_wid),
        'side_mid_R': (0.0, -half_wid),
    }
    worst = 0.0
    detail = {}
    for name, (x, y) in probes.items():
        d = min(math.hypot(x - offset, y), math.hypot(x + offset, y))
        detail[name] = round(d, 4)
        worst = max(worst, d)
    return worst <= radius, worst, detail


def minimal_capsule(half_len=HALF_LEN, half_wid=HALF_WID):
    """最小包住矩形的两圆胶囊解析解：offset = half_len/2, r = hypot(offset, half_wid)。"""
    offset = half_len / 2.0
    radius = math.hypot(offset, half_wid)
    return radius, offset


# ============================================================
# 2. 轮式可执行性
# ============================================================
def resample(traj, ds=0.05):
    """按水平弧长重采样。traj: (N,3) 世界系。"""
    traj = np.asarray(traj, dtype=np.float64)
    if len(traj) < 2:
        return traj
    d = np.hypot(np.diff(traj[:, 0]), np.diff(traj[:, 1]))
    s = np.concatenate([[0.0], np.cumsum(d)])
    total = s[-1]
    if total <= 1e-9:
        return traj
    n = max(int(total / ds) + 1, 2)
    sq = np.linspace(0.0, total, n)
    out = np.empty((n, 3))
    for k in range(3):
        out[:, k] = np.interp(sq, s, traj[:, k])
    return out


def heading_and_curvature(traj):
    """返回 (yaw[], kappa[], s[])。kappa 用三点外接圆，符号按左转为正。"""
    p = traj[:, :2]
    d = np.diff(p, axis=0)
    seg = np.hypot(d[:, 0], d[:, 1])
    yaw = np.arctan2(d[:, 1], d[:, 0])
    s = np.concatenate([[0.0], np.cumsum(seg)])
    kappa = np.zeros(len(traj))
    for i in range(1, len(traj) - 1):
        a = p[i] - p[i - 1]
        b = p[i + 1] - p[i]
        la, lb = np.hypot(*a), np.hypot(*b)
        if la < 1e-9 or lb < 1e-9:
            continue
        cross = a[0] * b[1] - a[1] * b[0]
        dot = float(a @ b)
        dtheta = math.atan2(cross, dot)
        kappa[i] = dtheta / (0.5 * (la + lb))
    kappa[0] = kappa[1] if len(kappa) > 1 else 0.0
    kappa[-1] = kappa[-2] if len(kappa) > 1 else 0.0
    # yaw 展开便于检查连续性
    yaw = np.unwrap(yaw)
    return yaw, kappa, s


def check_kinematics(traj, r_min=R_MIN, v_max=V_MAX, a_lin=A_LIN,
                     a_ang=A_ANG, allow_reverse=False, ds=0.05, r_tol=0.01):
    """无时间参数时的保守检查：按 v_max 匀速推时间上界，只看几何可执行性。

    r_tol：折线离散化对曲率半径的系统性低估容差（默认 0.01 m）。
           只用于抵消“圆弧被折线近似后 R 偏小”的数值效应，不是放宽标准。
    """
    t = resample(traj, ds)
    yaw, kappa, s = heading_and_curvature(t)
    k = np.abs(kappa)
    with np.errstate(divide='ignore'):
        radius = np.where(k > 1e-6, 1.0 / np.maximum(k, 1e-9), np.inf)

    viol = {
        'n_samples': int(len(t)),
        'length_m': float(s[-1]) if len(s) else 0.0,
        'min_radius_m': float(np.min(radius)) if len(radius) else float('inf'),
        'r_min': r_min,
        'r_tol': r_tol,
        'radius_violations': int(np.sum(radius < r_min - r_tol)),
        'radius_violation_ratio': float(np.mean(radius < r_min - r_tol)) if len(radius) else 0.0,
        'max_abs_kappa': float(k.max()) if len(k) else 0.0,
        'yaw_jump_max_rad': float(np.abs(np.diff(yaw)).max()) if len(yaw) > 1 else 0.0,
    }
    # 由 R_min 反推该轨迹在 v_max 下允许的最大 |wz|
    wz_needed = np.where(np.isfinite(radius) & (radius > 1e-9), v_max / np.maximum(radius, 1e-9), 0.0)
    viol['max_abs_wz_needed'] = float(wz_needed.max()) if len(wz_needed) else 0.0
    viol['wz_limit'] = WZ_MAX
    viol['wz_violations'] = int(np.sum(wz_needed > WZ_MAX + 1e-9))

    # 阿克曼自洽：|wz| <= |vx| / R_min。无时间参数时用 v_max 评估，等价于
    #   要求 R >= R_min（上面的检查）；这里额外报告"若按 v_max 走，实际会掉速"的比例
    viol['needs_slowdown_ratio'] = float(np.mean(wz_needed > WZ_MAX)) if len(wz_needed) else 0.0

    ok = (viol['radius_violations'] == 0
          and viol['wz_violations'] == 0
          and (allow_reverse or viol['yaw_jump_max_rad'] < math.pi / 2))
    viol['ok'] = bool(ok)
    return ok, viol, t


def check_scalar_cmd(vx, vy, wz, r_min=R_MIN, v_max=V_MAX, allow_reverse=False):
    """对**单个** Twist 做速度空间检查（用于 SCAN 的 closed_loop_controller 输出）。"""
    reasons = []
    if not allow_reverse and vx < -1e-6:
        reasons.append('vx<0 但 allow_reverse=false')
    if abs(vx) > v_max + 1e-9:
        reasons.append('|vx|=%.3f > v_max=%.3f' % (abs(vx), v_max))
    if vy != 0.0 and wz != 0.0:
        reasons.append('vy=%.3f 与 wz=%.3f 同时非零：本车 0x02 要求 wz=0，'
                       '0x01/0x04 要求 vy=0，无任何模式可执行' % (vy, wz))
    if vy != 0.0 and abs(vy) > v_max + 1e-9:
        reasons.append('|vy|=%.3f > 上限' % abs(vy))
    if abs(wz) > WZ_MAX + 1e-9:
        reasons.append('|wz|=%.3f > wz_max=%.3f' % (abs(wz), WZ_MAX))
    # 阿克曼曲率自洽（仅当 vy=0 且 vx!=0 时）
    if vy == 0.0 and abs(vx) > 1e-6 and abs(wz) > 1e-9:
        r = abs(vx) / abs(wz)
        if r < r_min - 1e-9:
            reasons.append('曲率半径 %.3f m < R_min %.2f m（需先掉速或改曲率）' % (r, r_min))
    return (len(reasons) == 0), reasons


# ============================================================
# 3. 三维体积碰撞
# ============================================================
def check_volume_collision(traj, points, corridor_half_len=HALF_LEN,
                           corridor_half_wid=HALF_WID,
                           clearance=None, height=None,
                           z_tol=0.0, max_report=20):
    """在每帧位姿处用车体盒（长×宽×高度带）查询点云。

    clearance / height 为 None 时**不做判定**，返回 status='INCOMPLETE'。
    这是刻意的：车体高度和离地间隙未实测，任何"通过"都无依据。
    """
    t = np.asarray(traj, dtype=np.float64)
    pts = np.asarray(points, dtype=np.float64)
    if clearance is None or height is None:
        return {
            'status': 'INCOMPLETE',
            'reason': '未提供 --clearance 与 --height（车体高度/离地间隙未实测），'
                      '无法给出体积碰撞结论',
            'n_poses': int(len(t)),
            'n_points': int(len(pts)),
        }

    hits = []
    min_ground_gap = float('inf')
    for i, pose in enumerate(t):
        x, y, z = pose
        # 局部窗口加速
        m = ((np.abs(pts[:, 0] - x) < corridor_half_len + 1.0)
             & (np.abs(pts[:, 1] - y) < corridor_half_len + 1.0))
        if not np.any(m):
            continue
        sub = pts[m]
        # 以轨迹的 z 作为该位姿的地面参考高度（PCT 的 z 就是 ground elevation）
        z_lo = z + clearance
        z_hi = z + height
        near = sub[(sub[:, 2] >= z_lo - z_tol) & (sub[:, 2] <= z_hi + z_tol)]
        if near.size == 0:
            continue
        # 转到车体系判断是否在足迹内
        yaw = 0.0
        if i + 1 < len(t):
            yaw = math.atan2(t[i + 1, 1] - y, t[i + 1, 0] - x)
        elif i > 0:
            yaw = math.atan2(y - t[i - 1, 1], x - t[i - 1, 0])
        c, s = math.cos(yaw), math.sin(yaw)
        dx = near[:, 0] - x
        dy = near[:, 1] - y
        bx = c * dx + s * dy
        by = -s * dx + c * dy
        inside = (np.abs(bx) <= corridor_half_len) & (np.abs(by) <= corridor_half_wid)
        cnt = int(inside.sum())
        # 记录该位姿下"足迹内最低障碍距轨线地面"的高度
        if cnt:
            below = near[inside]
            gap = float(below[:, 2].min() - z)
            min_ground_gap = min(min_ground_gap, gap)
            if len(hits) < max_report:
                hits.append({'i': int(i), 'xyz': [float(x), float(y), float(z)],
                             'yaw': float(yaw), 'points_inside': cnt,
                             'lowest_obstacle_above_ground_m': gap})
        else:
            # 记录足迹内所有点里最低的（可能在地面以下或上方）
            gap = float(near[:, 2].min() - z)
            min_ground_gap = min(min_ground_gap, gap)

    status = 'FAIL' if hits else 'PASS'
    return {
        'status': status,
        'n_poses': int(len(t)),
        'n_points': int(len(pts)),
        'box_half_len': corridor_half_len,
        'box_half_wid': corridor_half_wid,
        'z_band_from_path_ground': [clearance, height],
        'z_tol': z_tol,
        'colliding_poses': len(hits),
        'min_obstacle_above_ground_m': (min_ground_gap
                                        if math.isfinite(min_ground_gap) else None),
        'examples': hits,
    }


def main():
    ap = argparse.ArgumentParser(description='轮式可执行性 + 三维体积碰撞（后置保护）')
    ap.add_argument('--traj', help='轨迹 .npy (N,3)，世界系')
    ap.add_argument('--points', help='障碍点云 .npy (M,3)，与轨迹同世界系')
    ap.add_argument('--clearance', type=float, default=None)
    ap.add_argument('--height', type=float, default=None)
    ap.add_argument('--z-tol', type=float, default=0.0)
    ap.add_argument('--calibration-note', default='')
    ap.add_argument('--json-out', default='')
    a = ap.parse_args()

    report = {}

    # --- 胶囊覆盖性（撤回 r=0.26/offset=0.105 的结论）---
    ok026, worst026, detail026 = capsule_coverage(0.26, 0.105)
    rmin, dmin = minimal_capsule()
    okmin, worstmin, _ = capsule_coverage(rmin, dmin)
    report['capsule'] = {
        'footprint_half': [HALF_LEN, HALF_WID],
        'probe_snapshot': {'r=0.26,offset=0.105': {'covered': ok026, 'worst_needed_radius_m': round(worst026, 4)}}
                           ,
        'minimal_covering': {'radius_m': round(rmin, 4), 'offset_m': round(dmin, 4),
                             'covered': okmin, 'worst_needed_radius_m': round(worstmin, 4)},
        'scan_default': {'radius_m': 0.25, 'offset_m': 0.18,
                         'covered': capsule_coverage(0.25, 0.18)[0],
                         'worst_needed_radius_m': round(capsule_coverage(0.25, 0.18)[1], 4)},
        'point_dist_from_centers': detail026,
    }

    if a.traj:
        traj = np.load(a.traj)
        ok, viol, t = check_kinematics(traj)
        report['kinematics'] = viol

        # SCAN 闭环控制器默认参数下的单点速度检查（证明它不是本车可执行的）
        samples = [(0.75, 0.0, 0.0), (0.20, 0.0, 0.40), (0.10, 0.05, 0.20),
                   (0.20, 0.35, 0.0), (-0.05, 0.0, 0.0)]
        report['scan_default_cmds'] = [
            {'cmd': {'vx': vx, 'vy': vy, 'wz': wz},
             'executable': check_scalar_cmd(vx, vy, wz)[0],
             'reasons': check_scalar_cmd(vx, vy, wz)[1]}
            for (vx, vy, wz) in samples
        ]

        if a.points:
            pts = np.load(a.points)
            report['volume'] = check_volume_collision(
                t, pts, clearance=a.clearance, height=a.height, z_tol=a.z_tol)
        else:
            report['volume'] = {'status': 'INCOMPLETE', 'reason': '未提供 --points'}
    else:
        report['kinematics'] = {'status': 'skipped', 'reason': '未提供 --traj'}

    report['note'] = ('后置保护：只能拒绝坏轨迹，不等于已实现三维局部规划。'
                      'calibration=' + (a.calibration_note or '未标注'))

    text = json.dumps(report, ensure_ascii=False, indent=2)
    print(text)
    if a.json_out:
        with open(a.json_out, 'w', encoding='utf-8') as fh:
            fh.write(text)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
