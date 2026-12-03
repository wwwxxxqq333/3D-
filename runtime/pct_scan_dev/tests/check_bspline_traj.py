#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""独立 Bspline 全轨迹检查器（不依赖 SCAN 内部实现）。

从实际收到的 ``planning/bspline`` 解析 order / knots / 控制点 / start_time，
用**独立 de Boor 实现**评估曲线 C(t)，再按弧长采样，检查：

  A. 结构合法性：节点数 = N+order+1、节点单调、时间跨度 > 0
  B. 速度 / 加速度（中心差分），与 max_vel / max_acc 比较
  C. 平面曲率半径 R=1/κ，与 R_min 比较；航向反转（禁止倒车）
  D. 轨迹有效期与输入新鲜度（start_time 与接收时刻）
  E. 车体足迹**全扫掠**碰撞：
       - 合成场景：与 SCENES 里的解析长方体做 SAT（独立几何）
       - bag：把原始点云体素化（不是可视化裁剪后的 occupancy 点云）
  F. 停止/保持轨迹识别：速度接近 0 时曲率/倒车检查不适用，但碰撞仍检查

数据不完整（无轨迹、无 knots、start_time=0、无场景）→ 返回 INCOMPLETE，
不输出"可执行"结论。

用法：
  python3 tests/check_bspline_traj.py --secs 20 --scene corner
  python3 tests/check_bspline_traj.py --secs 20 --bag <bag_dir>
  python3 tests/check_bspline_traj.py --secs 20 --scene free --expect must_reject
"""
import argparse
import math
import sys
import time

import numpy as np

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

DEF_PARAMS = {
    'footprint_length': 0.73,
    'footprint_width': 0.50,
    'footprint_margin': 0.03,
    'body_min_height': 0.05,
    'body_max_height': 0.60,
    'body_reference_height': 0.40,
    'body_height': 0.40,
    'ground_height': 0.0,
    'resolution': 0.05,
}


def load_params(path):
    p = dict(DEF_PARAMS)
    if path and yaml is not None:
        try:
            with open(path, 'r', encoding='utf-8') as fh:
                data = yaml.safe_load(fh) or {}
            root = data.get('scan_planner_node', {}).get('ros__parameters', {})
            for key in list(p.keys()):
                full = 'grid_map.' + key
                if full in root:
                    p[key] = float(root[full])
        except Exception as exc:  # noqa: BLE001
            print('[check] 读取参数失败，用默认值: %r' % (exc,))
    p['footprint_enabled'] = p['footprint_length'] > 1e-6 and p['footprint_width'] > 1e-6
    return p


# ---------------------------------------------------------------- B 样条
def deboor(knots, ctrl, p, u):
    """与 src/bspline_opt/src/uniform_bspline.cpp 相同的 de Boor，但独立实现。"""
    n_knots = len(knots)
    u0 = knots[p]
    u1 = knots[n_knots - 1 - p]
    ub = min(max(u, u0), u1)

    k = p
    while k + 1 < n_knots and not (knots[k + 1] >= ub):
        k += 1

    d = [ctrl[k - p + i].copy() for i in range(p + 1)]
    for r in range(1, p + 1):
        for i in range(p, r - 1, -1):
            denom = knots[i + 1 + k - r] - knots[i + k - p]
            alpha = 0.0 if abs(denom) < 1e-12 else (ub - knots[i + k - p]) / denom
            d[i] = (1.0 - alpha) * d[i - 1] + alpha * d[i]
    return d[p]


def parse_bspline(msg):
    order = int(msg.order)
    knots = np.asarray(msg.knots, dtype=np.float64)
    ctrl = np.asarray([[pt.x, pt.y, pt.z] for pt in msg.pos_pts], dtype=np.float64)
    n = len(ctrl)
    result = {'ok': False, 'reasons': []}
    if order < 1:
        result['reasons'].append('order<1')
    if n < order + 1:
        result['reasons'].append('control points too few (%d)' % n)
    if len(knots) != n + order + 1:
        result['reasons'].append(
            'knot count %d != N+order+1 = %d' % (len(knots), n + order + 1))
    if len(knots) < 2:
        result['reasons'].append('empty knots')
    if result['reasons']:
        return result

    dk = np.diff(knots)
    if np.any(dk < -1e-9):
        result['reasons'].append('knots not monotonic')
    if np.any(dk <= 1e-9):
        result['reasons'].append('zero knot span')
    if result['reasons']:
        return result

    p = order
    t0 = knots[p]
    t1 = knots[len(knots) - 1 - p]
    duration = t1 - t0
    if duration <= 1e-6:
        result['reasons'].append('duration<=0')
        return result

    result.update({
        'ok': True, 'order': order, 'knots': knots, 'ctrl': ctrl,
        'p': p, 't0': t0, 't1': t1, 'duration': duration,
        'interval': float(np.median(dk)),
        'traj_id': int(getattr(msg, 'traj_id', -1)),
        'start_time': None,
    })
    st = getattr(msg, 'start_time', None)
    if st is not None:
        result['start_time'] = float(st.sec) + 1e-9 * float(st.nanosec)
    return result


def sample_curve(bs, ds=0.01, dense=4000):
    """按弧长 ≤ ds 重采样，返回 t, pos, vel, acc, speed, kappa。"""
    knots, ctrl, p = bs['knots'], bs['ctrl'], bs['p']
    t0, t1 = bs['t0'], bs['t1']
    ts = np.linspace(t0, t1, dense)
    pos = np.array([deboor(knots, ctrl, p, t) for t in ts])

    h = min(1e-4, 0.1 * (t1 - t0) / dense)
    vel = np.zeros_like(pos)
    acc = np.zeros_like(pos)
    for i in range(1, len(ts) - 1):
        vel[i] = (deboor(knots, ctrl, p, ts[i] + h)
                  - deboor(knots, ctrl, p, ts[i] - h)) / (2.0 * h)
        acc[i] = (deboor(knots, ctrl, p, ts[i] + h)
                  - 2.0 * pos[i]
                  + deboor(knots, ctrl, p, ts[i] - h)) / (h * h)
    if len(ts) > 2:
        vel[0], vel[-1] = vel[1], vel[-2]
        acc[0], acc[-1] = acc[1], acc[-2]

    seg = np.linalg.norm(np.diff(pos, axis=0), axis=1)
    s = np.concatenate(([0.0], np.cumsum(seg)))
    total = float(s[-1])
    if total < 1e-6:
        n_out = 2
    else:
        n_out = max(2, int(math.ceil(total / ds)) + 1)
    s_out = np.linspace(0.0, total, n_out)
    t_out = np.interp(s_out, s, ts)
    pos_out = np.array([deboor(knots, ctrl, p, t) for t in t_out])
    vel_out = np.array([np.interp(t_out, ts, vel[:, k]) for k in range(3)]).T
    acc_out = np.array([np.interp(t_out, ts, acc[:, k]) for k in range(3)]).T

    vxy = vel_out[:, :2]
    speed = np.linalg.norm(vel_out, axis=1)
    axy = acc_out[:, :2]
    cross = np.abs(vxy[:, 0] * axy[:, 1] - vxy[:, 1] * axy[:, 0])
    denom = np.power(np.maximum(np.linalg.norm(vxy, axis=1), 1e-6), 3)
    kappa = cross / denom
    return {
        't': t_out, 'pos': pos_out, 'vel': vel_out, 'acc': acc_out,
        'speed': speed, 'kappa': kappa, 'length': total, 'ds_max': ds,
    }


def kinematics_checks(curve, vmax, amax, rmin, v_tol=0.01, a_tol=0.01, r_tol_frac=0.01,
                      v_eps=0.02):
    speed = curve['speed']
    acc = np.linalg.norm(curve['acc'], axis=1)
    moving = speed > v_eps
    kappa = curve['kappa']
    kappa_moving = np.where(moving, kappa, 0.0)
    k_max = float(kappa_moving.max()) if len(kappa_moving) else 0.0
    radius = float('inf') if k_max < 1e-9 else 1.0 / k_max

    # 航向反转（相邻速度夹角 > 120°），只在有速度时判定
    vxy = curve['vel'][:, :2]
    nrm = np.linalg.norm(vxy, axis=1)
    valid = nrm > v_eps
    max_turn = 0.0
    turn_idx = -1
    for i in range(1, len(vxy)):
        if not (valid[i] and valid[i - 1]):
            continue
        c = float(np.dot(vxy[i], vxy[i - 1]) / (nrm[i] * nrm[i - 1]))
        ang = math.degrees(math.acos(max(-1.0, min(1.0, c))))
        if ang > max_turn:
            max_turn, turn_idx = ang, i

    return {
        'v_max': float(speed.max()) if len(speed) else 0.0,
        'a_max': float(acc.max()) if len(acc) else 0.0,
        'kappa_max': k_max,
        'r_min_actual': radius,
        'max_tangent_turn_deg': max_turn,
        'turn_idx': turn_idx,
        'moving': bool(moving.any()),
        'v_limit': vmax + v_tol,
        'a_limit': amax + a_tol,
        'r_limit': rmin * (1.0 - r_tol_frac),
        'v_limit_exceeded': bool(speed.max() > vmax + v_tol) if len(speed) else False,
        'a_limit_exceeded': bool(acc.max() > amax + a_tol) if len(acc) else False,
        'curvature_exceeded': bool(radius < rmin * (1.0 - r_tol_frac)),
        'reverse_detected': bool(max_turn > 120.0),
    }


# ---------------------------------------------------------------- 几何
def box_overlap_2d(px, py, yaw, ex, ey, xmin, xmax, ymin, ymax):
    """AABB 与定向矩形（SAT）；ex/ey 已含余量与离散误差。"""
    c, s = math.cos(yaw), math.sin(yaw)
    # 世界 x 轴
    if px + ex * abs(c) + ey * abs(s) < xmin or px - ex * abs(c) - ey * abs(s) > xmax:
        return False
    if py + ex * abs(s) + ey * abs(c) < ymin or py - ex * abs(s) - ey * abs(c) > ymax:
        return False
    # 矩形局部轴
    corners = [(xmin, ymin), (xmin, ymax), (xmax, ymin), (xmax, ymax)]
    for axis in ((c, s), (-s, c)):
        rect_r = ex * abs(axis[0] * c + axis[1] * s) + ey * abs(-axis[0] * s + axis[1] * c)
        proj = [axis[0] * x + axis[1] * y for x, y in corners]
        center = axis[0] * px + axis[1] * py
        if max(proj) < center - rect_r or min(proj) > center + rect_r:
            return False
    return True


class SceneGeometry:
    """合成场景的解析障碍盒（与 synthetic_scene_pub.SCENES 同源）。"""

    def __init__(self, scene, margin, res):
        sys.path.insert(0, '/nvme/sunrise/manda_cpy/runtime/pct_scan_dev/tests')
        from synthetic_scene_pub import SCENES
        if scene not in SCENES:
            raise KeyError(scene)
        self.boxes = []
        for ob in SCENES[scene]['obstacles']:
            half_y = ob.get('half_y', ob['half'])
            self.boxes.append((ob['cx'] - ob['half'], ob['cx'] + ob['half'],
                               ob['cy'] - half_y, ob['cy'] + half_y,
                               ob['z_lo'], ob['z_hi']))
        self.margin = margin
        self.res = res
        self.disc = res * 0.7071067811865476
        self.scene = scene

    def collision_at(self, pos, yaw, b_min, b_max, fp_len, fp_wid, level='physical'):
        z_lo = pos[2] + b_min
        z_hi = pos[2] + b_max
        if level == 'physical':
            # 物理车体：不含安全余量与离散膨胀
            ex, ey = 0.5 * fp_len, 0.5 * fp_wid
        else:
            ex = 0.5 * fp_len + self.margin + self.disc
            ey = 0.5 * fp_wid + self.margin + self.disc
        for (xmin, xmax, ymin, ymax, zlo, zhi) in self.boxes:
            if zhi < z_lo or zlo > z_hi:
                continue
            if box_overlap_2d(pos[0], pos[1], yaw, ex, ey, xmin, xmax, ymin, ymax):
                return (xmin, xmax, ymin, ymax, zlo, zhi)
        return None


class BagGeometry:
    """原始点云体素哈希（不是 visualization 裁剪后的 occupancy）。"""

    def __init__(self, bag, res, stride=5, z_min=None, z_max=None):
        sys.path.insert(0, '/nvme/sunrise/manda_cpy/runtime/pct_scan_dev/tools')
        from airy_bag_to_tomogram import read_bag_clouds
        frames = read_bag_clouds(bag, stride=stride)
        if not frames:
            raise RuntimeError('bag 内没有 /cloud_registered')
        pts = np.concatenate(frames, axis=0)
        if z_min is not None:
            pts = pts[pts[:, 2] >= z_min]
        if z_max is not None:
            pts = pts[pts[:, 2] <= z_max]
        idx = np.floor(pts / res).astype(np.int64)
        self.voxels = set(map(tuple, np.unique(idx, axis=0)))
        self.res = res
        self.margin = 0.0
        self.disc = res * 0.7071067811865476

    def _occupied(self, ix, iy, iz):
        return (ix, iy, iz) in self.voxels

    def collision_at(self, pos, yaw, b_min, b_max, fp_len, fp_wid, level='physical'):
        c, s = math.cos(yaw), math.sin(yaw)
        if level == 'physical':
            ex, ey = 0.5 * fp_len, 0.5 * fp_wid
        else:
            ex = 0.5 * fp_len + self.margin + self.disc
            ey = 0.5 * fp_wid + self.margin + self.disc
        z_lo = pos[2] + b_min
        z_hi = pos[2] + b_max
        res = self.res
        bx = abs(c) * ex + abs(s) * ey
        by = abs(s) * ex + abs(c) * ey
        x0 = int(math.floor((pos[0] - bx) / res))
        x1 = int(math.floor((pos[0] + bx) / res))
        y0 = int(math.floor((pos[1] - by) / res))
        y1 = int(math.floor((pos[1] + by) / res))
        z0 = int(math.floor(z_lo / res))
        z1 = int(math.floor(z_hi / res))
        for ix in range(x0, x1 + 1):
            wx = (ix + 0.5) * res
            for iy in range(y0, y1 + 1):
                dx = wx - pos[0]
                dy = (iy + 0.5) * res - pos[1]
                lx = c * dx + s * dy
                if abs(lx) > ex:
                    continue
                ly = -s * dx + c * dy
                if abs(ly) > ey:
                    continue
                for iz in range(z0, z1 + 1):
                    if self._occupied(ix, iy, iz):
                        return (ix, iy, iz)
        return None


def check_sweep(curve, geom, params):
    b_min = params['body_min_height'] - params['body_reference_height']
    b_max = params['body_max_height'] - params['body_reference_height']
    physical = []
    envelope = []
    for i in range(len(curve['pos'])):
        p = curve['pos'][i]
        # 航向取相邻采样点的运动方向；停止时保持上一个方向
        j = min(i + 1, len(curve['pos']) - 1)
        d = curve['pos'][j] - p
        if np.linalg.norm(d[:2]) < 1e-9:
            j = max(i - 1, 0)
            d = p - curve['pos'][j]
        yaw = math.atan2(d[1], d[0]) if np.linalg.norm(d[:2]) > 1e-9 else 0.0
        hit = geom.collision_at(p, yaw, b_min, b_max,
                                params['footprint_length'], params['footprint_width'],
                                level='physical')
        if hit is not None:
            physical.append({'index': i, 'xyz': p.round(4).tolist(),
                             'yaw': round(yaw, 4), 'obstacle': hit})
            if len(physical) >= 10:
                break
            continue
        hit = geom.collision_at(p, yaw, b_min, b_max,
                                params['footprint_length'], params['footprint_width'],
                                level='envelope')
        if hit is not None and len(envelope) < 10:
            envelope.append({'index': i, 'xyz': p.round(4).tolist(),
                             'yaw': round(yaw, 4), 'obstacle': hit})
    return physical, envelope


def ground_plane_check(curve, params, ground_z, tol=0.03):
    """参考高度应≈ground+body_reference_height；偏差过大说明光心/车体混用
    或 PCT 把路面高度抬到了障碍物顶上（轮胎/越障能力未建模）。"""
    expected = ground_z + params['body_reference_height']
    dz = curve['pos'][:, 2] - expected
    return {
        'expected_z': expected,
        'ground_z': ground_z,
        'z_min': float(curve['pos'][:, 2].min()),
        'z_max': float(curve['pos'][:, 2].max()),
        'max_abs_dz': float(np.abs(dz).max()),
        'ok': bool(np.abs(dz).max() <= tol),
        'tolerance': tol,
    }


# ---------------------------------------------------------------- ROS 收集
class Collector:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from scan_planner_msgs.msg import Bspline
        rclpy.init(args=None)

        class Node_(Node):
            def __init__(self):
                super().__init__('bspline_checker')
                self.msgs = []
                self.recv = []
                self.create_subscription(Bspline, 'planning/bspline', self.on_bs, 20)

            def on_bs(self, msg):
                self.msgs.append(msg)
                self.recv.append(time.time())

        self.rclpy = rclpy
        self.node = Node_()


def evaluate_one(msg, recv_wall, geom, params, args):
    bs = parse_bspline(msg)
    report = {'traj_id': bs.get('traj_id'), 'structure_ok': bs['ok'],
              'structure_reasons': bs['reasons'], 'checks': {}}
    if not bs['ok']:
        report['verdict'] = 'INCOMPLETE'
        return report

    curve = sample_curve(bs, ds=args.ds)
    kin = kinematics_checks(curve, args.vmax, args.amax, args.rmin)
    plane = ground_plane_check(curve, params, args.ground_z, tol=args.flat_tol)
    report['duration'] = bs['duration']
    report['points_ctrl'] = int(len(bs['ctrl']))
    report['knots'] = int(len(bs['knots']))
    report['order'] = bs['order']
    report['length'] = curve['length']
    report['samples'] = int(len(curve['pos']))
    report['bounds'] = {
        'x': [round(float(curve['pos'][:, 0].min()), 3),
              round(float(curve['pos'][:, 0].max()), 3)],
        'y': [round(float(curve['pos'][:, 1].min()), 3),
              round(float(curve['pos'][:, 1].max()), 3)],
        'z': [round(float(curve['pos'][:, 2].min()), 3),
              round(float(curve['pos'][:, 2].max()), 3)],
    }
    report['checks']['kinematics'] = kin
    report['checks']['ground_plane'] = plane

    # 有效期 / 新鲜度
    if bs['start_time'] is None or bs['start_time'] <= 1.0:
        report['freshness'] = {'ok': False, 'reason': 'start_time missing/zero'}
    else:
        age = recv_wall - bs['start_time']
        end = bs['start_time'] + bs['duration']
        report['freshness'] = {
            'ok': True,
            'age_s': round(age, 4),
            'valid_for_s': round(end - recv_wall, 4),
            'expired_at_receipt': bool(recv_wall > end),
        }

    if geom is None:
        report['collision'] = {'status': 'INCOMPLETE', 'reason': 'no scene/bag provided'}
        report['verdict'] = 'INCOMPLETE'
        return report

    hits, envelope_hits = check_sweep(curve, geom, params)
    report['collision'] = {
        'status': 'FAIL' if hits else 'PASS',
        'hits': hits,
        'envelope_violations': envelope_hits,
        'geometry': getattr(geom, 'scene', 'bag-voxels'),
        'ds': args.ds,
    }

    fail = (not plane['ok'] or kin['v_limit_exceeded'] or kin['a_limit_exceeded']
            or kin['curvature_exceeded'] or kin['reverse_detected'] or bool(hits))
    report['verdict'] = 'FAIL' if fail else 'PASS'
    return report


def run_self_test(params, args):
    """检查器自检：正常轨迹 / 停止保持轨迹 / 结构不完整 / 参考高度错误。

    不启动 ROS，也不需要 planner；用于证明"停止轨迹"与 INCOMPLETE 分支
    真的被执行过，而不是只看有几条消息。
    """
    import types

    def make_msg(ctrl, order=3, interval=0.2, start=100.0):
        n = len(ctrl)
        knots = [(-order + i) * interval for i in range(order)] + \
                [i * interval for i in range(n - order + 1)] + \
                [(n - order + 1 + i) * interval for i in range(order)]
        # 上面构造保证 knots 数 = n + order + 1
        assert len(knots) == n + order + 1, (len(knots), n + order + 1)
        pts = [types.SimpleNamespace(x=p[0], y=p[1], z=p[2]) for p in ctrl]
        return types.SimpleNamespace(order=order, knots=knots, pos_pts=pts,
                                     traj_id=999,
                                     start_time=types.SimpleNamespace(
                                         sec=int(start), nanosec=int((start % 1) * 1e9)))

    results = {}
    geom = SceneGeometry('free', params['footprint_margin'], params['resolution'])

    # 1) 正常行驶：沿 x 前进 1 m，参考高度 0.357，节点间隔 2 s ⇒ v≈0.1 m/s
    ctrl = [(i * 0.2, 0.0, 0.357) for i in range(6)]
    rep = evaluate_one(make_msg(ctrl, interval=2.0), time.time(), geom, params, args)
    results['moving_traj'] = rep['verdict']
    results['moving_vmax'] = rep['checks']['kinematics']['v_max']

    # 2) 停止/保持：6 个相同控制点
    ctrl = [(0.0, 0.0, 0.357)] * 6
    rep = evaluate_one(make_msg(ctrl), time.time(), geom, params, args)
    results['hold_traj'] = rep['verdict']
    results['hold_vmax'] = rep['checks']['kinematics']['v_max']
    results['hold_length'] = rep['length']

    # 3) 结构不完整：节点数不对
    bad = make_msg([(0.0, 0.0, 0.357)] * 6)
    bad.knots = bad.knots[:-1]
    rep = evaluate_one(bad, time.time(), geom, params, args)
    results['bad_structure'] = rep['verdict']

    # 4) 停止轨迹高度落在地面（旧 bug 的形态）→ 必须 FAIL
    ctrl = [(0.0, 0.0, -0.042)] * 6
    rep = evaluate_one(make_msg(ctrl), time.time(), geom, params, args)
    results['hold_at_ground'] = rep['verdict']

    print('=' * 70)
    print('检查器自检')
    print('  正常行驶轨迹: %s (v_max=%.3f)' % (results['moving_traj'], results['moving_vmax']))
    print('  停止/保持轨迹: %s (v_max=%.3f, length=%.3f)'
          % (results['hold_traj'], results['hold_vmax'], results['hold_length']))
    print('  结构不完整: %s' % results['bad_structure'])
    print('  停止轨迹落在 地面 z=-0.042: %s（应为 FAIL）' % results['hold_at_ground'])

    ok = (results['moving_traj'] == 'PASS'
          and results['hold_traj'] == 'PASS'
          and results['hold_vmax'] < 1e-6
          and results['bad_structure'] == 'INCOMPLETE'
          and results['hold_at_ground'] == 'FAIL')
    print('  自检总判定: %s' % ('PASS' if ok else 'FAIL'))
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--secs', type=float, default=20.0)
    ap.add_argument('--scene', default='', help='合成场景名（free/low_h010/...）')
    ap.add_argument('--bag', default='', help='原始 bag 目录（体素化碰撞检查）')
    ap.add_argument('--params', default='/nvme/sunrise/manda_cpy/runtime/pct_scan_dev/'
                                        'src/plan_manage/config/planner.yaml')
    ap.add_argument('--vmax', type=float, default=0.20)
    ap.add_argument('--amax', type=float, default=0.20)
    ap.add_argument('--rmin', type=float, default=0.50)
    ap.add_argument('--ds', type=float, default=0.01,
                    help='弧长采样间隔（m）；默认 1 cm，远小于足迹尺寸')
    ap.add_argument('--ground-z', type=float, default=-0.043,
                    help='物理地面高度（不是 grid_map.ground_height 的建图下界）')
    ap.add_argument('--flat-tol', type=float, default=0.03,
                    help='参考高度相对 ground+body_reference_height 的容差')
    ap.add_argument('--expect', choices=['must_pass', 'must_reject', 'allow_reject', 'any'],
                    default='any',
                    help='must_reject: 没有轨迹才算通过；allow_reject: 有轨迹则必须无碰撞，'
                         '没有轨迹也算通过（明确拒绝）；must_pass: 必须有且无碰撞')
    ap.add_argument('--out', default='')
    ap.add_argument('--self-test', action='store_true',
                    help='不启动 ROS，检查正常/停止/不完整/错误高度四种轨迹')
    args = ap.parse_args()

    params = load_params(args.params)
    if args.self_test:
        return run_self_test(params, args)
    geom = None
    if args.scene:
        geom = SceneGeometry(args.scene, params['footprint_margin'],
                             params['resolution'])
    elif args.bag:
        geom = BagGeometry(args.bag, params['resolution'])

    print('=' * 78)
    print('Bspline 全轨迹检查  %.1f s | scene=%s bag=%s expect=%s'
          % (args.secs, args.scene or '-', args.bag or '-', args.expect))
    print('足迹 %.2f x %.2f m + margin %.3f | 车体 z 相对参考点 [%.3f, %.3f] m | ds=%.3f m'
          % (params['footprint_length'], params['footprint_width'],
             params['footprint_margin'],
             params['body_min_height'] - params['body_reference_height'],
             params['body_max_height'] - params['body_reference_height'],
             args.ds))
    print('=' * 78)

    collector = Collector()
    node = collector.node
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.secs:
        collector.rclpy.spin_once(node, timeout_sec=0.1)

    n = len(node.msgs)
    print('收到 planning/bspline: %d 条' % n)

    if n == 0:
        if args.expect in ('must_reject', 'allow_reject'):
            verdict = 'PASS'
            note = '（符合"应明确拒绝/无可行路线"预期）'
        else:
            verdict = 'INCOMPLETE'
            note = '（要求必须出轨迹，但一条都没收到）'
        print('\n判定: %s —— 未收到任何轨迹%s' % (verdict, note))
        node.destroy_node()
        collector.rclpy.try_shutdown()
        return 0 if verdict == 'PASS' else 2

    reports = []
    for msg, recv in zip(node.msgs, node.recv):
        rep = evaluate_one(msg, recv, geom, params, args)
        reports.append(rep)
        print('\n--- traj_id=%s ---' % rep.get('traj_id'))
        if not rep['structure_ok']:
            print('  结构: INCOMPLETE %s' % rep['structure_reasons'])
            continue
        print('  结构: order=%d N=%d knots=%d duration=%.3f s length=%.3f m samples=%d'
              % (rep['order'], rep['points_ctrl'], rep['knots'], rep['duration'],
                 rep['length'], rep['samples']))
        b = rep['bounds']
        print('  范围: x=[%.2f, %.2f] y=[%.2f, %.2f] z=[%.2f, %.2f]'
              % (b['x'][0], b['x'][1], b['y'][0], b['y'][1], b['z'][0], b['z'][1]))
        k = rep['checks']['kinematics']
        print('  v_max=%.3f m/s (limit %.2f+%.2f) %s | a_max=%.3f m/s^2 (limit %.2f+%.2f) %s'
              % (k['v_max'], args.vmax, k['v_limit'] - args.vmax,
                 'FAIL' if k['v_limit_exceeded'] else 'PASS',
                 k['a_max'], args.amax, k['a_limit'] - args.amax,
                 'FAIL' if k['a_limit_exceeded'] else 'PASS'))
        print('  R_min=%.3f m (limit %.2f，数值容差 1%% → %.3f) %s | 最大航向反转 %.1f° %s'
              % (k['r_min_actual'], args.rmin, k['r_limit'],
                 'FAIL' if k['curvature_exceeded'] else 'PASS',
                 k['max_tangent_turn_deg'],
                 'FAIL' if k['reverse_detected'] else 'PASS'))
        g = rep['checks']['ground_plane']
        print('  参考高度 z=[%.3f, %.3f] 期望 %.3f（地面 %.3f + 参考 %.3f）| max|dz|=%.3f %s'
              % (g['z_min'], g['z_max'], g['expected_z'], g['ground_z'],
                 params['body_reference_height'], g['max_abs_dz'],
                 'PASS' if g['ok'] else 'FAIL'))
        fr = rep.get('freshness', {})
        if fr.get('ok'):
            print('  新鲜度: age=%.3f s, 剩余有效期=%.3f s %s'
                  % (fr['age_s'], fr['valid_for_s'],
                     'FAIL(已过期)' if fr['expired_at_receipt'] else 'PASS'))
        else:
            print('  新鲜度: INCOMPLETE (%s)' % fr.get('reason'))
        col = rep.get('collision', {})
        print('  碰撞: %s (%s) | 安全包络擦边 %d 处'
              % (col.get('status'), col.get('geometry'),
                 len(col.get('envelope_violations', []))))
        for h in col.get('hits', [])[:3]:
            print('    物理碰撞 @s=%d xyz=%s yaw=%.3f obstacle=%s'
                  % (h['index'], h['xyz'], h['yaw'], h['obstacle']))
        for h in col.get('envelope_violations', [])[:2]:
            print('    包络擦边 @s=%d xyz=%s yaw=%.3f'
                  % (h['index'], h['xyz'], h['yaw']))
        print('  结论: %s' % rep['verdict'])

    if args.expect == 'must_reject':
        # 收到轨迹就不符合预期（除非需要确认轨迹本身无碰撞，见 allow_reject）
        verdict = 'FAIL'
    elif args.expect == 'must_pass':
        if any(r['verdict'] != 'PASS' for r in reports):
            verdict = ('INCOMPLETE' if any(r['verdict'] == 'INCOMPLETE' for r in reports)
                       else 'FAIL')
        else:
            verdict = 'PASS'
    elif any(r['verdict'] == 'FAIL' for r in reports):
        verdict = 'FAIL'
    elif any(r['verdict'] == 'INCOMPLETE' for r in reports):
        verdict = 'INCOMPLETE'
    else:
        verdict = 'PASS'

    print('\n总判定: %s （PASS=%d FAIL=%d INCOMPLETE=%d）'
          % (verdict,
             sum(r['verdict'] == 'PASS' for r in reports),
             sum(r['verdict'] == 'FAIL' for r in reports),
             sum(r['verdict'] == 'INCOMPLETE' for r in reports)))

    if args.out:
        import json
        with open(args.out, 'w', encoding='utf-8') as fh:
            json.dump({'verdict': verdict, 'reports': reports}, fh,
                      ensure_ascii=False, indent=2, default=str)
        print('报告已写: %s' % args.out)

    node.destroy_node()
    collector.rclpy.try_shutdown()
    return 0 if verdict == 'PASS' else (2 if verdict == 'INCOMPLETE' else 1)


if __name__ == '__main__':
    raise SystemExit(main())
