#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""逐级碰撞证据链（离线、确定性，不依赖 ROS 时序）。

对失败场景打印：
  原始障碍点 → 进入局部地图的点 → 障碍体素 → 旧查询(单点双圆柱)
  → 新查询(足迹体积) → 整条轨迹扫掠

旧查询完全按修改前 grid_map.h 的语义复现：
  · 障碍体素在 XY 上被半径 R 的圆盘膨胀、Z 上被 [-z_down, +z_up] 膨胀；
  · 查询点只取车体参考点（以及前瞻/后瞻双圆柱中心）所在的**单个体素**。
新查询按本轮实现：
  · 定向矩形足迹 + margin + 半个体素对角线；
  · Z 带 [z + b_min, z + b_max]（b 相对参考点）。

用法：python3 tools/collision_stage_trace.py --scene corner
"""
import argparse
import math
import os
import sys

import numpy as np

DEV = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(DEV, 'tests'))

RES = 0.05
GROUND_Z = -0.043
REF_Z = GROUND_Z + 0.40          # 参考路径 + body_height
OLD_RADIUS = 0.25
OLD_OFFSET = 0.18
OLD_Z_UP = 0.10
OLD_Z_DOWN = 0.10
FP_LEN = 0.73
FP_WID = 0.50
FP_MARGIN = 0.03
B_MIN = 0.05 - 0.40
B_MAX = 0.60 - 0.40


def qkey(ix, iy, iz):
    return (int(ix), int(iy), int(iz))


def voxelize(points, res=RES):
    idx = np.floor(points / res).astype(np.int64)
    return set(map(tuple, np.unique(idx, axis=0)))


def old_query(vox, x, y, z):
    """返回 (front_occ, rear_occ)；1=碰撞，0=自由。

    z 方向严格按 rebuildInflationOffsets 复现：
      for z in [-ceil(z_down/res), +ceil(z_up/res)]
    ⇒ 障碍向 **上** 膨胀 z_up、向 **下** 膨胀 z_down；
      查询点 z 命中区为 [p_z - z_down, p_z + z_up]。
    """
    out = []
    for sign in (+1, -1):
        cx = x + sign * OLD_OFFSET
        cy = y + sign * 0.0
        ix0 = int(math.floor(cx / RES))
        iy0 = int(math.floor(cy / RES))
        iz0 = int(math.floor(z / RES))
        r_cells = int(math.ceil(OLD_RADIUS / RES))
        zlo = iz0 - int(math.ceil(OLD_Z_DOWN / RES))
        zhi = iz0 + int(math.ceil(OLD_Z_UP / RES))
        hit = 0
        for ix in range(ix0 - r_cells, ix0 + r_cells + 1):
            for iy in range(iy0 - r_cells, iy0 + r_cells + 1):
                if math.hypot((ix - ix0) * RES, (iy - iy0) * RES) >= OLD_RADIUS:
                    continue
                for iz in range(zlo, zhi + 1):
                    if qkey(ix, iy, iz) in vox:
                        hit = 1
                        break
                if hit:
                    break
            if hit:
                break
        out.append(hit)
    return out


def new_query(vox, x, y, z, yaw=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    disc = RES * 0.7071067811865476
    ex = 0.5 * FP_LEN + FP_MARGIN + disc
    ey = 0.5 * FP_WID + FP_MARGIN + disc
    zlo = z + B_MIN
    zhi = z + B_MAX
    bx = abs(c) * ex + abs(s) * ey
    by = abs(s) * ex + abs(c) * ey
    x0 = int(math.floor((x - bx) / RES))
    x1 = int(math.floor((x + bx) / RES))
    y0 = int(math.floor((y - by) / RES))
    y1 = int(math.floor((y + by) / RES))
    z0 = int(math.floor(zlo / RES))
    z1 = int(math.floor(zhi / RES))
    hits = []
    for ix in range(x0, x1 + 1):
        wx = (ix + 0.5) * RES
        for iy in range(y0, y1 + 1):
            dx = wx - x
            dy = (iy + 0.5) * RES - y
            if abs(c * dx + s * dy) > ex:
                continue
            if abs(-s * dx + c * dy) > ey:
                continue
            for iz in range(z0, z1 + 1):
                if qkey(ix, iy, iz) in vox:
                    hits.append((ix, iy, iz))
    return hits


def independent_geometry_check(boxes, start, goal, body_z_lo, body_z_hi):
    """独立几何（不经过任何体素/规划器）判断直线路径是否与障碍相交。

    障碍坐标含义：make_box(cx, cy, half, ...) 的 cx/cy 是**中心**，
    边界为 [cx-half, cx+half]、[cy-half_y, cy+half_y]。
    车体按物理足迹 0.73x0.50（不含 margin/离散）扫掠整条直线，
    高度区间用 body_z_lo/body_z_hi（世界系）严格判定。
    """
    ex, ey = 0.5 * FP_LEN, 0.5 * FP_WID
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    length = math.hypot(dx, dy)
    n = max(1, int(math.ceil(length / 0.01)))
    first = None
    for i in range(n + 1):
        t = i / n
        px = start[0] + dx * t
        py = start[1] + dy * t
        for (xmin, xmax, ymin, ymax, zlo, zhi) in boxes:
            if zhi < body_z_lo or zlo > body_z_hi:
                continue
            if box_overlap_2d(px, py, 0.0, ex, ey, xmin, xmax, ymin, ymax):
                first = (px, py, xmin, xmax, ymin, ymax)
                break
        if first:
            break
    return first


def box_overlap_2d(px, py, yaw, ex, ey, xmin, xmax, ymin, ymax):
    c, s = math.cos(yaw), math.sin(yaw)
    if px + ex * abs(c) + ey * abs(s) < xmin or px - ex * abs(c) - ey * abs(s) > xmax:
        return False
    if py + ex * abs(s) + ey * abs(c) < ymin or py - ex * abs(s) - ey * abs(c) > ymax:
        return False
    corners = [(xmin, ymin), (xmin, ymax), (xmax, ymin), (xmax, ymax)]
    for axis in ((c, s), (-s, c)):
        rect_r = ex * abs(axis[0] * c + axis[1] * s) + ey * abs(-axis[0] * s + axis[1] * c)
        proj = [axis[0] * x + axis[1] * y for x, y in corners]
        center = axis[0] * px + axis[1] * py
        if max(proj) < center - rect_r or min(proj) > center + rect_r:
            return False
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scene', required=True, choices=[
        'free', 'low_h010', 'hover_h035', 'high_h120', 'corner', 'blocked'])
    ap.add_argument('--start', type=float, nargs=2, default=[0.0, 0.0])
    ap.add_argument('--goal', type=float, nargs=2, default=[2.6, 0.0])
    ap.add_argument('--ds', type=float, default=0.01)
    a = ap.parse_args()

    from synthetic_scene_pub import SCENES, make_box, make_ground

    spec = SCENES[a.scene]
    parts = [make_ground()]
    boxes = []
    for ob in spec['obstacles']:
        half_y = ob.get('half_y', ob['half'])
        parts.append(make_box(ob['cx'], ob['cy'], ob['half'],
                              ob['z_lo'], ob['z_hi'], half_y=half_y))
        boxes.append((ob['cx'] - ob['half'], ob['cx'] + ob['half'],
                      ob['cy'] - half_y, ob['cy'] + half_y,
                      ob['z_lo'], ob['z_hi']))
    pts = np.concatenate(parts, axis=0)
    print('场景 %s：%s' % (a.scene, spec['desc']))
    print('  原始点云 %d 点 | 障碍盒 %s' % (len(pts), boxes))
    print('  障碍坐标含义：中心 cx=cy=场景值，边界 = 中心 ± half')

    # ---- 独立几何：直线路径是否真的相交 ----
    body_z_lo = GROUND_Z + 0.05
    body_z_hi = GROUND_Z + 0.60
    hit = independent_geometry_check(boxes, a.start, a.goal, body_z_lo, body_z_hi)
    if hit:
        px, py, xmin, xmax, ymin, ymax = hit
        print('\n  独立几何（物理足迹 %.2fx%.2f m，车体 z=[%.3f, %.3f]，'
              '不含 margin/离散）:' % (FP_LEN, FP_WID, body_z_lo, body_z_hi))
        print('    直线路径在 x=%.3f y=%.3f 与障碍盒 x∈[%.2f,%.2f] y∈[%.2f,%.2f] 相交'
              % (px, py, xmin, xmax, ymin, ymax))
        print('    ⇒ 场景确实相交，规划必须绕开或明确失败；直穿即为漏检')
        scene_intersects = True
    else:
        print('\n  独立几何（物理足迹 %.2fx%.2f m，车体 z=[%.3f, %.3f]）:'
              ' 直线路径与所有障碍都不相交' % (FP_LEN, FP_WID, body_z_lo, body_z_hi))
        print('    ⇒ 若规划器仍判碰撞，就是过度保守/误判；测试期望需按几何修正')
        scene_intersects = False

    # 局部地图范围过滤（与 grid_map.cloudCallback 的 local_update_range 一致）
    rx, ry, rz = 5.0, 5.0, 2.5
    keep = ((np.abs(pts[:, 0] - a.start[0]) <= rx)
            & (np.abs(pts[:, 1] - a.start[1]) <= ry)
            & (np.abs(pts[:, 2] - REF_Z) <= rz))
    pts_local = pts[keep]
    print('  局部范围过滤后 %d 点（丢弃 %d）' % (len(pts_local), len(pts) - len(pts_local)))

    vox = voxelize(pts_local)
    obstacle_vox = [k for k in vox
                    if any((bx0 <= (k[0] + 0.5) * RES <= bx1
                            and by0 <= (k[1] + 0.5) * RES <= by1
                            and bz0 <= (k[2] + 0.5) * RES <= bz1)
                           for (bx0, bx1, by0, by1, bz0, bz1) in boxes)]
    print('  体素总数 %d | 落在障碍盒内的体素 %d' % (len(vox), len(obstacle_vox)))

    # 参考路线采样
    n = int(np.hypot(a.goal[0] - a.start[0], a.goal[1] - a.start[1]) / a.ds) + 1
    xs = np.linspace(a.start[0], a.goal[0], n)
    ys = np.linspace(a.start[1], a.goal[1], n)

    first_old = None
    first_new = None
    for i, (x, y) in enumerate(zip(xs, ys)):
        f, r = old_query(vox, x, y, REF_Z)
        if (f or r) and first_old is None:
            first_old = (i, x, y)
        hits = new_query(vox, x, y, REF_Z)
        if hits and first_new is None:
            first_new = (i, x, y, hits[:3])

    print('\n  查询高度 z_ref = %.3f m（地面 %.3f + body_height 0.40）' % (REF_Z, GROUND_Z))
    print('  旧查询：单点双圆柱 R=%.2f offset=%.2f z_up=%.2f z_down=%.2f'
          % (OLD_RADIUS, OLD_OFFSET, OLD_Z_UP, OLD_Z_DOWN))
    print('    → %s' % ('第一次判碰撞 @x=%.3f y=%.3f（样本 %d）' % (first_old[1], first_old[2], first_old[0])
                        if first_old else '整条直线参考路线都判为自由（漏检）'))
    print('  新查询：足迹 %.2fx%.2f + margin %.2f + 离散 %.3f，Z 带 [%.3f, %.3f]'
          % (FP_LEN, FP_WID, FP_MARGIN, RES * 0.7071,
             REF_Z + B_MIN, REF_Z + B_MAX))
    print('    → %s' % ('第一次判碰撞 @x=%.3f y=%.3f 障碍体素 %s'
                        % (first_new[1], first_new[2], first_new[3])
                        if first_new else '整条直线参考路线都判为自由'))

    # 结论：若参考路线是直线且两种查询结论不同，说明漏检点定位成功
    if first_old is None and first_new is not None:
        print('\n  根因：旧查询只查车体参考点所在单个体素；低矮障碍（z 顶 0.10）'
              '经过 z_up=0.10 膨胀后最高 0.20，低于 0.357 的查询体素；'
              'corner 障碍在 y=0.20~0.40，经过 R=0.25 膨胀后从 y=0.05 起，'
              '也覆盖不到 y=0 的查询体素。')
    elif first_old is not None and first_new is not None:
        print('\n  两种查询都判碰撞；差异只在触发位置/覆盖范围。')
    elif first_old is None and first_new is None:
        print('\n  两种查询都判自由（该场景本就不应阻挡）。')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
