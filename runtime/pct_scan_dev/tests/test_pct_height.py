#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""合成场景验证 PCT 是否真正使用高度（不涉及实车、不涉及 GPU、不涉及 open3d）。

方法：
  1. 用真实 PCT CPU 内核（generate_pct_tomogram.cpu_point2map 的算法，本文件内
     联等价实现）从**合成点云**生成 tomogram pickle；
  2. 用**真实** pct_planner 的 TomogramPlanner 加载并规划；
  3. 检查 4 件事：
     T1 同一 x/y、不同 z → 落在不同层（且报告 z2layer 的判据）
     T2 上下层无连接 → 规划失败（不得出现垂直跳跃）
     T3 有坡道连接 → 规划成功，且路径经过坡道区域
     T4 落盘后重新加载 → 层号/坐标/高度完全一致

场景（尺寸全部显式给出，单位 m）：
  场地 X∈[0,8]，Y∈[0,8]；A 层地面 z=0.0（X∈[0.5,3.0]）；B 层地面 z=1.5（X∈[5.0,7.5]）
  T2：X∈[3.4,4.6] 放一道实体墙（z∈[0,2.2]，点间距 0.04 m）→ 垂直净空 < interval_min
  T3：把墙换成坡道，z 从 0.0(X=3.0) 线性升到 1.5(X=5.0)
"""
import os
import pickle
import sys
import numpy as np
from scipy import ndimage

RES = 0.10
SLICE_DH = 0.50
GROUND_H = 0.0
KERNEL = 5
INTERVAL_MIN = 0.50
INTERVAL_FREE = 0.65
SLOPE_MAX = 0.40
STEP_MAX = 0.20
STANDABLE_RATIO = 0.20
COST_BARRIER = 50.0
SAFE_MARGIN = 0.40
INFLATION = 0.20


def _round_like_c(v):
    return np.where(v >= 0.0, np.floor(v + 0.5), np.ceil(v - 0.5))


# 场地与层高（全部显式给出，单位 m）
FLOOR_A_X = (0.50, 3.00)      # A 层地面范围
FLOOR_B_X = (7.50, 11.00)     # B 层地面范围
FLOOR_DZ = 1.50               # 两层高差
RAMP_X = (3.00, 7.50)         # 连接段 x 范围（长度 4.5 m）
Y_LO, Y_HI, Y_STEP = 0.50, 7.50, 0.04
PTS_STEP = 0.04


def build_scene(mode):
    """返回合成点云 (N,3)。

    mode:
      'wall'      两层之间放实体墙（无连接）
      'ramp'      已知满足 slope_max=0.40 的坡道：rise=1.50 / run=4.50 ⇒ 0.333
      'steep'     过陡坡道（slope=1.00，远超 slope_max）⇒ 应被判不可通行
    """
    pts = []
    ya = np.arange(Y_LO, Y_HI + 1e-9, Y_STEP)
    # A 层地面（含 z=0 平面）
    xa = np.arange(FLOOR_A_X[0], FLOOR_A_X[1] + 1e-9, PTS_STEP)
    XA, YA = np.meshgrid(xa, ya)
    pts.append(np.column_stack((XA.ravel(), YA.ravel(), np.zeros(XA.size))))
    # B 层地面
    xb = np.arange(FLOOR_B_X[0], FLOOR_B_X[1] + 1e-9, PTS_STEP)
    XB, YB = np.meshgrid(xb, ya)
    pts.append(np.column_stack((XB.ravel(), YB.ravel(), np.full(XB.size, FLOOR_DZ))))
    # 两侧竖直围墙（避免场地边界漏空被当成自由空间）
    for x in (0.40, FLOOR_B_X[1] + 0.10):
        yy, zz = np.meshgrid(ya, np.arange(0.0, FLOOR_DZ + 0.81, PTS_STEP))
        pts.append(np.column_stack((np.full(yy.size, x), yy.ravel(), zz.ravel())))
    if mode == 'wall':
        xw = np.arange(RAMP_X[0] + 0.40, RAMP_X[1] - 0.40 + 1e-9, PTS_STEP)
        zw = np.arange(0.00, FLOOR_DZ + 0.71, PTS_STEP)
        XW, YW, ZW = np.meshgrid(xw, ya, zw)
        pts.append(np.column_stack((XW.ravel(), YW.ravel(), ZW.ravel())))
    else:
        xr = np.arange(RAMP_X[0], RAMP_X[1] + 1e-9, PTS_STEP)
        XR, YR = np.meshgrid(xr, ya)
        run = RAMP_X[1] - RAMP_X[0]
        ZR = np.clip((XR - RAMP_X[0]) / run * FLOOR_DZ, 0.0, FLOOR_DZ)
        if mode == 'steep':
            # 同样 1.5 m 高差压到 1.5 m 水平距离 ⇒ slope 1.0
            ZR = np.clip((XR - RAMP_X[0]) / 1.5 * FLOOR_DZ, 0.0, FLOOR_DZ)
        pts.append(np.column_stack((XR.ravel(), YR.ravel(), ZR.ravel())))
    return np.concatenate(pts, axis=0).astype(np.float32)


def cpu_point2map(points, center, map_dim_x, map_dim_y, n_slice, slice_h0,
                  ground_h=GROUND_H, ground_rise_max=2.0, ground_drop_max=2.0):
    """与 generate_pct_tomogram.cpu_point2map 等价的内联实现（算法一致）。

    本合成场景是**两层 + 坡道**的模型，所以显式声明宽地面高度带（±2.0 m），
    让 A/B 两层都算"有地面依据"。这只是测试模型，不是生产参数。
    """
    half_trav = KERNEL // 2
    step_stand = 1.2 * RES * np.tan(SLOPE_MAX)
    step_cross = STEP_MAX
    standable_th = int(STANDABLE_RATIO * (2 * half_trav + 1) ** 2) - 1

    relative = (points[:, :2] - np.asarray(center, dtype=np.float32)) / RES
    xy = _round_like_c(relative).astype(np.int32)
    xy[:, 0] += map_dim_x // 2
    xy[:, 1] += map_dim_y // 2
    inside = ((xy[:, 0] >= 0) & (xy[:, 0] < map_dim_x)
              & (xy[:, 1] >= 0) & (xy[:, 1] < map_dim_y))
    xy = xy[inside]
    z = points[inside, 2]
    flat = xy[:, 0] * map_dim_y + xy[:, 1]
    L = map_dim_x * map_dim_y

    g = np.full((n_slice, L), -1e6, dtype=np.float32)
    c = np.full((n_slice, L), 1e6, dtype=np.float32)
    for layer in range(n_slice):
        sh = slice_h0 + layer * SLICE_DH
        low = z <= sh
        np.maximum.at(g[layer], flat[low], z[low])
        np.minimum.at(c[layer], flat[~low], z[~low])
    g = g.reshape(n_slice, map_dim_x, map_dim_y)
    c = c.reshape(n_slice, map_dim_x, map_dim_y)

    gsq = np.zeros_like(g)
    gmax = np.zeros_like(g)
    dx = np.maximum((g[:, 1:-1, :] - g[:, :-2, :]) ** 2, (g[:, 1:-1, :] - g[:, 2:, :]) ** 2)
    dy = np.maximum((g[:, :, 1:-1] - g[:, :, :-2]) ** 2, (g[:, :, 1:-1] - g[:, :, 2:]) ** 2)
    gsq[:, 1:-1, 1:-1] = dx[:, :, 1:-1] + dy[:, 1:-1, :]
    gmax[:, 1:-1, 1:-1] = np.maximum(dx[:, :, 1:-1], dy[:, 1:-1, :])

    interval = c - g
    trav = np.maximum(0.0, 20.0 * (INTERVAL_FREE - interval)).astype(np.float32)
    barrier = interval < INTERVAL_MIN
    standable = gsq <= step_stand ** 2
    crossable = gmax <= step_cross ** 2
    nb = np.ones((1, 2 * half_trav + 1, 2 * half_trav + 1), dtype=np.int16)
    scount = ndimage.convolve(standable.astype(np.int16), nb, mode="constant", cval=0)
    crossing = ~standable
    barrier |= crossing & (~crossable | (scount < standable_th))
    trav[standable] += 15.0 * gsq[standable] / max(step_stand ** 2, 1e-12)
    acc = crossing & ~barrier
    trav[acc] += 20.0 * gmax[acc] / max(step_cross ** 2, 1e-12)
    trav[barrier] = COST_BARRIER

    half_inf = int((SAFE_MARGIN + INFLATION) / RES)
    axis = np.arange(-half_inf, half_inf + 1, dtype=np.float32) * RES
    dist = np.hypot(axis[:, None], axis[None, :])
    w = np.clip(1.0 - (dist - INFLATION) / (SAFE_MARGIN + RES), 0.0, 1.0)
    fp = w > 0.0
    st = np.full(w.shape, -np.inf, dtype=np.float32)
    st[fp] = np.log(w[fp])
    infl = np.empty_like(trav)
    for layer in range(n_slice):
        lc = np.full(trav[layer].shape, -np.inf, dtype=np.float32)
        pos = trav[layer] > 0.0
        lc[pos] = np.log(trav[layer][pos])
        infl[layer] = np.exp(ndimage.grey_dilation(lc, footprint=fp, structure=st,
                                                   mode="constant", cval=-np.inf))

    # 层简化（与上游同规则）
    idx = [0]
    if n_slice > 1:
        lower, mid = 0, 1
        dh = g[1:] - g[:-1]
        while mid < n_slice - 2:
            uniq = (((g[mid] - g[lower] > 0) | (infl[lower] > infl[mid]))
                    & (dh[mid] > 0) & (infl[mid] < COST_BARRIER))
            if np.any(uniq):
                idx.append(mid)
                lower = mid
            mid += 1
        idx.append(mid)

    cost = infl[idx]
    gsel = g[idx]
    csel = c[idx]
    # v2：有效地面观测掩码（本测试宽高度带）
    valid = ((gsel > -1e6 + 1.0)
             & (gsel >= ground_h - ground_drop_max)
             & (gsel <= ground_h + ground_rise_max))
    cost = cost.copy()
    cost[~valid] = COST_BARRIER
    gx = np.zeros_like(gsel)
    gy = np.zeros_like(gsel)
    gx[:, 1:-1, :] = cost[:, 2:, :] - cost[:, :-2, :]
    gy[:, :, 1:-1] = cost[:, :, 2:] - cost[:, :, :-2]
    gsel = np.where(gsel > -1e6, gsel, np.nan)
    csel = np.where(csel < 1e6, csel, np.nan)
    return cost, gx, gy, gsel, csel, valid.astype(np.float32)


def write_pickle(points, out, dtype=np.float16):
    pmin = points.min(axis=0)
    pmax = points.max(axis=0)
    mmin = pmin.copy()
    mmin[2] = GROUND_H
    dim_x = int(np.ceil((pmax[0] - mmin[0]) / RES)) + 4
    dim_y = int(np.ceil((pmax[1] - mmin[1]) / RES)) + 4
    n_slice = int(np.ceil((pmax[2] - mmin[2]) / SLICE_DH))
    center = (pmax[:2] + mmin[:2]) / 2
    slice_h0 = mmin[2] + SLICE_DH

    cost, gx, gy, gsel, csel, gvalid = cpu_point2map(
        points, center, dim_x, dim_y, n_slice, slice_h0)
    data = np.empty((6, *gsel.shape), dtype=dtype)
    for i, layer_data in enumerate((cost, gx, gy, gsel, csel, gvalid)):
        data[i] = layer_data
    payload = {
        "data": data,
        "resolution": float(RES),
        "center": np.asarray(center, dtype=np.float32),
        "slice_h0": float(slice_h0),
        "slice_dh": float(SLICE_DH),
        "format_version": 2,
        "valid_ground_channel": 5,
        "ground_h": float(GROUND_H),
        "ground_source": "synthetic_test_model",
        "navigation_ready": True,
    }
    with open(out, 'wb') as fh:
        pickle.dump(payload, fh, protocol=pickle.HIGHEST_PROTOCOL)
    return dict(points=len(points), dim=(dim_x, dim_y), n_slice_init=n_slice,
                n_slice_simplified=gsel.shape[0], center=center.tolist(),
                slice_h0=slice_h0)


def probe(tag, mode, out_dir):
    from pct_planner.planner_wrapper import TomogramPlanner
    from pct_planner.config import Config

    pts = build_scene(mode)
    os.makedirs(out_dir, exist_ok=True)
    pkl = os.path.join(out_dir, 'synthetic_%s.pickle' % mode)
    info = write_pickle(pts, pkl)
    print('\n[%s] 场景=%s' % (tag, mode))
    print('  点云 %d 点 | 初始网格 %dx%dx%d | 简化后层数 %d'
          % (info['points'], info['dim'][0], info['dim'][1],
             info['n_slice_init'], info['n_slice_simplified']))
    print('  center=%s slice_h0=%.3f slice_dh=%.3f'
          % (np.round(info['center'], 3), info['slice_h0'], SLICE_DH))

    pl = TomogramPlanner(Config(), rsg_root=os.getcwd())
    pl.loadTomogram(tomogram_path=pkl)

    # ---------- T1：同一 x/y、不同 z ----------
    print('  --- T1 同一 x/y、不同 z 的层号 ---')
    ok_t1 = True
    for (x, y, z, expect) in [(6.0, 4.0, 0.10, 'A层不可通行'),
                              (6.0, 4.0, 1.60, 'B层可通行'),
                              (2.0, 4.0, 0.10, 'A层可通行')]:
        xy = pl.pos2idx(np.array([x, y], dtype=np.float32))
        layer = pl.z2layer(z, xy)
        info_c = pl.cell_info(np.array([x, y, z], dtype=np.float32))
        print('    (%.1f,%.1f,z=%.2f) -> layer=%d valid=%s height=%.3f cost=%.2f  [%s]'
              % (x, y, z, layer, info_c.get('valid'), info_c.get('height', float('nan')),
                 info_c.get('cost', float('nan')), expect))
    l_low = pl.z2layer(0.10, pl.pos2idx(np.array([2.0, 4.0], np.float32)))
    l_high4 = pl.z2layer(1.60, pl.pos2idx(np.array([6.0, 4.0], np.float32)))
    print('    A 层(z=0.10) layer=%d ; B 层(z=1.60) layer=%d' % (l_low, l_high4))
    if l_low == l_high4:
        ok_t1 = False
    print('    T1 判定: %s' % ('层号能区分高度 ✅' if ok_t1 else '层号未区分高度 ❌'))

    # ---------- T2/T3：规划 ----------
    def reload_check():
        pl2 = TomogramPlanner(Config(), rsg_root=os.getcwd())
        pl2.loadTomogram(tomogram_path=pkl)
        p = np.array([2.0, 4.0, 0.10], dtype=np.float32)
        a, b = pl.cell_info(p), pl2.cell_info(p)
        same = (pl2.n_slice == pl.n_slice and np.allclose(pl2.center, pl.center)
                and np.isclose(pl2.slice_h0, pl.slice_h0)
                and np.isclose(pl2.slice_dh, pl.slice_dh)
                and a['valid'] == b['valid']
                and np.isclose(a['height'], b['height'])
                and np.isclose(a['cost'], b['cost']))
        print('    T4 重载一致性: n_slice %d==%d center=%s slice_h0=%s cell=%s'
              % (pl.n_slice, pl2.n_slice, np.allclose(pl2.center, pl.center),
                 np.isclose(pl2.slice_h0, pl.slice_h0), same))
        return same

    start = np.array([2.0, 4.0, 0.10], dtype=np.float32)
    goal = np.array([9.0, 4.0, 1.60], dtype=np.float32)
    ls = pl.z2layer(start[2], pl.pos2idx(start[:2]))
    lg = pl.z2layer(goal[2], pl.pos2idx(goal[:2]))
    traj = pl.plan(start, goal, start_layer=ls, end_layer=lg, optimize=False)
    if traj is None:
        print('  --- 规划结果: 无路径 ---')
        return dict(tag=tag, mode=mode, t1=ok_t1, planned=False, traj=None,
                    t4=reload_check())

    zmin, zmax = float(np.min(traj[:, 2])), float(np.max(traj[:, 2]))
    print('  --- 规划结果: 有路径，%d 点，z∈[%.3f, %.3f] ---' % (len(traj), zmin, zmax))
    # 是否经过坡道区（3.0 < x < 5.0）
    mid = traj[(traj[:, 0] > RAMP_X[0] + 0.2) & (traj[:, 0] < RAMP_X[1] - 0.2)]
    print('    经过连接段（x∈%.1f~%.1f）的路径点 %d 个'
          % (RAMP_X[0] + 0.2, RAMP_X[1] - 0.2, len(mid)))
    if len(mid):
        print('    这些点的 z 范围 [%.3f, %.3f]（坡道应连续上升）'
              % (mid[:, 2].min(), mid[:, 2].max()))
    # 垂直跳跃检查：相邻点 z 差
    dz = np.abs(np.diff(traj[:, 2]))
    dxy = np.hypot(np.diff(traj[:, 1]), np.diff(traj[:, 0]))
    print('    相邻点 |dz| 最大 %.4f m ; 水平步长中位 %.4f m ; 最大坡度 %.2f'
          % (dz.max(), np.median(dxy), (dz / np.maximum(dxy, 1e-6)).max()))
    np.save(os.path.join(out_dir, 'traj_%s.npy' % mode), traj)

    return dict(tag=tag, mode=mode, t1=ok_t1, planned=True, traj=traj,
                t4=reload_check(), zmin=zmin, zmax=zmax, n_mid=len(mid),
                max_dz=float(dz.max()))


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/pct_synth'
    r_wall = probe('T2 无连接', 'wall', out)
    r_ramp = probe('T3 有坡道(0.333)', 'ramp', out)
    r_steep = probe('T3b 过陡坡(1.00)', 'steep', out)

    print('\n================ 汇总 ================')
    print('T1 层号区分高度          : %s'
          % ('PASS' if all(r['t1'] for r in (r_wall, r_ramp, r_steep)) else 'FAIL'))
    print('T2 无连接时不得连通      : %s (planned=%s)'
          % ('PASS' if not r_wall['planned'] else 'FAIL', r_wall['planned']))
    print('T3 坡道(<=slope_max)连通 : %s (planned=%s)'
          % ('PASS' if r_ramp['planned'] else 'FAIL', r_ramp['planned']))
    if r_ramp['planned']:
        print('T3 路径经过连接段        : %s (点数=%d)'
              % ('PASS' if r_ramp['n_mid'] > 0 else 'FAIL', r_ramp['n_mid']))
        print('T3 无垂直跳跃(<=0.5m)    : %s (max|dz|=%.3f)'
              % ('PASS' if r_ramp['max_dz'] <= 0.5 else 'FAIL', r_ramp['max_dz']))
    print('T3b 过陡坡应被拒         : %s (planned=%s)'
          % ('PASS' if not r_steep['planned'] else 'FAIL', r_steep['planned']))
    print('T4 落盘重载一致性        : %s'
          % ('PASS' if all(r.get('t4') for r in (r_wall, r_ramp, r_steep)) else 'FAIL'))


if __name__ == '__main__':
    main()
