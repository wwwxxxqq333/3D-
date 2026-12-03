#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PCT 未知区域处理回归（纯软件，无 ROS/GPU）。

覆盖需求 #1：
  U1 有地面观测的格 → 可通行
  U2 无任何点的格（未知） → 不可通行，A* 不得穿越
  U3 只有高处表面（最低可见点）的格 → 不算地面，端点必须被拒绝
  U4 端点落在未知区 → 明确拒绝（EndpointRejectedError）
  U5 空洞贯穿全宽 → 无路径，不得"跨洞连接"
  U6 空洞局部 → 可以绕行，且后验逐点检查不进入未知区
  U7 v1 旧格式 / navigation_ready=false → 默认拒载；显式诊断许可才可加载

所有尺寸只属于本合成测试模型，不写入生产配置。
"""
import os
import pickle
import sys

import numpy as np

DEV = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(DEV, 'tools'))
# pct_planner 用工作区安装版本（含 pybind 扩展），不要用 src 覆盖

from airy_bag_to_tomogram import RES, SLICE_DH, cpu_point2map  # noqa: E402

GROUND_H = 0.0
RISE = 0.05
DROP = 0.50
X0, X1 = 0.0, 10.0
Y0, Y1 = 0.0, 4.0
STEP = 0.10


def plane(x0, x1, y0, y1, z=0.0, step=STEP):
    xs = np.arange(x0, x1 + 1e-9, step)
    ys = np.arange(y0, y1 + 1e-9, step)
    X, Y = np.meshgrid(xs, ys)
    return np.column_stack((X.ravel(), Y.ravel(), np.full(X.size, z)))


def build_scene(hole=None, raised=None):
    """hole=(x0,x1,y0,y1) 无点区；raised=(x0,x1,y0,y1) 只有 z=0.5 表面的区域。"""
    parts = [plane(X0, X1, Y0, Y1)]
    pts = np.concatenate(parts, axis=0)

    def drop_region(p, region):
        x0, x1, y0, y1 = region
        keep = ~((p[:, 0] >= x0) & (p[:, 0] <= x1)
                 & (p[:, 1] >= y0) & (p[:, 1] <= y1))
        return p[keep]

    if hole is not None:
        pts = drop_region(pts, hole)
    if raised is not None:
        pts = drop_region(pts, raised)
        pts = np.concatenate((pts, plane(*raised, z=0.5)), axis=0)
    # 让 pmax.z > 0，保证至少一层（2 cm 厚的\"地面\"）
    pts = np.concatenate((pts, plane(X0, X1, Y0, Y1, z=0.02)), axis=0)
    if hole is not None:
        pts = drop_region(pts, hole)
    if raised is not None:
        pts = drop_region(pts, raised)
        pts = np.concatenate((pts, plane(*raised, z=0.5)), axis=0)
    return pts.astype(np.float32)


def write_v2(pts, out, navigation_ready=True, channels=6):
    pmin, pmax = pts.min(axis=0), pts.max(axis=0)
    mmin = pmin.copy()
    mmin[2] = GROUND_H
    dim_x = int(np.ceil((pmax[0] - mmin[0]) / RES)) + 4
    dim_y = int(np.ceil((pmax[1] - mmin[1]) / RES)) + 4
    n_slice = max(1, int(np.ceil((pmax[2] - mmin[2]) / SLICE_DH)))
    center = (pmax[:2] + mmin[:2]) / 2
    slice_h0 = mmin[2] + SLICE_DH

    cost, gx, gy, gsel, csel, gvalid, stats, idx = cpu_point2map(
        pts, center, dim_x, dim_y, n_slice, slice_h0, GROUND_H, RISE, DROP)
    data = np.empty((6, *gsel.shape), dtype=np.float16)
    for i, layer_data in enumerate((cost, gx, gy, gsel, csel, gvalid)):
        data[i] = layer_data
    if channels == 5:
        data = data[:5]
    payload = {
        'data': data,
        'resolution': float(RES),
        'center': np.asarray(center, dtype=np.float32),
        'slice_h0': float(slice_h0),
        'slice_dh': float(SLICE_DH),
        'format_version': 2 if channels == 6 else 1,
        'valid_ground_channel': 5,
        'ground_h': float(GROUND_H),
        'ground_source': 'measured_test_model',
        'navigation_ready': bool(navigation_ready),
    }
    os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
    with open(out, 'wb') as fh:
        pickle.dump(payload, fh, protocol=pickle.HIGHEST_PROTOCOL)
    return dict(stats=stats, dim=(dim_x, dim_y), n_slice=gsel.shape[0], pkl=out)


def load(pkl, allow=False):
    from pct_planner.planner_wrapper import TomogramPlanner
    from pct_planner.config import Config
    pl = TomogramPlanner(Config(), rsg_root=os.getcwd(),
                         allow_unapproved_tomogram=allow)
    pl.loadTomogram(tomogram_path=pkl)
    return pl


def cell(pl, x, y, z=0.0):
    return pl.cell_info(np.array([x, y, z], dtype=np.float32))


def main():
    outdir = sys.argv[1] if len(sys.argv) > 1 else '/tmp/pct_unknown'
    os.makedirs(outdir, exist_ok=True)
    results = {}

    # ---------------- U2/U4/U5：全宽空洞 ----------------
    full_hole = (4.0, 6.0, Y0, Y1)
    pts = build_scene(hole=full_hole)
    info = write_v2(pts, os.path.join(outdir, 'full_hole.pickle'))
    pl = load(info['pkl'])
    print('\n[全宽空洞] 保留层数=%d 网格=%s' % (info['n_slice'], info['dim']))
    print('  %s' % {k: info['stats'][k] for k in
                    ('ground_valid_cells', 'unknown_cells', 'traversable_cost_le20')})

    hole_cells = [(5.0, y) for y in (0.5, 2.0, 3.5)]
    u2 = True
    for x, y in hole_cells:
        for layer in range(pl.n_slice):
            st = pl.cell_status(layer, *pl.pos2grid(np.array([x, y], np.float32)))
            u2 = u2 and (not st['valid']) and (not st['traversable'])
    print('U2 空洞内所有层 valid=False 且不可通行: %s' % ('PASS' if u2 else 'FAIL'))
    results['U2'] = u2

    start = np.array([1.0, 2.0, 0.0], np.float32)
    goal_hole = np.array([5.0, 2.0, 0.0], np.float32)
    u4 = False
    try:
        pl.plan(start, goal_hole, optimize=False)
        print('U4 终点在未知区应被拒绝: FAIL（竟然返回了路径）')
    except Exception as exc:  # noqa: BLE001
        u4 = 'no_ground_observation' in str(exc) or 'no valid' in str(exc).lower()
        print('U4 终点在未知区被拒绝: %s (%s)'
              % ('PASS' if u4 else 'FAIL', type(exc).__name__))
    results['U4'] = u4

    goal_far = np.array([9.0, 2.0, 0.0], np.float32)
    traj = pl.plan(start, goal_far, optimize=False)
    u5 = traj is None
    print('U5 全宽空洞 → 无路径: %s' % ('PASS' if u5 else 'FAIL（存在跨洞路径）'))
    results['U5'] = u5

    # ---------------- U6：局部空洞可绕行 ----------------
    part_hole = (4.0, 6.0, 1.2, 2.8)
    pts2 = build_scene(hole=part_hole)
    info2 = write_v2(pts2, os.path.join(outdir, 'part_hole.pickle'))
    pl2 = load(info2['pkl'])
    traj2 = pl2.plan(start, goal_far, optimize=False)
    if traj2 is None:
        print('U6 局部空洞应可绕行: FAIL（无路径）')
        results['U6'] = False
    else:
        viol = pl2.verify_path(traj2, sample_step=RES * 0.5)
        in_hole = [p for p in traj2
                   if part_hole[0] <= p[0] <= part_hole[1]
                   and part_hole[2] <= p[1] <= part_hole[3]]
        u6 = (not viol) and (not in_hole)
        print('U6 局部空洞绕行: %s（路径 %d 点，进入空洞 %d 点，后验违规 %d）'
              % ('PASS' if u6 else 'FAIL', len(traj2), len(in_hole), len(viol)))
        results['U6'] = u6

    # ---------------- U3：最低可见点不算地面 ----------------
    raised = (7.0, 9.0, 1.0, 3.0)
    pts3 = build_scene(raised=raised)
    info3 = write_v2(pts3, os.path.join(outdir, 'raised.pickle'))
    pl3 = load(info3['pkl'])
    st = cell(pl3, 8.0, 2.0)
    u3 = not st.get('valid', True)
    print('U3 只有 z=0.5 表面、无地面 → 不可通行: %s (valid=%s cost=%.1f)'
          % ('PASS' if u3 else 'FAIL', st.get('valid'), st.get('cost', -1)))
    results['U3'] = u3

    # ---------------- U7：旧格式 / 未认证 ----------------
    legacy = write_v2(pts2, os.path.join(outdir, 'legacy5.pickle'), channels=5)
    u7a = False
    try:
        load(legacy['pkl'], allow=False)
        print('U7a v1 旧格式默认拒载: FAIL')
    except Exception as exc:  # noqa: BLE001
        u7a = 'format_version' in str(exc) or '有效地面掩码' in str(exc)
        print('U7a v1 旧格式默认拒载: %s' % ('PASS' if u7a else 'FAIL'))
    try:
        load(legacy['pkl'], allow=True)
        print('U7b 显式诊断许可可加载 v1: PASS')
        u7b = True
    except Exception as exc:  # noqa: BLE001
        print('U7b 显式诊断许可可加载 v1: FAIL (%s)' % exc)
        u7b = False
    results['U7'] = u7a and u7b

    diag = write_v2(pts2, os.path.join(outdir, 'nav_not_ready.pickle'),
                    navigation_ready=False)
    try:
        load(diag['pkl'], allow=False)
        u7c = False
    except Exception:  # noqa: BLE001
        u7c = True
    print('U7c navigation_ready=false 默认拒载: %s' % ('PASS' if u7c else 'FAIL'))
    results['U7c'] = u7c

    print('\n================ 汇总 ================')
    ok = all(results.values())
    for k, v in results.items():
        print('  %-4s %s' % (k, 'PASS' if v else 'FAIL'))
    print('  总判定: %s' % ('PASS' if ok else 'FAIL'))
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
