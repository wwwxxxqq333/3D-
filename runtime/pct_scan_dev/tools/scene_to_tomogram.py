#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把合成场景点云写成 v2 tomogram，供 PCT→SCAN 全链路测试使用。

与 synthetic_scene_pub 共用同一份几何定义，保证"点云看到的障碍"和
"tomogram 里的障碍"是同一个场景、同一个世界系（camera_init）。

用法：
  python3 tools/scene_to_tomogram.py --scene corner --out /tmp/corner.pickle \
      --ground-z -0.043
"""
import argparse
import os
import pickle
import sys

import numpy as np

DEV = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(DEV, 'tests'))
sys.path.insert(0, os.path.join(DEV, 'tools'))

from airy_bag_to_tomogram import RES, SLICE_DH, cpu_point2map  # noqa: E402


def build_scene_points(scene):
    from synthetic_scene_pub import SCENES, make_box, make_ground
    spec = SCENES[scene]
    parts = [make_ground()]
    for ob in spec['obstacles']:
        parts.append(make_box(ob['cx'], ob['cy'], ob['half'], ob['z_lo'],
                              ob['z_hi'], half_y=ob.get('half_y')))
    return np.concatenate(parts, axis=0).astype(np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scene', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--ground-z', type=float, default=-0.043)
    ap.add_argument('--rise-max', type=float, default=0.05)
    ap.add_argument('--drop-max', type=float, default=0.50)
    a = ap.parse_args()

    pts = build_scene_points(a.scene)
    pmin, pmax = pts.min(axis=0), pts.max(axis=0)
    mmin = pmin.copy()
    mmin[2] = a.ground_z
    dim_x = int(np.ceil((pmax[0] - mmin[0]) / RES)) + 4
    dim_y = int(np.ceil((pmax[1] - mmin[1]) / RES)) + 4
    # 至少 1 层；本合成场景 z 范围 < 0.5 m 时只有 1 层
    n_slice = max(1, int(np.ceil((pmax[2] - mmin[2]) / SLICE_DH)))
    center = (pmax[:2] + mmin[:2]) / 2
    slice_h0 = mmin[2] + SLICE_DH

    cost, gx, gy, gsel, csel, gvalid, stats, idx = cpu_point2map(
        pts, center, dim_x, dim_y, n_slice, slice_h0,
        a.ground_z, a.rise_max, a.drop_max)

    data = np.empty((6, *gsel.shape), dtype=np.float16)
    for i, layer_data in enumerate((cost, gx, gy, gsel, csel, gvalid)):
        data[i] = layer_data
    payload = {
        'data': data,
        'resolution': float(RES),
        'center': np.asarray(center, dtype=np.float32),
        'slice_h0': float(slice_h0),
        'slice_dh': float(SLICE_DH),
        'format_version': 2,
        'valid_ground_channel': 5,
        'ground_h': float(a.ground_z),
        'ground_source': 'synthetic_test_model',
        'navigation_ready': True,
    }
    os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
    with open(a.out, 'wb') as fh:
        pickle.dump(payload, fh, protocol=pickle.HIGHEST_PROTOCOL)

    print('scene=%s points=%d grid=%dx%dx%d kept_layers=%d'
          % (a.scene, len(pts), dim_x, dim_y, n_slice, gsel.shape[0]))
    print('  valid=%d unknown=%d traversable=%d'
          % (stats['ground_valid_cells'], stats['unknown_cells'],
             stats['traversable_cost_le20']))
    print('  out=%s' % a.out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
