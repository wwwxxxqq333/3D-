#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在真实 bag 生成的 tomogram 上做诊断性规划，报告实际结果（不做美化）。

用法：
  python3 tools/pct_probe_real.py --tomogram X.pickle --start x,y,z --goal x,y,z
可选：
  --allow-unapproved   允许加载 v1/无有效地面掩码的旧文件（仅诊断，结果不得放行）
  --optimize           同时测试优化后轨迹

输出包括：格式版本、有效地面格/未知格/可通行格、起终点状态、A* 与优化结果、
以及后验逐点校验结果。任何一步拒绝都会打印明确原因。
"""
import argparse
import os
import sys

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tomogram', required=True)
    ap.add_argument('--start', required=True, help='x,y,z')
    ap.add_argument('--goal', required=True, help='x,y,z')
    ap.add_argument('--allow-unapproved', action='store_true')
    ap.add_argument('--optimize', action='store_true')
    ap.add_argument('--out', default='')
    a = ap.parse_args()

    from pct_planner.planner_wrapper import TomogramPlanner, EndpointRejectedError
    from pct_planner.config import Config

    s = np.array([float(v) for v in a.start.split(',')], dtype=np.float32)
    g = np.array([float(v) for v in a.goal.split(',')], dtype=np.float32)

    pl = TomogramPlanner(Config(), rsg_root=os.getcwd(),
                         allow_unapproved_tomogram=a.allow_unapproved)
    try:
        pl.loadTomogram(tomogram_path=a.tomogram)
    except ValueError as exc:
        print('加载被拒绝: %s' % exc)
        return 2

    valid = pl.ground_valid
    effective = pl.trav_effective
    print('tomogram: %s' % a.tomogram)
    print('  format_version=%d ground_source=%s navigation_ready=%s'
          % (pl.format_version, pl.ground_source, pl.navigation_ready))
    print('  resolution=%.3f center=%s slice_h0=%.3f slice_dh=%.3f n_slice=%d dim=%s'
          % (pl.resolution, np.round(pl.center, 3), pl.slice_h0, pl.slice_dh,
             pl.n_slice, pl.map_dim))
    total = valid.size
    print('  有效地面格 %d (%.2f%%) | 未知格 %d (%.2f%%) | 可通行(cost<=20) %d (%.2f%%)'
          % (int(valid.sum()), 100.0 * valid.sum() / total,
             int((~valid).sum()), 100.0 * (~valid).sum() / total,
             int((valid & (effective <= 20.0)).sum()),
             100.0 * (valid & (effective <= 20.0)).sum() / total))
    print('  旧语义 cost==0 格 %d | 掩码后 cost==0 格 %d'
          % (int((pl.trav <= 0.0).sum()), int((valid & (effective <= 0.0)).sum())))

    for name, p in (('start', s), ('goal', g)):
        res = pl.resolve_endpoint(name, p)
        print('  %-5s xyz=(%.2f,%.2f,%.2f) ok=%s reason=%s valid=%s cost=%s '
              'height=%s layer=%s'
              % (name, p[0], p[1], p[2], res.get('ok'), res.get('reason'),
                 res.get('valid'), res.get('cost'), res.get('height'),
                 res.get('layer')))

    try:
        traj = pl.plan(s, g, optimize=a.optimize)
    except EndpointRejectedError as exc:
        print('\n规划结果: 明确拒绝 → %s' % exc)
        print('  last_result: %s' % pl.last_result)
        return 1
    except ValueError as exc:
        print('\n规划结果: 拒绝 → %s' % exc)
        print('  last_result: %s' % pl.last_result)
        return 1

    print('\n规划结果: %s' % pl.last_result.get('status'))
    if traj is None:
        print('  无路径（A* 未找到满足同一掩码与代价阈值的通路）')
        return 1
    print('  路径来源=%s 点数=%d' % (pl.last_result.get('path_source'), len(traj)))
    print('  z 范围 [%.3f, %.3f]' % (traj[:, 2].min(), traj[:, 2].max()))
    dz = np.abs(np.diff(traj[:, 2]))
    dxy = np.hypot(np.diff(traj[:, 1]), np.diff(traj[:, 0]))
    print('  相邻点 |dz| max=%.4f ; 水平步长中位=%.4f ; max|dz|/dxy=%.2f'
          % (dz.max(), np.median(dxy), (dz / np.maximum(dxy, 1e-9)).max()))
    violations = pl.verify_path(traj)
    print('  后验逐点校验: %s'
          % ('PASS（无违规）' if not violations else 'FAIL %d 项' % len(violations)))
    for v in violations[:5]:
        print('    %s' % v)
    dseg = np.hypot(np.hypot(np.diff(traj[:, 0]), np.diff(traj[:, 1])), np.diff(traj[:, 2]))
    print('  总长 %.2f m' % dseg.sum())
    if a.out:
        np.save(a.out, traj)
        print('  轨迹已存 %s' % a.out)
    return 0 if not violations else 1


if __name__ == '__main__':
    raise SystemExit(main())
