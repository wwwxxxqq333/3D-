#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从现有 FAST-LIO bag 生成 PCT tomogram，并报告**真实**可通行性统计。

严格不做的事：
  · 不补造地面点
  · 不把未知填成空闲或障碍（用算法本身的定义，并如实报告"无点=大 interval"这一
    上游性质带来的后果）
  · 不下调任何门槛

算法与 combo 版 scripts/generate_pct_tomogram.py 的 CPU 后端保持一致
（同样的 tombstone 规则、同样的层简化规则、同样的 float16 落盘）。
"""
import argparse
import json
import os
import pickle
import sys

import numpy as np

RES = 0.10
SLICE_DH = 0.50
KERNEL = 5
INTERVAL_MIN = 0.50
INTERVAL_FREE = 0.65
SLOPE_MAX = 0.40
STEP_MAX = 0.20
STANDABLE_RATIO = 0.20
COST_BARRIER = 50.0
SAFE_MARGIN = 0.40
INFLATION = 0.20


def read_bag_clouds(bag_dir, stride=1, max_frames=None):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    cls = get_message('sensor_msgs/msg/PointCloud2')
    out = []
    idx = 0
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic != '/cloud_registered':
            continue
        if idx % stride:
            idx += 1
            continue
        idx += 1
        msg = deserialize_message(raw, cls)
        names = [f.name for f in msg.fields]
        off = {n: msg.fields[names.index(n)].offset for n in ('x', 'y', 'z')}
        n = msg.width * msg.height
        row = np.frombuffer(bytes(msg.data[:n * msg.point_step]),
                            dtype=np.uint8).reshape(n, msg.point_step)
        xyz = np.stack([row[:, off[k]:off[k] + 4].copy().view('<f4').reshape(-1)
                        for k in ('x', 'y', 'z')], axis=1)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        out.append(xyz.astype(np.float32))
        if max_frames and len(out) >= max_frames:
            break
    return out


def cpu_point2map(points, center, dim_x, dim_y, n_slice, slice_h0,
                  ground_h, ground_rise_max=0.05, ground_drop_max=0.50):
    from scipy import ndimage
    half = KERNEL // 2
    step_stand = 1.2 * RES * np.tan(SLOPE_MAX)
    standable_th = int(STANDABLE_RATIO * (2 * half + 1) ** 2) - 1

    rel = (points[:, :2] - np.asarray(center, dtype=np.float32)) / RES
    xy = np.where(rel >= 0, np.floor(rel + 0.5), np.ceil(rel - 0.5)).astype(np.int32)
    xy[:, 0] += dim_x // 2
    xy[:, 1] += dim_y // 2
    keep = ((xy[:, 0] >= 0) & (xy[:, 0] < dim_x)
            & (xy[:, 1] >= 0) & (xy[:, 1] < dim_y))
    xy = xy[keep]
    z = points[keep, 2]
    flat = xy[:, 0] * dim_y + xy[:, 1]
    L = dim_x * dim_y

    g = np.full((n_slice, L), -1e6, dtype=np.float32)
    c = np.full((n_slice, L), 1e6, dtype=np.float32)
    for layer in range(n_slice):
        sh = slice_h0 + layer * SLICE_DH
        low = z <= sh
        np.maximum.at(g[layer], flat[low], z[low])
        np.minimum.at(c[layer], flat[~low], z[~low])
    g = g.reshape(n_slice, dim_x, dim_y)
    c = c.reshape(n_slice, dim_x, dim_y)

    gsq = np.zeros_like(g)
    gmax = np.zeros_like(g)
    dx = np.maximum((g[:, 1:-1, :] - g[:, :-2, :]) ** 2, (g[:, 1:-1, :] - g[:, 2:, :]) ** 2)
    dy = np.maximum((g[:, :, 1:-1] - g[:, :, :-2]) ** 2, (g[:, :, 1:-1] - g[:, :, 2:]) ** 2)
    gsq[:, 1:-1, 1:-1] = dx[:, :, 1:-1] + dy[:, 1:-1, :]
    gmax[:, 1:-1, 1:-1] = np.maximum(dx[:, :, 1:-1], dy[:, 1:-1, :])

    interval = c - g
    trav = np.maximum(0.0, 20.0 * (INTERVAL_FREE - interval)).astype(np.float32)
    barrier = interval < INTERVAL_MIN
    stats = {
        'cells_total': int(interval.size),
        'ground_observed_raw': int((g > -1e6).sum()),
        'ceiling_observed': int((c < 1e6).sum()),
        'interval_huge_both_missing': int(((g <= -1e6) & (c >= 1e6)).sum()),
        'barrier_interval': int(barrier.sum()),
    }
    standable = gsq <= step_stand ** 2
    crossable = gmax <= STEP_MAX ** 2
    nb = np.ones((1, 2 * half + 1, 2 * half + 1), dtype=np.int16)
    scount = ndimage.convolve(standable.astype(np.int16), nb, mode='constant', cval=0)
    crossing = ~standable
    barrier |= crossing & (~crossable | (scount < standable_th))
    trav[standable] += 15.0 * gsq[standable] / max(step_stand ** 2, 1e-12)
    acc = crossing & ~barrier
    trav[acc] += 20.0 * gmax[acc] / max(STEP_MAX ** 2, 1e-12)
    trav[barrier] = COST_BARRIER
    stats['barrier_final'] = int(barrier.sum())
    stats['free_cells'] = int((trav <= 0.0).sum())
    stats['cheap_cells'] = int((trav < 5.0).sum())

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
                                                   mode='constant', cval=-np.inf))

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
    gsel = np.where(g[idx] > -1e6, g[idx], np.nan)
    csel = np.where(c[idx] < 1e6, c[idx], np.nan)
    # ---- 有效地面观测掩码（与 GPU kernel 同规则）----
    # 1) 该层该格至少有一个 z<=slice 的实测点
    # 2) 累积地面高度落在实测地面带 [ground_h-drop, ground_h+rise] 内
    # 高过 ground_h+rise 的"最低可见点"不是地面（例如本车 Airy 仰装看到的
    # 天花板/墙上沿），一律判 unknown 并按 barrier 处理。
    valid = ((g[idx] > -1e6 + 1.0)
             & (g[idx] >= ground_h - ground_drop_max)
             & (g[idx] <= ground_h + ground_rise_max))
    cost = cost.copy()
    cost[~valid] = COST_BARRIER

    stats['ground_valid_cells'] = int(valid.sum())
    stats['unknown_cells'] = int((~valid).sum())
    stats['traversable_cells'] = int((valid & (cost < COST_BARRIER)).sum())
    stats['traversable_cost_le20'] = int((valid & (cost <= 20.0)).sum())
    # 掩码前（旧行为）的"自由"统计，用于前后对比
    stats['free_cells_legacy'] = int((trav <= 0.0).sum())
    stats['free_cells_effective'] = int((valid & (cost <= 0.0)).sum())
    gx = np.zeros_like(gsel)
    gy = np.zeros_like(gsel)
    gx[:, 1:-1, :] = cost[:, 2:, :] - cost[:, :-2, :]
    gy[:, :, 1:-1] = cost[:, :, 2:] - cost[:, :, :-2]
    return cost, gx, gy, gsel, csel, valid.astype(np.float32), stats, idx


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--stride', type=int, default=1)
    ap.add_argument('--max-frames', type=int, default=0)
    ap.add_argument('--z-min', type=float, default=None,
                    help='可选：只保留 z>=该值的点（默认不裁）')
    ap.add_argument('--z-max', type=float, default=None,
                    help='可选：只保留 z<=该值的点（默认不裁）')
    ap.add_argument('--ground-z', type=float, default=None,
                    help='实测/标定的地面高度（必填，除非显式使用 --ground-z-from-min-z）')
    ap.add_argument('--ground-z-from-min-z', action='store_true',
                    help='诊断专用：把点云最低点当地面。产物 navigation_ready=false')
    ap.add_argument('--ground-rise-max', type=float, default=0.05,
                    help='地面高度带上界（相对 ground_z）。不得超过已验证的越障能力；'
                         '未实测前只允许测量噪声（5 cm），否则会把 10 cm 箱顶当地面。')
    ap.add_argument('--ground-drop-max', type=float, default=0.50,
                    help='地面高度带下界（相对 ground_z）')
    args = ap.parse_args()

    if args.ground_z is None and not args.ground_z_from_min_z:
        print('错误：必须给出 --ground-z（实测/标定值）。\n'
              '  本工具禁止把点云最低点默认当地面；若只是做诊断，\n'
              '  显式加 --ground-z-from-min-z，产物会被标记为不可用于正式导航。',
              file=sys.stderr)
        return 2
    if args.ground_z is not None and args.ground_z_from_min_z:
        print('错误：--ground-z 与 --ground-z-from-min-z 互斥', file=sys.stderr)
        return 2

    frames = read_bag_clouds(args.bag, args.stride, args.max_frames or None)
    pts = np.concatenate(frames, axis=0)
    n_raw = len(pts)
    if args.z_min is not None:
        pts = pts[pts[:, 2] >= args.z_min]
    if args.z_max is not None:
        pts = pts[pts[:, 2] <= args.z_max]
    print('[tomogram] 帧数 %d | 原始点 %d | 裁剪后 %d' % (len(frames), n_raw, len(pts)))
    if len(pts) == 0:
        print('错误：裁剪后无点', file=sys.stderr)
        return 2

    pmin, pmax = pts.min(axis=0), pts.max(axis=0)
    if args.ground_z is not None:
        ground_h = float(args.ground_z)
        ground_source = 'measured'
        navigation_ready = True
    else:
        ground_h = float(pmin[2])
        ground_source = 'min_z_diagnostic'
        navigation_ready = False
        print('[tomogram] 警告：ground_h 取自点云最低点 %.3f，仅用于诊断；'
              '产物 navigation_ready=false' % ground_h)
    mmin = pmin.copy()
    mmin[2] = ground_h
    dim_x = int(np.ceil((pmax[0] - mmin[0]) / RES)) + 4
    dim_y = int(np.ceil((pmax[1] - mmin[1]) / RES)) + 4
    n_slice = int(np.ceil((pmax[2] - mmin[2]) / SLICE_DH))
    center = (pmax[:2] + mmin[:2]) / 2
    slice_h0 = mmin[2] + SLICE_DH
    print('[tomogram] 点云范围 x[%.3f,%.3f] y[%.3f,%.3f] z[%.3f,%.3f]'
          % (pmin[0], pmax[0], pmin[1], pmax[1], pmin[2], pmax[2]))
    print('[tomogram] ground_h=%.3f ⇒ slice_h0=%.3f slice_dh=%.3f n_slice_init=%d'
          % (ground_h, slice_h0, SLICE_DH, n_slice))
    print('[tomogram] 初始网格 %d x %d x %d = %s cells'
          % (dim_x, dim_y, n_slice, format(dim_x * dim_y * n_slice, ',')))

    cost, gx, gy, gsel, csel, gvalid, stats, idx = cpu_point2map(
        pts, center, dim_x, dim_y, n_slice, slice_h0,
        ground_h, args.ground_rise_max, args.ground_drop_max)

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
        'ground_h': float(ground_h),
        'ground_source': ground_source,
        'navigation_ready': bool(navigation_ready),
    }
    os.makedirs(os.path.dirname(args.out) or '.', exist_ok=True)
    with open(args.out, 'wb') as fh:
        pickle.dump(payload, fh, protocol=pickle.HIGHEST_PROTOCOL)

    meta = {
        'bag': os.path.abspath(args.bag),
        'frames': len(frames), 'stride': args.stride,
        'points_raw': int(n_raw), 'points_used': int(len(pts)),
        'z_crop': [args.z_min, args.z_max],
        'resolution': RES, 'slice_dh': SLICE_DH,
        'ground_h': ground_h, 'slice_h0': float(slice_h0),
        'center': [float(center[0]), float(center[1])],
        'grid_initial': [dim_x, dim_y, n_slice],
        'kept_layer_indices': idx,
        'kept_layers': int(gsel.shape[0]),
        'stats_initial': stats,
        'artifact_dtype': 'float16',
        'format_version': 2,
        'ground_source': ground_source,
        'navigation_ready': bool(navigation_ready),
        'note': ('ground_h=%s；v2 格式含有效地面掩码 (channel 5)' % ground_source),
    }
    with open(args.out + '.meta.json', 'w', encoding='utf-8') as fh:
        json.dump(meta, fh, ensure_ascii=False, indent=2)

    print('\n--- 可通行性真实统计（保留 %d 层）---' % gsel.shape[0])
    print('  总格数                    %s' % format(stats['cells_total'], ','))
    print('  原始 ground 观测（哨兵前）%s (%.2f%%)'
          % (format(stats['ground_observed_raw'], ','),
             100.0 * stats['ground_observed_raw'] / stats['cells_total']))
    print('  有效地面格（含高度带）    %s (%.2f%%)'
          % (format(stats['ground_valid_cells'], ','),
             100.0 * stats['ground_valid_cells'] / stats['cells_total']))
    print('  未知格（无可信地面）      %s (%.2f%%)'
          % (format(stats['unknown_cells'], ','),
             100.0 * stats['unknown_cells'] / stats['cells_total']))
    print('  可通行格 cost<50          %s (%.2f%%)'
          % (format(stats['traversable_cells'], ','),
             100.0 * stats['traversable_cells'] / stats['cells_total']))
    print('  可通行格 cost<=20         %s'
          % format(stats['traversable_cost_le20'], ','))
    print('  掩码前 cost==0（旧行为）  %s'
          % format(stats['free_cells_legacy'], ','))
    print('  掩码后 cost==0            %s'
          % format(stats['free_cells_effective'], ','))
    print('  ceiling 观测格            %s'
          % format(stats['ceiling_observed'], ','))
    print('  ground/ceiling 都无       %s'
          % format(stats['interval_huge_both_missing'], ','))
    print('  保留层数 %d（原 %d），保留下标 %s'
          % (gsel.shape[0], n_slice, idx))
    print('  navigation_ready = %s (ground_source=%s)'
          % (navigation_ready, ground_source))
    print('\n产物: %s (%.2f MiB)'
          % (args.out, os.path.getsize(args.out) / 2 ** 20))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
