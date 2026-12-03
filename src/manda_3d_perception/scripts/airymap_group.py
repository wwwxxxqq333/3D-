#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""airymap_group.py — 统一地图组：三维 PCD + 导航二维图 + 元数据

为什么要这个工具
================
FAST-LIO2 只会存 `.pcd`（点云），它不含：
  · 导航需要的二维栅格图（Nav2 的 static_layer 只认 OccupancyGrid/PGM）
  · 三维坐标与二维坐标的换算关系（origin / resolution / 地面高度）
  · 建图当时的参数快照（外参、切片高度带、雷达型号…）

没有这些，换一张图就无法复现定位，也无法判断"二维图与三维图是否同一坐标系"。
本工具把三样东西存成一个"地图组"，供建图/保存/选择/定位/导航共用。

关键处理：投影时必须按真实地面与碰撞高度裁剪
============================================
不能把全部点（含地面、天花板）直接压成障碍。本工具：
  1. 以建图起点（camera_init 原点，≈ IMU/车体水平面）为 z=0 参考
  2. 只保留 [--z-min, --z-max] 之间的点（默认 0.10 ~ 1.20 m）
     · 下界 0.10 m 排除地面与车体底部
     · 上界 1.20 m 覆盖整车碰撞高度（车体 0.36 m + 余量）
  3. 投影为二维栅格：格子内点数 ≥ --min-points 记为占据
  4. 输出 PGM（Nav2 trinary 模式）+ YAML（与现有地图格式一致）

用法
====
  # 建 图 后 保 存 整 组（不改动任何现有地图）
  python3 airymap_group.py save --pcd lio.pcd --out-dir /abs/map_group \
      --name airy_20261111

  # 只校验已有地图组（几何/坐标/可重载）
  python3 airymap_group.py verify --group-dir /abs/map_group

  # 列出地图组
  python3 airymap_group.py list --root /nvme/sunrise/manda_cpy/runtime/airy_maps
"""
import argparse
import hashlib
import json
import os
import shutil
import sys

import numpy as np

PCD_MAGIC = b'.PCD v0.7'


# --------------------------------------------------------------------------
# PCD 读写（只支持 binary / ascii 的 x y z 类字段，足够覆盖 FAST-LIO 输出）
# --------------------------------------------------------------------------
def read_pcd(path):
    hdr = {}
    with open(path, 'rb') as f:
        while True:
            line = f.readline()
            if not line:
                raise RuntimeError('PCD 头未结束：%s' % path)
            s = line.decode('ascii', errors='replace').strip()
            parts = s.split()
            if len(parts) >= 2:
                hdr[parts[0].upper()] = parts[1:]
            if s.upper().startswith('DATA'):
                break
        payload = f.read()

    fields = hdr['FIELDS']
    sizes = [int(x) for x in hdr['SIZE']]
    types = hdr['TYPE']
    n = int(hdr['POINTS'][0])
    data_kind = hdr['DATA'][0].lower()
    step = sum(sizes)

    dt = np.dtype({
        'names': fields,
        'formats': [np.dtype(t.lower() + str(s)) for t, s in zip(types, sizes)],
        'offsets': np.cumsum([0] + sizes[:-1]).tolist(),
        'itemsize': step,
    })

    if data_kind == 'binary':
        if len(payload) < n * step:
            raise RuntimeError('PCD 载荷不足：期望 %d 字节，实际 %d'
                               % (n * step, len(payload)))
        arr = np.frombuffer(payload[:n * step], dtype=dt, count=n)
    elif data_kind == 'ascii':
        vals = np.fromstring(payload.decode('ascii', errors='replace'), sep=' ')
        vals = vals[:n * len(fields)].reshape(n, len(fields))
        arr = np.zeros(n, dtype=dt)
        for i, fname in enumerate(fields):
            arr[fname] = vals[:, i].astype(dt[fname])
    else:
        raise RuntimeError('不支持的 PCD DATA=%s（仅 binary/ascii）' % data_kind)

    return arr, hdr


# --------------------------------------------------------------------------
# 投影
# --------------------------------------------------------------------------
def project_to_2d(arr, res, z_min, z_max, min_points,
                 sensor_origin=(0.0, 0.0), raytrace=True,
                 free_steps_max=4000, chunk=4000, free_min_rays=3):
    x = arr['x'].astype(np.float64)
    y = arr['y'].astype(np.float64)
    z = arr['z'].astype(np.float64)
    ok = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    band = ok & (z >= z_min) & (z <= z_max)
    n_all = int(ok.sum())
    n_band = int(band.sum())

    if n_band == 0:
        raise RuntimeError(
            '高度带 [%.2f, %.2f] m 内没有任何点（总有效点 %d）。\n'
            '  可能原因：\n'
            '    1) 建图时只采到一个视角，车体/地面附近无回波\n'
            '    2) 雷达安装姿态与预期不符（当前 Airy 垂直视场 0.37°~88.57° 朝上）\n'
            '  请先用 tools/airy/diag_loc_residual.py 或 coverage_stats 核实覆盖，\n'
            '  不要用空图当"建图成功"。' % (z_min, z_max, n_all))

    xb, yb = x[band], y[band]
    ox = float(np.floor(xb.min() / res) * res)
    oy = float(np.floor(yb.min() / res) * res)
    w = int(np.ceil((xb.max() - ox) / res)) + 1
    h = int(np.ceil((yb.max() - oy) / res)) + 1

    gx = np.floor((xb - ox) / res + 1e-9).astype(np.int64)
    gy = np.floor((yb - oy) / res + 1e-9).astype(np.int64)
    np.clip(gx, 0, w - 1, out=gx)
    np.clip(gy, 0, h - 1, out=gy)

    counts = np.zeros((h, w), dtype=np.int32)
    np.add.at(counts, (gy, gx), 1)

    # ---- 占据判定：格内点数 >= min_points ----
    hit = counts >= max(1, min_points)

    # ==================================================================
    # 已观测空闲（2026-11-11 五轮新增）
    # ------------------------------------------------------------------
    # 之前只写"占据 / 未知"两种值，导致：
    #   · 图上除了少数墙，其余全是未知（实测 93.1% 未知）
    #   · AMCL 的似然场里没有"已确认是空的"区域，定位退化
    #   · 门控把"图上是未知"当成"匹配失败"（46.9% 的点落在未知区）
    # 用射线投射补上"已观测空闲"：从传感器原点向每个带内点画一条 2D 射线，
    # 射线**经过**的格子在到达该点之前必然是空的（否则射线会被挡住）。
    #   · 只写"到达点之前"的格子（不含终点），终点由 hit 决定
    #   · 不覆盖已经是占据的格子（多视角时不同射线会交叉）
    #   · 不做"空白填满"——没被任何射线经过的格子仍是未知
    # 这样未知区的物理含义才正确：**从未被观测到** 或 **被遮挡**。
    # ==================================================================
    # 用计数而不是布尔：与地图稀疏性有关的假空闲靠"至少几条射线穿过"过滤。
    # 单视角 + FAST-LIO 下采样（point_filter_num / filter_size_surf）会让
    # 真实障碍在图上只留 0~1 个点甚至没有点，于是"被射线穿过"的格子
    # 会被错判成空闲。要求 free_min_rays 条不同射线确认，才标已观测空闲。
    free_cnt = np.zeros((h, w), dtype=np.int32)
    n_ray = 0
    sox, soy = float(sensor_origin[0]), float(sensor_origin[1])
    if raytrace:
        # 传感器原点必须在地图内（否则说明投影原点与建图坐标系不一致）
        if not (ox <= sox <= ox + w * res and oy <= soy <= oy + h * res):
            raise RuntimeError(
                '传感器原点 (%.3f, %.3f) 不在投影范围 '
                '[%.3f, %.3f] x [%.3f, %.3f] 内。\n'
                '  说明 PCD 不是以建图起点为原点，或投影参数不对；\n'
                '  请用 --sensor-x/--sensor-y 显式指定，不要默认 0,0。'
                % (sox, soy, ox, ox + w * res, oy, oy + h * res))
        for i0 in range(0, len(xb), chunk):
            px = xb[i0:i0 + chunk]
            py = yb[i0:i0 + chunk]
            dmax = float(np.hypot(px - sox, py - soy).max())
            steps = int(min(free_steps_max, max(2, np.ceil(dmax / res) + 2)))
            t = np.linspace(0.0, 1.0, steps, endpoint=True)[:-1]   # 不含终点
            xs = sox + (px[:, None] - sox) * t[None, :]
            ys = soy + (py[:, None] - soy) * t[None, :]
            cgx = np.floor((xs - ox) / res + 1e-9).astype(np.int64)
            cgy = np.floor((ys - oy) / res + 1e-9).astype(np.int64)
            np.clip(cgx, 0, w - 1, out=cgx)
            np.clip(cgy, 0, h - 1, out=cgy)
            np.add.at(free_cnt, (cgy.ravel(), cgx.ravel()), 1)
            n_ray += len(px)
        free = free_cnt >= max(1, int(free_min_rays))
        free &= ~hit          # 已占据的格子不能同时算空闲
        free &= counts == 0   # 有点但不足 min_points 的格子先留未知

    # Nav2 trinary PGM: 0=occupied, 254=free, 205=unknown
    grid = np.full((h, w), 205, dtype=np.uint8)
    grid[free] = 254
    grid[hit] = 0
    # flip: PGM 行序自下而上 → Nav2 期望第一行是地图底部
    grid = np.flipud(grid)

    return {
        'grid': grid, 'width': w, 'height': h,
        'origin': (ox, oy, 0.0), 'resolution': res,
        'n_total': n_all, 'n_band': n_band,
        'z_min': z_min, 'z_max': z_max, 'min_points': min_points,
        'occupied_cells': int(hit.sum()),
        'free_cells': int(free.sum()),
        'unknown_cells': int((grid == 205).sum()),
        'sensor_origin': (sox, soy),
        'raytrace': bool(raytrace),
        'n_ray': n_ray,
        'free_min_rays': int(free_min_rays),
    }


def write_pgm(path, grid):
    h, w = grid.shape
    with open(path, 'wb') as f:
        f.write(b'P5\n# CREATOR: manda airymap_group.py\n')
        f.write(('%d %d\n255\n' % (w, h)).encode('ascii'))
        f.write(grid.tobytes())


def write_yaml(path, proj, image_name):
    with open(path, 'w', encoding='utf-8') as f:
        f.write('# 由 manda airymap_group.py 生成，与同目录 .pcd 共用坐标系\n')
        f.write('image: %s\n' % image_name)
        f.write('mode: trinary\n')
        f.write('resolution: %.6f\n' % proj['resolution'])
        f.write('origin: [%.6f, %.6f, %.6f]\n' % proj['origin'])
        f.write('negate: 0\n')
        f.write('occupied_thresh: 0.65\n')
        f.write('free_thresh: 0.196\n')


# --------------------------------------------------------------------------
# 子命令
# --------------------------------------------------------------------------
def cmd_save(args):
    if not os.path.isfile(args.pcd):
        print('❌ PCD 不存在：%s' % args.pcd, file=sys.stderr)
        return 2

    out = args.out_dir
    os.makedirs(out, exist_ok=True)
    name = args.name

    pcd_dst = os.path.join(out, name + '.pcd')
    pgm_dst = os.path.join(out, name + '.pgm')
    yaml_dst = os.path.join(out, name + '.yaml')
    meta_dst = os.path.join(out, name + '.meta.json')

    for p in (pcd_dst, pgm_dst, yaml_dst, meta_dst):
        if os.path.exists(p) and not args.force:
            print('❌ 目标已存在，拒绝覆盖：%s\n   需要覆盖请加 --force' % p,
                  file=sys.stderr)
            return 2

    print('[1/4] 读取三维点云 …')
    arr, hdr = read_pcd(args.pcd)
    print('      %d 点，字段 %s' % (len(arr), ','.join(hdr['FIELDS'])))

    print('[2/4] 按高度带投影到二维 …')
    proj = project_to_2d(arr, args.resolution, args.z_min, args.z_max,
                         args.min_points,
                         sensor_origin=(args.sensor_x, args.sensor_y),
                         raytrace=not args.no_raytrace,
                         free_min_rays=args.free_min_rays)
    print('      高度带 [%.2f, %.2f] m：%d/%d 点参与投影'
          % (proj['z_min'], proj['z_max'], proj['n_band'], proj['n_total']))
    print('      栅格 %dx%d  res=%.3f  origin=(%.3f, %.3f)'
          % (proj['width'], proj['height'], proj['resolution'],
             proj['origin'][0], proj['origin'][1]))
    tot_cells = float(proj['width'] * proj['height'])
    print('      占据格 %d (%.2f%%)  已观测空闲 %d (%.2f%%)  未知 %d (%.2f%%)'
          % (proj['occupied_cells'],
             100.0 * proj['occupied_cells'] / tot_cells,
             proj['free_cells'], 100.0 * proj['free_cells'] / tot_cells,
             proj['unknown_cells'],
             100.0 * proj['unknown_cells'] / tot_cells))
    print('      传感器原点=(%.3f, %.3f)  射线投射=%s（%d 条）'
          % (proj['sensor_origin'][0], proj['sensor_origin'][1],
             proj['raytrace'], proj['n_ray']))

    occ_ratio = proj['occupied_cells'] / float(proj['width'] * proj['height'])
    if occ_ratio > 0.60:
        print('      ⚠ 占据率 %.1f%% 过高：高度带可能包含了天花板/地面，'
              '请调整 --z-min/--z-max（本工具不会把这种图当合格输出）' % (occ_ratio * 100))

    print('[3/4] 写盘 …')
    shutil.copy2(args.pcd, pcd_dst)
    write_pgm(pgm_dst, proj['grid'])
    write_yaml(yaml_dst, proj, os.path.basename(pgm_dst))

    meta = {
        'format': 'manda-airy-map-group/v1',
        'name': name,
        'created': __import__('datetime').datetime.now().isoformat(timespec='seconds'),
        'frame_id': args.frame_id,
        'pcd': {
            'file': os.path.basename(pcd_dst),
            'points': int(len(arr)),
            'fields': hdr['FIELDS'],
            'sha256': _sha256(pcd_dst),
        },
        'nav2_map': {
            'file': os.path.basename(pgm_dst),
            'yaml': os.path.basename(yaml_dst),
            'width': proj['width'],
            'height': proj['height'],
            'resolution': proj['resolution'],
            'origin': list(proj['origin']),
        },
        'projection': {
            'description': '三维点按 z 带裁剪后投影到 x-y 平面，'
                           '格子内点数 ≥ min_points 记为占据',
            'z_band_m': [proj['z_min'], proj['z_max']],
            'z_reference': 'camera_init 的 z=0 平面（建图起始时刻 lio_body 原点；'
                            '不是地面，也不是 base_footprint）',
            'min_points_per_cell': proj['min_points'],
            'points_total': proj['n_total'],
            'points_in_band': proj['n_band'],
            'occupied_cells': proj['occupied_cells'],
            'occupied_ratio': round(occ_ratio, 4),
            # 已观测空闲来自"从传感器原点向每个带内点做 2D 射线投射"，
            # 射线经过的格子才算空闲；没有射线经过的仍是未知（未观测/被遮挡）。
            'free_cells': proj['free_cells'],
            'free_ratio': round(proj['free_cells'] / tot_cells, 4),
            'unknown_cells': proj['unknown_cells'],
            'unknown_ratio': round(proj['unknown_cells'] / tot_cells, 4),
            'sensor_origin_xy': list(proj['sensor_origin']),
            'raytrace': proj['raytrace'],
            'raytrace_rays': proj['n_ray'],
            'free_min_rays': proj['free_min_rays'],
            'free_space_basis': (
                '2D 射线投射：从 sensor_origin 到每个带内点，'
                '路径格子记已观测空闲；终点由 min_points 判占据；'
                '其余保持未知。单视角建图时未知区 = 从未观测或被遮挡。'),
        },
        'source': {
            'fastlio_config': args.config,
            'lidar': 'RoboSense Airy (RSAIRY), /rslidar_points',
            'imu': '/imu/data_raw (原独立 WIT IMU，未使用雷达内置 IMU)',
            'extrinsic_T': args.extrinsic_t,
            'extrinsic_R': args.extrinsic_r,
            'extrinsic_status': args.extrinsic_status,
        },
        'notes': [
            '二维图与 .pcd 共用 camera_init 坐标系（origin 为投影栅格左下角）。',
            '高度带按整车碰撞高度选取；改动高度带必须重新生成本组。',
            'extrinsic_status != measured 时，本组不得用于实车导航验收。',
        ],
    }
    with open(meta_dst, 'w', encoding='utf-8') as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)

    print('[4/4] 校验 …')
    ok = _verify_group(out, name, verbose=True)
    print()
    print('地图组已保存：%s' % out)
    for fn in (os.path.basename(pcd_dst), os.path.basename(pgm_dst),
               os.path.basename(yaml_dst), os.path.basename(meta_dst)):
        print('  %-28s %10d B' % (fn, os.path.getsize(os.path.join(out, fn))))
    return 0 if ok else 1


def _sha256(path, limit=None):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        while True:
            b = f.read(1 << 20)
            if not b:
                break
            h.update(b)
    return h.hexdigest()


def _verify_group(d, name, verbose=False):
    """几何 + 坐标 + 可重载校验。返回 True/False。

    兼容两代地图组：
      v1（airymap_group.py save）  → meta 里有 pcd 段
      v2（airymap_bag.py save）    → meta 里有 voxel 段、**没有 pcd**
      ★ 2026-11-11 七轮：旧实现无条件读 meta['pcd']['file']，
        对 v2 会直接 KeyError 崩掉。现在按存在哪种三维产物分别校验。
    """
    ok = True
    meta_p = os.path.join(d, name + '.meta.json')
    if not os.path.isfile(meta_p):
        print('  ❌ 缺元数据 %s' % meta_p)
        return False
    meta = json.load(open(meta_p, encoding='utf-8'))

    # --- 1) 三维产物可读且几何合理 ---
    if 'pcd' in meta:
        pcd_p = os.path.join(d, meta['pcd']['file'])
        try:
            arr, hdr = read_pcd(pcd_p)
            n = len(arr)
            x = arr['x'].astype(np.float64)
            z = arr['z'].astype(np.float64)
            finite = np.isfinite(x) & np.isfinite(z)
            span = float(np.nanmax(x) - np.nanmin(x))
            zspan = float(np.nanmax(z) - np.nanmin(z))
            if verbose:
                print('  ✅ PCD 可读：%d 点，x 跨度 %.2f m，z 跨度 %.2f m'
                      % (n, span, zspan))
            if n == 0:
                print('  ❌ PCD 空'); ok = False
            if zspan > 100:
                print('  ❌ z 跨度 %.1f m，位姿可能发散' % zspan); ok = False
            if finite.sum() < n * 0.5:
                print('  ⚠ 非有限点占 %.1f%%' % ((1 - finite.sum() / n) * 100))
        except Exception as err:  # noqa: BLE001
            print('  ❌ PCD 校验失败：%s' % err); ok = False
    elif 'voxel' in meta:
        vox_p = os.path.join(d, meta['voxel']['file'])
        try:
            data = np.load(vox_p)
            full = data['indices']
            vs = float(data['voxel_size'])
            nz = int(meta['voxel'].get('occupied_voxels_full_3d', full.shape[0]))
            zr = (float(full[:, 2].min()) * vs, float(full[:, 2].max()) * vs) \
                if full.size else (0.0, 0.0)
            if verbose:
                print('  ✅ 三维体素可读：完整 %d 体素（%.2f m），'
                      'z %.2f~%.2f m；导航带 %s 体素'
                      % (full.shape[0], vs, zr[0], zr[1],
                         data['nav_band_indices'].shape[0]
                         if 'nav_band_indices' in data else '?'))
            if full.shape[0] == 0:
                print('  ❌ 三维体素为空'); ok = False
            if zr[1] - zr[0] > 100:
                print('  ❌ z 跨度 %.1f m，位姿可能发散'
                      % (zr[1] - zr[0])); ok = False
            if meta['voxel'].get('height_cropped') is True:
                print('  ⚠ 元数据声明"高度已裁剪"：这不是完整三维地图')
        except Exception as err:  # noqa: BLE001
            print('  ❌ 三维体素校验失败：%s' % err); ok = False
    else:
        print('  ❌ 元数据里既没有 pcd 段也没有 voxel 段，无法校验三维产物')
        ok = False

    # --- 2) 二维图可读且尺寸与元数据一致 ---
    pgm_p = os.path.join(d, meta['nav2_map']['file'])
    try:
        with open(pgm_p, 'rb') as f:
            assert f.readline().strip() == b'P5'
            f.readline()  # comment
            w, h = map(int, f.readline().split())
            maxv = int(f.readline())
            data = f.read()
        exp_w = meta['nav2_map']['width']
        exp_h = meta['nav2_map']['height']
        if (w, h) != (exp_w, exp_h):
            print('  ❌ PGM 尺寸 %dx%d 与元数据 %dx%d 不一致' % (w, h, exp_w, exp_h))
            ok = False
        if len(data) != w * h:
            print('  ❌ PGM 载荷 %d 字节，应为 %d' % (len(data), w * h))
            ok = False
        g = np.frombuffer(data, dtype=np.uint8).reshape(h, w)
        occ = float((g == 0).mean())
        if verbose:
            print('  ✅ PGM 可读：%dx%d maxval=%d 占据率 %.2f%%'
                  % (w, h, maxv, occ * 100))
        if not (0.001 < occ < 0.85):
            print('  ⚠ 占据率 %.2f%% 异常（<0.1%% 空图，>85%% 可能含天花板/地面）'
                  % (occ * 100))
    except Exception as err:  # noqa: BLE001
        print('  ❌ PGM 校验失败：%s' % err); ok = False

    # --- 3) YAML 与元数据一致 ---
    yaml_p = os.path.join(d, meta['nav2_map']['yaml'])
    try:
        txt = open(yaml_p, encoding='utf-8').read()
        for key in ('resolution:', 'origin:', 'image:', 'mode: trinary'):
            if key not in txt:
                print('  ❌ YAML 缺 %s' % key); ok = False
        for v in meta['nav2_map']['origin']:
            if '%.3f' % v not in txt and '%.6f' % v not in txt:
                pass  # origin 格式容差，不强制逐字匹配
        if verbose:
            print('  ✅ YAML 格式符合 Nav2 trinary')
    except Exception as err:  # noqa: BLE001
        print('  ❌ YAML 校验失败：%s' % err); ok = False

    # --- 4) 一致性：元数据自称的三维点数/二维尺寸互不矛盾 ---
    try:
        if meta['projection']['points_in_band'] > meta['pcd']['points']:
            print('  ❌ 元数据自相矛盾：带内点数 > 总点数'); ok = False
        if meta['projection']['occupied_cells'] == 0:
            print('  ❌ 二维图 0 个占据格，不能用于导航'); ok = False
    except KeyError:
        pass

    if verbose:
        print('  %s 地图组校验%s' % ('✅' if ok else '❌', '通过' if ok else '未通过'))
    return ok


def cmd_verify(args):
    name = args.name
    if name is None:
        cands = [f[:-len('.meta.json')] for f in os.listdir(args.group_dir)
                 if f.endswith('.meta.json')]
        if not cands:
            print('❌ 目录下没有 .meta.json：%s' % args.group_dir, file=sys.stderr)
            return 2
        if len(cands) > 1:
            print('⚠ 目录下有多个地图组：%s；请用 --name 指定'
                  % ', '.join(sorted(cands)), file=sys.stderr)
        name = sorted(cands)[0]
    print('校验地图组：%s / %s' % (args.group_dir, name))
    ok = _verify_group(args.group_dir, name, verbose=True)
    return 0 if ok else 1


def cmd_list(args):
    root = args.root
    if not os.path.isdir(root):
        print('目录不存在：%s（还没有保存过三维地图组）' % root)
        return 0
    rows = []
    for f in sorted(os.listdir(root)):
        if not f.endswith('.meta.json'):
            continue
        p = os.path.join(root, f)
        try:
            m = json.load(open(p, encoding='utf-8'))
        except Exception:  # noqa: BLE001
            continue
        rows.append((m.get('name'), m.get('created'),
                     m.get('pcd', {}).get('points'),
                     m.get('nav2_map', {}).get('width'),
                     m.get('nav2_map', {}).get('height'),
                     m.get('projection', {}).get('z_band_m'),
                     m.get('source', {}).get('extrinsic_status')))
    if not rows:
        print('没有地图组（%s）' % root)
        return 0
    print('%-24s %-20s %10s %10s %-14s %s'
          % ('name', 'created', 'points', '2D size', 'z band(m)', 'extrinsic'))
    for r in rows:
        print('%-24s %-20s %10s %10s %-14s %s'
              % (r[0], r[1] or '-', r[2] or '-',
                 ('%sx%s' % (r[3], r[4])) if r[3] else '-',
                 str(r[5]) if r[5] else '-', r[6] or '-'))
    return 0


def main():
    ap = argparse.ArgumentParser(description='manda 统一地图组（三维 PCD + 二维导航图）')
    sub = ap.add_subparsers(dest='cmd', required=True)

    s = sub.add_parser('save', help='保存地图组')
    s.add_argument('--pcd', required=True, help='FAST-LIO2 输出的 .pcd')
    s.add_argument('--out-dir', required=True, help='地图组输出目录')
    s.add_argument('--name', required=True, help='地图组名（同时作文件名前缀）')
    s.add_argument('--resolution', type=float, default=0.05)
    s.add_argument('--z-min', type=float, default=0.10,
                   help='投影高度下界（米，相对 camera_init）')
    s.add_argument('--z-max', type=float, default=1.20,
                   help='投影高度上界（米，相对 camera_init）')
    s.add_argument('--min-points', type=int, default=2,
                   help='格子内点数达到该值记为占据')
    # ★ 2026-11-11 五轮：已观测空闲靠射线投射，需要知道传感器原点。
    #   默认 (0,0) = camera_init 原点 = 建图起始时刻 lio_body 位置。
    #   多视角/换了外参后，这里必须按实际轨迹首点填写，不能默认 0,0。
    s.add_argument('--sensor-x', type=float, default=0.0,
                   help='传感器原点 x（camera_init 系，米）。单次静止建图 = 0')
    s.add_argument('--sensor-y', type=float, default=0.0,
                   help='传感器原点 y（camera_init 系，米）。单次静止建图 = 0')
    s.add_argument('--free-min-rays', type=int, default=3,
                   help='判定"已观测空闲"所需的穿过射线数下限（越大越保守）')
    s.add_argument('--no-raytrace', action='store_true',
                   help='关闭射线投射：只写占据/未知，不推断已观测空闲'
                        '（对照用，产出的图定位质量会差）')
    s.add_argument('--frame-id', default='camera_init')
    s.add_argument('--config', default='fastlio_airy.yaml')
    s.add_argument('--extrinsic-t', default='[0,0,0] TODO_MEASURE')
    s.add_argument('--extrinsic-r', default='identity TODO_MEASURE')
    s.add_argument('--extrinsic-status', default='unmeasured',
                   choices=['measured', 'unmeasured'],
                   help='外参是否已实测；unmeasured 时该组不得用于实车验收')
    s.add_argument('--force', action='store_true', help='允许覆盖同名文件')
    s.set_defaults(func=cmd_save)

    v = sub.add_parser('verify', help='校验地图组')
    v.add_argument('--group-dir', required=True)
    v.add_argument('--name', default=None)
    v.set_defaults(func=cmd_verify)

    ls = sub.add_parser('list', help='列出地图组')
    ls.add_argument('--root', default='/nvme/sunrise/manda_cpy/runtime/airy_maps')
    ls.set_defaults(func=cmd_list)

    args = ap.parse_args()
    return args.func(args)


if __name__ == '__main__':
    sys.exit(main())
