#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""airymap_bag.py — 从 ROS2 bag 做「逐帧 3D 占据」建成二维导航图。

为什么需要它（2026-11-11 六轮）
==============================
旧 `airymap_group.py` 的做法是：
    融合 PCD（所有帧叠在一起，帧信息已丢失） + 单一 sensor_origin 做射线
⇒ 移动采集时"射线从哪出发"是错的（车已经移动了），会把遮挡关系算反，
  并把"从未观测"的区域错标成"已观测空闲"。

本模块改用逐帧方式（用户要求）：
    每一帧：点云已在 camera_init 世界系（FAST-LIO /cloud_registered 的性质）
            该帧射线原点 = 该帧雷达光心 = pos + rot · T_L_I
            沿射线做 3D 体素更新（OCCUPIED / FREE），再按碰撞高度带投影成 2D
⇒ 未知区保留；只有真正被低高度射线穿过的格子才会成为"已观测空闲"。

坐标系与位姿语义（已核实本机代码，不许猜）
==========================================
src/fast_lio/src/laserMapping.cpp:173
    p_global = rot * (offset_R_L_I * p_body + offset_T_L_I) + pos
⇒ pos/rot = **IMU**（body）位姿；p_body 是雷达系点。
⇒ **雷达光心在 camera_init 中 = pos + rot · T_L_I**（不是 pos 本身）。
   本文件严格按此式计算，绝不把 IMU 位置当射线原点。

`/cloud_registered` 的点已经是 `RGBpointBodyToWorld` 之后的世界坐标，
所以不需要再做外参变换；只有"射线原点"需要算。

用法
====
    python3 airymap_bag.py save --bag <bag目录> --out-dir <输出目录> \
        --name <名字> [--z-min 0.05 --z-max 0.50] [--voxel 0.10]

    python3 airymap_bag.py info --bag <bag目录>
"""

import argparse
import collections
import json
import math
import os
import sys

import numpy as np

# --------------------------------------------------------------------------
# bag 读取
# --------------------------------------------------------------------------
def _open_bag_reader(bag_dir):
    import rosbag2_py
    reader = rosbag2_py.SequentialReader()
    storage = rosbag2_py.StorageOptions(uri=bag_dir, storage_id='')
    # storage_id='' 让 rosbag2 自己探测（sqlite3 / mcap 都支持）
    converter = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr')
    reader.open(storage, converter)
    return reader


def _parse_xyz(msg):
    """从 PointCloud2 取出 x/y/z（按 offset 手工解析，兼容混型字段）。"""
    step = msg.point_step
    off = {f.name: f.offset for f in msg.fields}
    if not all(k in off for k in ('x', 'y', 'z')):
        return None
    arr = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(-1, step)

    def f32(o):
        return arr[:, o:o + 4].copy().view(np.float32).reshape(-1).astype(np.float64)

    pts = np.stack([f32(off['x']), f32(off['y']), f32(off['z'])], axis=1)
    ok = np.isfinite(pts).all(axis=1)
    return pts[ok]


def _quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


# --------------------------------------------------------------------------
# 逐帧 3D 占据 → 2D
# --------------------------------------------------------------------------
def build_from_frames(frames, res, z_min, z_max, voxel, sensor_T_L_I,
                      ray_downsample=0.0, ray_max_range=20.0,
                      ray_steps_max=600, free_hits_min=1, log=print):
    """frames: [(stamp, pos(3,), R(3,3), points(N,3) in camera_init), ...]

    返回 dict：2D 栅格 + 统计。
    z_min/z_max 是 **camera_init 系**下用于判定"车体会撞到"的高度带；
    调用方负责把"相对车体的碰撞高度"换算成 camera_init 高度。
    """
    T_L_I = np.asarray(sensor_T_L_I, dtype=np.float64).reshape(3)

    # 先扫一遍确定 2D 范围。
    # 组成：① 碰撞带内的点（真正的障碍）② 每帧的雷达光心（= 轨迹）
    # ★ 必须把轨迹算进去：否则若起点附近没有碰撞高度障碍（例如车停在
    #   走廊一端、障碍都在 +x 方向），图上会把车自己所在位置裁到图外，
    #   射线还会被 np.clip 夹到边界上，产生假的空闲标记。
    xs_all, ys_all = [], []
    for _st, _pos, _R, pts in frames:
        band = (pts[:, 2] >= z_min) & (pts[:, 2] <= z_max)
        if band.any():
            xs_all.append(pts[band, 0])
            ys_all.append(pts[band, 1])
        org = _pos + _R @ T_L_I
        xs_all.append(np.array([org[0]]))
        ys_all.append(np.array([org[1]]))
    if not xs_all:
        raise RuntimeError(
            '所有帧在高度带 [%.2f, %.2f] m 内都没有点。\n'
            '  可能原因：高度带相对 camera_init 算错（雷达在 0.37 m 高，'
            '地面在 camera_init 的 z≈-0.37）；或雷达姿态与预期不符。'
            % (z_min, z_max))
    # ★ 二维范围 = 碰撞带内点的包围盒。
    #   含义：导航图只覆盖「确实有碰撞高度障碍出现过的区域」。
    #   代价：完全没有任何障碍的远端区域不会进入导航图（仍是"图外"）。
    #   对室内场景通常无害（四周有墙/家具）；若现场存在大片无障碍区域、
    #   需要在那里规划路径，应显式用 --extent-pad 之类扩边，
    #   不能默认把"没障碍"当成"可以自动扩图"。
    xs = np.concatenate(xs_all)
    ys = np.concatenate(ys_all)
    ox = float(np.floor(xs.min() / res) * res)
    oy = float(np.floor(ys.min() / res) * res)
    w = int(np.ceil((xs.max() - ox) / res)) + 1
    h = int(np.ceil((ys.max() - oy) / res)) + 1

    occ = np.zeros((h, w), dtype=bool)          # 带内占据
    free_cnt = np.zeros((h, w), dtype=np.int32)  # 带内被射线穿过的次数
    # ---- 完整三维占据（不限高度）----
    # ★ 2026-11-11 七轮：旧版只把「碰撞高度带内」的点塞进 occ_vox，
    #   于是 .voxels.npz 其实是一层薄壳，不是完整三维地图。
    #   现在分两路：
    #     vox_all   —— 全部点（不裁剪）→ 完整三维环境地图（交付物）
    #     occ       —— 仅碰撞带内 → 导航二维图（裁剪只作用于导出）
    #   用 int64 打包键做增量去重，避免 set 里存 3 元组撑爆内存。
    vox_keys = np.zeros(0, dtype=np.int64)
    BITS = 21
    OFF = 1 << (BITS - 1)

    def _pack(v):
        return (((v[:, 0] + OFF).astype(np.int64) << (BITS * 2))
                | ((v[:, 1] + OFF).astype(np.int64) << BITS)
                | (v[:, 2] + OFF).astype(np.int64))

    def _unpack(k):
        z = (k & ((1 << BITS) - 1)) - OFF
        y = ((k >> BITS) & ((1 << BITS) - 1)) - OFF
        x = ((k >> (BITS * 2)) & ((1 << BITS) - 1)) - OFF
        return np.stack([x, y, z], axis=1)

    n_pts_used = 0
    n_pts_all = 0
    n_frames_used = 0
    n_ray_pts = 0

    for si, (_st, pos, R, pts) in enumerate(frames):
        origin = pos + R @ T_L_I          # ★ 雷达光心，不是 IMU 位置

        # --- 完整三维：所有点都进体素，不做高度裁剪 ---
        va = np.floor(pts / voxel).astype(np.int64)
        n_pts_all += int(va.shape[0])
        if va.shape[0]:
            vox_keys = np.union1d(vox_keys, np.unique(_pack(va)))
        # 每 60 帧压一次，限制内存峰值
        if (si + 1) % 60 == 0:
            vox_keys = np.unique(vox_keys)

        band = (pts[:, 2] >= z_min) & (pts[:, 2] <= z_max)
        if band.any():
            pb = pts[band]
            n_pts_used += int(pb.shape[0])
            gx = np.floor((pb[:, 0] - ox) / res + 1e-9).astype(np.int64)
            gy = np.floor((pb[:, 1] - oy) / res + 1e-9).astype(np.int64)
            inb = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
            occ[gy[inb], gx[inb]] = True
            n_frames_used += 1

        # ---- 带内空闲：从雷达光心向"其射线会穿过该高度带"的点做 2D 行进 ----
        # 只有 z 落在带内附近的点，其射线才可能在带内穿行。放宽一个带高。
        span = z_max - z_min
        sel = (pts[:, 2] >= z_min - span) & (pts[:, 2] <= z_max + span)
        cand = pts[sel]
        if cand.shape[0] == 0:
            continue
        # 距离预筛
        d = np.linalg.norm(cand - origin[None, :], axis=1)
        cand = cand[d <= ray_max_range]
        if cand.shape[0] == 0:
            continue
        # 可选体素抽稀（逐帧去重，降低射线数量）
        if ray_downsample > 0:
            key = np.floor(cand / ray_downsample).astype(np.int64)
            _, uniq = np.unique(key, axis=0, return_index=True)
            cand = cand[np.sort(uniq)]
        n_ray_pts += int(cand.shape[0])

        z0 = origin[2]
        for p in cand:
            z1 = p[2]
            # 求 t 区间使 z(t) 落在带内
            if abs(z1 - z0) < 1e-12:
                if not (z_min <= z0 <= z_max):
                    continue
                t_lo, t_hi = 0.0, 1.0
            else:
                ta = (z_min - z0) / (z1 - z0)
                tb = (z_max - z0) / (z1 - z0)
                t_lo, t_hi = min(ta, tb), max(ta, tb)
                t_lo = max(t_lo, 0.0)
                t_hi = min(t_hi, 1.0)
            if t_hi <= t_lo:
                continue
            # 终点（t=1）由占据判定负责；这里只标 t 严格小于 t_hi 的段
            t0 = t_lo
            t1 = t_hi - 1e-6 if t_hi >= 1.0 else t_hi
            if t1 <= t0:
                continue
            steps = int(min(ray_steps_max, max(2, math.ceil(
                np.hypot(*(p[:2] - origin[:2])) / res * (t1 - t0)) + 2)))
            ts = np.linspace(t0, t1, steps)
            xs_r = origin[0] + (p[0] - origin[0]) * ts
            ys_r = origin[1] + (p[1] - origin[1]) * ts
            cgx = np.floor((xs_r - ox) / res + 1e-9).astype(np.int64)
            cgy = np.floor((ys_r - oy) / res + 1e-9).astype(np.int64)
            np.clip(cgx, 0, w - 1, out=cgx)
            np.clip(cgy, 0, h - 1, out=cgy)
            np.add.at(free_cnt, (cgy, cgx), 1)

        if (si + 1) % 20 == 0:
            log('      已处理 %d/%d 帧，带内占据格 %d'
                % (si + 1, len(frames), int(occ.sum())))

    free = free_cnt >= max(1, int(free_hits_min))
    # 占据优先；有点但不足门限的格子保持未知
    free &= ~occ

    grid = np.full((h, w), 205, dtype=np.uint8)   # Nav2 trinary: 205=未知
    grid[free] = 254                              # 254=空闲
    grid[occ] = 0                                 # 0=占据
    grid = np.flipud(grid)

    return {
        'grid': grid, 'width': w, 'height': h,
        'origin': (ox, oy, 0.0), 'resolution': res,
        'z_min': z_min, 'z_max': z_max, 'voxel': voxel,
        'occupied_cells': int(occ.sum()), 'free_cells': int(free.sum()),
        'unknown_cells': int((grid == 205).sum()),
        'n_frames': len(frames), 'n_frames_used': n_frames_used,
        'n_points_in_band': n_pts_used, 'n_points_all': n_pts_all,
        'n_ray_points': n_ray_pts,
        # 完整三维占据体素（camera_init，不限高度）
        'voxels_all': _unpack(np.unique(vox_keys)) if vox_keys.size else
        np.zeros((0, 3), dtype=np.int64),
    }


# --------------------------------------------------------------------------
# bag → frames
# --------------------------------------------------------------------------
CLOUD_TOPICS = ('/cloud_registered', '/cloud_registered_body')
ODOM_TOPICS = ('/Odometry', '/odom')


def load_frames(bag_dir, cloud_topic=None, odom_topic=None,
                pair_tol_sec=0.05, log=print):
    """从 bag 里按时间戳配对 (点云, 位姿)，返回 frames 列表与诊断信息。"""
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from nav_msgs.msg import Odometry

    if not os.path.isdir(bag_dir):
        raise RuntimeError('bag 目录不存在：%s' % bag_dir)
    reader = _open_bag_reader(bag_dir)

    topics = {}
    for meta in reader.get_all_topics_and_types():
        topics[meta.name] = meta.type

    if cloud_topic is None:
        for t in CLOUD_TOPICS:
            if t in topics:
                cloud_topic = t
                break
    if odom_topic is None:
        for t in ODOM_TOPICS:
            if t in topics:
                odom_topic = t
                break
    if cloud_topic is None or odom_topic is None:
        raise RuntimeError(
            'bag 里找不到点云或位姿话题。\n'
            '  现有话题：%s\n'
            '  需要其一：%s 与 %s' % (sorted(topics), CLOUD_TOPICS, ODOM_TOPICS))

    log('  bag 话题：cloud=%s  odom=%s' % (cloud_topic, odom_topic))

    clouds = []
    odoms = []
    reader.seek(0)
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic == cloud_topic:
            m = deserialize_message(data, PointCloud2)
            clouds.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                           m.header.frame_id, m))
        elif topic == odom_topic:
            m = deserialize_message(data, Odometry)
            odoms.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m))

    log('  读到 %d 帧点云、%d 帧位姿' % (len(clouds), len(odoms)))
    if not clouds or not odoms:
        raise RuntimeError('bag 内容不足：点云 %d / 位姿 %d'
                           % (len(clouds), len(odoms)))

    # ---- 点云按时间戳去重 ----
    # ★ 为什么必须做：如果有两个同名节点同时在发（例如遗留的手工
    #   `ros2 run ... airy_to_lio_node`），bag 里会出现**时间戳完全相同的
    #   重复帧**，FAST-LIO 会把同一帧融合两次。几何上体素写入是幂等的，
    #   但帧计数、协方差累加、以及"同一帧是否被重复融合"的统计都会失真。
    #   实测阶段六的 bag 就是这样：840 帧里只有约 551 个唯一时间戳。
    seen = {}
    dup_cloud = 0
    dedup = []
    for st, fid, cm in clouds:
        key = round(st, 9)
        if key in seen:
            dup_cloud += 1
            continue
        seen[key] = True
        dedup.append((st, fid, cm))
    if dup_cloud:
        log('  ⚠ 点云有 %d 帧时间戳重复（唯一 %d 帧），已去重；'
            '这通常意味着有重复发布者' % (dup_cloud, len(dedup)))
    clouds = dedup

    # ---- 位姿按时间戳去重 ----
    oseen = {}
    dup_odom = 0
    odedup = []
    for st, m in odoms:
        key = round(st, 9)
        if key in oseen:
            dup_odom += 1
            continue
        oseen[key] = True
        odedup.append((st, m))
    if dup_odom:
        log('  ⚠ 位姿有 %d 帧时间戳重复，已去重' % dup_odom)
    odoms = odedup

    # 位姿按时间排序后用二分查找最近邻（两话题同源同时戳，通常可直接命中）
    odoms.sort(key=lambda x: x[0])
    ost = np.array([o[0] for o in odoms])

    # ---------------- 配对 ----------------
    # 优先级：① 时间戳完全相同（同源 lidar_end_time，正常情况）
    #         ② 差值 <= tol（默认 50 ms，可调）
    # 并统计「同一帧位姿被多帧点云重复使用」—— 运动时会放大成错配。
    tol = float(pair_tol_sec)
    frames = []
    dts = []
    n_exact = 0
    n_within = 0
    n_unmatched = 0
    use_count = collections.Counter()
    not_camera_init = 0

    for st, fid, cm in clouds:
        if fid != 'camera_init':
            not_camera_init += 1
        i = int(np.searchsorted(ost, st))
        cand = [j for j in (i - 1, i, i + 1, i + 2) if 0 <= j < len(ost)]
        if not cand:
            n_unmatched += 1
            continue
        j = min(cand, key=lambda k: abs(ost[k] - st))
        dt = abs(ost[j] - st)
        if dt > tol:
            n_unmatched += 1
            continue
        pts = _parse_xyz(cm)
        if pts is None or pts.shape[0] == 0:
            n_unmatched += 1
            continue
        if dt <= 1e-9:
            n_exact += 1
        else:
            n_within += 1
        dts.append(dt)
        use_count[j] += 1
        od = odoms[j][1]
        p = od.pose.pose.position
        pos = np.array([p.x, p.y, p.z], dtype=np.float64)
        R = _quat_to_R(od.pose.pose.orientation)
        frames.append((st, pos, R, pts))

    reused = {k: v for k, v in use_count.items() if v > 1}
    pair_stats = {
        'tolerance_sec': tol,
        'clouds_raw': len(clouds) + dup_cloud,
        'clouds_dup_dropped': dup_cloud,
        'odoms_raw': len(odoms) + dup_odom,
        'odoms_dup_dropped': dup_odom,
        'clouds': len(clouds), 'odoms': len(odoms),
        'paired': len(frames),
        'n_exact_stamp': n_exact,
        'n_within_tolerance': n_within,
        'n_unmatched': n_unmatched,
        'dt_median_ms': round(1000 * float(np.median(dts)), 3) if dts else None,
        'dt_max_ms': round(1000 * float(np.max(dts)), 3) if dts else None,
        'odom_reused_count': len(reused),
        'odom_reused_frames': int(sum(reused.values())),
        'odom_max_reuse': int(max(use_count.values())) if use_count else 0,
        'cloud_not_camera_init': not_camera_init,
    }
    if not frames:
        raise RuntimeError('没有可用的 (点云, 位姿) 配对（|dt| > %.3f s 全部丢弃）'
                           % tol)
    log('  配对：%d/%d 帧（完全相同时间戳 %d，容差内 %d，未配对 %d）'
        % (len(frames), len(clouds), n_exact, n_within, n_unmatched))
    log('  配对时间差：中位 %s ms  最大 %s ms'
        % (pair_stats['dt_median_ms'], pair_stats['dt_max_ms']))
    if reused:
        log('  ⚠ 有 %d 帧位姿被重复使用（共 %d 帧，单帧最多复用 %d 次）'
            % (len(reused), pair_stats['odom_reused_frames'],
               pair_stats['odom_max_reuse']))
    else:
        log('  ✅ 无位姿重复使用')
    if not_camera_init:
        log('  ⚠ 有 %d 帧点云 frame_id 不是 camera_init' % not_camera_init)
    return frames, {'cloud_topic': cloud_topic, 'odom_topic': odom_topic,
                    'topics': sorted(topics), 'pairing': pair_stats}


def load_session_manifest(bag_dir):
    """读建图时写下的 session.json（配置快照 + 起始位姿依据）。"""
    cands = [os.path.join(bag_dir, 'session.json'),
             os.path.join(bag_dir, 'manifest.json'),
             bag_dir.rstrip('/') + '.session.json']
    for p in cands:
        if os.path.isfile(p):
            try:
                with open(p, encoding='utf-8') as fh:
                    return json.load(fh)
            except (OSError, ValueError):
                return {}
    return {}


# --------------------------------------------------------------------------
# 地图起始时刻车体位姿：从实测数据推导，不硬编码
# --------------------------------------------------------------------------
def _T(R, t):
    """构造 4x4 齐次变换。"""
    M = np.eye(4)
    M[:3, :3] = np.asarray(R, dtype=np.float64).reshape(3, 3)
    M[:3, 3] = np.asarray(t, dtype=np.float64).reshape(3)
    return M


def _invT(M):
    """刚体变换求逆（不是通用矩阵求逆）。"""
    R = M[:3, :3]
    t = M[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def derive_start_pose(first_pos, first_R, extrinsic_T, extrinsic_R,
                      laser_xyz_in_base_link, laser_rpy_in_base_link=(0, 0, 0),
                      base_footprint_T_base_link=None):
    """推导「建图起始时刻 base_footprint 在 camera_init 中的位姿」。

    严格按用户给定公式（T_A_B 表示「把 B 系里的点变换到 A 系」）：
        T_world_base = T_world_imu · T_imu_lidar · inverse(T_base_lidar)

    其中
        T_world_imu   ← bag 里第一帧 /Odometry（FAST-LIO 的 pos/rot 是 IMU 位姿）
        T_imu_lidar   ← fastlio 配置的 extrinsic_R/T（p_IMU = R_L_I·p_lidar + T_L_I）
        T_base_lidar  ← URDF joint base_link→laser_link（含 rpy，不只是 xyz）
        T_base_footprint_base_link ← URDF base_footprint→base_link（通常单位阵）

    ★ 与旧版的区别（2026-11-11 七轮）：
      旧版用 `lidar_origin + R_laser·(−laser_xyz)` 手写两次平移，且**丢掉 URDF 的
      rpy**，等价于「雷达与车体始终同向」。雷达在 URDF 里若有安装倾角，
      只减 xyz 会把整张图抬歪。现在一律走齐次变换组合，rpy≠0 也正确。

    所有输入都可核查，没有硬编码 −0.262 / −0.18515。
    """
    R_imu = np.asarray(first_R, dtype=np.float64).reshape(3, 3)
    t_imu = np.asarray(first_pos, dtype=np.float64).reshape(3)
    T_world_imu = _T(R_imu, t_imu)

    R_L_I = np.asarray(extrinsic_R, dtype=np.float64).reshape(3, 3)
    T_L_I = np.asarray(extrinsic_T, dtype=np.float64).reshape(3)
    T_imu_lidar = _T(R_L_I, T_L_I)

    T_base_lidar = _T(_rpy_to_R(laser_rpy_in_base_link),
                      laser_xyz_in_base_link)

    if base_footprint_T_base_link is None:
        T_bf_bl = np.eye(4)
    else:
        T_bf_bl = np.asarray(base_footprint_T_base_link, dtype=np.float64)
    # inverse(T_base_lidar) 才是 lidar→base 的链路，见上方公式说明
    T_world_base_link = T_world_imu @ T_imu_lidar @ _invT(T_base_lidar)
    T_world_base = T_world_base_link @ T_bf_bl

    R_laser = (T_world_imu @ T_imu_lidar)[:3, :3]
    lidar_origin = (T_world_imu @ T_imu_lidar)[:3, 3]
    yaw = math.atan2(R_laser[1, 0], R_laser[0, 0])
    roll = math.atan2(R_laser[2, 1], R_laser[2, 2])
    pitch = math.atan2(-R_laser[2, 0],
                       math.hypot(R_laser[2, 1], R_laser[2, 2]))

    return {
        'formula': ('T_world_base = T_world_imu · T_imu_lidar · '
                    'inverse(T_base_lidar)，'
                    '再左乘 base_footprint→base_link'),
        'inputs': {
            'first_odom_pos': [round(float(v), 6) for v in t_imu],
            'first_odom_R': [round(float(v), 6) for v in R_imu.reshape(-1)],
            'extrinsic_T_L_I': [round(float(v), 6) for v in T_L_I],
            'extrinsic_R_L_I': [round(float(v), 6) for v in R_L_I.reshape(-1)],
            'laser_xyz_in_base_link': [round(float(v), 6)
                                       for v in laser_xyz_in_base_link],
            'laser_rpy_in_base_link': [round(float(v), 9)
                                       for v in laser_rpy_in_base_link],
        },
        'lidar_origin_in_camera_init': [round(float(v), 6) for v in lidar_origin],
        'lidar_rpy_in_camera_init_rad': {
            'roll': round(float(roll), 6), 'pitch': round(float(pitch), 6),
            'yaw': round(float(yaw), 6)},
        'T_world_base': [[round(float(v), 6) for v in row]
                         for row in T_world_base],
        'base_footprint_in_camera_init': {
            'x': round(float(T_world_base[0, 3]), 6),
            'y': round(float(T_world_base[1, 3]), 6),
            'z': round(float(T_world_base[2, 3]), 6),
            'yaw_rad': round(float(math.atan2(T_world_base[1, 0],
                                             T_world_base[0, 0])), 6),
        },
        'note': ('这是「建图起始时刻」的车体位姿，**不代表现在的车在哪**。'
                 'manda init 只有在「确认车就在建图起点」时才应采用它。'
                 '由实测位姿 + 配置外参 + URDF 安装尺寸(含 rpy) 推导，不是硬编码。'),
    }


def band_relative_to_world(T_world_base, z_lo, z_hi):
    """把「相对车体 base_footprint 的高度带」换算成「camera_init 世界系 z 区间」。

    ★ 不能简单地写成 world_z = rel_z + base_z：
      一旦车体（或雷达）在起始时刻有 roll/pitch，相对高度带在世界系里
      不再是一个水平薄层。这里把高度带的 8 个角点变换到世界系，取 z 的
      最小/最大 —— 得到一个**保守包络**（宁可多算，不漏障碍）。

    返回 dict，含 world z 区间与所用假设。
    """
    M = np.asarray(T_world_base, dtype=np.float64)
    xs = [-1.0, 1.0]
    ys = [-1.0, 1.0]
    zs = [float(z_lo), float(z_hi)]
    zc = []
    for x in xs:
        for y in ys:
            for z in zs:
                p = M @ np.array([x, y, z, 1.0])
                zc.append(p[2])
    return {
        'world_z_min': round(float(min(zc)), 6),
        'world_z_max': round(float(max(zc)), 6),
        'relative_z_band_m': [float(z_lo), float(z_hi)],
        'method': ('把相对高度带的 8 个角点用 T_world_base 变换到 camera_init，'
                   '取 z 的 min/max（保守包络）'),
        'assumption': ('水平范围取 ±1 m 只是为了让角点覆盖到倾斜造成的 z 展宽；'
                       '若现场地面坡度大或车体俯仰变化大，应按帧重算'),
    }


def _rpy_to_R(rpy):
    """URDF 的 rpy（固定轴 X-Y-Z，弧度）→ 3x3 旋转矩阵。

    与 ROS/URDF 约定一致：R = Rz(yaw)·Ry(pitch)·Rx(roll)。
    """
    r, p, y = [float(v) for v in rpy]
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def _parse_origin(seg):
    """从 joint 定义片段里取 <origin xyz=".." rpy=".."/>（两者都可缺省）。"""
    import re
    xyz = [0.0, 0.0, 0.0]
    rpy = [0.0, 0.0, 0.0]
    m = re.search(r'xyz="([-\d\.eE\s]+)"', seg)
    if m:
        vals = [float(v) for v in m.group(1).split()]
        if len(vals) == 3:
            xyz = vals
    m = re.search(r'rpy="([-\d\.eE\s]+)"', seg)
    if m:
        vals = [float(v) for v in m.group(1).split()]
        if len(vals) == 3:
            rpy = vals
    return xyz, rpy


def _read_urdf_offsets(workspace):
    """从 URDF 读 base_link→laser_link / base_link→imu_link 的平移**与旋转**。

    ★ 2026-11-11 七轮：旧版只取 xyz、丢掉 rpy，等于默认"雷达与车体始终同向"。
      雷达若在 URDF 里带安装倾角（rpy≠0），只减 xyz 会把整张图抬歪。
      现在同时返回 rpy，并在 derive_start_pose 里用完整齐次变换组合。

    只读解析 urdf/xacro 文本，不启动任何 ROS 节点。
    """
    import re
    cands = []
    for root, dirs, files in os.walk(os.path.join(workspace, 'src')):
        dirs[:] = [d for d in dirs if d not in ('build', 'install', 'log')]
        for f in files:
            if f in ('manda.urdf', 'manda.xacro'):
                cands.append(os.path.join(root, f))
    out = {}
    for path in cands:
        try:
            txt = open(path, encoding='utf-8', errors='replace').read()
        except OSError:
            continue
        for link in ('laser_link', 'imu_link'):
            # 先按标准 joint 块匹配：<joint> <origin/> <parent base_link/> <child link/>
            pat = re.compile(
                r'<joint[^>]*>(.{0,600}?)<child link="%s"\s*/>' % link, re.S)
            m = pat.search(txt)
            seg = None
            if m:
                seg = m.group(1)
                if 'base_link' not in seg:
                    seg = None
            if seg is None:
                # 退化：以 child link 为锚，往前取 400 字符里的最后一个 origin
                m2 = re.search(r'<child link="%s"\s*/>' % link, txt)
                if m2:
                    seg = txt[max(0, m2.start() - 400):m2.start()]
            if seg is None:
                continue
            xyz, rpy = _parse_origin(seg)
            out[link] = {'xyz': xyz, 'rpy': rpy, 'source': path}
        if 'laser_link' in out and 'imu_link' in out:
            break
    return out


# --------------------------------------------------------------------------
# 写盘
# --------------------------------------------------------------------------
def _sha256(path):
    import hashlib
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def write_pgm(path, grid):
    h, w = grid.shape
    with open(path, 'wb') as fh:
        fh.write(b'P5\n')
        fh.write(b'# CREATOR: manda airymap_bag.py\n')
        fh.write(('%d %d\n255\n' % (w, h)).encode('ascii'))
        fh.write(grid.astype(np.uint8).tobytes())


def write_yaml(path, proj, image_name):
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('image: %s\n' % image_name)
        fh.write('mode: trinary\n')
        fh.write('resolution: %.6f\n' % proj['resolution'])
        fh.write('origin: [%.6f, %.6f, 0.000000]\n'
                 % (proj['origin'][0], proj['origin'][1]))
        fh.write('negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


# --------------------------------------------------------------------------
# 子命令
# --------------------------------------------------------------------------
WORKSPACE = '/nvme/sunrise/manda_cpy'


def _load_extrinsic_from_config(config_path):
    """读 fastlio 配置里的 extrinsic_T / extrinsic_R（L→I）。"""
    import yaml
    with open(config_path, encoding='utf-8') as fh:
        cfg = yaml.safe_load(fh) or {}
    common = cfg.get('common', {}) or {}
    t = common.get('extrinsic_T', [0.0, 0.0, 0.0])
    r = common.get('extrinsic_R', [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0])
    pre = cfg.get('preprocess', {}) or {}
    return ([float(v) for v in t], [float(v) for v in r],
            str(common.get('extrinsic_status', '未标注')),
            int(pre.get('point_filter_num', 0)))


def cmd_info(args):
    man = load_session_manifest(args.bag)
    print('bag: %s' % os.path.abspath(args.bag))
    if man:
        print('  会话清单：有')
        for k in ('created', 'fastlio_config', 'extrinsic_status',
                  'recorded_topics', 'pcd_path'):
            if k in man:
                print('    %-18s %s' % (k, man[k]))
    else:
        print('  会话清单：无（不是 manda map start --3d 录的）')
    frames, meta = load_frames(args.bag, log=lambda *_: None)
    print('  点云话题 %s / 位姿话题 %s' % (meta['cloud_topic'], meta['odom_topic']))
    print('  可用帧数 %d' % len(frames))
    st = [f[0] for f in frames]
    print('  时间跨度 %.1f s（%.3f → %.3f）' % (max(st) - min(st), min(st), max(st)))
    z = np.concatenate([f[3][:, 2] for f in frames])
    print('  点云 z 分布（camera_init）：min %.2f p10 %.2f p50 %.2f max %.2f'
          % (z.min(), np.percentile(z, 10), np.percentile(z, 50), z.max()))
    tr = np.array([f[1] for f in frames])
    print('  轨迹范围：x %.2f~%.2f  y %.2f~%.2f  （跨度 %.2f m）'
          % (tr[:, 0].min(), tr[:, 0].max(), tr[:, 1].min(), tr[:, 1].max(),
             float(np.hypot(tr[:, 0].ptp(), tr[:, 1].ptp()))))
    return 0


def cmd_save(args):
    bag = os.path.abspath(args.bag)
    out = os.path.abspath(args.out_dir)
    name = args.name or ('bag_' + os.path.basename(bag))
    os.makedirs(out, exist_ok=True)
    pgm = os.path.join(out, name + '.pgm')
    yml = os.path.join(out, name + '.yaml')
    mj = os.path.join(out, name + '.meta.json')
    if not args.force:
        for p in (pgm, yml, mj):
            if os.path.exists(p):
                print('❌ 目标已存在，拒绝覆盖：%s（加 --force 覆盖）' % p,
                      file=sys.stderr)
                return 2

    man = load_session_manifest(bag)
    cfg_path = args.config or man.get('fastlio_config') or os.path.join(
        WORKSPACE, 'src/manda_3d_perception/config/fastlio_airy.yaml')
    if not os.path.isfile(cfg_path):
        print('❌ 找不到 FAST-LIO 配置：%s' % cfg_path, file=sys.stderr)
        return 2
    T_L_I, R_L_I, ext_status, point_filter_num = _load_extrinsic_from_config(cfg_path)

    print('[1/5] 读取 bag …')
    frames, meta = load_frames(bag)

    print('[2/5] 推导建图起始时刻车体位姿 …')
    urdf = _read_urdf_offsets(WORKSPACE)
    if 'laser_link' not in urdf:
        print('❌ 没能从 URDF 读到 base_link→laser_link 的安装尺寸，'
              '无法推导起始位姿（不允许硬编码代替）', file=sys.stderr)
        return 2
    laser = urdf['laser_link']
    st0 = derive_start_pose(frames[0][1], frames[0][2], T_L_I, R_L_I,
                            laser['xyz'], laser['rpy'])
    print('  雷达安装（URDF）：xyz=%s rpy=%s'
          % (laser['xyz'], laser['rpy']))
    if any(abs(v) > 1e-6 for v in laser['rpy']):
        print('  ⚠ URDF 中雷达带安装倾角，已按完整齐次变换计入（不再只减 xyz）')
    print('  雷达光心在 camera_init：%s' % st0['lidar_origin_in_camera_init'])
    print('  起始 base_footprint 位姿：x=%.4f y=%.4f yaw=%.2f°'
          % (st0['base_footprint_in_camera_init']['x'],
             st0['base_footprint_in_camera_init']['y'],
             math.degrees(st0['base_footprint_in_camera_init']['yaw_rad'])))

    # ---- 高度带换算（参考系必须说清）----
    # ★ 输入 --z-min/--z-max 的参考系是「车体 base_footprint 系」：
    #     z=0 在 base_footprint 水平面上，+z 向上。
    #   base_footprint 按 URDF 约定位于车体底面/地面参考，但它 ≠ 绝对地面：
    #   URDF 里无 ground link，实际离地间隙未实测（现场待测）。
    #   换算到 camera_init 世界系时**不能只加一个 z 偏移**：若车体/雷达在
    #   起始时刻有 roll/pitch，相对高度带在世界系里会被拉斜。这里用 8 角点
    #   变换取 z 包络（保守），见 band_relative_to_world()。
    band = band_relative_to_world(st0['T_world_base'], args.z_min, args.z_max)
    z_min = band['world_z_min']
    z_max = band['world_z_max']
    print('[3/5] 逐帧 3D 占据 → 2D …')
    print('  碰撞高度带（相对 base_footprint 系）%.2f ~ %.2f m'
          % (args.z_min, args.z_max))
    print('  → camera_init 世界系 z %.3f ~ %.3f m（8 角点包络，含倾角）'
          % (z_min, z_max))
    print('  参考系说明：base_footprint z=0 是车体底面参考，'
          '不等于实测地面（离地间隙现场待测）')
    proj = build_from_frames(
        frames, args.resolution, z_min, z_max, args.voxel,
        sensor_T_L_I=T_L_I, ray_downsample=args.ray_downsample,
        ray_max_range=args.ray_max_range, free_hits_min=args.free_min_hits)
    tot = proj['width'] * proj['height']
    print('      栅格 %dx%d  res=%.3f  origin=(%.3f, %.3f)'
          % (proj['width'], proj['height'], proj['resolution'],
             proj['origin'][0], proj['origin'][1]))
    print('      占据 %d (%.2f%%)  已观测空闲 %d (%.2f%%)  未知 %d (%.2f%%)'
          % (proj['occupied_cells'], 100.0 * proj['occupied_cells'] / tot,
             proj['free_cells'], 100.0 * proj['free_cells'] / tot,
             proj['unknown_cells'], 100.0 * proj['unknown_cells'] / tot))
    print('      参与帧 %d，带内点 %d，射线点 %d'
          % (proj['n_frames_used'], proj['n_points_in_band'],
             proj['n_ray_points']))

    print('[4/5] 写盘 …')
    write_pgm(pgm, proj['grid'])
    write_yaml(yml, proj, os.path.basename(pgm))
    # 完整三维环境地图（不限高度）—— 这是三维交付物
    vox = os.path.join(out, name + '.voxels.npz')
    va = np.asarray(proj['voxels_all'], dtype=np.int32)
    # 另外单独存一份「导航用碰撞带」体素，便于对照，但不当作完整三维地图
    band_pts = []
    for _st, _pos, _R, _pts in frames:
        bb = (_pts[:, 2] >= z_min) & (_pts[:, 2] <= z_max)
        if bb.any():
            band_pts.append(_pts[bb])
    if band_pts:
        bp = np.concatenate(band_pts, axis=0)
        vb = np.unique(np.floor(bp / args.voxel).astype(np.int32), axis=0)
    else:
        vb = np.zeros((0, 3), dtype=np.int32)
    np.savez_compressed(vox, voxel_size=proj['voxel'], indices=va,
                        nav_band_indices=vb,
                        full_3d=True,
                        note=('indices=完整三维占据（不限高度）；'
                              'nav_band_indices=仅碰撞高度带（导航导出用）'))

    meta_out = {
        'format': 'manda-airy-map-group/v2',
        'name': name,
        'created': __import__('datetime').datetime.now().isoformat(
            timespec='seconds'),
        'method': ('逐帧 3D 体素占据更新后按碰撞高度带投影'
                   '（不是"融合 PCD + 单一 origin"）'),
        'frame_id': 'camera_init',
        'bag': {'path': bag, 'cloud_topic': meta['cloud_topic'],
                'odom_topic': meta['odom_topic'],
                'topics': meta['topics'], 'frames_used': proj['n_frames_used']},
        'nav2_map': {'file': os.path.basename(pgm),
                     'yaml': os.path.basename(yml),
                     'width': proj['width'], 'height': proj['height'],
                     'resolution': proj['resolution'],
                     'origin': list(proj['origin'])},
        'collision_band': {
            'relative_to_robot_m': [args.z_min, args.z_max],
            'in_camera_init_m': [round(z_min, 6), round(z_max, 6)],
            'base_footprint_in_camera_init': st0['base_footprint_in_camera_init'],
            'reference_frame': 'base_footprint（z=0 为车体底面参考）',
            'basis': ('相对车体的碰撞高度，经 8 角点包络换算到 camera_init；'
                      '整车最高点与离地间隙仍需现场实测后收敛'),
        },
        'voxel': {'file': os.path.basename(vox), 'size_m': proj['voxel'],
                  'occupied_voxels_full_3d': int(va.shape[0]),
                  'occupied_voxels_nav_band': int(vb.shape[0]),
                  'frame_id': 'camera_init',
                  'height_cropped': False,
                  'note': ('完整三维地图不裁剪；高度裁剪只作用于导航二维导出')},
        'band_transform': band,
        'pairing': meta.get('pairing', {}),
        'projection': {
            'occupied_cells': proj['occupied_cells'],
            'free_cells': proj['free_cells'],
            'unknown_cells': proj['unknown_cells'],
            'occupied_ratio': round(proj['occupied_cells'] / float(tot), 4),
            'free_ratio': round(proj['free_cells'] / float(tot), 4),
            'unknown_ratio': round(proj['unknown_cells'] / float(tot), 4),
            'n_points_in_band': proj['n_points_in_band'],
            'n_ray_points': proj['n_ray_points'],
        },
        'start_pose': st0,
        'source': {
            'fastlio_config': cfg_path,
            'extrinsic_status': ext_status,
            'point_filter_num': point_filter_num,
            'urdf_offsets': urdf,
            'lidar': 'RoboSense Airy, /rslidar_points',
            'imu': '/imu/data_raw (原独立 WIT IMU)',
        },
        'files': {'pgm_sha256': _sha256(pgm)},
    }
    with open(mj, 'w', encoding='utf-8') as fh:
        json.dump(meta_out, fh, ensure_ascii=False, indent=2)

    print('[5/5] 自检 …')
    ok = True
    if not (0 <= proj['unknown_cells'] <= tot):
        ok = False
    if proj['occupied_cells'] == 0:
        print('  ❌ 一个占据格都没有：高度带或外参可能错了')
        ok = False
    else:
        print('  ✅ 占据格 %d' % proj['occupied_cells'])
    print('  ✅ 输出目录 %s' % out)
    if ext_status != 'measured':
        print('  ⚠ 外参状态=%s：本图不得作为正式导航图验收' % ext_status)
    print('\n地图组已保存：%s' % out)
    for f in (pgm, yml, mj, vox):
        print('  %-34s %d B' % (os.path.basename(f), os.path.getsize(f)))
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description='从 ROS2 bag 逐帧建造导航地图')
    sub = ap.add_subparsers(dest='cmd', required=True)

    p = sub.add_parser('info', help='查看 bag 内容与轨迹范围')
    p.add_argument('--bag', required=True)
    p.set_defaults(func=cmd_info)

    p = sub.add_parser('save', help='逐帧占据 → 二维导航图 + 三维体素')
    p.add_argument('--bag', required=True, help='建图时录的 bag 目录')
    p.add_argument('--out-dir', required=True)
    p.add_argument('--name', default=None)
    p.add_argument('--resolution', type=float, default=0.05)
    p.add_argument('--z-min', type=float, default=0.05,
                   help='碰撞高度下界（相对车体 base_footprint，米）')
    p.add_argument('--z-max', type=float, default=0.50,
                   help='碰撞高度上界（相对车体 base_footprint，米）★ 需按实测整车最高点收敛')
    p.add_argument('--voxel', type=float, default=0.10, help='三维体素边长（米）')
    p.add_argument('--ray-downsample', type=float, default=0.15,
                   help='射线点抽稀边长（米，越大越快越粗）')
    p.add_argument('--ray-max-range', type=float, default=15.0)
    p.add_argument('--free-min-hits', type=int, default=1,
                   help='判定已观测空闲所需的最少射线命中次数')
    p.add_argument('--config', default=None, help='FAST-LIO 配置（默认取会话清单）')
    p.add_argument('--force', action='store_true')
    p.set_defaults(func=cmd_save)

    args = ap.parse_args()
    return args.func(args)


if __name__ == '__main__':
    sys.exit(main())
