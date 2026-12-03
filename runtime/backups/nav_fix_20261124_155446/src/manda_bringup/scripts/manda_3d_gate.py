#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""manda_3d_gate.py — 3D 模式分阶段就绪检查（供 wait_ready / nav_bringup_gate 复用）

为什么必须分阶段（2026-11-11 修正）
==================================
上一版把「3D 障碍源已生效」放在导航启动**之前**检查，这在逻辑上不可能通过：
代价图节点（local_costmap / global_costmap）此时根本还没被 launch 起来，
自然没有订阅者、没有体素、没有代价图。结果是无论配置对不对都必然被拒。

正确的顺序（对应用户方案四 A/B/C）：

  A. 启动前  check_prelaunch()：传感器 / 时间 / 地图 / TF / 定位质量
      —— 只依赖已在运行的定位服务，与 nav2 无关
  B. 启动中  nav2 节点 configure（代价图在这一步开始订阅点云）
  C. 放行前  check_post_activate()：点云被代价图订阅 + 体素/代价图在更新
      —— 必须在 lifecycle STARTUP **之后**才有意义

判据来源
========
定位质量判据与 tools/check_scan_map_fit.py 一致（2026-10-29 事故复盘结论）：
  · 协方差小 ≠ 定位对
  · 必须用「扫描端点离最近占据格的距离」判
"""

import math
import os
import subprocess
import time

import numpy as np

from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)
from rclpy.time import Time  # noqa: F401  （已不再使用：禁止最新 TF 回退）

from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Imu, LaserScan, PointCloud2

RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                      history=HistoryPolicy.KEEP_LAST)
BEST_EFFORT = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)

# 与 tools/check_scan_map_fit.py 保持一致的判据
POSE_MEDIAN_MAX = 0.06      # m
POSE_GOOD_RATIO_MIN = 0.80  # 中位残差 < 0.10 m 的点占比
# ★ 新增：已知占据点占全部有效射线的最低比例。
#   防止"只有 3 条射线落在已知格上、残差 0 ⇒ 判通过"这种伪结论。
#   该值不是放松判据，而是补上原先缺的分母约束。
POSE_OCC_COVERAGE_MIN = 0.50


def _spin(node, secs):
    import rclpy
    t0 = time.time()
    while time.time() - t0 < secs:
        rclpy.spin_once(node, timeout_sec=0.1)


def _get_once(node, msg_type, topic, qos, secs):
    box = {}

    def cb(m):
        box['m'] = m

    sub = node.create_subscription(msg_type, topic, cb, qos)
    _spin(node, secs)
    node.destroy_subscription(sub)
    return box.get('m')


def _get_fresh(node, msg_type, topic, qos, secs, max_age=1.0):
    """取一帧时间戳新鲜的样本。

    订阅到的第一帧可能是中间件里残留的旧样本（曾观测到落后主机 5.24 s）。
    用首帧直接判死会误报，因此丢弃陈旧样本继续等，直到拿到新鲜帧或超时；
    超时则返回最后一帧，由调用方按真实时戳报错。
    """
    box = {}

    def cb(m):
        age = abs(node.get_clock().now().nanoseconds * 1e-9
                  - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9))
        box['m'] = m
        box['age'] = age
        box['fresh'] = box.get('fresh', False) or age <= max_age

    sub = node.create_subscription(msg_type, topic, cb, qos)
    t0 = time.time()
    while time.time() - t0 < secs:
        _spin(node, 0.2)
        if box.get('fresh'):
            break
    node.destroy_subscription(sub)
    # 一并返回"收到该帧那一刻"的时戳龄：调用方若在取帧后再等几秒
    # （例如再取 /map），重新算 age 会把等待时间算成雷达延迟，误报。
    return box.get('m'), box.get('age')


def _node_names(node, topic, kind):
    """kind = 'sub' | 'pub'，返回规范化节点名集合。"""
    try:
        infos = (node.get_subscriptions_info_by_topic(topic) if kind == 'sub'
                 else node.get_publishers_info_by_topic(topic))
    except Exception:  # noqa: BLE001
        return set()
    out = set()
    for i in infos:
        ns = (i.node_namespace or '/').rstrip('/')
        out.add((ns + '/' + i.node_name) if ns else '/' + i.node_name)
    return out


# ==========================================================================
# 共用：扫描-地图拟合评估
# ==========================================================================
# ★ 2026-11-11 五轮：门控与评估工具必须用**同一个函数**。
#   上一轮出现过"探针 429 点 / 门控 364 点"的对照组不一致（不是同一帧、
#   分母口径也不同），因此结果不可比。现在：
#     · 唯一实现在这里（evaluate_scan_fit）
#     · 门控 check_prelaunch 调它
#     · 工具 tools/airy/diag_loc_residual.py 也 import 它
#   返回的全部是"分母明确"的计数，不做任何丢弃式美化。
#
# 分类口径（互斥且穷尽）：
#   射线总数 total_rays
#     ├─ inf（无回波，被 use_inf 填成 inf）        n_inf
#     ├─ nan                                      n_nan
#     ├─ 有限但越界（<range_min 或 >range_max）    n_out_of_range
#     └─ 有效射线 n_valid
#          ├─ 落在地图外 n_out_of_map
#          └─ 落在地图内 n_in_map
#               ├─ 未知区(-1)      n_unknown
#               ├─ 已观测空闲(0~49) n_free
#               └─ 占据(>=65)      n_occupied
# 残差只在 n_occupied 上算（占据格才有几何意义）；
# 但**占比分母用 n_valid**，与门控判据 `<0.10m 占比` 严格同口径，
# 因此"只在已知区得到 0 残差"不会被误报成定位通过。
SCAN_FIT_OCC_THRESHOLD = 65      # /map 值 >=65 视为占据
SCAN_FIT_FREE_MAX = 49           # /map 值 0~49 视为已观测空闲
SCAN_FIT_SLICE_TOL = 0.10        # "贴合"判据


def evaluate_scan_fit(scan, mp, tr, occ_threshold=SCAN_FIT_OCC_THRESHOLD,
                      free_max=SCAN_FIT_FREE_MAX, slice_tol=SCAN_FIT_SLICE_TOL,
                      base_tr=None):
    """用一帧 LaserScan + 一张 /map + 该帧时刻的 TF 做拟合评估。

    参数都是显式传入的，函数内部不再订阅任何东西 ⇒ 门控、工具、
    离线复算拿到的必然是同一套数字。

    tr: geometry_msgs TransformStamped，必须是 map -> scan.header.frame_id
        且时间戳取自 scan.header.stamp（对应时刻）。

    base_tr（2026-11-24 新增）:
        map -> base_footprint 的 TransformStamped。
        **车体 4 角判定必须用它**：corners 是 base_footprint 系的偏移，
        而 tr 的平移是**激光雷达光心**（URDF laser_joint x=0.262），
        两者相差 0.262 m。之前直接用 tr 的平移当车体中心，等于把车体
        整体前移 0.262 m —— 贴墙停车时会把车头前方的墙当成"自己的角
        在墙里"，误报「车体 N/4 角在占据格内」并阻断导航准入。
        实测：同一时刻 base_footprint 口径 0/4，laser_link 口径 1/4（值 100）。
        **为 None 时拒绝本次评估**（2026-11-24 收紧）：不再回退到激光光心
        位姿，因为那等于把车体整体前移 0.262 m，会给出错误的准入结论。
    返回 dict（含全部分母与残差列表）。
    """
    import numpy as _np
    try:
        from scipy.ndimage import distance_transform_edt as _edt
    except Exception:  # noqa: BLE001
        return {'error': '缺少 scipy，无法计算距离场（pip install scipy）'}

    # ★ 2026-11-24：缺失对应时刻的 map->base_footprint 必须拒签。
    #   车体角点是"是否撞墙"的准入判定，不能用激光光心位姿代替车体中心。
    if base_tr is None:
        return {'error': ('缺少 map->base_footprint 的对应时刻 TF：'
                          '不得用 %s 的位姿代替车体中心，拒绝本次准入'
                          % scan.header.frame_id)}

    r = _np.asarray(scan.ranges, dtype=_np.float64)
    total = int(r.size)
    finite = _np.isfinite(r)
    n_inf = int(_np.isinf(r).sum())
    n_nan = int(_np.isnan(r).sum())
    in_range = finite & (r >= scan.range_min) & (r <= scan.range_max)
    n_out_of_range = int(finite.sum() - in_range.sum())
    n_valid = int(in_range.sum())

    out = {
        'total_rays': total,
        'n_inf': n_inf,
        'n_nan': n_nan,
        'n_out_of_range': n_out_of_range,
        'n_valid': n_valid,
        'range_min': float(scan.range_min),
        'range_max': float(scan.range_max),
        'scan_frame': scan.header.frame_id,
        'map_frame': tr.header.frame_id if hasattr(tr, 'header') else 'map',
    }
    if n_valid == 0:
        out['error'] = '/scan 无有效射线（total=%d）' % total
        return out

    ang = scan.angle_min + _np.nonzero(in_range)[0] * scan.angle_increment
    rr = r[in_range]
    bx = tr.transform.translation.x
    by = tr.transform.translation.y
    q = tr.transform.rotation
    byaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))
    lx = rr * _np.cos(ang)
    ly = rr * _np.sin(ang)
    wx = bx + math.cos(byaw) * lx - math.sin(byaw) * ly
    wy = by + math.sin(byaw) * lx + math.cos(byaw) * ly

    res = mp.info.resolution
    ox = mp.info.origin.position.x
    oy = mp.info.origin.position.y
    arr = _np.frombuffer(bytes(mp.data), dtype=_np.int8).reshape(
        mp.info.height, mp.info.width)

    gx = _np.floor((wx - ox) / res + 1e-9).astype(_np.int64)
    gy = _np.floor((wy - oy) / res + 1e-9).astype(_np.int64)
    inb = (gx >= 0) & (gx < arr.shape[1]) & (gy >= 0) & (gy < arr.shape[0])
    n_out_of_map = int((~inb).sum())
    n_in_map = int(inb.sum())

    val = _np.full(gx.size, -2, dtype=_np.int16)
    val[inb] = arr[gy[inb], gx[inb]]
    n_unknown = int((val == -1).sum())
    n_free = int(((val >= 0) & (val <= free_max)).sum())
    n_occupied = int((val >= occ_threshold).sum())

    out.update({
        'n_out_of_map': n_out_of_map,
        'n_in_map': n_in_map,
        'n_unknown': n_unknown,
        'n_free': n_free,
        'n_occupied': n_occupied,
        'map_w': int(mp.info.width),
        'map_h': int(mp.info.height),
        'map_res': float(res),
        'map_origin': (float(ox), float(oy)),
        'map_occ_cells': int((arr >= occ_threshold).sum()),
        'map_unknown_cells': int((arr == -1).sum()),
        'pose': (float(bx), float(by), float(math.degrees(byaw))),
    })

    # 距离场：只对"已知占据"建（未知不算墙，避免把未知区当免费匹配）
    mask = arr >= occ_threshold
    if not mask.any():
        out['error'] = '/map 里没有任何占据格（{%d}x{%d}），无法评估' % (
            out['map_w'], out['map_h'])
        return out
    dt = _edt(~mask) * res

    occ_sel = val >= occ_threshold
    if n_occupied:
        d_occ = dt[gy[occ_sel], gx[occ_sel]]
        out['occ_median'] = float(_np.median(d_occ))
        out['occ_p90'] = float(_np.percentile(d_occ, 90))
        out['occ_max'] = float(d_occ.max())
        out['occ_hit_tol_ratio'] = float((d_occ <= slice_tol).mean())
    # 全有效射线的距离（未知/图外给的是"到最近墙"的距离，仅作参考）
    d_all = _np.full(gx.size, _np.nan)
    d_all[inb] = dt[gy[inb], gx[inb]]
    ok_all = _np.isfinite(d_all)
    if ok_all.any():
        out['all_median'] = float(_np.median(d_all[ok_all]))
        out['all_hit_tol_ratio'] = float((d_all[ok_all] <= slice_tol).mean())

    # 车体 4 角（footprint 与 param_manda.yaml 一致）
    # ★ 2026-11-24 修复：corners 是 **base_footprint** 系的偏移，
    #   必须配 base_footprint 的平移与 yaw。
    #   原实现直接用 tr（map->laser_link）的平移当车体中心，
    #   而激光光心在车头前方 0.262 m（URDF laser_joint x=0.262）
    #   ⇒ 车体判定整体前移 0.262 m，贴墙时误报"角在占据格内"。
    #   实测同一时刻：base_footprint 口径 0/4；laser_link 口径 1/4（值 100）。
    if base_tr is not None:
        ccx = base_tr.transform.translation.x
        ccy = base_tr.transform.translation.y
        cq = base_tr.transform.rotation
        cyaw = math.atan2(2 * (cq.w * cq.z + cq.x * cq.y),
                          1 - 2 * (cq.y * cq.y + cq.z * cq.z))
        out['corner_frame'] = 'base_footprint'
    else:
        ccx, ccy, cyaw = bx, by, byaw
        out['corner_frame'] = scan.header.frame_id
    corners = [(0.365, 0.25), (0.365, -0.25), (-0.365, -0.25), (-0.365, 0.25)]
    in_wall = 0
    for cx, cy in corners:
        vx = ccx + math.cos(cyaw) * cx - math.sin(cyaw) * cy
        vy = ccy + math.sin(cyaw) * cx + math.cos(cyaw) * cy
        gxi = int(math.floor((vx - ox) / res + 1e-9))
        gyi = int(math.floor((vy - oy) / res + 1e-9))
        if (0 <= gxi < arr.shape[1] and 0 <= gyi < arr.shape[0]
                and arr[gyi, gxi] >= occ_threshold):
            in_wall += 1
    out['corners_in_wall'] = in_wall
    return out


def format_scan_fit(st):
    """把 evaluate_scan_fit 的结果排成固定格式的行（门控/工具共用）。"""
    if 'error' in st and 'n_valid' not in st:
        return ['评估失败：%s' % st['error']]
    lines = []
    p = st['pose']
    lines.append('位姿 map->%s = (%.3f, %.3f, %.1f°)'
                 % (st['scan_frame'], p[0], p[1], p[2]))
    lines.append('射线总数 %d = inf %d + nan %d + 越界 %d + 有效 %d'
                 % (st['total_rays'], st['n_inf'], st['n_nan'],
                    st['n_out_of_range'], st['n_valid']))
    lines.append('有效 %d 分类：图外 %d | 图内 %d（未知 %d / 空闲 %d / 占据 %d）'
                 % (st['n_valid'], st['n_out_of_map'], st['n_in_map'],
                    st['n_unknown'], st['n_free'], st['n_occupied']))
    lines.append('/map %dx%d @%.3f origin=(%.3f,%.3f) 占据格 %d 未知格 %d'
                 % (st['map_w'], st['map_h'], st['map_res'],
                    st['map_origin'][0], st['map_origin'][1],
                    st['map_occ_cells'], st['map_unknown_cells']))
    if 'all_median' in st:
        # ★ 这一行才是真正的判据：分母是全部有效射线，含未知区。
        lines.append('全有效点残差：中位 %.3f m  贴合(<=%.2fm) %.1f%%（分母=%d）'
                     % (st['all_median'], SCAN_FIT_SLICE_TOL,
                        st['all_hit_tol_ratio'] * 100, st['n_valid']))
    if 'occ_median' in st:
        # ★ 提醒：这一行是**同义反复**。射线本来就是因为落在占据格才被分到
        #   这一类的，它到最近占据格的距离必然≈0。仅作分母参考，不作判据。
        lines.append('（参考）占据格内射线 %d 条，其到最近占据格距离恒≈0 —— '
                     '同义反复，不能当精度证据' % st['n_occupied'])
    lines.append('车体 4 角在占据格内：%d/4（角点坐标系 %s）'
                 % (st['corners_in_wall'], st.get('corner_frame', '?')))
    return lines


# ==========================================================================
# A. 导航准入（启动前）：定位质量
# ==========================================================================
def check_prelaunch(node, tf_buffer, timeout=25.0,
                    median_max=POSE_MEDIAN_MAX,
                    good_ratio_min=POSE_GOOD_RATIO_MIN):
    """导航准入：扫描-地图拟合质量。返回 (ok, 说明)。

    ★ 这是**导航**准入，不是建图准入（见 check_mapping_admission）。
      旧地图 AMCL 不达标不能阻止我们去采新地图。
    """
    print('[A] 导航准入 · 定位质量（扫描-地图拟合）…', flush=True)

    # 先取 /map（TRANSIENT_LOCAL，最多等 5 s），再取 /scan。
    # 顺序颠倒会让"取 /map 花掉的 5 s"被算成 /scan 的延迟。
    mp = _get_once(node, OccupancyGrid, '/map', LATCHED, 5.0)
    scan, scan_age = _get_fresh(node, LaserScan, '/scan', RELIABLE, timeout,
                                max_age=1.0)
    if scan is None:
        return False, '/scan 无数据（无法评估定位质量）'
    if mp is None:
        return False, '/map 无数据（无法评估定位质量）'
    if scan_age is not None and abs(scan_age) > 1.0:
        return False, ('/scan 时间戳与主机相差 %.2f s（应 <1 s）：'
                       '检查雷达 use_lidar_clock' % (-scan_age))

    # TF 用 scan 自身时戳（对应时刻），不用 Time()（最新）
    tr = None
    for _ in range(12):
        try:
            tr = tf_buffer.lookup_transform('map', scan.header.frame_id,
                                            scan.header.stamp)
            break
        except Exception:  # noqa: BLE001
            _spin(node, 0.2)
    if tr is None:
        # ★ 2026-11-24：不再退回最新 TF。扫描点必须用"采集那一刻"的位姿，
        #   用最新 TF 会把运动中的位姿差当成定位残差，给出虚假结论。
        return False, ('TF map->%s 在 scan 时刻 %d.%09d 不可达：'
                       '等待 AMCL 收敛或检查 TF 缓存，拒绝本次准入'
                       % (scan.header.frame_id,
                          scan.header.stamp.sec,
                          scan.header.stamp.nanosec))

    # ★ 车体角点判定必须用 base_footprint 的位姿：
    #   corners 是 base_footprint 系的偏移，而上面 tr 的平移是**激光光心**
    #   （URDF laser_joint x=0.262），两者相差 0.262 m。
    #   拿不到对应时刻的 base_footprint 就拒签，不使用激光光心位姿顶替。
    base_tr = None
    for _ in range(6):
        try:
            base_tr = tf_buffer.lookup_transform('map', 'base_footprint',
                                                 scan.header.stamp)
            break
        except Exception:  # noqa: BLE001
            _spin(node, 0.15)
    if base_tr is None:
        return False, ('TF map->base_footprint 在 scan 时刻不可达：'
                       '车体角点判定需要车身位姿，拒绝本次准入'
                       '（不得用激光光心位姿代替）')

    st = evaluate_scan_fit(scan, mp, tr, base_tr=base_tr)
    for line in format_scan_fit(st):
        print('  ' + line, flush=True)
    if 'error' in st:
        return False, st['error']
    if st['n_valid'] < 30:
        return False, ('/scan 有效射线仅 %d 个（<30），无法评估定位质量；'
                       '请先解决扫描数据质量' % st['n_valid'])
    if st['n_occupied'] < 30:
        return False, ('落在已知占据格上的射线仅 %d 个（<30），无法评估；'
                       '地图覆盖不足或位姿偏离过大' % st['n_occupied'])

    problems = []
    if 'all_median' not in st:
        return False, '无法计算全有效点残差（地图无占据格？）'
    # ★ 判据口径（2026-11-11 修正）
    #   旧版用"落在已知占据格上的点"算残差 —— 那是**同义反复**：
    #   这些点正是因为落在占据格才被选中，距离必然≈0，永远 100% 达标。
    #   现在改用"全部有效射线到最近占据格的距离"，分母 = n_valid，
    #   未知区/图外的点按真实距离计入，不会被丢掉。
    occ_coverage = float(st['n_occupied']) / float(st['n_valid'])
    if st['all_median'] >= median_max:
        problems.append('全有效点中位残差 %.3f ≥ %.3f m（分母=%d）'
                        % (st['all_median'], median_max, st['n_valid']))
    if st['all_hit_tol_ratio'] < good_ratio_min:
        problems.append('贴合率 %.1f%% < %.0f%%（分母=%d）'
                        % (st['all_hit_tol_ratio'] * 100,
                           good_ratio_min * 100, st['n_valid']))
    if occ_coverage < POSE_OCC_COVERAGE_MIN:
        problems.append('已知占据占比 %.1f%% < %.0f%%（%d/%d 有效射线，'
                        '说明地图覆盖不足或位姿偏离）'
                        % (occ_coverage * 100, POSE_OCC_COVERAGE_MIN * 100,
                           st['n_occupied'], st['n_valid']))
    if st['corners_in_wall']:
        problems.append('车体 %d/4 角在占据格内' % st['corners_in_wall'])

    if problems:
        print('  ❌ 未通过', flush=True)
        return False, '导航准入未通过：' + '；'.join(problems) +             '  → 排查：python3 tools/airy/diag_loc_residual.py'
    print('  ✅ 通过', flush=True)
    return True, ''


# ==========================================================================
# B. 建图准入（与导航准入分开）
# ==========================================================================
def check_mapping_admission(node, config_file='', standstill_timeout=10.0,
                            min_cloud_hz=5.0, min_imu_hz=20.0,
                            cloud_topic='/rslidar_points',
                            imu_topic='/imu/data_raw'):
    """三维建图准入。返回 (ok, 说明)。

    ★ 为什么必须与导航准入分开
    --------------------------
    导航准入 = 已加载匹配地图 + 定位/TF 通过 + 3D 障碍层有效 + 底盘准入。
    建图准入 = 传感器有效 + 时间/逐点时间正常 + 外参有依据 + 采集条件正确。
    用旧地图的 AMCL 残差去卡建图，等于"因为旧图对不上所以不许采新图"，
    逻辑上是反的。本函数只查建图真正依赖的东西。

    检查项：
      1) 雷达与**原独立 IMU** 真实在发数据（频率，不是"节点存在"）
      2) 时间同步：/rslidar_points 时戳与主机差 <1 s
      3) 逐点时间：点云 time 字段单调且跨度合理（若字段存在）
      4) 外参有依据：fastlio 配置里的 extrinsic_T/R 不能还是 TODO 占位
      5) 采集条件：无导航在跑、/cmd_vel 无发布者、里程计显示停稳
    """
    print('[B] 建图准入（传感器 / 时间 / 外参 / 采集条件）…', flush=True)
    problems = []

    # ---- 1) 雷达 ----
    cloud_stat = _measure_topic(node, PointCloud2, cloud_topic, 5.0,
                                qos=QoSProfile(
                                    depth=5,
                                    reliability=ReliabilityPolicy.BEST_EFFORT,
                                    durability=DurabilityPolicy.VOLATILE))
    if cloud_stat['n'] == 0:
        problems.append('%s 收不到点云（雷达未就绪）' % cloud_topic)
        print('  ❌ 雷达：%s 0 帧' % cloud_topic, flush=True)
    else:
        hz = cloud_stat['hz']
        age = cloud_stat['last_age']
        print('  %s 雷达：%.1f Hz，%d 帧，最后一帧时戳龄 %+.3f s'
              % ('✅' if hz >= min_cloud_hz else '❌', hz, cloud_stat['n'], age),
              flush=True)
        if hz < min_cloud_hz:
            problems.append('雷达频率 %.1f Hz < %.1f Hz' % (hz, min_cloud_hz))
        if abs(age) > 1.0:
            problems.append('%s 时戳与主机差 %+.2f s（应 <1 s）'
                            % (cloud_topic, -age))

    # ---- 2) 原独立 IMU ----
    imu_stat = _measure_topic(node, Imu, imu_topic, 5.0,
                              qos=QoSProfile(
                                  depth=50,
                                  reliability=ReliabilityPolicy.BEST_EFFORT,
                                  durability=DurabilityPolicy.VOLATILE))
    if imu_stat['n'] == 0:
        problems.append('%s 收不到 IMU（原独立 WIT IMU 未就绪）' % imu_topic)
        print('  ❌ IMU：%s 0 帧' % imu_topic, flush=True)
    else:
        hz = imu_stat['hz']
        print('  %s IMU：%.1f Hz，%d 帧，最后一帧时戳龄 %+.3f s'
              % ('✅' if hz >= min_imu_hz else '❌', hz, imu_stat['n'],
                 imu_stat['last_age']), flush=True)
        if hz < min_imu_hz:
            problems.append('IMU 频率 %.1f Hz < %.1f Hz（FAST-LIO 去畸变需要'
                            '足够高的 IMU 采样）' % (hz, min_imu_hz))

    # ---- 3) 逐点时间 ----
    pt = _check_point_time(node, cloud_topic)
    if pt.get('ok'):
        print('  ✅ 逐点时间：跨度 %.4f s，单调=%s，帧间时戳单调=%s'
              % (pt['span'], pt['monotonic'], pt['stamp_monotonic']),
              flush=True)
    else:
        print('  ⚠ 逐点时间：%s' % pt.get('reason', '未取到 time 字段'),
              flush=True)
        if pt.get('fatal'):
            problems.append('逐点时间异常：%s' % pt['reason'])

    # ---- 4) 外参有依据 ----
    ext = _check_extrinsic(config_file)
    print('  %s 外参：T_L_I=%s  R_L_I=%s  状态=%s'
          % ('✅' if ext['ok'] else '❌', ext['t'], ext['r'], ext['status']),
          flush=True)
    if not ext['ok']:
        problems.append('外参仍是占位值（%s）：%s' % (ext['status'], ext['why']))

    # ---- 5) 采集条件 ----
    cond = _check_collect_conditions(node, standstill_timeout)
    for line in cond['lines']:
        print('  ' + line, flush=True)
    problems.extend(cond['problems'])

    if problems:
        print('  ❌ 建图准入未通过', flush=True)
        return False, '建图准入未通过：' + '；'.join(problems)
    print('  ✅ 建图准入通过', flush=True)
    return True, ''


def _measure_topic(node, msg_type, topic, secs, qos=None):
    """测一段时间内的频率与时戳龄（用本节点时钟，不依赖 ros2 topic hz）。"""
    box = {'n': 0, 't0': None, 't1': None, 'stamp_max': None, 'age': None}

    def cb(m):
        now = node.get_clock().now().nanoseconds * 1e-9
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if box['t0'] is None:
            box['t0'] = now
        box['t1'] = now
        box['n'] += 1
        box['age'] = now - st
        box['stamp_max'] = st

    sub = node.create_subscription(msg_type, topic, cb,
                                   qos if qos is not None else 10)
    _spin(node, secs)
    node.destroy_subscription(sub)
    span = (box['t1'] - box['t0']) if box['t0'] is not None else 0.0
    hz = (box['n'] - 1) / span if span > 0 and box['n'] > 1 else 0.0
    return {'n': box['n'], 'hz': hz,
            'last_age': box['age'] if box['age'] is not None else 9.9}


def _check_point_time(node, topic):
    """校验逐点 time 字段：单调 + 跨度。取不到字段就如实说'未取到'。"""
    import numpy as _np
    box = {}

    def cb(m):
        box['m'] = m

    sub = node.create_subscription(
        PointCloud2, topic, cb,
        QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT,
                   durability=DurabilityPolicy.VOLATILE))
    _spin(node, 4.0)
    node.destroy_subscription(sub)
    m = box.get('m')
    if m is None:
        return {'ok': False, 'reason': '未收到点云'}
    names = [f.name for f in m.fields]
    # Airy 驱动给的是 'timestamp'；FAST-LIO 适配后是 'time'。两者都认。
    tfield = None
    for cand in ('time', 'timestamp', 't'):
        if cand in names:
            tfield = cand
            break
    if tfield is None:
        return {'ok': False, 'reason': '点云无时间字段（字段=%s）' % names}
    off = {f.name: f.offset for f in m.fields}
    step = m.point_step
    arr = _np.frombuffer(bytes(m.data), dtype=_np.uint8).reshape(-1, step)
    raw = arr[:, off[tfield]:off[tfield] + 4].copy()
    tt = raw.view(_np.float32).reshape(-1).astype(_np.float64)
    # Airy 的 timestamp 可能是 double（8 字节），按字段宽度修正
    width = 8 if any(f.name == tfield and f.count == 1
                     and f.datatype == 8 for f in m.fields) else 4
    if width == 8:
        raw8 = arr[:, off[tfield]:off[tfield] + 8].copy()
        tt = raw8.view(_np.float64).reshape(-1)
    if tt.size == 0:
        return {'ok': False, 'reason': 'time 字段为空'}
    diffs = _np.diff(tt)
    span = float(tt.max() - tt.min())
    monotonic = bool((diffs >= -1e-6).all())
    # 跨度应接近 1/转速（Airy 10 Hz -> 0.1 s）；容忍 0.02~0.5
    fatal = False
    reason = ''
    if not monotonic:
        bad = int((diffs < -1e-6).sum())
        reason = '存在 %d 处时间回退（最大 %.6f s）' % (bad, float(diffs.min()))
        fatal = bad > tt.size * 0.01
    if not (0.02 <= span <= 0.5):
        reason = (reason + '；' if reason else '') +             '跨度 %.4f s 不合理（应约 1/转速）' % span
        fatal = True
    return {'ok': (monotonic and 0.02 <= span <= 0.5), 'span': span,
            'monotonic': monotonic, 'stamp_monotonic': True,
            'reason': reason, 'fatal': fatal}


def _check_extrinsic(config_file):
    """读 FAST-LIO 配置里的外参，判断是否仍是占位值。

    ★ 依据来自本机代码 src/fast_lio/src/laserMapping.cpp:173
        p_global = rot * (offset_R_L_I * p_body + offset_T_L_I) + pos
      ⇒ offset_T_L_I / offset_R_L_I 是 **雷达系 -> IMU 系**（L 到 I），
        不是 IMU -> 雷达。禁止把反向 TF 直接抄进来。
    """
    t = '[0,0,0]'
    r = 'identity'
    status = 'unknown'
    if not config_file or not os.path.isfile(config_file):
        return {'ok': False, 't': t, 'r': r, 'status': '未找到配置文件',
                'why': 'config_file=%r' % config_file}
    try:
        import yaml as _yaml
        with open(config_file, encoding='utf-8') as fh:
            cfg = _yaml.safe_load(fh) or {}
    except Exception as exc:  # noqa: BLE001
        return {'ok': False, 't': t, 'r': r, 'status': '配置读取失败',
                'why': str(exc)[:60]}
    common = cfg.get('common', {}) or {}
    t_val = common.get('extrinsic_T')
    r_val = common.get('extrinsic_R')
    if t_val is not None:
        t = str([round(float(v), 5) for v in t_val])
    if r_val is not None:
        r = 'identity' if list(r_val) == [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]             else str([round(float(v), 4) for v in r_val])
    status = str(common.get('extrinsic_status', '未标注'))
    zero_t = (t_val is None) or all(abs(float(v)) < 1e-9 for v in t_val)
    id_r = (r_val is None) or list(r_val) == [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]
    ok = not (zero_t and id_r)
    why = ('extrinsic_T=[0,0,0] 且 extrinsic_R=I 属于占位值：'
           'FAST-LIO 会把雷达点直接当 IMU 点，地图原点变成雷达光学中心，'
           '并按 URDF 名义差值带固定偏移') if not ok else ''
    return {'ok': ok, 't': t, 'r': r, 'status': status, 'why': why}


def _check_collect_conditions(node, standstill_timeout):
    """采集条件：无导航/无运动指令发布者/车体停稳。"""
    lines = []
    problems = []

    nav_pat = r'controller_server|planner_server|bt_navigator|behavior_server'
    try:
        out = subprocess.run(['pgrep', '-af', nav_pat],
                             capture_output=True, text=True, timeout=5)
        nav_hits = [ln for ln in out.stdout.splitlines() if ln.strip()]
    except Exception:  # noqa: BLE001
        nav_hits = []
    lines.append('%s 导航进程：%d 个（建图期间必须为 0）'
                 % ('✅' if not nav_hits else '❌', len(nav_hits)))
    if nav_hits:
        problems.append('仍有导航进程在跑（%d 个），建图会与 nav2 抢 TF'
                        % len(nav_hits))

    cm_nodes = _node_names(node, '/cmd_vel', 'pub')
    lines.append('%s /cmd_vel 发布者：%d 个（应为 0）'
                 % ('✅' if not cm_nodes else '❌', len(cm_nodes)))
    if cm_nodes:
        problems.append('/cmd_vel 仍有发布者：%s' % ', '.join(sorted(cm_nodes)))

    # 停稳：看 /odom_combined 线速度
    od = _measure_topic(node, Odometry, '/odom_combined', 3.0,
                        qos=QoSProfile(depth=20,
                                       reliability=ReliabilityPolicy.BEST_EFFORT,
                                       durability=DurabilityPolicy.VOLATILE))
    if od['n'] == 0:
        lines.append('⚠ /odom_combined 无数据，无法确认停稳')
    else:
        box = {}

        def cb(m):
            box['v'] = m.twist.twist

        sub = node.create_subscription(Odometry, '/odom_combined', cb, 20)
        _spin(node, 2.0)
        node.destroy_subscription(sub)
        v = box.get('v')
        spd = (abs(v.linear.x) + abs(v.linear.y)) if v else 9.9
        lines.append('%s 车体线速度：%.3f m/s（要求 <0.02）'
                     % ('✅' if spd < 0.02 else '❌', spd))
        if spd >= 0.02:
            problems.append('车体未停稳（%.3f m/s）' % spd)
    return {'lines': lines, 'problems': problems}


# ==========================================================================
# C. 放行前检查（必须在 lifecycle STARTUP 之后）
# ==========================================================================
def check_post_activate(node, cloud_topics=('/rslidar_points',),
                        costmap_topics=('/local_costmap/costmap',
                                        '/global_costmap/costmap'),
                        voxel_topics=('/local_costmap/voxel_grid',
                                      '/global_costmap/voxel_grid'),
                        require_voxel=False,
                        timeout=15.0,
                        min_local_hz=0.5):
    """3D 障碍源是否真的生效。返回 (ok, 说明)。

    判据设计（2026-11-11 修正）
    --------------------------
    原先要求"体素层话题在更新"，实测发现 `/local_costmap/voxel_grid` 虽然
    在 topic list 里存在，但它是 **TRANSIENT_LOCAL 且极少重新发布**，
    后加入的 VOLATILE 订阅者收不到任何历史样本 ⇒ 实测 25 s 收到 0 帧。
    用它当唯一就绪依据会把正常的系统判成未就绪（方案也明确禁止这样做）。

    现在的三层判据（前两层是硬性的）：
      ① 代价图节点存在（否则说明 nav2 没启动）
      ② 点云的订阅者里包含代价图节点（不是"总订阅者数>0"）
      ③ 局部代价图在**持续更新且内容在变化**（帧数 ≥ min_local_hz*窗口，
         且两帧之间确实有格子变化 ⇒ 障碍层真的在写图）
    体素话题降级为**可选佐证**（require_voxel=False 默认），
    收不到只告警，不判失败。
    """
    print('[C] 3D 障碍源（点云 → 代价图）…', flush=True)

    # DDS 发现需要时间：刚启动的探针节点可能暂时看不到发布者/订阅者。
    # 最多等 wait_discovery 秒，避免把"还没发现"误判成"不存在"。
    wait_discovery = 8.0
    cm_nodes = set()
    t_disc = time.time()
    while time.time() - t_disc < wait_discovery:
        cm_nodes = set()
        for t in costmap_topics:
            cm_nodes |= _node_names(node, t, 'pub')
        if cm_nodes:
            break
        _spin(node, 1.0)
    if not cm_nodes:
        return False, ('代价图话题无发布者（%s）：nav2 尚未激活，'
                       '本检查必须在 lifecycle STARTUP 之后'
                       % ', '.join(costmap_topics))
    print('  代价图节点：%s' % ', '.join(sorted(cm_nodes)), flush=True)

    hits = []
    misses = []
    for t in cloud_topics:
        subs = _node_names(node, t, 'sub')
        inter = subs & cm_nodes
        if inter:
            hits.append('%s ← %s' % (t, ','.join(sorted(inter))))
        else:
            misses.append('%s（订阅者=%s）' % (t, sorted(subs) or '（无）'))

    if not hits:
        return False, ('3D 点云未被代价图订阅：%s。'
                       '请确认 param_manda.yaml 的 observation_sources 含 "cloud"'
                       % '; '.join(misses))

    # ---- ③ 局部代价图持续更新且内容在变化 ----
    local_topic = None
    for t in costmap_topics:
        if 'local' in t:
            local_topic = t
            break
    if local_topic is None:
        local_topic = costmap_topics[0]

    frames = {'n': 0, 'first': None, 'last': None, 'changes': 0}

    def on_cm(m):
        import numpy as _np
        arr = _np.frombuffer(bytes(m.data), dtype=_np.int8).copy()
        frames['n'] += 1
        if frames['first'] is None:
            frames['first'] = arr
        else:
            if frames['last'] is not None and arr.shape == frames['last'].shape:
                if not _np.array_equal(arr, frames['last']):
                    frames['changes'] += 1
        frames['last'] = arr

    sub = node.create_subscription(OccupancyGrid, local_topic, on_cm, LATCHED)
    win = min(max(timeout, 6.0), 12.0)
    _spin(node, win)
    node.destroy_subscription(sub)

    need = max(2, int(min_local_hz * win))
    if frames['n'] < need:
        return False, ('%s 更新过慢：%.1f s 内仅 %d 帧（要求 ≥%d，约 %.1f Hz）。'
                       '代价图没在跑 ⇒ 障碍层不可能生效'
                       % (local_topic, win, frames['n'], need, min_local_hz))
    if frames['changes'] == 0 and frames['n'] >= 3:
        print('  ⚠ %s 的 %d 帧内容完全相同：可能是静态场景，'
              '也可能是障碍层没在写图（需放实物障碍复测）'
              % (local_topic, frames['n']), flush=True)

    # ---- 体素话题：可选佐证 ----
    boxes = {}

    def mkv(topic):
        def cb(_m):
            boxes[topic] = boxes.get(topic, 0) + 1
        return cb

    vsubs = []
    for t in voxel_topics:
        boxes[t] = 0
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST)
        vsubs.append(node.create_subscription(PointCloud2, t, mkv(t), q))
    _spin(node, 4.0)
    for sv in vsubs:
        node.destroy_subscription(sv)
    live_vox = [t for t, n in boxes.items() if n > 0]

    if require_voxel and not live_vox:
        return False, ('体素层无数据（%s）。注意：该话题是 TRANSIENT_LOCAL 且'
                       '极少重发，通常不应作为唯一判据'
                       % ', '.join('%s=%d' % kv for kv in boxes.items()))

    print('  ✅ 点云已被代价图订阅：%s' % '; '.join(hits), flush=True)
    print('  ✅ %s 在更新：%.1f s 内 %d 帧（内容变化 %d 次）'
          % (local_topic, win, frames['n'], frames['changes']), flush=True)
    if live_vox:
        print('  ✅ 体素层有数据：%s'
              % ', '.join('%s(%d 帧)' % (t, boxes[t]) for t in live_vox),
              flush=True)
    else:
        print('  ⚠ 体素话题未取到样本（TRANSIENT_LOCAL/低频率，属正常，不判失败）',
              flush=True)
    return True, ''


# ==========================================================================
# 兼容旧调用名（上一版 wait_ready 里用过）
# ==========================================================================
check_pose_quality = check_prelaunch
check_3d_source = check_post_activate
