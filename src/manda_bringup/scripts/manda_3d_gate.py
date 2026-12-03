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
  C. 放行前  check_post_activate()：点云被代价图订阅 + 局部代价图持续更新
      —— 体素话题仅作可选佐证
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

# ============================================================================
# 定位准入判据（★ 2026-12-02 重构：固定百分比 ⇒ 诊断指标 + 多帧稳定性）
# ----------------------------------------------------------------------------
# 【为什么要改】
#   旧实现是"三条硬阈值全过才放行"：
#       中位残差 < 0.06 m   且   <0.10m 占比 >= 80%   且   已知占据占比 >= 50%
#   现场反复出现"只差 0.3 个百分点"（11-30 曾得 79.7%），或者地图本身稀疏、
#   已知占据占比天然偏低，于是一次性把整条导航拒掉 —— 这是**伪拒绝**。
#   而真正的危险（位姿整体偏了 0.2 m）只要三条里有一条恰好达标就会放过。
#
# 【新口径】分三类，各管一件事：
#   A. 数据侧硬门（必须全过，逐帧）：TF 可达 / 扫描新鲜 / 有效射线够多 /
#      与地图确有重叠。这些是"有没有能力判断"的问题，不能降级。
#   B. 安全硬门（必须全过，逐帧）：车体 4 角不得落在占据格内。
#   C. 可信度判定（多帧统计 + 多指标一致）：
#        C1 位姿稳定性：静止时多帧位姿极差（AMCL 抖成什么程度）
#        C2 明显错误：多帧中位残差中位数 > 0.10 m（实测正确位姿 0.026 m，
#           错误位姿 0.150 m ⇒ 0.10 落在两者中间，远离正常波动带）
#        C3 多指标一致：下面三个**诊断指标**里 >=2 项不达标才判不可信
#             · 中位残差 > 0.06 m
#             · 贴合率(<0.10m) < 80%
#             · 已知占据占比 < 50%
#   单独一项不达标只打印"⚠ 诊断"，不否决 —— 这正是本轮要求：
#   固定 80% / 50% 从"唯一强制条件"降级为"诊断指标之一（需多项一致）"。
#   反过来，任何一个"明显错误"信号单独出现仍然拒绝，所以不会放行错位。
#
#   三个诊断基线值（仅用于诊断与一致性投票，不单独否决）：
POSE_MEDIAN_MAX = 0.06      # m   中位残差诊断基线
POSE_GOOD_RATIO_MIN = 0.80  #     贴合率诊断基线
POSE_OCC_COVERAGE_MIN = 0.50  #   已知占据占比诊断基线（地图稀疏时天然偏低）

# ---- 多帧采样 ----
POSE_FRAMES = 5             # 采样帧数（静止时连续 5 帧，约 0.5 s @10 Hz）
POSE_FRAME_WAIT = 1.5       # s  每帧最多等这么久（超时按"帧不足"处理）
POSE_MIN_FRAMES = 3         # 至少要有 3 帧能评估，否则退回单帧判定并告警

# ---- A. 数据侧硬门（逐帧）----
POSE_MIN_VALID_RAYS = 30    # 有效射线下限
POSE_MIN_OCC_RAYS = 12      # 落在已知占据格上的射线下限（只要求"确有重叠"）

# ---- B. 安全硬门（逐帧）----
POSE_MAX_CORNERS_IN_WALL = 0

# ---- C1. 位姿稳定性（静止时多帧极差）----
#   静止时 AMCL 只做 nomotion 更新，位置漂移应远小于 5 cm；
#   0.10 m / 6° 是"明显在动或来回跳"的量级，不会误伤正常抖动。
POSE_STABILITY_XY_MAX = 0.10     # m
POSE_STABILITY_YAW_MAX = 0.105   # rad ≈ 6°

# ---- C2. 明显错误（多帧中位数）----
POSE_REJECT_MEDIAN = 0.10        # m  多帧中位残差中位数
POSE_REJECT_HIT_RATIO = 0.40     # 极端：贴合率不到 40%，任何位姿都说不过去

# ---- C3. 诊断指标一致投票（>=2 项不达标才否决）----
POSE_MIN_BAD_INDICATORS = 2


class ScanStreamMonitor:
    """Track /scan freshness + source-stamp continuity (monotonic arrivals).

    ★ 2026-11-30 修正：判据从"曾经超限一次"改为"**连续**超限"。
    ------------------------------------------------------------
    现场证据（18:21 那次导航起不来，nav_bringup_gate exit 3）：
      `[WARN] /scan 消息时间戳龄期 1.024 s 超过 1.000 s` ⇒ 整栈 SHUTDOWN。
    同一时段实测 /scan：
      源时间戳龄期  中位 0.008 s，max 0.910 s     ← 稳态正常，偶发尖峰
      源时间戳间隔  中位 0.100 s（10 Hz）
      回调到达间隔  中位 0.100 s，max 0.704 s     ← 一次调度停顿
    ⇒ 这是 STARTUP 后 CPU 高峰造成的**瞬时尖峰**，不是断流。
      旧实现用 max() 累积 + 单次判定，一次尖峰就永久否决整条任务。

    新语义（阈值不放宽，只修正"断流"的定义）：
      · 间隔类（arrival_gap / stamp_gap）必须**连续** `consecutive` 帧超限，
        单帧尖峰只记入 max_* 与 spike_count 供诊断；
      · 龄期类（receive_age / source_age）必须连续 `consecutive` 次轮询超限。
    真断流（消息彻底停止）在第 2 帧 / 第 2 次轮询即失败，灵敏度几乎不变。
    """

    def __init__(self, started_at, stale_after=1.0, consecutive=2,
                 first_frame_timeout=5.0):
        self.started_at = started_at
        self.stale_after = stale_after
        self.consecutive = max(1, int(consecutive))
        # ★ 首帧等待属于"DDS 发现期"，与稳态 `stale_after` 不是同一件事。
        #   实测探针新建订阅后首帧需 1.066 s（>1.0 s）就到，
        #   用 stale_after 判首帧必然误杀。发现期单独给 5 s。
        self.first_frame_timeout = max(first_frame_timeout, stale_after)
        self.last_arrival = None
        self.last_stamp = None
        self.first_arrival_delay = None
        # 仅用于诊断日志（不再单独决定失败）
        self.max_arrival_gap = 0.0
        self.max_stamp_gap = 0.0
        # 连续超限计数
        self._gap_streak = 0
        self._gap_streak_reason = ""
        self._age_over_count = 0
        self._age_over_reason = ""
        self.spike_count = 0          # 被过滤掉的单次尖峰数

    def observe(self, stamp, arrival):
        if self.last_arrival is None:
            self.first_arrival_delay = arrival - self.started_at
        else:
            arrival_gap = arrival - self.last_arrival
            stamp_gap = stamp - self.last_stamp
            self.max_arrival_gap = max(self.max_arrival_gap, arrival_gap)
            self.max_stamp_gap = max(self.max_stamp_gap, stamp_gap)

            limit = self.stale_after
            reason = ""
            if arrival_gap > limit:
                reason = ("回调到达间隔 %.3f s 超过 %.3f s"
                          % (arrival_gap, limit))
            elif stamp_gap > limit:
                reason = ("源时间戳间隔 %.3f s 超过 %.3f s"
                          % (stamp_gap, limit))
            if reason:
                self._gap_streak += 1
                self._gap_streak_reason = reason
                if self._gap_streak == 1:
                    self.spike_count += 1
            else:
                self._gap_streak = 0
                self._gap_streak_reason = ""
        self.last_arrival = arrival
        self.last_stamp = stamp

    def failure(self, now, ros_now):
        limit = self.stale_after
        if (self.first_arrival_delay is not None and
                self.first_arrival_delay > self.first_frame_timeout):
            return ("/scan 首帧接收延迟 %.3f s 超过发现期预算 %.3f s"
                    % (self.first_arrival_delay, self.first_frame_timeout))
        if self.last_arrival is None:
            if now - self.started_at > self.first_frame_timeout:
                return ("/scan 在发现期 %.3f s 内未收到首帧"
                        % (now - self.started_at,))
            return None

        # 连续帧间隔超限 ⇒ 真断流
        if self._gap_streak >= self.consecutive:
            return ("/scan %s（连续 %d 帧）"
                    % (self._gap_streak_reason, self._gap_streak))

        receive_age = now - self.last_arrival
        source_age = ros_now - self.last_stamp
        age_reason = ""
        if receive_age > limit:
            age_reason = ("/scan 最近接收龄期 %.3f s 超过 %.3f s"
                          % (receive_age, limit))
        elif source_age > limit:
            age_reason = ("/scan 消息时间戳龄期 %.3f s 超过 %.3f s"
                          % (source_age, limit))
        if age_reason:
            self._age_over_count += 1
            self._age_over_reason = age_reason
        else:
            self._age_over_count = 0
            self._age_over_reason = ""
        if self._age_over_count >= self.consecutive:
            return ("%s（连续 %d 次）"
                    % (self._age_over_reason, self._age_over_count))
        return None



def _spin(node, secs):
    import rclpy
    t0 = time.time()
    while time.time() - t0 < secs:
        rclpy.spin_once(node, timeout_sec=0.1)


# ============================================================================
# ★ 2026-12-02：多样本定位准入（采集 / 统计 / 判定拆分，全部可离线复算）
# ----------------------------------------------------------------------------
# 为什么拆成三个纯函数：
#   · collect_pose_frames() 只负责取数据（有 ROS 依赖）
#   · summarize_pose_frames() / decide_pose_admission() 只做算术与判定，
#     不碰 ROS ⇒ tools/validate_pose_admission.py 可以用录制数据直接回归，
#     保证"改判据"这件事本身可被验证（本轮要求的第 5 点）。
# ============================================================================
def _median(values):
    v = sorted(x for x in values if x is not None)
    if not v:
        return None
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def _circular_yaw_span(yaws):
    """一组朝向的**全宽**极差（弧度），正确处理 ±π 跨越。

    ★ 必须算全宽：先求围绕圆形均值的相对角，再取 max-min。
      若只看“到均值的最大偏差”，得到的是半宽（0~12° 会被算成 6°），
      会让漂移阈值宽松一倍。
    """
    if not yaws:
        return None
    s = sum(math.sin(y) for y in yaws)
    c = sum(math.cos(y) for y in yaws)
    ref = math.atan2(s, c)
    rel = [((y - ref + math.pi) % (2.0 * math.pi)) - math.pi
           for y in yaws]
    return max(rel) - min(rel)


def summarize_pose_frames(frames):
    """把多帧 evaluate_scan_fit 结果压成统计量（纯函数）。"""
    ok = [f for f in frames if 'error' not in f and 'n_valid' in f]
    st = {
        'n_frames_total': len(frames),
        'n_frames_ok': len(ok),
        'errors': [f['error'] for f in frames if 'error' in f],
    }
    if not ok:
        return st

    def cov(f):
        return float(f['n_occupied']) / float(max(1, f['n_valid']))

    st['median_residual'] = _median([f.get('all_median') for f in ok])
    st['median_hit_ratio'] = _median([f.get('all_hit_tol_ratio') for f in ok])
    st['median_occ_coverage'] = _median([cov(f) for f in ok])
    st['max_residual'] = max(
        (f.get('all_median') for f in ok if f.get('all_median') is not None),
        default=None)
    st['min_hit_ratio'] = min(
        (f.get('all_hit_tol_ratio') for f in ok
         if f.get('all_hit_tol_ratio') is not None), default=None)
    st['max_corners_in_wall'] = max(f.get('corners_in_wall', 0) for f in ok)
    st['min_valid_rays'] = min(f['n_valid'] for f in ok)
    st['min_occ_rays'] = min(f['n_occupied'] for f in ok)
    st['median_out_of_map_ratio'] = _median(
        [float(f['n_out_of_map']) / float(max(1, f['n_valid'])) for f in ok])

    xs = [f['pose'][0] for f in ok]
    ys = [f['pose'][1] for f in ok]
    yaws = [math.radians(f['pose'][2]) for f in ok]
    st['pose_xy_span'] = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
    st['pose_yaw_span'] = _circular_yaw_span(yaws)
    st['pose_median'] = (_median(xs), _median(ys),
                         math.degrees(math.atan2(
                             sum(math.sin(y) for y in yaws),
                             sum(math.cos(y) for y in yaws))))
    # 所有帧位姿完全相同 ⇒ AMCL 在该窗口内根本没更新过（可能是 nomotion 卡住）
    st['pose_frozen'] = (st['pose_xy_span'] < 1e-6
                         and (st['pose_yaw_span'] or 0.0) < 1e-6)
    return st


def decide_pose_admission(stats):
    """多帧定位准入判定（纯函数）。

    返回 dict：
      ok               : bool
      hard             : [str]   数据侧/安全侧硬失败（任何一条即拒绝）
      reject_signals   : [str]   明显错误信号（任何一条即拒绝）
      diagnostics      : [str]   诊断指标不达标项（用于一致性投票）
      indicators_bad   : int     诊断不达标项数
      reason           : str     汇总说明
    """
    out = {'ok': False, 'hard': [], 'reject_signals': [],
           'diagnostics': [], 'indicators_bad': 0, 'reason': ''}

    if not stats or stats.get('n_frames_ok', 0) == 0:
        out['hard'].append('没有任何一帧能评估（%s）'
                           % '; '.join((stats or {}).get('errors') or
                                       ['未知原因'])[:200])
        out['reason'] = '；'.join(out['hard'])
        return out

    # ---- A. 数据侧硬门 ----
    if stats['min_valid_rays'] < POSE_MIN_VALID_RAYS:
        out['hard'].append('有效射线最少只有 %d 条（<%d）'
                           % (stats['min_valid_rays'], POSE_MIN_VALID_RAYS))
    if stats['min_occ_rays'] < POSE_MIN_OCC_RAYS:
        out['hard'].append('落在已知占据格的射线最少只有 %d 条（<%d）：'
                           '地图覆盖不足或位姿整体偏离'
                           % (stats['min_occ_rays'], POSE_MIN_OCC_RAYS))

    # ---- B. 安全硬门 ----
    if stats['max_corners_in_wall'] > POSE_MAX_CORNERS_IN_WALL:
        out['hard'].append('车体 %d/4 角落在占据格内（物理不可能位置）'
                           % stats['max_corners_in_wall'])

    # ---- C1. 位姿稳定性 ----
    if stats['pose_xy_span'] > POSE_STABILITY_XY_MAX:
        out['hard'].append('静止采样期间位姿漂移 %.3f m（>%.2f m）：'
                           'AMCL 未收敛或正在来回跳'
                           % (stats['pose_xy_span'], POSE_STABILITY_XY_MAX))
    if (stats['pose_yaw_span'] or 0.0) > POSE_STABILITY_YAW_MAX:
        out['hard'].append('静止采样期间航向漂移 %.1f°（>%.0f°）'
                           % (math.degrees(stats['pose_yaw_span']),
                              math.degrees(POSE_STABILITY_YAW_MAX)))

    # ---- C2. 明显错误 ----
    med = stats['median_residual']
    if med is not None and med > POSE_REJECT_MEDIAN:
        out['reject_signals'].append(
            '多帧中位残差 %.3f m > %.2f m（正常位姿实测约 0.03 m）'
            % (med, POSE_REJECT_MEDIAN))
    hit = stats['median_hit_ratio']
    if hit is not None and hit < POSE_REJECT_HIT_RATIO:
        out['reject_signals'].append(
            '多帧贴合率 %.0f%% < %.0f%%：端点大面积贴不上任何墙'
            % (hit * 100, POSE_REJECT_HIT_RATIO * 100))

    # ---- C3. 诊断指标一致投票 ----
    if med is not None and med > POSE_MEDIAN_MAX:
        out['diagnostics'].append(
            '中位残差 %.3f m > %.2f m' % (med, POSE_MEDIAN_MAX))
    if hit is not None and hit < POSE_GOOD_RATIO_MIN:
        out['diagnostics'].append(
            '贴合率 %.0f%% < %.0f%%' % (hit * 100, POSE_GOOD_RATIO_MIN * 100))
    cov = stats['median_occ_coverage']
    if cov is not None and cov < POSE_OCC_COVERAGE_MIN:
        out['diagnostics'].append(
            '已知占据占比 %.0f%% < %.0f%%（地图稀疏时属正常）'
            % (cov * 100, POSE_OCC_COVERAGE_MIN * 100))
    out['indicators_bad'] = len(out['diagnostics'])

    out['ok'] = (not out['hard'] and not out['reject_signals']
                 and out['indicators_bad'] < POSE_MIN_BAD_INDICATORS)

    if out['hard']:
        out['reason'] = '定位不可用：' + '；'.join(out['hard'])
    elif out['reject_signals']:
        out['reason'] = '定位不可信：' + '；'.join(out['reject_signals'])
    elif not out['ok']:
        out['reason'] = ('定位可疑（%d 项诊断指标同时不达标）：%s'
                         % (out['indicators_bad'],
                            '；'.join(out['diagnostics'])))
    return out


def collect_pose_frames(node, tf_buffer, mp, n_frames=POSE_FRAMES,
                        per_frame_wait=POSE_FRAME_WAIT, max_age=1.0):
    """连续采集 n_frames 帧 /scan 并逐帧评估扫描-地图拟合。

    ★ 每一帧都用**该帧自己的时间戳**查 map->laser、map->base_footprint。
      绝不用"最新 TF"代替（运动时会把位姿差当成定位残差）。
    ★ 只用**新到的**帧（按 header.stamp 去重），同一帧不会被评估两次。
    返回 (frames, notes)；frames 是 evaluate_scan_fit 结果 + stamp/arrival。
    """
    import rclpy

    box = {'scan': None, 'n': 0, 'stamp': None, 'arrival': None}

    def cb(m):
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if box['stamp'] is None or st > box['stamp'] + 1e-9:
            box['stamp'] = st
            box['scan'] = m
            box['arrival'] = time.monotonic()
            box['n'] += 1

    sub = node.create_subscription(LaserScan, '/scan', cb, RELIABLE)
    frames = []
    notes = []
    try:
        overall = time.time() + max(3.0, n_frames * per_frame_wait + 2.0)
        while len(frames) < n_frames and time.time() < overall:
            want = box['n'] + 1
            t0 = time.time()
            while time.time() - t0 < per_frame_wait and box['n'] < want:
                rclpy.spin_once(node, timeout_sec=0.02)
            if box['n'] < want:
                notes.append('等待新 /scan 超时（%.1f s），已采 %d/%d 帧'
                             % (per_frame_wait, len(frames), n_frames))
                break
            scan = box['scan']
            age = time.monotonic() - (box['arrival'] or 0.0)
            if age > max_age:
                notes.append('丢弃过期帧（到达后已 %.2f s）' % age)
                continue
            tr = None
            for _ in range(10):
                try:
                    tr = tf_buffer.lookup_transform(
                        'map', scan.header.frame_id, scan.header.stamp)
                    break
                except Exception:  # noqa: BLE001
                    _spin(node, 0.05)
            if tr is None:
                frames.append({'error': 'TF map->%s 在该帧时刻不可达'
                                        % scan.header.frame_id,
                               'stamp': box['stamp']})
                continue
            base_tr = None
            for _ in range(6):
                try:
                    base_tr = tf_buffer.lookup_transform(
                        'map', 'base_footprint', scan.header.stamp)
                    break
                except Exception:  # noqa: BLE001
                    _spin(node, 0.05)
            st = evaluate_scan_fit(scan, mp, tr, base_tr=base_tr)
            st['stamp'] = box['stamp']
            frames.append(st)
    finally:
        node.destroy_subscription(sub)
    return frames, notes


def nudge_nomotion_update(node, wait_sec=1.5):
    """请求一次 AMCL 静止更新（/request_nomotion_update）。

    ★ 用途（本轮要求第 4 点）：**保留 AMCL 正常的运动更新机制**，
      只在其"完全没动过"时补一次静止更新，而不是靠外部硬塞位姿。
      静止时 AMCL 只有收到该请求才会用当前扫描重新加权，否则位姿
      会一直停在上一次运动更新的结果上（协方差也可能塌死）。
    返回 True = 请求已发出（不代表一定有人处理），False = 服务不可用。
    """
    from std_srvs.srv import Empty
    import rclpy
    try:
        cli = node.create_client(Empty, '/request_nomotion_update')
        if not cli.wait_for_service(timeout_sec=min(wait_sec, 1.0)):
            node.destroy_client(cli)
            return False
        fut = cli.call_async(Empty.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=wait_sec)
        ok = fut.done()
        node.destroy_client(cli)
        return bool(ok)
    except Exception:  # noqa: BLE001
        return False


def _spin_with_scan(node, secs, monitor, fatal=False):
    """边 spin 边监测 /scan。

    ★ fatal=False（默认）：监测到异常只打印 ⚠，**继续** spin 到时间结束。
      原因：monitor 的 `receive_age` 是"本进程多久没处理回调"，会被
      检查进程自身被调度延迟污染。实测同一个窗口内
        max_arrival_gap = 0.104 s（源端正常）
        receive_age     = 1.104 s（本进程卡了 1.1 s）
      用这种信号去 SHUTDOWN 整个导航栈是误判。
      gate 的核心判据是"点云被代价图订阅 + 局部代价图持续更新"，
      /scan 只作附加佐证。
    fatal=True：真正需要"信号即停"的场合（目前 gate 内未使用）。
    """
    import rclpy
    warned = False
    deadline = time.monotonic() + secs
    while time.monotonic() < deadline:
        remaining = max(0.0, deadline - time.monotonic())
        rclpy.spin_once(node, timeout_sec=min(0.1, remaining))
        now = time.monotonic()
        ros_now = node.get_clock().now().nanoseconds / 1e9
        failure = monitor.failure(now, ros_now)
        if failure:
            if fatal:
                return failure
            if not warned:
                print('  ⚠ [scan] %s（非致命，继续检查代价图）' % failure,
                      flush=True)
                warned = True
    if fatal:
        return monitor.failure(
            time.monotonic(), node.get_clock().now().nanoseconds / 1e9)
    return None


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
                    good_ratio_min=POSE_GOOD_RATIO_MIN,
                    frames=POSE_FRAMES):
    """导航准入：扫描-地图拟合质量（★ 2026-12-02 改为多帧 + 一致性判定）。

    ★ 这是**导航**准入，不是建图准入（见 check_mapping_admission）。
      旧地图 AMCL 不达标不能阻止我们去采新地图。

    判定口径见文件顶部常量说明：固定 80% / 50% 已降级为**诊断指标**，
    只有"多项同时不达标"或"出现明显错误信号"才拒绝；
    数据侧（TF/新鲜度/有效射线/地图重叠）与安全侧（车体角点在墙内）
    仍是逐帧硬门，不可绕过。
    """
    del median_max, good_ratio_min    # 兼容旧签名：诊断基线取模块常量
    print('[A] 导航准入 · 定位质量（%d 帧扫描-地图拟合）…' % frames,
          flush=True)

    # 先取 /map（TRANSIENT_LOCAL，最多等 5 s），再取 /scan。
    # 顺序颠倒会让"取 /map 花掉的 5 s"被算成 /scan 的延迟。
    mp = _get_once(node, OccupancyGrid, '/map', LATCHED, 5.0)
    if mp is None:
        return False, '/map 无数据（无法评估定位质量）'

    frame_list, notes = collect_pose_frames(
        node, tf_buffer, mp, n_frames=max(1, frames))
    for line in notes:
        print('  ⚠ ' + line, flush=True)

    ok_frames = [f for f in frame_list if 'error' not in f]
    if not ok_frames:
        why = (frame_list[0]['error'] if frame_list else '/scan 无数据')
        return False, ('无法评估定位质量：%s'
                       '（/scan 无数据或 TF 在扫描时刻不可达）' % why)

    # ---- 逐帧明细（诊断用，紧凑一行）----
    for f in frame_list:
        if 'error' in f:
            print('  · 帧失败：%s' % f['error'], flush=True)
            continue
        cov = float(f['n_occupied']) / float(max(1, f['n_valid']))
        print('  · (%6.3f,%6.3f,%6.1f°) 中位 %.3f m 贴合 %.0f%% 占据占比 %.0f%% '
              '角在墙内 %d/4 有效 %d'
              % (f['pose'][0], f['pose'][1], f['pose'][2],
                 f.get('all_median', float('nan')),
                 f.get('all_hit_tol_ratio', 0.0) * 100, cov * 100,
                 f.get('corners_in_wall', 0), f['n_valid']),
              flush=True)

    stats = summarize_pose_frames(frame_list)

    # ★ 静止窗口内位姿一个字节都没变 ⇒ AMCL 可能没做任何更新。
    #   先按"正常运动更新机制"补一次 nomotion update，再补采一帧对照，
    #   而不是直接判故障（这是 AMCL 的正常工作方式，不是异常）。
    if stats.get('pose_frozen') and stats['n_frames_ok'] >= 2:
        print('  · 静止采样期间位姿完全未变化 ⇒ 请求一次 /request_nomotion_update'
              '（AMCL 静止更新），再补采 1 帧核对', flush=True)
        sent = nudge_nomotion_update(node)
        print('  · nomotion 请求%s' % ('已发出' if sent else '不可用（跳过）'),
              flush=True)
        if sent:
            extra, more = collect_pose_frames(
                node, tf_buffer, mp, n_frames=1)
            frame_list.extend(extra)
            for line in more:
                print('  ⚠ ' + line, flush=True)
            stats = summarize_pose_frames(frame_list)

    if stats['n_frames_ok'] < POSE_MIN_FRAMES:
        print('  ⚠ 只有 %d 帧可评估（<%d）：判定可靠性下降，'
              '按现有帧继续判定' % (stats['n_frames_ok'], POSE_MIN_FRAMES),
              flush=True)

    # ---- 汇总（全部为诊断输出，判据见 decide_pose_admission）----
    def _fmt(v, spec='%.3f'):
        """0.0 必须正常显示（不能用 `or`，0.0 是 falsy）。"""
        if v is None:
            return '-'
        try:
            fv = float(v)
        except (TypeError, ValueError):
            return '-'
        if math.isnan(fv) or math.isinf(fv):
            return '-'
        return spec % fv

    p = stats.get('pose_median')
    if p is not None:
        print('  多帧中位位姿 map->base_footprint = (%.3f, %.3f, %.1f°)  '
              '漂移 %.3f m / %.1f°'
              % (p[0], p[1], p[2], stats['pose_xy_span'],
                 math.degrees(stats['pose_yaw_span'] or 0.0)), flush=True)
    print('  多帧统计：中位残差 %s m（最大 %s）｜贴合 %s%%（最低 %s%%）'
          '｜占据占比 %s%%｜图外 %s%%'
          % (_fmt(stats.get('median_residual')),
             _fmt(stats.get('max_residual')),
             _fmt((stats.get('median_hit_ratio') or 0.0) * 100, '%.0f'),
             _fmt((stats.get('min_hit_ratio') or 0.0) * 100, '%.0f'),
             _fmt((stats.get('median_occ_coverage') or 0.0) * 100, '%.0f'),
             _fmt((stats.get('median_out_of_map_ratio') or 0.0) * 100, '%.0f')),
          flush=True)
    print('  诊断基线（不单独否决）：中位 < %.2f m ｜ 贴合 >= %.0f%% ｜ '
          '占据占比 >= %.0f%%（需 %d 项同时不达标才判不可信）'
          % (POSE_MEDIAN_MAX, POSE_GOOD_RATIO_MIN * 100,
             POSE_OCC_COVERAGE_MIN * 100, POSE_MIN_BAD_INDICATORS),
          flush=True)

    verdict = decide_pose_admission(stats)
    for item in verdict['hard']:
        print('  ✗ 硬门：%s' % item, flush=True)
    for item in verdict['reject_signals']:
        print('  ✗ 明显错误：%s' % item, flush=True)
    for item in verdict['diagnostics']:
        print('  ⚠ 诊断：%s' % item, flush=True)

    if verdict['ok']:
        print('  ✅ 通过（多帧稳定、无安全冲突、无一致性异常）', flush=True)
        return True, ''
    print('  ❌ 未通过', flush=True)
    return False, verdict['reason'] + '  → 排查：python3 tools/airy/diag_loc_residual.py'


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

    /scan 在整个 post-activate 检查窗口内按 1.0 s 阈值持续监测，
    但**只告警、不判失败**（2026-11-30 修正）。

    为什么 /scan 不能单独决定 SHUTDOWN
    ----------------------------------
    monitor 的 receive_age = now - last_arrival，两者都是本进程的单调时钟，
    所以它测的是"**本进程**多久没处理回调"。17:xx/18:21 两次实测：
      同一窗口 max_arrival_gap = 0.104 s（源端 10 Hz，完全正常）
      但 receive_age = 1.104 s（检查进程自己被调度卡了 1.1 s）
    用这种信号 SHUTDOWN 导航栈会把"CPU 抖动"当成"传感器断流"。
    本阶段真正的判据是 ①代价图节点存在 ②点云被代价图订阅
    ③局部代价图持续更新且内容变化 —— 扫描若真的断了，③ 必然先失败。
    """
    print('[C] 3D 障碍源（点云 → 代价图）…', flush=True)
    scan_monitor = ScanStreamMonitor(time.monotonic())

    def on_scan(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        scan_monitor.observe(stamp, time.monotonic())

    scan_sub = node.create_subscription(LaserScan, '/scan', on_scan, RELIABLE)

    def finish(ok, reason=''):
        node.destroy_subscription(scan_sub)
        if reason:
            print('  ❌ ' + reason, flush=True)
        return ok, reason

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
        _spin_with_scan(node, 1.0, scan_monitor)
    if not cm_nodes:
        return finish(False, ('代价图话题无发布者（%s）：nav2 尚未激活，'
                              '本检查必须在 lifecycle STARTUP 之后'
                              % ', '.join(costmap_topics)))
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
        return finish(False, ('3D 点云未被代价图订阅：%s。'
                              '请确认 param_manda.yaml 的 observation_sources 含 "cloud"'
                              % '; '.join(misses)))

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
    # 非致命：/scan 异常只告警，真正的判据是下面的代价图帧数/内容变化
    _spin_with_scan(node, win, scan_monitor)
    node.destroy_subscription(sub)

    need = max(2, int(min_local_hz * win))
    if frames['n'] < need:
        return finish(False, ('%s 更新过慢：%.1f s 内仅 %d 帧（要求 ≥%d，约 %.1f Hz）。'
                              '代价图没在跑 ⇒ 障碍层不可能生效'
                              % (local_topic, win, frames['n'], need, min_local_hz)))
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
    _spin_with_scan(node, 4.0, scan_monitor)
    for sv in vsubs:
        node.destroy_subscription(sv)
    live_vox = [t for t, n in boxes.items() if n > 0]

    if require_voxel and not live_vox:
        return finish(False, ('体素层无数据（%s）。注意：该话题是 TRANSIENT_LOCAL 且'
                              '极少重发，通常不应作为唯一判据'
                              % ', '.join('%s=%d' % kv for kv in boxes.items())))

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
    return finish(True)


# ==========================================================================
# 兼容旧调用名（上一版 wait_ready 里用过）
# ==========================================================================
check_pose_quality = check_prelaunch
check_3d_source = check_post_activate
