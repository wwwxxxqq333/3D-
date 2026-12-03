# Copyright 2026 manda project. MIT.
"""数据"时间有效性"判据的离线测试。

背景（2026-11-30 现场）
-----------------------
`localization_watchdog.py` 原来用 `age() = now - header.stamp` 判断流，
结果把"时钟基准偏差"当成"传感器停更"，SHUTDOWN 掉整个导航栈。改成
**接收龄期**（`time.monotonic()`）之后误判消失，但如果就此只看"有没有
消息"，会漏掉另一类真实故障：

  · 驱动把旧缓冲区反复重发 —— 消息照常到达，`header.stamp` 不前进
  · 传感器/驱动时钟被改写 —— `stamp` 相对 ROS 时钟整体滑动

任务书要求：**不能只靠放宽或绕过检查**解决启动问题。所以这里补三条与
"绝对龄期阈值"无关的判据，并逐条验证：

  ① 绝对合理性：|src_age| > SRC_AGE_HARD_MAX  ⇒ 故障
  ② 时间基漂移：窗口内 src_age 极差 > SRC_DRIFT_MAX ⇒ 故障
  ③ 时间戳冻结：连续 N 帧 stamp 完全不变 ⇒ 故障

并且验证**正常情形不误报**：AMCL 故意把 map→odom 前推
transform_tolerance(≈1 s)，src_age 恒为 -0.9 s 左右，必须判为正常。

不启动 ROS 图、不连真车：直接对 `Health` 的判据函数喂数据。
"""

import importlib.util
import os

import pytest

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_HERE, "..", "..", ".."))
_WD = os.path.join(_ROOT, "tools", "localization_watchdog.py")


def _load_watchdog():
    """按文件路径加载 watchdog 模块（它顶层 import rclpy，但不需要 init）。"""
    spec = importlib.util.spec_from_file_location("manda_localization_watchdog", _WD)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def wd():
    if not os.path.exists(_WD):
        pytest.skip("localization_watchdog.py 不存在：%s" % _WD)
    return _load_watchdog()


def _bare_health(wd):
    """绕过 Health.__init__（它会建订阅），只取判据需要的字段。"""
    h = object.__new__(wd.Health)
    h.t = {"scan": None, "odom": None, "imu": None,
           "ekf_tf": None, "amcl_tf": None, "cloud": None}
    h.rx = {}
    h.src_hist = {}
    h.src_last_stamp = {}
    h.src_frozen = {}
    h.src_faults = {}
    return h


# ---------------------------------------------------------------------------
# 正常情形：绝不能误报
# ---------------------------------------------------------------------------
def test_stable_small_offset_is_ok(wd):
    """odom 稳定 50 ms 偏差 ⇒ 正常。"""
    h = _bare_health(wd)
    now = 1000.0
    h.t["odom"] = now - 0.05
    h.src_hist["odom"] = [(i * 0.1, 0.05) for i in range(20)]
    assert h.source_time_fault("odom", now) == ""


def test_amcl_negative_constant_offset_is_ok(wd):
    """AMCL 故意前推 transform_tolerance(1 s)：src_age≈-0.9 s 必须判正常。

    这是 11-30 误判的反面：绝对值为 0.9 s，但**不漂移**，属正常。
    """
    h = _bare_health(wd)
    now = 1000.0
    h.t["amcl_tf"] = now + 0.9          # stamp 在未来 ⇒ src_age = -0.9
    h.src_hist["amcl_tf"] = [(i * 0.1, -0.9) for i in range(20)]
    assert h.source_time_fault("amcl_tf", now) == ""


def test_never_received_is_not_a_time_fault(wd):
    """从未收到过的手不该被这里判时间失效（断流由 age() 负责）。"""
    h = _bare_health(wd)
    assert h.source_time_fault("imu", 1000.0) == ""


# ---------------------------------------------------------------------------
# ① 绝对合理性
# ---------------------------------------------------------------------------
def test_absurd_source_age_is_fault(wd):
    """stamp 落后 20 s ⇒ 时间失效（任何真实传感器都不该差这么多）。"""
    h = _bare_health(wd)
    now = 1000.0
    h.t["imu"] = now - 20.0
    msg = h.source_time_fault("imu", now)
    assert "相差" in msg and "s" in msg


# ---------------------------------------------------------------------------
# ② 时间基漂移
# ---------------------------------------------------------------------------
def test_source_offset_drift_is_fault(wd):
    """15 s 内 src_age 从 0.05 s 滑到 1.8 s ⇒ 时间基在变 ⇒ 故障。"""
    h = _bare_health(wd)
    now = 1000.0
    h.t["ekf_tf"] = now - 1.8
    vals = [0.05 + 1.75 * i / 19.0 for i in range(20)]     # 极差 1.75 > 1.0
    h.src_hist["ekf_tf"] = [(i * 0.1, v) for i, v in enumerate(vals)]
    msg = h.source_time_fault("ekf_tf", now)
    assert "漂移" in msg


def test_amcl_drift_is_not_a_fault(wd):
    """AMCL 的 src_age 单向漂移 1.2 s **不得**判故障（2026-12-02 现场事故）。

    原因：AMCL 的 map→odom_combined stamp = scan_stamp + transform_tolerance。
    transform_tolerance 由 1.0 改为 2.0（修 MPPI 未来外推 ABORT）后，
    src_age 在 -1.0 ~ -2.0 s 之间摆，15 s 窗内"单向漂移"很容易 >1.0 s。
    现场实测（13:02:36）：
        [BADTS] AMCL map→odom_combined 60 ms
        中位残差 0 mm、贴合 82.2%、receive_age 60 ms —— 全链路正常
        ⇒ 仍判故障 → PAUSE 导航栈 → 故障锁存 → 航点器"map 帧不存在"
    真时钟漂移由上游 /scan 那一项负责（见上一条用例）。
    """
    h = _bare_health(wd)
    now = 1000.0
    vals = [-1.0 - 0.08 * i for i in range(20)]            # -1.0 → -2.52
    h.t["amcl_tf"] = now - vals[-1]
    h.src_hist["amcl_tf"] = [(i * 0.1, v) for i, v in enumerate(vals)]
    assert h.source_time_fault("amcl_tf", now) == ""


def test_amcl_frozen_stamp_is_still_fault(wd):
    """AMCL 的 stamp 连续不变仍要报（这条对派生时间戳同样有效）。"""
    h = _bare_health(wd)
    now = 1000.0
    h.t["amcl_tf"] = now + 1.0
    h.src_frozen["amcl_tf"] = 200
    msg = h.source_time_fault("amcl_tf", now)
    assert "不变" in msg


def test_small_drift_within_window_is_ok(wd):
    """极差 0.3 s < 1.0 s ⇒ 不判故障（避免把正常抖动当漂移）。"""
    h = _bare_health(wd)
    now = 1000.0
    h.t["odom"] = now - 0.30
    vals = [0.05 + 0.25 * i / 19.0 for i in range(20)]
    h.src_hist["odom"] = [(i * 0.1, v) for i, v in enumerate(vals)]
    assert h.source_time_fault("odom", now) == ""


# ---------------------------------------------------------------------------
# ③ 时间戳冻结（旧数据重发）
# ---------------------------------------------------------------------------
def test_frozen_stamp_is_fault(wd):
    """帧数在涨但 stamp 一直不变 ⇒ 旧缓冲区重发 ⇒ 故障。"""
    h = _bare_health(wd)
    stamp = 500.0
    h.t["scan"] = stamp
    # 反复喂同一个 stamp，模拟"消息在到、时间戳不动"
    for _ in range(wd.SRC_FROZEN_FRAMES + 5):
        h.track_source_time("scan", 1000.0)
    msg = h.source_time_fault("scan", 1000.0)
    assert "不变" in msg


def test_advancing_stamp_is_ok(wd):
    """stamp 每帧前进 ⇒ 冻结计数必须被清零。"""
    h = _bare_health(wd)
    for i in range(wd.SRC_FROZEN_FRAMES + 5):
        h.t["scan"] = 500.0 + i * 0.1
        h.track_source_time("scan", 500.0 + i * 0.1 + 0.05)
    assert h.src_frozen["scan"] == 0
    assert h.source_time_fault("scan", 500.0 + 10.05) == ""


# ---------------------------------------------------------------------------
# 阈值本身必须保持"严格但合理"
# ---------------------------------------------------------------------------
def test_thresholds_are_sane(wd):
    """防止有人日后把门限改成"等于关掉"。"""
    assert wd.SRC_AGE_HARD_MAX <= 30.0, "绝对上限不能大到失效"
    assert wd.SRC_DRIFT_MAX <= 2.0, "漂移门限不能大到失效"
    assert wd.SRC_FROZEN_FRAMES <= 500, "冻结门限不能大到失效"
    assert wd.SRC_DRIFT_WINDOW >= 5.0, "窗口太短会被抖动误判"
    # 正常链路阈值不得被放宽
    assert wd.SCAN_STALE <= 1.5
    assert wd.ODOM_STALE <= 1.5
    assert wd.IMU_STALE <= 1.5
    assert wd.EKF_TF_STALE <= 1.5


@pytest.mark.parametrize(
    ("guard_motion", "peer_guard_active", "expected"),
    [(False, False, True), (False, True, False), (True, True, True)],
)
def test_pose_quality_is_not_computed_twice(
        wd, guard_motion, peer_guard_active, expected):
    assert wd.should_compute_pose_quality(
        guard_motion, peer_guard_active) is expected


@pytest.mark.parametrize(
    ("guard_motion", "peer_guard_active", "last_report", "now", "expected"),
    [
        (False, False, 0.0, 1.0, True),
        (False, True, 10.0, 14.9, False),
        (False, True, 10.0, 15.0, True),
        (True, True, 10.0, 10.1, True),
    ],
)
def test_read_only_monitor_backs_off_while_guard_runs(
        wd, guard_motion, peer_guard_active, last_report, now, expected):
    assert wd.should_run_monitor_tick(
        guard_motion, peer_guard_active, last_report, now) is expected
