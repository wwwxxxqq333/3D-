"""Startup/state scenarios using actual node methods and small ROS stand-ins.

These tests verify application logic, not DDS/TF/ROS binary compatibility.
"""
import ast
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pose_memory.storage import QualityGate, map_fingerprint, new_record

source = Path(__file__).resolve().parents[1] / "pose_memory" / "node.py"
tree = ast.parse(source.read_text())
definitions = [item for item in tree.body
               if isinstance(item, (ast.ClassDef, ast.FunctionDef))
               and item.name in ("PoseMemory", "stamp_ns", "yaw_of")]
scope = dict(Node=object, math=math, time=time, QualityGate=QualityGate,
             map_fingerprint=map_fingerprint, new_record=new_record,
             TransformException=RuntimeError,
             Empty=NS(Request=lambda: None))
exec(compile(ast.Module(body=definitions, type_ignores=[]), str(source), "exec"), scope)
PoseMemory = scope["PoseMemory"]


def covariance():
    c = [0.0] * 36
    c[0] = c[7] = c[35] = 0.01
    return c


def quaternion(yaw=0):
    return NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def message(sec=99, x=0, y=0, yaw=0):
    return NS(header=NS(frame_id="map", stamp=NS(sec=sec, nanosec=0)),
              pose=NS(pose=NS(position=NS(x=x, y=y), orientation=quaternion(yaw)),
                      covariance=covariance()))


def fake_node():
    n = PoseMemory.__new__(PoseMemory)
    n.frames = ("map", "base_footprint", "odom_combined")
    n.now_ns = lambda: 100_000_000_000
    n.p = dict(sensor_timeout=2.0, amcl_timeout=3.0, tf_timeout=1.0,
               save_period=0.5, restore_position_stddev=0.15, restore_yaw_stddev=0.175)
    n.gate = QualityGate()
    n.gate.arm()
    n.seed_ns = 90_000_000_000
    n.amcl_ns = 99_000_000_000
    n.scan_ns = 99_000_000_000
    n.map_id = "a" * 64
    n.covariance = covariance()
    n.active = True
    n.active_checked = time.monotonic()
    n.last_save = n.last_save_warning = 0.0
    n.first_write = True
    n.seed_generation = 0
    n.restore_attempted = False
    n.live_pose_before_seed = False
    # 显式原点初始化标记（prepare_reset_origin 会置位；缺省 False）
    n.reset_pending = False
    n.saved = new_record(n.map_id, *n.frames[:2], 4.08, 0.12, 1.51,
                         covariance(), 99, 98)
    n.states = []
    n.publish_state = lambda ready, state: n.states.append((ready, state))
    n.get_logger = lambda: NS(info=lambda *a: None, warning=lambda *a: None, error=lambda *a: None)
    n.writes = []
    n.store = NS(save=n.writes.append)
    n.checked_transform = lambda target, source: NS(
        header=NS(stamp=NS(sec=100, nanosec=0)),
        transform=NS(translation=NS(x=4.08, y=0.12), rotation=quaternion(1.51)))
    for _ in range(3):
        n.gate.observe(4.08, 0.12, 1.51, n.covariance)
    return n


class StartupTests(unittest.TestCase):
    def test_stale_sensor_never_overwrites_good_history(self):
        n = fake_node()
        n.scan_ns = 80_000_000_000
        self.assertFalse(n.save_pose(force=True))
        self.assertEqual(n.writes, [])

    def test_stale_amcl_never_overwrites_good_history(self):
        n = fake_node()
        n.amcl_ns = 80_000_000_000
        self.assertFalse(n.save_pose(force=True))
        self.assertEqual(n.writes, [])

    def test_stale_lifecycle_never_overwrites_good_history(self):
        n = fake_node()
        n.active_checked -= 10
        self.assertFalse(n.save_pose(force=True))
        self.assertEqual(n.writes, [])

    def test_unconfirmed_pose_is_not_saved(self):
        n = fake_node()
        n.gate.reset()
        self.assertFalse(n.save_pose(force=True))
        self.assertEqual(n.writes, [])

    def test_valid_save_uses_current_map_tf_and_full_record(self):
        n = fake_node()
        self.assertTrue(n.save_pose(force=True))
        self.assertEqual(n.writes[0]["x"], 4.08)
        self.assertEqual(n.writes[0]["base_frame"], "base_footprint")
        self.assertEqual(n.writes[0]["pose_stamp_ns"], 100_000_000_000)

    def test_save_period_prevents_extra_writes(self):
        n = fake_node()
        n.last_save = time.monotonic()
        self.assertTrue(n.save_pose())
        self.assertEqual(n.writes, [])

    def test_missing_tf_is_not_saved(self):
        n = fake_node()

        def missing(*args):
            raise RuntimeError("TF missing")
        n.checked_transform = missing
        self.assertFalse(n.save_pose(force=True))
        self.assertEqual(n.writes, [])

    def test_wrong_map_blocks_restore(self):
        n = fake_node()
        n.gate.disarm()
        n.saved["map_sha256"] = "b" * 64
        n.attempt_restore(time.monotonic())
        self.assertEqual(n.states[-1][1], "SAVED_MAP_OR_FRAME_MISMATCH")
        self.assertFalse(n.gate.armed)

    def test_first_use_waits_for_manual_seed(self):
        n = fake_node()
        n.gate.disarm()
        n.saved = None
        n.attempt_restore(time.monotonic())
        self.assertEqual(n.states[-1][1], "FIRST_USE_WAIT_MANUAL_INITIAL_POSE")

    def test_late_started_node_does_not_reset_existing_amcl(self):
        n = fake_node()
        n.gate.disarm()
        n.on_pose(message())
        n.attempt_restore(time.monotonic())
        self.assertEqual(n.states[-1][1], "EXISTING_AMCL_POSE_USE_ACCEPT_CURRENT")

    def test_old_or_duplicate_amcl_messages_cannot_confirm_seed(self):
        n = fake_node()
        n.arm(99_000_000_000)
        n.on_pose(message(sec=98))
        n.on_pose(message(sec=99))
        self.assertEqual(n.gate.count, 0)
        n.on_pose(message(sec=100))
        n.on_pose(message(sec=100))
        self.assertEqual(n.gate.count, 1)

    def test_map_switch_disarms_memory(self):
        n = fake_node()
        m = NS(header=NS(frame_id="map"),
               info=NS(width=1, height=1, resolution=0.05,
                       origin=NS(position=NS(x=0, y=0, z=0), orientation=quaternion())),
               data=[0])
        n.on_map(m)
        self.assertFalse(n.gate.armed)
        self.assertTrue(n.restore_attempted)

    def test_manual_origin_is_a_valid_seed(self):
        n = fake_node()
        n.gate.disarm()
        n.on_manual_pose(message(sec=100, x=0, y=0))
        self.assertTrue(n.gate.armed)
        self.assertFalse(n.gate.ready)
        self.assertEqual(n.seed_ns, 100_000_000_000)

    def test_manual_seed_cancels_an_older_pending_restore(self):
        n = fake_node()
        cancellations = []
        n.restore_future = NS(done=lambda: False, cancel=lambda: cancellations.append(True))
        n.on_manual_pose(message(sec=100))
        self.assertEqual(cancellations, [True])
        self.assertIsNone(n.restore_future)


class _NomotionClient:
    """记录 /request_nomotion_update 调用次数。"""

    def __init__(self):
        self.calls = 0

    def service_is_ready(self):
        return True

    def call_async(self, request):
        del request
        self.calls += 1
        return NS(done=lambda: False, cancel=lambda: None)


def _nomotion_node():
    n = PoseMemory.__new__(PoseMemory)
    n.p = dict(sensor_timeout=2.0, nomotion_max_speed=0.02,
               nomotion_max_yaw_rate=0.03)
    n.nomotion_client = _NomotionClient()
    n.nomotion_future = None
    n.last_nomotion = 0.0
    n.nomotion_skipped = 0
    n.last_nomotion_skip_log = 0.0
    n.odom_lin = 0.0
    n.odom_ang = 0.0
    n.odom_seen = 0.0
    n.logs = []
    n.get_logger = lambda: NS(
        info=lambda m: n.logs.append(m), warning=lambda m: None,
        error=lambda m: None)
    return n


class NomotionRequestTests(unittest.TestCase):
    """★ 2026-12-03：运动中禁止请求 AMCL 静止更新（现场 1 h 3600+ 次）。

    静止更新本身是必要的（车不动时 AMCL 不会自己更新，pose_memory
    就永远拿不到 READY），所以判据必须“拿不到轮速时保守放行”，
    不能用一个新的卡死换掉一个 CPU 浪费。
    """

    def test_stationary_robot_requests_nomotion_update(self):
        n = _nomotion_node()
        n.on_odom(NS(twist=NS(twist=NS(linear=NS(x=0.0, y=0.0),
                                       angular=NS(z=0.0)))))
        n.request_update(10.0)
        self.assertEqual(n.nomotion_client.calls, 1)

    def test_moving_robot_never_requests_nomotion_update(self):
        n = _nomotion_node()
        n.on_odom(NS(twist=NS(twist=NS(linear=NS(x=0.16, y=0.0),
                                       angular=NS(z=0.08)))))
        for t in (10.0, 11.0, 12.0, 13.0):
            n.request_update(t)
        self.assertEqual(n.nomotion_client.calls, 0)
        self.assertEqual(n.nomotion_skipped, 4)

    def test_spin_in_place_also_blocks_request(self):
        n = _nomotion_node()
        n.on_odom(NS(twist=NS(twist=NS(linear=NS(x=0.0, y=0.0),
                                       angular=NS(z=0.14)))))
        n.request_update(10.0)
        self.assertEqual(n.nomotion_client.calls, 0)

    def test_missing_odom_falls_back_to_old_behaviour(self):
        """从未收到轮速 ⇒ 保守放行，否则 READY 永远等不到。"""
        n = _nomotion_node()
        n.request_update(10.0)
        self.assertEqual(n.nomotion_client.calls, 1)

    def test_stale_odom_falls_back_to_old_behaviour(self):
        n = _nomotion_node()
        n.on_odom(NS(twist=NS(twist=NS(linear=NS(x=0.0, y=0.0),
                                       angular=NS(z=0.0)))))
        n.odom_lin = 0.5          # 旧消息里的速度不参与判断
        self.assertTrue(n.nomotion_allowed(n.odom_seen + 5.0))
        self.assertFalse(n.nomotion_allowed(n.odom_seen + 1.0))


if __name__ == "__main__":
    unittest.main()
