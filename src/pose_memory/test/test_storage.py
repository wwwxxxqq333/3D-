import copy
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pose_memory.storage import (PoseStore, QualityGate, angle_difference,
                                 map_fingerprint, new_record)


def covariance():
    values = [0.0] * 36
    values[0] = values[7] = 0.01
    values[35] = 0.02
    return values


def record(x=1.0):
    return new_record("a" * 64, "map", "base_footprint", x, 2.0, 0.3,
                      covariance(), 100, 99)


class StorageTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.store = PoseStore(self.temporary.name)

    def tearDown(self):
        self.store.close()
        self.temporary.cleanup()

    def test_empty_store_does_not_create_a_default_origin(self):
        self.assertIsNone(self.store.load()[0])
        self.assertFalse(self.store.latest.exists())

    def test_latest_and_previous_only_after_many_writes(self):
        for i in range(300):
            self.store.save(record(i))
        files = {p.name for p in Path(self.temporary.name).glob("*.json")}
        self.assertEqual(files, {"last_pose.json", "last_pose.backup.json"})
        self.assertEqual(self.store.load()[0]["x"], 299)
        self.assertEqual(self.store._read(self.store.backup)["x"], 298)

    def test_truncated_latest_falls_back_to_previous(self):
        self.store.save(record(1))
        self.store.save(record(2))
        self.store.latest.write_text('{"record":')
        saved, source, errors = self.store.load()
        self.assertEqual(saved["x"], 1)
        self.assertEqual(source, "last_pose.backup.json")
        self.assertTrue(errors)

    def test_checksum_detects_valid_json_with_changed_position(self):
        self.store.save(record(1))
        self.store.save(record(2))
        wrapper = json.loads(self.store.latest.read_text())
        wrapper["record"]["x"] = 100
        self.store.latest.write_text(json.dumps(wrapper))
        self.assertEqual(self.store.load()[0]["x"], 1)

    def test_malformed_objects_do_not_crash_recovery(self):
        for value in ([], {"record": []}, {"record": {"schema": 1}}):
            self.store.latest.write_text(json.dumps(value))
            self.assertIsNone(self.store.load()[0])

    def test_real_zero_coordinate_can_be_saved(self):
        self.store.save(record(0))
        self.assertEqual(self.store.load()[0]["x"], 0)

    def test_clock_correction_does_not_make_backup_override_latest(self):
        old = record(1)
        old["saved_at_ns"] = 999999
        self.store.save(old)
        current = record(2)
        current["saved_at_ns"] = 1000
        self.store.save(current)
        self.assertEqual(self.store.load()[0]["x"], 2)

    def test_invalid_new_pose_does_not_damage_saved_pose(self):
        self.store.save(record(1))
        invalid = record(2)
        invalid["x"] = float("nan")
        with self.assertRaises(ValueError):
            self.store.save(invalid)
        self.assertEqual(self.store.load()[0]["x"], 1)

    def test_failed_latest_replace_keeps_previous_committed_data(self):
        self.store.save(record(1))
        original = os.replace

        def replace(source, target):
            if Path(target) == self.store.latest:
                raise OSError("simulated write interruption")
            return original(source, target)

        with patch("os.replace", replace):
            with self.assertRaises(OSError):
                self.store.save(record(2))
        self.assertEqual(self.store.load()[0]["x"], 1)
        self.assertFalse(list(Path(self.temporary.name).glob("*.tmp")))

    def test_corrupt_latest_does_not_replace_good_backup(self):
        self.store.save(record(1))
        self.store.save(record(2))
        self.store.latest.write_text("broken")
        self.store.save(record(3))
        self.assertEqual(self.store.load()[0]["x"], 3)
        self.assertEqual(self.store._read(self.store.backup)["x"], 1)

    def test_fsync_is_used_for_files_and_directory(self):
        original = os.fsync
        with patch("os.fsync", wraps=original) as sync:
            self.store.save(record())
            self.assertGreaterEqual(sync.call_count, 2)

    def test_cleanup_is_scoped_and_preserves_latest_backup_other_files(self):
        self.store.save(record(1))
        self.store.save(record(2))
        folder = Path(self.temporary.name)
        for name in (".pose-memory-abcd.tmp", "pose_snapshot_20261019.json", "route.json", "notes.txt"):
            (folder / name).write_text("test")
        self.assertEqual(self.store.cleanup(), 2)
        for name in ("last_pose.json", "last_pose.backup.json", "route.json", "notes.txt"):
            self.assertTrue((folder / name).exists())

    def test_second_process_cannot_write_same_directory(self):
        with self.assertRaises(RuntimeError):
            PoseStore(self.temporary.name)

    def test_process_death_before_latest_commit_recovers_prior_pose(self):
        self.store.save(record(7))
        self.store.close()
        script = """
import os, sys
from pathlib import Path
from pose_memory.storage import PoseStore
store = PoseStore(sys.argv[1])
record = store.load()[0]
record['x'] = 8
original = os.replace
def interrupted(source, target):
    if Path(target).name == 'last_pose.json':
        os._exit(47)
    original(source, target)
os.replace = interrupted
store.save(record)
"""
        environment = os.environ.copy()
        environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[1])
        result = subprocess.run([sys.executable, "-c", script, self.temporary.name],
                                env=environment, check=False)
        self.assertEqual(result.returncode, 47)
        self.store = PoseStore(self.temporary.name)
        self.assertEqual(self.store.load()[0]["x"], 7)
        self.assertFalse(list(Path(self.temporary.name).glob(".pose-memory-*.tmp")))


class GateTests(unittest.TestCase):
    def test_uninitialized_zero_pose_is_not_accepted(self):
        gate = QualityGate()
        for _ in range(20):
            self.assertFalse(gate.observe(0, 0, 0, covariance()))

    def test_three_good_updates_after_seed_are_required(self):
        gate = QualityGate()
        gate.arm()
        self.assertFalse(gate.observe(0, 0, 0, covariance()))
        self.assertFalse(gate.observe(0.01, 0, 0, covariance()))
        self.assertTrue(gate.observe(0.02, 0, 0, covariance()))

    def test_lost_localization_requires_reconfirmation(self):
        gate = QualityGate()
        gate.arm()
        for _ in range(3):
            gate.observe(1, 2, 0, covariance())
        uncertain = covariance()
        uncertain[0] = 4.0
        self.assertFalse(gate.observe(1, 2, 0, uncertain))
        self.assertFalse(gate.observe(1, 2, 0, covariance()))

    def test_large_position_jump_resets_confirmation(self):
        gate = QualityGate()
        gate.arm()
        for _ in range(3):
            gate.observe(1, 2, 0, covariance())
        self.assertFalse(gate.observe(4, 2, 0, covariance()))

    def test_yaw_wrap_does_not_look_like_a_large_rotation(self):
        gate = QualityGate()
        gate.arm()
        gate.observe(0, 0, math.pi - 0.01, covariance())
        gate.observe(0, 0, -math.pi + 0.01, covariance())
        self.assertTrue(gate.observe(0, 0, math.pi - 0.01, covariance()))
        self.assertLess(abs(angle_difference(math.pi - 0.01, -math.pi + 0.01)), 0.03)

    def test_invalid_covariance_is_rejected(self):
        gate = QualityGate()
        gate.arm()
        for invalid in ([0.0] * 3, [float("nan")] * 36):
            self.assertFalse(gate.observe(0, 0, 0, invalid))
        invalid = covariance()
        invalid[0] = -1
        self.assertFalse(gate.observe(0, 0, 0, invalid))

    def test_map_fingerprint_is_deterministic_and_detects_changes(self):
        args = ("map", 2, 2, 0.05, (0, 0, 0, 0, 0, 0, 1), [0, 0, -1, 100])
        fingerprint = map_fingerprint(*args)
        self.assertEqual(fingerprint, map_fingerprint(*args))
        changed = list(args)
        changed[-1] = [0, 0, -1, 0]
        self.assertNotEqual(fingerprint, map_fingerprint(*changed))
        changed = list(args)
        changed[3] = 0.1
        self.assertNotEqual(fingerprint, map_fingerprint(*changed))


if __name__ == "__main__":
    unittest.main()
