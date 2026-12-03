import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from manda_3d_gate import ScanStreamMonitor


class ScanStreamMonitorTests(unittest.TestCase):
    # ---------------------------------------------------------------- 正常流
    def test_accepts_fresh_contiguous_scans(self):
        monitor = ScanStreamMonitor(started_at=0.0)
        for i in range(10):
            monitor.observe(stamp=10.0 + i * 0.1, arrival=0.1 + i * 0.1)
            self.assertIsNone(
                monitor.failure(now=0.1 + i * 0.1, ros_now=10.1 + i * 0.1))

    # ------------------------------------------------- 单次尖峰必须被容忍
    def test_single_arrival_spike_is_tolerated(self):
        """现场：STARTUP 后 CPU 高峰造成一次 0.9~1.0 s 回调停顿。

        这正是 18:21 那次 gate exit 3 的场景。单次尖峰不得判失败。
        """
        monitor = ScanStreamMonitor(started_at=0.0)
        monitor.observe(stamp=10.0, arrival=0.1)
        monitor.observe(stamp=10.1, arrival=1.2)      # 到达间隔 1.1 s（尖峰）
        monitor.observe(stamp=10.2, arrival=1.3)      # 尖峰后立刻恢复

        self.assertIsNone(monitor.failure(now=1.3, ros_now=10.3))
        self.assertGreaterEqual(monitor.spike_count, 1)
        self.assertGreater(monitor.max_arrival_gap, 1.0)   # 诊断仍记录

    def test_single_stale_age_poll_is_tolerated(self):
        """单次"时间戳龄期"超限（1.024 s > 1.0 s）不得判失败。"""
        monitor = ScanStreamMonitor(started_at=0.0)
        monitor.observe(stamp=10.0, arrival=0.1)

        self.assertIsNone(monitor.failure(now=0.2, ros_now=11.1))
        monitor.observe(stamp=10.1, arrival=0.25)
        self.assertIsNone(monitor.failure(now=0.25, ros_now=10.2))

    # --------------------------------------------- 连续超限必须判失败
    def test_rejects_consecutive_arrival_gaps(self):
        monitor = ScanStreamMonitor(started_at=0.0)
        monitor.observe(stamp=10.0, arrival=0.1)
        monitor.observe(stamp=10.1, arrival=1.2)   # 第 1 帧超限
        monitor.observe(stamp=10.2, arrival=2.3)   # 第 2 帧超限

        msg = monitor.failure(now=2.3, ros_now=10.3)
        self.assertIn("回调到达间隔", msg)
        self.assertIn("连续 2 帧", msg)

    def test_rejects_consecutive_source_stamp_gaps(self):
        monitor = ScanStreamMonitor(started_at=0.0)
        monitor.observe(stamp=10.0, arrival=0.1)
        monitor.observe(stamp=11.2, arrival=0.3)   # stamp gap 1.2 s
        monitor.observe(stamp=12.4, arrival=0.5)   # 又一次

        msg = monitor.failure(now=0.5, ros_now=12.5)
        self.assertIn("源时间戳间隔", msg)

    def test_rejects_persistent_stale_age(self):
        """消息彻底停了：龄期连续超限 ⇒ 判失败。"""
        monitor = ScanStreamMonitor(started_at=0.0)
        monitor.observe(stamp=10.0, arrival=0.1)

        self.assertIsNone(monitor.failure(now=0.2, ros_now=11.1))   # 1/2
        msg = monitor.failure(now=0.3, ros_now=11.2)               # 2/2
        self.assertIsNotNone(msg)
        self.assertIn("连续 2 次", msg)

    # ----------------------------------------------- 首帧相关（保持严格）
    def test_dds_discovery_delay_is_not_a_failure(self):
        """实测：新建订阅后首帧可能 1.066 s 才到（DDS 发现期）。

        这不是断流，不能判失败。
        """
        monitor = ScanStreamMonitor(started_at=0.0)
        monitor.observe(stamp=10.0, arrival=1.066)
        self.assertIsNone(monitor.failure(now=1.066, ros_now=10.1))

    def test_rejects_missing_first_scan_after_discovery_budget(self):
        monitor = ScanStreamMonitor(started_at=0.0, first_frame_timeout=5.0)
        self.assertIsNone(monitor.failure(now=4.9, ros_now=4.9))
        self.assertIn("未收到首帧", monitor.failure(now=5.1, ros_now=5.1))

    def test_rejects_first_scan_after_discovery_budget(self):
        monitor = ScanStreamMonitor(started_at=0.0, first_frame_timeout=5.0)
        monitor.observe(stamp=10.0, arrival=6.0)
        self.assertIn("首帧接收延迟", monitor.failure(now=6.0, ros_now=16.0))

    # ---------------------------------------------------- 可配置的连续次数
    def test_consecutive_is_configurable(self):
        monitor = ScanStreamMonitor(started_at=0.0, consecutive=3)
        monitor.observe(stamp=10.0, arrival=0.1)
        monitor.observe(stamp=10.1, arrival=1.2)
        monitor.observe(stamp=10.2, arrival=2.3)
        self.assertIsNone(monitor.failure(now=2.3, ros_now=10.3))
        monitor.observe(stamp=10.3, arrival=3.4)
        self.assertIsNotNone(monitor.failure(now=3.4, ros_now=10.4))

    def test_consecutive_one_restores_strict_behaviour(self):
        monitor = ScanStreamMonitor(started_at=0.0, consecutive=1)
        monitor.observe(stamp=10.0, arrival=0.1)
        monitor.observe(stamp=10.1, arrival=1.2)
        self.assertIsNotNone(monitor.failure(now=1.2, ros_now=10.2))


if __name__ == "__main__":
    unittest.main()
