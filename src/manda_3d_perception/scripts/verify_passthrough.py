#!/usr/bin/env python3
"""验证 airy_to_lio 的透传正确性（阶段1 §5 A/C 项）。只读。

同时订阅输入与输出，按 header.stamp 配对，逐项比对：
  A) x/y/z/intensity/ring 是否逐点一致（point_step 允许不同）
  C) 输出 header.stamp 是否等于输入逐点时间最小值；time 是否 = timestamp - t0
另统计：time 非负、帧内跨度、帧间推进、排序是否必要。
"""
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2

FMT = {'x': 'f4', 'y': 'f4', 'z': 'f4', 'intensity': 'f4',
       'ring': 'u2', 'timestamp': 'f8', 'time': 'f4'}


def to_array(msg):
    names = [f.name for f in msg.fields]
    dt = np.dtype({'names': names,
                   'formats': [np.dtype(FMT.get(n, 'f4')) for n in names],
                   'offsets': [f.offset for f in msg.fields],
                   'itemsize': msg.point_step})
    return np.frombuffer(msg.data, dtype=dt, count=msg.width * msg.height), names


def stamp_of(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def key_of(msg):
    return (msg.header.stamp.sec, msg.header.stamp.nanosec)


class Verifier(Node):
    def __init__(self, in_topic, out_topic, pairs):
        super().__init__('airy_passthrough_verify')
        self.pairs = pairs
        self.buf = {}
        self.done = []
        qos = QoSProfile(depth=30, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(PointCloud2, in_topic, lambda m: self.add('in', m), qos)
        self.create_subscription(PointCloud2, out_topic, lambda m: self.add('out', m), qos)

    def add(self, kind, msg):
        self.buf.setdefault(key_of(msg), {})[kind] = msg
        for k in list(self.buf):
            d = self.buf[k]
            if 'in' in d and 'out' in d:
                self.done.append((d['in'], d['out']))
                del self.buf[k]
        if len(self.done) >= self.pairs:
            raise SystemExit(0)


def main():
    in_topic = sys.argv[1] if len(sys.argv) > 1 else '/rslidar_points'
    out_topic = sys.argv[2] if len(sys.argv) > 2 else '/airy_points_for_lio'
    pairs = int(sys.argv[3]) if len(sys.argv) > 3 else 5

    rclpy.init()
    node = Verifier(in_topic, out_topic, pairs)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

    print(f"paired frames: {len(node.done)}")
    prev = None
    for i, (mi, mo) in enumerate(node.done, 1):
        ai, nin = to_array(mi)
        ao, nout = to_array(mo)
        t_abs = ai['timestamp'].astype(np.float64)
        t_rel = ao['time'].astype(np.float64)

        x, y, z = ai['x'], ai['y'], ai['z']
        valid = (np.isfinite(x) & np.isfinite(y) & np.isfinite(z) &
                 (x != 0) & (y != 0) & (z != 0))
        t0 = float(t_abs[valid].min()) if valid.any() else float(t_abs.min())

        print('=' * 74)
        print(f"pair #{i}")
        print(f"  IN  fields = {nin}")
        print(f"  OUT fields = {nout}")
        print(f"  IN  point_step={mi.point_step} n={ai.size}    "
              f"OUT point_step={mo.point_step} n={ao.size}")
        print(f"  IN  header.stamp = {stamp_of(mi):.9f}")
        print(f"  OUT header.stamp = {stamp_of(mo):.9f}")
        print(f"  IN  t0(min valid) = {t0:.9f}")
        print(f"  [C] OUT stamp == IN t0 ?  {abs(stamp_of(mo) - t0) < 1e-9}")
        print(f"  frame_id  IN='{mi.header.frame_id}' OUT='{mo.header.frame_id}' "
              f"same={mi.header.frame_id == mo.header.frame_id}")

        if ai.size == ao.size:
            print("  [A] passthrough max|diff| (IN vs OUT):")
            for f in ('x', 'y', 'z', 'intensity', 'ring'):
                d = np.abs(ai[f].astype(np.float64) - ao[f].astype(np.float64))
                d = d[np.isfinite(d)]
                print(f"       {f:>9} = {d.max() if d.size else 0.0:.3e}")
            expect = (t_abs - t0)          # double 期望值
            err = np.abs(t_rel - expect)   # 输出 float32 与 double 期望的差
            err = err[np.isfinite(err)]
            print(f"  [C] |time - (timestamp-t0)| max = {err.max():.3e} s")
            print(f"      time min={t_rel.min():+.9f} max={t_rel.max():+.9f}  "
                  f"all_nonneg={bool((t_rel >= -1e-9).all())}")
            print(f"      unsorted monotonic = {bool(np.all(np.diff(t_rel) >= -1e-12))}")
            o = np.argsort(t_rel, kind='stable')
            print(f"      stable-sorted monotonic = "
                  f"{bool(np.all(np.diff(t_rel[o]) >= -1e-12))}")
            last = float(t_rel[-1])
            print(f"      last point time = {last:.9f}  (>0 needed by FAST-LIO: {last > 0})")
        else:
            print("  !! point count differs, skipping point-wise compare")

        st = stamp_of(mo)
        if prev is not None:
            print(f"  [B] d(stamp) vs prev frame = {st - prev:+.6f} s")
        prev = st


if __name__ == '__main__':
    main()
