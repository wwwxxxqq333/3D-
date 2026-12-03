#!/usr/bin/env python3
"""三维障碍层验收检查工具（阶段1 §8）。只读，不驱动车辆。

针对上一轮的错误判据做的修正：
  1. 不只看「总订阅者数」，而是列出【哪个节点】在订阅点云话题；
     并与代价图话题的发布者节点名交叉核对。
  2. 按【消息类型】选择取值判据：
       nav_msgs/OccupancyGrid : -1=unknown, 0..100
       nav2_msgs/Costmap      : 0..255（254=LETHAL, 253=INSCRIBED）
     **对 OccupancyGrid 用 cost>=253 是错误判据**。
  3. 滚动代价图每帧 origin/resolution 都可能变：每帧用「目标世界坐标」
     重新换算格子下标，禁止固定数组下标。
  4. 点数/文件大小只作统计，不作通过依据。

用法：
  python3 costmap_3d_checker.py --topics-only
  python3 costmap_3d_checker.py --probe -1.50 2.30 --frames 3
"""
import argparse
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import OccupancyGrid

try:
    from nav2_msgs.msg import Costmap as Nav2Costmap
    HAS_NAV2 = True
except Exception:
    HAS_NAV2 = False


def cm_qos():
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      history=HistoryPolicy.KEEP_LAST)


class Checker(Node):
    def __init__(self, costmaps, clouds, need_frames):
        super().__init__('costmap_3d_checker')
        self.costmaps = costmaps
        self.clouds = clouds
        self.need = need_frames
        self.samples = {}     # topic -> dict(kind, origin, res, w, h, arr)
        self.subs = {}
        self.pubs = {}
        self.cloud_sub_nodes = {}
        self.t_start = time.time()
        self.create_timer(1.0, self.refresh_graph)
        self.create_timer(1.0, self.try_bind)

    # ---------- graph ----------
    def refresh_graph(self):
        for t in self.clouds:
            try:
                infos = self.get_subscriptions_info_by_topic(t)
            except Exception:
                infos = []
            names = set()
            for i in infos:
                ns = i.node_namespace or '/'
                names.add(f"{ns.rstrip('/')}/{i.node_name}" if ns != '/' else f'/{i.node_name}')
            self.cloud_sub_nodes[t] = sorted(names)

        for t in self.costmaps:
            try:
                infos = self.get_publishers_info_by_topic(t)
            except Exception:
                infos = []
            names = set()
            for i in infos:
                ns = i.node_namespace or '/'
                names.add(f"{ns.rstrip('/')}/{i.node_name}" if ns != '/' else f'/{i.node_name}')
            self.pubs[t] = sorted(names)

    def try_bind(self):
        for t in self.costmaps:
            if t in self.subs:
                continue
            info = [x for x in self.get_topic_names_and_types() if x[0] == t]
            if not info:
                continue
            typ = ','.join(info[0][1])
            if 'nav2_msgs/msg/Costmap' in typ and HAS_NAV2:
                self.subs[t] = self.create_subscription(
                    Nav2Costmap, t,
                    lambda m, tt=t: self.on_nav2(tt, m), cm_qos())
            elif 'nav_msgs/msg/OccupancyGrid' in typ:
                self.subs[t] = self.create_subscription(
                    OccupancyGrid, t,
                    lambda m, tt=t: self.on_og(tt, m), cm_qos())

    # ---------- callbacks ----------
    def on_og(self, t, m):
        arr = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        self.samples[t] = {'kind': 'OccupancyGrid', 'arr': arr,
                           'origin': (m.info.origin.position.x, m.info.origin.position.y),
                           'res': m.info.resolution,
                           'w': m.info.width, 'h': m.info.height,
                           'frame': m.header.frame_id, 'n': self.samples.get(t, {}).get('n', 0) + 1}

    def on_nav2(self, t, m):
        md = m.metadata
        arr = np.array(m.data, dtype=np.int16).reshape(md.size_y, md.size_x)
        self.samples[t] = {'kind': 'nav2_msgs/Costmap', 'arr': arr,
                           'origin': (md.origin.position.x, md.origin.position.y),
                           'res': md.resolution,
                           'w': md.size_x, 'h': md.size_y,
                           'frame': md.header.frame_id, 'n': self.samples.get(t, {}).get('n', 0) + 1}


def cell_of(s, x, y):
    ox, oy = s['origin']
    res = s['res']
    gx = int(np.floor((x - ox) / res + 1e-9))
    gy = int(np.floor((y - oy) / res + 1e-9))
    ok = 0 <= gx < s['w'] and 0 <= gy < s['h']
    return gx, gy, ok


def describe(s, x, y, radius_m):
    gx, gy, ok = cell_of(s, x, y)
    if not ok:
        return f"OUT_OF_BOUNDS (gx={gx}, gy={gy}, w={s['w']}, h={s['h']})"
    v = int(s['arr'][gy, gx])
    r = max(1, int(round(radius_m / s['res'])))
    y0, y1 = max(0, gy - r), min(s['h'], gy + r + 1)
    x0, x1 = max(0, gx - r), min(s['w'], gx + r + 1)
    nb = s['arr'][y0:y1, x0:x1]
    if s['kind'] == 'nav2_msgs/Costmap':
        vd = ('LETHAL(254+)' if v >= 254 else
              'INSCRIBED(253)' if v >= 253 else
              f'cost={v}')
        nd = f'max={nb.max()} mean={nb.mean():.1f}'
    else:
        vd = ('UNKNOWN(-1)' if v < 0 else
              f'OCCUPIED({v}%)' if v >= 65 else
              f'partial({v}%)' if v > 0 else 'FREE(0)')
        nd = f'max={nb.max()} mean={nb.mean():.1f}'
    return (f"cell=({gx},{gy}) value={v} -> {vd} | "
            f"nbhd({radius_m}m): {nd} | frame='{s['frame']}' res={s['res']}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--costmaps', nargs='*',
                    default=['/local_costmap/costmap', '/local_costmap/costmap_raw',
                             '/global_costmap/costmap', '/global_costmap/costmap_raw'])
    ap.add_argument('--cloud-topics', nargs='*', default=['/rslidar_points', '/scan'])
    ap.add_argument('--probe', nargs=2, type=float, metavar=('X', 'Y'))
    ap.add_argument('--nbhd', type=float, default=0.15)
    ap.add_argument('--frames', type=int, default=3)
    ap.add_argument('--timeout', type=float, default=20.0)
    args = ap.parse_args()

    rclpy.init()
    node = Checker(args.costmaps, args.cloud_topics, args.frames)
    t0 = time.time()
    while time.time() - t0 < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
        got = all(t in node.samples for t in args.costmaps if t in node.subs)
        if got and node.samples:
            enough = all(node.samples[t]['n'] >= args.frames
                         for t in node.samples if node.subs.get(t))
            if enough:
                break

    print('=' * 78)
    print('1) 点云话题 -> 订阅者节点')
    for t in args.cloud_topics:
        names = node.cloud_sub_nodes.get(t, [])
        print(f"   {t}: {names if names else '（无订阅者）'}")

    print()
    print('2) 代价图话题 -> 发布者节点 / 实际类型 / 数据规模')
    for t in args.costmaps:
        s = node.samples.get(t)
        pub = node.pubs.get(t, [])
        if s is None:
            print(f"   {t}: 未收到数据   publishers={pub}")
            continue
        print(f"   {t}: kind={s['kind']} frame='{s['frame']}' "
              f"{s['w']}x{s['h']} res={s['res']} origin=({s['origin'][0]:.2f},"
              f"{s['origin'][1]:.2f}) frames={s['n']}   publishers={pub}")

    print()
    print('3) 交叉核对：点云订阅者 ⊆ 代价图发布者 ?')
    cm_nodes = set()
    for t in args.costmaps:
        cm_nodes.update(node.pubs.get(t, []))
    for t in args.cloud_topics:
        subs = set(node.cloud_sub_nodes.get(t, []))
        inter = subs & cm_nodes
        print(f"   {t}: 订阅者中属于代价图节点 = {sorted(inter) if inter else '空'}")
    print('   说明：空表示代价图节点没有实际订阅该点云 —— 障碍层未生效。')

    if args.probe:
        x, y = args.probe
        print()
        print(f'4) 世界坐标探针 ({x:+.3f}, {y:+.3f})')
        for t in args.costmaps:
            s = node.samples.get(t)
            if s is None:
                print(f"   {t}: 无数据")
                continue
            print(f"   {t}: {describe(s, x, y, args.nbhd)}")
        print('   注意：滚动代价图的 origin 每帧变化，本工具每次都用当前帧'
              'origin/res 重算格子，不要用固定下标比对。')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
