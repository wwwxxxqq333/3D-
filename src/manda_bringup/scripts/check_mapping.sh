#!/bin/bash
# ================================================================
# check_mapping.sh — 建图模式一键体检（只读：不发布消息、不运动）
#
# 回答三个问题:
#   1) 硬件链路是否正常: 底盘里程计 / IMU / 雷达 / TF
#   2) slam_toolbox 是否真的在处理扫描（看 scan_visualization 速率）
#   3) 地图是否在增长
#
# 关键背景（2026-10-20 事故）:
#   slam_toolbox 只有"车动够了"才把扫描并入地图:
#     minimum_travel_distance: 0.1 m
#     minimum_travel_heading: 0.174 rad (10°)
#   车停在原地时地图会永远停在"一帧扇形"，看起来像没建图 —— 这是设计行为。
#   所以本脚本会明确报告"车有没有动"。
#
# 用法:
#   bash check_mapping.sh
#   bash check_mapping.sh --seconds 20
# ================================================================
set -u

WORKSPACE="${WORKSPACE:-/nvme/sunrise/manda_cpy}"
ENV_FILE="$WORKSPACE/src/manda_bringup/config/manda.env"
SECONDS_PROBE=12
[ "${1:-}" = "--seconds" ] && SECONDS_PROBE="${2:-12}"

# ---- 与常驻服务对齐 domain ----
CONFIG_DOMAIN="$(grep -E '^[[:space:]]*ROS_DOMAIN_ID=' "$ENV_FILE" 2>/dev/null \
    | tail -1 | cut -d= -f2- | tr -d ' "' )"
export ROS_DOMAIN_ID="${CONFIG_DOMAIN:-42}"

echo "================================================================"
echo " 建图体检  (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)"
echo "================================================================"

# ---- 1) 服务 / 进程 ----
echo "[服务]"
printf '  manda-mapping      : %s\n' "$(systemctl is-active manda-mapping 2>/dev/null || true)"
printf '  manda-localization : %s\n' "$(systemctl is-active manda-localization 2>/dev/null || true)"
N_SLAM=$(pgrep -c -f async_slam_toolbox_node 2>/dev/null || true)
N_CHASSIS=$(pgrep -c -f chassis_bridge_node 2>/dev/null || true)
N_LIDAR=$(pgrep -c -f lslidar_driver_node 2>/dev/null || true)
N_SLAM=${N_SLAM:-0}
N_CHASSIS=${N_CHASSIS:-0}
N_LIDAR=${N_LIDAR:-0}
printf '  进程数: slam_toolbox=%s chassis_bridge=%s lslidar=%s\n' \
    "$N_SLAM" "$N_CHASSIS" "$N_LIDAR"
if [ "$N_SLAM" -gt 1 ] || [ "$N_CHASSIS" -gt 1 ] || [ "$N_LIDAR" -gt 1 ]; then
    echo '  ⚠️ 检测到重复进程（systemd + 手工 launch 同时跑？）请只保留一套'
fi

# ---- 2) ROS 环境 ----
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "$WORKSPACE/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$WORKSPACE/install/setup.bash"
fi
set -u

if ! command -v ros2 >/dev/null 2>&1 || ! ros2 pkg prefix slam_toolbox >/dev/null 2>&1; then
    echo '❌ 找不到 ROS 2 环境或 slam_toolbox, 请检查 /opt/ros/humble 与工作空间'
    exit 1
fi

# ---- 3) 数据流探针 ----
echo
echo "[数据流 ${SECONDS_PROBE}s]"
python3 - "$SECONDS_PROBE" <<'PY'
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Imu, LaserScan

DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0


def latched():
    q = QoSProfile(depth=1)
    q.reliability = ReliabilityPolicy.RELIABLE
    q.durability = DurabilityPolicy.TRANSIENT_LOCAL
    q.history = HistoryPolicy.KEEP_LAST
    return q


def sensor_qos(depth=10):
    q = QoSProfile(depth=depth)
    q.reliability = ReliabilityPolicy.BEST_EFFORT
    q.history = HistoryPolicy.KEEP_LAST
    return q


class Probe(Node):
    """只订阅少量话题，避免把 rclpy 单线程执行器拖垮导致统计失真。"""

    def __init__(self):
        super().__init__('manda_mapping_check')
        self.stamps = {}
        self.vis_n = 0
        self.map_msg = None
        self.odom_first = None
        self.odom_last = None
        for topic, typ in (('/scan', LaserScan),
                           ('/odom_wheel', Odometry),
                           ('/odom_combined', Odometry),
                           ('/imu/data_raw', Imu),
                           ('/slam_toolbox/scan_visualization', LaserScan)):
            self.stamps[topic] = []
            self.create_subscription(typ, topic, self.make_cb(topic), sensor_qos())
        self.create_subscription(OccupancyGrid, '/map', self.cb_map, latched())

    def make_cb(self, topic):
        def cb(msg):
            self.stamps[topic].append(
                msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            if topic == '/slam_toolbox/scan_visualization':
                self.vis_n += 1
            elif topic == '/odom_combined':
                p = msg.pose.pose.position
                if self.odom_first is None:
                    self.odom_first = (p.x, p.y)
                self.odom_last = (p.x, p.y)
        return cb

    def cb_map(self, msg):
        self.map_msg = msg


def main():
    rclpy.init()
    node = Probe()
    # 先等发现完成，否则 count_publishers 会是 0
    t0 = time.time()
    while time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.05)

    for topic in node.stamps:
        node.stamps[topic].clear()
    node.vis_n = 0

    t_start = time.time()
    while time.time() - t_start < DURATION:
        rclpy.spin_once(node, timeout_sec=0.05)
    now = time.time()
    elapsed = now - t_start

    rates = {}
    for topic, name in (('/scan', '雷达 /scan'),
                        ('/odom_wheel', '轮速 /odom_wheel'),
                        ('/odom_combined', 'EKF /odom_combined'),
                        ('/imu/data_raw', 'IMU /imu/data_raw'),
                        ('/slam_toolbox/scan_visualization', '扫描已处理')):
        stamps = node.stamps[topic]
        pubs = node.count_publishers(topic)
        rate = len(stamps) / elapsed
        rates[topic] = rate
        lag = f'  延迟={now - max(stamps):+.2f}s' if stamps else ''
        flag = '✅'
        if pubs == 0:
            flag = '❌ 无发布者'
        elif rate < 1.0:
            flag = '❌ 无数据'
        print(f'  {name:<16} 发布者={pubs} 速率={rate:5.1f}Hz{lag} {flag}')

    # TF: 用 tf2 直接查询，避免订阅 /tf 拖慢执行器
    try:
        from tf2_ros import Buffer, TransformListener
        buf = Buffer()
        TransformListener(buf, node)
        deadline = time.time() + 3.0
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        print(f'  {"TF /tf":<16} 发布者={node.count_publishers("/tf")}')
        for parent, child in (('map', 'odom_combined'),
                              ('odom_combined', 'base_footprint'),
                              ('base_footprint', 'laser_link')):
            try:
                buf.lookup_transform(parent, child, rclpy.time.Time())
                print(f'    {parent} -> {child}: ✅')
            except Exception as exc:  # noqa: BLE001
                print(f'    {parent} -> {child}: ❌ {type(exc).__name__}')
    except Exception as exc:  # noqa: BLE001
        print(f'  TF 检查跳过: {exc}')

    if node.map_msg is None:
        print('  /map             ❌ 没有收到地图')
    else:
        info = node.map_msg.info
        data = node.map_msg.data
        occ = sum(1 for v in data if v > 50)
        free = sum(1 for v in data if v == 0)
        print(f'  /map             {info.width}x{info.height} '
              f'({info.width * info.resolution:.1f}m x {info.height * info.resolution:.1f}m) '
              f'已占据={occ} 空闲={free}')
        if occ < 300:
            print('    ⚠️ 障碍物点很少，通常说明车还没怎么移动')

    moved = 0.0
    if node.odom_first and node.odom_last:
        dx = node.odom_last[0] - node.odom_first[0]
        dy = node.odom_last[1] - node.odom_first[1]
        moved = (dx * dx + dy * dy) ** 0.5
        print(f'  车体位移         {moved * 100:.1f}cm '
              f'(odom=({node.odom_last[0]:.2f},{node.odom_last[1]:.2f}))')

    print()
    print('  [结论]')
    scan_rate = rates.get('/scan', 0.0)
    vis_rate = rates.get('/slam_toolbox/scan_visualization', 0.0)
    if scan_rate < 1.0:
        print('  ❌ 雷达没有数据，先排查 /scan（驱动/串口/CAN）')
    elif vis_rate < 0.5:
        if moved < 0.05:
            print('  ⚠️ 车没有移动 → slam_toolbox 按设计不并入新扫描，'
                  '地图会停在"一帧扇形"')
            print('     请用键盘/遥控把车开动 ≥10cm 或旋转 ≥10°，地图才会生长')
        else:
            print('  ❌ 车在动但扫描未被处理，检查 slam_toolbox 日志'
                  '（message filter 丢帧 / TF 超时）')
    else:
        print('  ✅ slam_toolbox 正在处理扫描，地图应随移动不断扩展')

    rclpy.shutdown()


main()
PY

echo
echo "提示: 保存地图  ros2 launch wheeltec_nav2 save_map.launch.py"
echo "      结束建图  sudo systemctl stop manda-mapping  (会自动恢复定位)"
