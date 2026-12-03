#!/bin/bash
# ================================================================
# check_ros.sh — ROS 可见性一键体检
#
# 专治"话题列表里看不到 /map /amcl_pose /pose_memory"这类问题。
# 常见原因是 ros2 daemon 缓存过期：它记住的是几秒/几分钟前的节点图，
# 服务重启后地图话题就"消失"了。本脚本会自动刷新 daemon 再检查。
#
# 只读操作：不发布任何消息，不运动。
#
# 用法:
#   bash check_ros.sh
#   bash check_ros.sh --fix     # 发现缺失时自动重启 daemon 并复检
# ================================================================
set -u

WORKSPACE="${WORKSPACE:-/nvme/sunrise/manda_cpy}"
ENV_FILE="$WORKSPACE/src/manda_bringup/config/manda.env"
FIX=0
[ "${1:-}" = "--fix" ] && FIX=1

echo "================================================================"
echo " ROS 可见性体检"
echo "================================================================"

# ---- 1) 期望的 domain ----
CONFIG_DOMAIN="$(grep -E '^[[:space:]]*ROS_DOMAIN_ID=' "$ENV_FILE" 2>/dev/null \
    | tail -1 | cut -d= -f2- | tr -d ' "' )"
CONFIG_DOMAIN="${CONFIG_DOMAIN:-42}"
TERM_DOMAIN="${ROS_DOMAIN_ID:-未设置}"
# 未设置时终端实际加入 ROS 默认域 0，与工程配置不一致就要提示
EFFECTIVE_DOMAIN="$TERM_DOMAIN"
[ "$TERM_DOMAIN" = "未设置" ] && EFFECTIVE_DOMAIN="0"

if [ "$TERM_DOMAIN" = "未设置" ]; then
    echo "ROS_DOMAIN_ID: 终端未设置（将使用工程配置 $CONFIG_DOMAIN）"
elif [ "$EFFECTIVE_DOMAIN" != "$CONFIG_DOMAIN" ]; then
    echo "ROS_DOMAIN_ID: 终端=$TERM_DOMAIN  工程配置=$CONFIG_DOMAIN  ⚠️ 不一致"
else
    echo "ROS_DOMAIN_ID: $TERM_DOMAIN  ✅ 与工程配置一致"
fi

if [ "$EFFECTIVE_DOMAIN" != "$CONFIG_DOMAIN" ]; then
    echo
    echo "请先执行（否则本脚本看不到任何服务端话题）:"
    echo "  source $WORKSPACE/src/manda_bringup/scripts/manda-env.sh"
    echo
fi

# ---- 2) 服务状态 ----
echo
echo "--- 服务 ---"
for u in manda-localization manda-navigation manda-mapping; do
    printf '  %-22s %-10s (enabled=%s)\n' "$u" \
        "$(systemctl is-active $u.service 2>/dev/null)" \
        "$(systemctl is-enabled $u.service 2>/dev/null)"
done

# ---- 3) 关键话题 ----
KEY_TOPICS="/map /scan /amcl_pose /odom_combined /odom_wheel /imu/data_raw /tf /tf_static"
EXTRA_TOPICS="/pose_memory/status /pose_memory/ready"

check_topics() {
    local missing=0
    for t in $KEY_TOPICS $EXTRA_TOPICS; do
        if ros2 topic list 2>/dev/null | grep -qx "$t"; then
            printf '  OK   %s\n' "$t"
        else
            printf '  缺失 %s\n' "$t"
            missing=$((missing + 1))
        fi
    done
    return $missing
}

echo
echo "--- 关键话题（total=$(ros2 topic list 2>/dev/null | wc -l)） ---"
check_topics || true
MISSING_BEFORE=$(check_topics 2>/dev/null | grep -c '^  缺失' || true)

if [ "${MISSING_BEFORE:-0}" -gt 0 ]; then
    if [ "$FIX" = "1" ]; then
        echo
        echo "发现缺失，重启 ros2 daemon 后复检…"
        ros2 daemon stop >/dev/null 2>&1 || true
        sleep 1
        ros2 daemon start >/dev/null 2>&1 || true
        sleep 2
        echo "--- 复检 ---"
        check_topics || true
    else
        echo
        echo "提示: ros2 daemon 可能缓存了旧节点图。执行:"
        echo "  ros2 daemon stop        # 下一条 ros2 命令会自动重启 daemon"
        echo "或直接: bash $0 --fix"
    fi
fi

# ---- 4) 位姿记忆 ----
echo
echo "--- 位姿记忆 ---"
STATUS="$(timeout 6 ros2 topic echo /pose_memory/status --once 2>/dev/null \
    | sed -n 's/^data: //p')"
READY="$(timeout 6 ros2 topic echo /pose_memory/ready --once 2>/dev/null \
    | sed -n 's/^data: //p')"
echo "  status = ${STATUS:-（无响应）}"
echo "  ready  = ${READY:-（无响应）}"
if [ -f "$WORKSPACE/runtime/pose_memory/last_pose.json" ]; then
    echo "  记录   = $(stat -c '%y' "$WORKSPACE/runtime/pose_memory/last_pose.json" | cut -d. -f1)"
else
    echo "  记录   = 尚未生成 last_pose.json"
fi

# ---- 5) TF 链 ----
echo
echo "--- TF 链 ---"
timeout 20 python3 - <<'PY'
try:
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from tf2_ros import Buffer, TransformListener
except Exception as error:
    print("  无法导入 ROS 模块:", error)
    raise SystemExit(0)

rclpy.init()
node = Node("check_ros_tf")
buffer = Buffer()
TransformListener(buffer, node)
import time
deadline = time.time() + 4
while time.time() < deadline and rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.1)

pairs = [("map", "odom_combined"), ("odom_combined", "base_footprint"),
         ("map", "base_footprint"), ("map", "laser_link")]
bad = 0
for target, source in pairs:
    try:
        buffer.lookup_transform(target, source, rclpy.time.Time(),
                                timeout=Duration(seconds=1.0))
        print("  OK   %s -> %s" % (target, source))
    except Exception:
        print("  缺失 %s -> %s" % (target, source))
        bad += 1
print("  结论:", "TF 完整" if bad == 0 else "TF 不完整（%d 条缺失）" % bad)
node.destroy_node()
rclpy.shutdown()
PY

# ---- 6) 地图 ----
echo
echo "--- 地图 ---"
timeout 12 python3 - <<'PY'
try:
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import (DurabilityPolicy, QoSProfile,
                           ReliabilityPolicy)
except Exception as error:
    print("  无法导入 ROS 模块:", error)
    raise SystemExit(0)

rclpy.init()
node = Node("check_ros_map")
got = []
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(OccupancyGrid, "/map", lambda m: got.append(m), qos)
import time
deadline = time.time() + 6
while time.time() < deadline and rclpy.ok() and not got:
    rclpy.spin_once(node, timeout_sec=0.1)
if got:
    m = got[0]
    info = m.info
    print("  /map %dx%d res=%.3f origin=(%.2f, %.2f) frame=%s"
          % (info.width, info.height, info.resolution,
             info.origin.position.x, info.origin.position.y,
             m.header.frame_id))
else:
    print("  未收到 /map（检查 ROS_DOMAIN_ID 与 map_server 是否运行）")
node.destroy_node()
rclpy.shutdown()
PY

echo "================================================================"
