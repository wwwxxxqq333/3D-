#!/bin/bash
# ================================================================
# check_map.sh — 地图自检
#
# 回答三个问题：
#   1) 当前配置要加载哪张地图？image 字段指向的 pgm 是否存在？
#   2) 运行中的 map_server 实际加载的是哪个文件？
#   3) /map 话题的尺寸/分辨率/原点是什么？
#
# 地图来源优先级：环境变量 MANDA_MAP_FILE > manda.env > 内置默认
#
# 用法:
#   bash check_map.sh
#   bash check_map.sh --ref V2.19        # 顺便与某个 tag 比较该 pgm
# ================================================================
set -u

WORKSPACE="${WORKSPACE:-/nvme/sunrise/manda_cpy}"
ENV_FILE="$WORKSPACE/src/manda_bringup/config/manda.env"
MAP_DIR="$WORKSPACE/src/wheeltec_robot_nav2/map"

REF_TAG=""
SCAN_MATCH=0
case "${1:-}" in
    --ref) REF_TAG="${2:-V2.19}" ;;
    --scan-match) SCAN_MATCH=1 ;;
esac

# ---- 解析当前地图配置 ----
MAP_YAML=""
SOURCE=""
if [ -n "${MANDA_MAP_FILE:-}" ]; then
    MAP_YAML="$MANDA_MAP_FILE"
    SOURCE="环境变量 MANDA_MAP_FILE"
elif [ -f "$ENV_FILE" ]; then
    MAP_YAML="$(grep -E '^[[:space:]]*MANDA_MAP_FILE=' "$ENV_FILE" 2>/dev/null \
        | tail -1 | cut -d= -f2- | tr -d '"' | tr -d "'")"
    [ -n "$MAP_YAML" ] && SOURCE="配置文件 $ENV_FILE"
fi
if [ -z "$MAP_YAML" ]; then
    MAP_YAML="$MAP_DIR/WHEELTEC.big.yaml"
    SOURCE="内置默认"
fi

echo "================================================================"
echo " 地图自检"
echo "================================================================"
echo "配置来源: $SOURCE"
echo "地图 yaml: $MAP_YAML"

if [ ! -f "$MAP_YAML" ]; then
    echo "❌ 地图 yaml 不存在"
    exit 1
fi

IMAGE_NAME="$(grep -E '^[[:space:]]*image:' "$MAP_YAML" | head -1 \
    | sed 's/.*image:[[:space:]]*//' | tr -d '"' | tr -d "'")"
IMAGE_PATH="$IMAGE_NAME"
case "$IMAGE_PATH" in
    /*) ;;
    *) IMAGE_PATH="$(dirname "$MAP_YAML")/$IMAGE_NAME" ;;
esac

echo
echo "--- 配置内容 ---"
sed 's/^/    /' "$MAP_YAML"
echo "    -> image 解析为: $IMAGE_PATH"

if [ ! -f "$IMAGE_PATH" ]; then
    echo "❌ image 指向的 pgm 不存在（常见原因：yaml 的 image 字段写错）"
    exit 1
fi

python3 - "$IMAGE_PATH" <<'PY'
import hashlib
import sys
p = sys.argv[1]
data = open(p, 'rb').read()
i = 0
tokens = []
while len(tokens) < 4:
    while data[i:i+1].isspace():
        i += 1
    if data[i:i+1] == b'#':
        while data[i:i+1] not in (b'\n', b''):
            i += 1
        continue
    s = i
    while not data[i:i+1].isspace():
        i += 1
    tokens.append(data[s:i])
w, h = int(tokens[1]), int(tokens[2])
print("    图像尺寸: %d x %d  (0.05 m/格 -> %.1f m x %.1f m)" % (w, h, w*0.05, h*0.05))
print("    sha256: %s" % hashlib.sha256(data).hexdigest())
PY

if [ -n "$REF_TAG" ]; then
    echo
    echo "--- 与 $REF_TAG 比较 ---"
    REL="${IMAGE_PATH#$WORKSPACE/}"
    CUR=$(git -C "$WORKSPACE" hash-object "$IMAGE_PATH" 2>/dev/null)
    REF=$(git -C "$WORKSPACE" rev-parse "$REF_TAG:$REL" 2>/dev/null || echo missing)
    echo "    当前 blob: $CUR"
    echo "    $REF_TAG blob: $REF"
    if [ "$CUR" = "$REF" ]; then
        echo "    ✅ 与 $REF_TAG 一致"
    else
        echo "    ⚠️ 与 $REF_TAG 不同"
    fi
fi

echo
echo "--- 运行中的 map_server ---"
if systemctl list-unit-files 2>/dev/null | grep -q '^manda-localization.service'; then
    echo "    服务状态: $(systemctl is-active manda-localization.service)"
    journalctl -u manda-localization.service --since "3 hours ago" --no-pager 2>/dev/null \
        | grep -E "Loading yaml file|Loading image_file|Read map" \
        | tail -3 | sed 's/^/    /'
fi

echo
echo "--- /map 话题 ---"
# shellcheck disable=SC1090
. "$WORKSPACE/src/manda_bringup/scripts/manda-env.sh" >/dev/null 2>&1
timeout 12 python3 - <<'PY'
import os
import time
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from nav_msgs.msg import OccupancyGrid
except Exception as error:
    print("    无法导入 ROS 模块:", error)
    raise SystemExit(0)

rclpy.init()
node = Node("check_map_probe")
messages = []
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(OccupancyGrid, "/map", lambda m: messages.append(m), qos)

deadline = time.time() + 6.0
while time.time() < deadline and rclpy.ok() and not messages:
    rclpy.spin_once(node, timeout_sec=0.1)

if messages:
    m = messages[0]
    o = m.info.origin.position
    print("    frame=%s  %dx%d  res=%.3f  origin=(%.2f, %.2f)  ROS_DOMAIN_ID=%s"
          % (m.header.frame_id, m.info.width, m.info.height, m.info.resolution,
             o.x, o.y, os.environ.get("ROS_DOMAIN_ID", "未设置")))
else:
    print("    未收到 /map（ROS_DOMAIN_ID=%s，需与常驻服务一致）"
          % os.environ.get("ROS_DOMAIN_ID", "未设置"))

node.destroy_node()
rclpy.shutdown()
PY

if [ "$SCAN_MATCH" = "1" ]; then
    echo
    echo "--- 扫描匹配验证（这张图是不是当前场地） ---"
    timeout 600 python3 "$WORKSPACE/src/manda_bringup/scripts/map_scan_match.py"
fi

echo "================================================================"
