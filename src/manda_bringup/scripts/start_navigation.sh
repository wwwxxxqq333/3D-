#!/bin/bash
# ================================================================
# start_navigation.sh — 一条命令完成「停建图 → 定位就绪 → 初始化 → 启动导航」
#
# 为什么需要它
# ============
# 建图结束到能够导航，手工要做 5 件事，顺序错了就出问题：
#   ① 停建图（否则 chassis_bridge 单实例锁冲突、串口被占、
#      slam_toolbox 与 AMCL 同时发布 map->odom）
#   ② 确认定位加载的是**刚保存的新地图**（换图后旧位姿会被拒绝套用）
#   ③ 用真实位置初始化 AMCL（否则不发布 map->odom_combined，
#      导航报 Invalid frame ID "map"、costmap 超时、车不动）
#   ④ 等 /pose_memory/ready=true（固定 sleep 不能代替就绪检查）
#   ⑤ 启动导航
#
# 本脚本把这 5 步串成一条命令，每步都有硬校验与超时，失败就停下并说明原因，
# 绝不"看起来启动了但其实是坏的"。
#
# 用法
# ====
#   # 最常见：车停在原点、车头朝 +x
#   bash src/manda_bringup/scripts/start_navigation.sh
#
#   # 车不在原点：让脚本用激光扫描自动匹配出真实位姿
#   bash src/manda_bringup/scripts/start_navigation.sh --scan-match
#
#   # 已知精确位姿
#   bash src/manda_bringup/scripts/start_navigation.sh --x 1.2 --y -0.5 --yaw 1.57
#
#   # 只准备定位、不启动导航（想自己 launch 或用服务方式时）
#   bash src/manda_bringup/scripts/start_navigation.sh --no-nav
#
#   # 换图后不确定位置时推荐
#   bash src/manda_bringup/scripts/start_navigation.sh --scan-match --no-nav
#
# 说明
# ====
#   - 若位姿记忆已经是 READY（同一张图、车没被搬动），会自动跳过初始化，
#     所以本脚本每次跑都安全，不需要你判断"这次要不要 seed"。
#   - 导航是前台进程：Ctrl+C 只停导航，定位服务继续常驻。
# ================================================================
set -u

WORKSPACE="${WORKSPACE:-/nvme/sunrise/manda_cpy}"
ENV_FILE="$WORKSPACE/src/manda_bringup/config/manda.env"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
SYSTEMD_LOC="manda-localization.service"
SYSTEMD_MAP="manda-mapping.service"
SYSTEMD_NAV="manda-navigation.service"

USE_SCAN_MATCH=0
NO_NAV=0
POSE_X=""
POSE_Y=""
POSE_YAW=""
READY_TIMEOUT=90
BOOT_TIMEOUT=90

while [ $# -gt 0 ]; do
    case "$1" in
        --scan-match) USE_SCAN_MATCH=1 ;;
        --no-nav)     NO_NAV=1 ;;
        --x)          POSE_X="${2:-}"; shift ;;
        --y)          POSE_Y="${2:-}"; shift ;;
        --yaw)        POSE_YAW="${2:-}"; shift ;;
        --timeout)    READY_TIMEOUT="${2:-90}"; shift ;;
        -h|--help)    sed -n '2,45p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "未知参数: $1（用 --help 查看用法）"; exit 2 ;;
    esac
    shift
done

log()  { printf '[start_nav] %s\n' "$*"; }
step() { printf '\n==================== %s ====================\n' "$*"; }
die()  { printf '\n❌ %s\n' "$*"; exit 1; }

# ---------------------------------------------------------------
# 0) 环境准备
# ---------------------------------------------------------------
# 用户会习惯性 source .venv；ROS 2 的 python 节点必须用系统解释器
# （venv 里没有 numpy 时 seed_initial_pose 会 ModuleNotFoundError）。
if [ -n "${VIRTUAL_ENV:-}" ]; then
    log "检测到已激活虚拟环境（${VIRTUAL_ENV}），本次调用自动退出 venv"
    unset VIRTUAL_ENV PYTHONHOME
    CLEAN_PATH=""
    IFS=':' read -r -a _paths <<< "$PATH"
    for _p in "${_paths[@]}"; do
        case "$_p" in
            *"/.venv/bin"|*"/venv/bin") continue ;;
        esac
        CLEAN_PATH="${CLEAN_PATH:+$CLEAN_PATH:}$_p"
    done
    PATH="$CLEAN_PATH"
    unset CLEAN_PATH _paths _p
    hash -r 2>/dev/null || true
fi

[ -f "$ROS_SETUP" ] || die "未找到 $ROS_SETUP"
[ -f "$WORKSPACE/install/setup.bash" ] || die "未找到 $WORKSPACE/install/setup.bash（请先 colcon build）"

# 与常驻服务使用同一 ROS 域，终端 export 了别的值一律以配置为准
CONFIG_DOMAIN="$(grep -E '^[[:space:]]*ROS_DOMAIN_ID=' "$ENV_FILE" 2>/dev/null \
    | tail -1 | cut -d= -f2- | tr -d ' "')"
CONFIG_DOMAIN="${CONFIG_DOMAIN:-42}"
if [ -n "${ROS_DOMAIN_ID:-}" ] && [ "$ROS_DOMAIN_ID" != "$CONFIG_DOMAIN" ]; then
    log "终端 ROS_DOMAIN_ID=$ROS_DOMAIN_ID 与工程配置 $CONFIG_DOMAIN 不一致，改用 $CONFIG_DOMAIN"
fi
export ROS_DOMAIN_ID="$CONFIG_DOMAIN"

# shellcheck disable=SC1090
set +u
source "$ROS_SETUP"
source "$WORKSPACE/install/setup.bash"
set -u
cd "$WORKSPACE" || die "无法进入 $WORKSPACE"

log "ROS_DOMAIN_ID=$ROS_DOMAIN_ID  workspace=$WORKSPACE  python=$(command -v python3)"

# ---------------------------------------------------------------
# 辅助函数
# ---------------------------------------------------------------
wait_unit_inactive() {   # $1=unit  $2=最多秒
    local unit="$1" limit="$2" i=0
    while [ "$i" -lt "$limit" ]; do
        case "$(unit_state "$unit")" in
            inactive|failed|unknown) return 0 ;;
        esac
        sleep 1
        i=$((i + 1))
    done
    return 1
}

# systemctl is-active 对 activating 也返回 0，容易误判"已就绪"，
# 这里统一取精确的 ActiveState。
unit_state() {
    systemctl show -p ActiveState --value "$1" 2>/dev/null || echo unknown
}

wait_unit_active() {     # $1=unit  $2=最多秒
    local unit="$1" limit="$2" i=0
    while [ "$i" -lt "$limit" ]; do
        [ "$(unit_state "$unit")" = "active" ] && return 0
        sleep 1
        i=$((i + 1))
    done
    return 1
}

drivers_left() {
    pgrep -f 'chassis_bridge_node|nav2_amcl|nav2_map_server|lslidar_driver_node' 2>/dev/null | wc -l
}

wait_drivers_gone() {    # $1=最多秒
    local limit="$1" i=0
    while [ "$i" -lt "$limit" ]; do
        [ "$(drivers_left)" -eq 0 ] && return 0
        sleep 1
        i=$((i + 1))
    done
    return 1
}

# 探针：等 /scan、/odom_combined、/map，并把实际地图尺寸与配置文件比对
# 退出码: 0=地图匹配  2=地图不匹配  1=等不到数据
probe_topics() {         # $1=超时秒
    PROBE_TIMEOUT="$1" MANDA_MAP_FILE_CFG="$MAP_FILE" python3 - <<'PY'
import os
import re
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)

from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan

TOPIC_WAIT = float(os.environ.get("PROBE_TIMEOUT", "90"))
MAP_FILE = os.environ.get("MANDA_MAP_FILE_CFG", "")


def pgm_size(path):
    """读 PGM 头部尺寸，支持 P2/P5 与 # 注释。"""
    try:
        with open(path, "rb") as handle:
            tokens = []
            while len(tokens) < 4:
                line = handle.readline()
                if not line:
                    return None
                line = line.split(b"#", 1)[0].strip()
                if line:
                    tokens.extend(line.split())
            if tokens[0] not in (b"P2", b"P5"):
                return None
            return int(tokens[1]), int(tokens[2])
    except OSError:
        return None


def yaml_image(yaml_path):
    """解析地图 yaml 的 image 字段，返回绝对路径。"""
    try:
        with open(yaml_path, encoding="utf-8") as handle:
            for line in handle:
                match = re.match(r"\s*image\s*:\s*(.+?)\s*$", line)
                if match:
                    return os.path.join(os.path.dirname(os.path.abspath(yaml_path)),
                                        match.group(1).strip().strip('"\''))
    except OSError:
        pass
    return None


class Probe(Node):
    def __init__(self):
        super().__init__("start_navigation_probe")
        sensor = QoSProfile(depth=10)
        sensor.reliability = ReliabilityPolicy.BEST_EFFORT
        sensor.history = HistoryPolicy.KEEP_LAST
        latched = QoSProfile(depth=1)
        latched.reliability = ReliabilityPolicy.RELIABLE
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
        latched.history = HistoryPolicy.KEEP_LAST

        self.scan = 0
        self.odom = 0
        self.map_msg = None
        self.create_subscription(LaserScan, "/scan", self.on_scan, sensor)
        self.create_subscription(Odometry, "/odom_combined", self.on_odom, sensor)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)

    def on_scan(self, _msg):
        self.scan += 1

    def on_odom(self, _msg):
        self.odom += 1

    def on_map(self, msg):
        self.map_msg = msg


def main():
    rclpy.init()
    node = Probe()
    deadline = time.monotonic() + TOPIC_WAIT
    last_report = 0.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.scan > 0 and node.odom > 0 and node.map_msg is not None:
            break
        now = time.monotonic()
        if now - last_report >= 10.0:
            last_report = now
            print(f"  等待传感器/地图… scan={node.scan} odom={node.odom} "
                  f"map={'ok' if node.map_msg else 'none'}", flush=True)

    have_scan = node.scan > 0
    have_odom = node.odom > 0
    have_map = node.map_msg is not None
    if not have_scan:
        print("  /scan 没有数据（雷达驱动或串口异常）", flush=True)
    if not have_odom:
        print("  /odom_combined 没有数据（底盘/EKF 异常）", flush=True)
    if not have_map:
        print("  /map 没有数据（map_server 未激活或地图文件缺失）", flush=True)

    if not (have_scan and have_odom and have_map):
        rclpy.shutdown()
        return 1

    info = node.map_msg.info
    loaded = (info.width, info.height)
    print(f"  已加载地图: {loaded[0]}x{loaded[1]} "
          f"res={info.resolution:.3f} "
          f"origin=({info.origin.position.x:.2f},{info.origin.position.y:.2f})",
          flush=True)

    if MAP_FILE:
        image = yaml_image(MAP_FILE)
        expected = pgm_size(image) if image else None
        if expected:
            print(f"  配置地图: {expected[0]}x{expected[1]}  ({image})", flush=True)
            if tuple(expected) != loaded:
                print("  ⚠️ 运行中的地图与 MANDA_MAP_FILE 不一致 "
                      "（定位还在用旧图，需要重启定位）", flush=True)
                rclpy.shutdown()
                return 2
        else:
            print(f"  无法读取配置地图尺寸（{MAP_FILE}），跳过比对", flush=True)
    rclpy.shutdown()
    return 0


sys.exit(main())
PY
}

read_map_file() {
    local configured
    configured="$(grep -E '^[[:space:]]*MANDA_MAP_FILE=' "$ENV_FILE" 2>/dev/null \
        | tail -1 | cut -d= -f2- | tr -d ' "')"
    if [ -n "$configured" ] && [ -f "$configured" ]; then
        printf '%s' "$configured"
        return 0
    fi

    # 配置地图丢了（曾两次被误删）→ 先试 runtime/maps 的最新备份，自动还原
    local backup_dir="$WORKSPACE/runtime/maps"
    local newest
    newest="$(ls -1t "$backup_dir"/WHEELTEC_*.yaml 2>/dev/null | head -1)"
    if [ -n "$newest" ] && [ -n "$configured" ]; then
        log "⚠️ 配置地图不存在: $configured"
        log "   改用最新备份还原: $(basename "$newest")"
        cp -f "$newest" "$configured" || true
        local backup_pgm="${newest%.yaml}.pgm"
        local target_pgm
        target_pgm="$(dirname "$configured")/$(sed -n 's/^[[:space:]]*image[[:space:]]*:[[:space:]]*//p' "$newest" | head -1 | tr -d '"'"'"' ')"
        if [ -f "$backup_pgm" ] && [ -n "$target_pgm" ]; then
            cp -f "$backup_pgm" "$target_pgm" || true
        fi
        if [ -f "$configured" ]; then
            log "   已还原到 $configured（请确认这是你想要的地图）"
            printf '%s' "$configured"
            return 0
        fi
    fi

    # 回退：包内默认地图
    local share
    share="$(ros2 pkg prefix wheeltec_nav2 2>/dev/null)/share/wheeltec_nav2/map/WHEELTEC.yaml"
    if [ -f "$share" ]; then
        printf '%s' "$share"
        return 0
    fi
    return 1
}

pose_memory_ready() {
    timeout 6 ros2 topic echo /pose_memory/ready --once 2>/dev/null \
        | grep -qi 'data: *true'
}

# ---------------------------------------------------------------
step "① 停建图 / 停旧导航，切回定位"
# ---------------------------------------------------------------
MAPPING_WAS_ACTIVE=0
if [ "$(unit_state "$SYSTEMD_MAP")" = "active" ] \
   || [ "$(unit_state "$SYSTEMD_MAP")" = "activating" ]; then
    log "停止建图服务（它的 ExecStopPost 会自动拉起定位）"
    sudo systemctl stop "$SYSTEMD_MAP" \
        || die "停止 $SYSTEMD_MAP 失败（sudo 权限？）"
    MAPPING_WAS_ACTIVE=1
    wait_unit_inactive "$SYSTEMD_MAP" 45 \
        || die "$SYSTEMD_MAP 在 45s 内没有停下，请检查 systemctl status $SYSTEMD_MAP"
else
    log "建图服务未运行"
fi

if [ "$(unit_state "$SYSTEMD_NAV")" = "active" ]; then
    log "停止残留的导航服务（避免两份控制器抢 cmd_vel）"
    sudo systemctl stop "$SYSTEMD_NAV" || true
    wait_unit_inactive "$SYSTEMD_NAV" 25 || true
fi

# ---- 定位：优先复用已经在跑的（这是正常基线状态）----
LOC_STATE="$(unit_state "$SYSTEMD_LOC")"
if [ "$MAPPING_WAS_ACTIVE" -eq 1 ]; then
    # 建图刚停：ExecStopPost 会 --no-block 拉起定位，等它真正 active
    log "等待建图退出后自动恢复的定位服务…"
    if ! wait_unit_active "$SYSTEMD_LOC" 60; then
        log "定位没有自动恢复，手动启动"
        systemctl is-failed --quiet "$SYSTEMD_LOC" \
            && sudo systemctl reset-failed "$SYSTEMD_LOC" 2>/dev/null
        sudo systemctl start "$SYSTEMD_LOC" || die "启动 $SYSTEMD_LOC 失败"
        wait_unit_active "$SYSTEMD_LOC" 60 || die "$SYSTEMD_LOC 启动后仍未 active"
    fi
    log "定位服务已恢复 ✅"
elif [ "$LOC_STATE" = "active" ]; then
    log "定位服务已在运行（复用，不重启）✅"
elif [ "$LOC_STATE" = "activating" ] || [ "$LOC_STATE" = "reloading" ]; then
    log "定位服务正在启动（$LOC_STATE），等待就绪…"
    wait_unit_active "$SYSTEMD_LOC" 60 || die "$SYSTEMD_LOC 未能进入 active"
else
    # 没有定位在跑：先确认没有野生驱动占着 CAN/串口
    log "定位未运行（$LOC_STATE），检查是否有残留驱动"
    if ! wait_drivers_gone 20; then
        log "以下进程仍占用硬件："
        pgrep -af 'chassis_bridge_node|nav2_amcl|nav2_map_server|lslidar_driver_node' \
            | sed 's/^/    /'
        die "驱动没有退干净，无法安全启动定位，请先执行: bash $WORKSPACE/kill_all.sh"
    fi
    log "启动定位服务"
    systemctl is-failed --quiet "$SYSTEMD_LOC" \
        && sudo systemctl reset-failed "$SYSTEMD_LOC" 2>/dev/null
    sudo systemctl start "$SYSTEMD_LOC" || die "启动 $SYSTEMD_LOC 失败"
    wait_unit_active "$SYSTEMD_LOC" 60 || die "$SYSTEMD_LOC 启动后仍未 active"
    log "定位服务已启动 ✅"
fi

# ---------------------------------------------------------------
step "② 等定位就绪，并确认加载的是配置里的新地图"
# ---------------------------------------------------------------
MAP_FILE="$(read_map_file)" || die "找不到地图文件（MANDA_MAP_FILE 与包内默认地图都不存在）"
log "配置地图: $MAP_FILE"

probe_topics "$BOOT_TIMEOUT"
PROBE_RC=$?
if [ "$PROBE_RC" -eq 2 ]; then
    log "运行中的 map_server 加载的不是配置地图 → 重启定位以加载新图"
    sudo systemctl restart "$SYSTEMD_LOC" || die "重启定位失败"
    wait_drivers_gone 60 || true
    probe_topics "$BOOT_TIMEOUT"
    PROBE_RC=$?
fi
[ "$PROBE_RC" -eq 0 ] || die "定位没有就绪（缺少 /scan、/odom_combined 或 /map），见上面输出"

for lifecmd in /map_server /amcl; do
    for _ in $(seq 1 30); do
        STATE="$(timeout 5 ros2 lifecycle get "$lifecmd" 2>/dev/null | head -1)"
        case "$STATE" in
            active*) break ;;
            *) sleep 1; STATE="" ;;
        esac
    done
    case "$STATE" in
        active*) log "$lifecmd 已 active ✅" ;;
        *) die "$lifecmd 未激活（当前: ${STATE:-无响应}）" ;;
    esac
done

# ---------------------------------------------------------------
step "③ 初始化位姿"
# ---------------------------------------------------------------
SEED_ARGS=()

if pose_memory_ready; then
    log "位姿记忆已是 READY（同一张图），跳过初始化"
else
    if [ -n "$POSE_X" ] || [ -n "$POSE_Y" ] || [ -n "$POSE_YAW" ]; then
        SEED_ARGS+=(--ros-args
                    -p "x:=${POSE_X:-0.0}"
                    -p "y:=${POSE_Y:-0.0}"
                    -p "yaw:=${POSE_YAW:-0.0}")
        log "使用指定位姿 x=${POSE_X:-0.0} y=${POSE_Y:-0.0} yaw=${POSE_YAW:-0.0}"
    elif [ "$USE_SCAN_MATCH" -eq 1 ]; then
        log "用激光扫描匹配计算真实位姿（最多 120s）…"
        MATCH_OUT="$(timeout 120 ros2 run manda_bringup map_scan_match 2>&1)"
        echo "$MATCH_OUT" | tail -6
        PARSED="$(echo "$MATCH_OUT" \
            | grep -o '建议初始位姿: x=[-0-9.]* y=[-0-9.]* yaw=[-0-9.]*' \
            | tail -1)"
        if [ -z "$PARSED" ]; then
            die "扫描匹配没有给出建议位姿；请改用 --x/--y/--yaw 指定，或确认车在场地内、/scan 正常"
        fi
        MX="$(echo "$PARSED" | sed -n 's/.*x=\([-0-9.]*\).*/\1/p')"
        MY="$(echo "$PARSED" | sed -n 's/.*y=\([-0-9.]*\).*/\1/p')"
        MYYAW="$(echo "$PARSED" | sed -n 's/.*yaw=\([-0-9.]*\).*/\1/p')"
        SEED_ARGS+=(--ros-args -p "x:=$MX" -p "y:=$MY" -p "yaw:=$MYYAW")
        log "采用扫描匹配位姿 x=$MX y=$MY yaw=$MYYAW"
    else
        SEED_ARGS+=(--ros-args -p "x:=0.0" -p "y:=0.0" -p "yaw:=0.0")
        log "使用默认原点位姿 (0,0,0)。若车不在原点，请加 --scan-match 或 --x/--y/--yaw"
    fi

    log "发布初始位姿（最多等 ${READY_TIMEOUT}s 进入 READY）…"
    # timeout 是浮点参数：传整数会被 rclpy 判为 INTEGER 而抛
    # InvalidParameterTypeException，所以统一补成带小数的写法
    READY_TIMEOUT_FLOAT="$(awk -v v="$READY_TIMEOUT" 'BEGIN{printf "%.1f", v}')"
    timeout "$READY_TIMEOUT" ros2 run manda_bringup seed_initial_pose \
        --ros-args -p "timeout:=$READY_TIMEOUT_FLOAT" "${SEED_ARGS[@]}"
    SEED_RC=$?
    if [ "$SEED_RC" -ne 0 ]; then
        die "初始化失败（exit=$SEED_RC）。常见原因：/scan 无数据、地图未加载、车不在该位置附近
    排查: bash $WORKSPACE/src/manda_bringup/scripts/check_ros.sh"
    fi
fi

# ---------------------------------------------------------------
step "④ 等 /pose_memory/ready=true"
# ---------------------------------------------------------------
READY_OK=0
for _ in $(seq 1 "$READY_TIMEOUT"); do
    if pose_memory_ready; then
        READY_OK=1
        break
    fi
    sleep 1
done
[ "$READY_OK" -eq 1 ] || die "位姿记忆未在 ${READY_TIMEOUT}s 内 READY；不会启动导航（否则 costmap 会一直超时）"
log "位姿记忆 READY ✅  map→odom_combined 已发布"

if [ "$NO_NAV" -eq 1 ]; then
    step "完成（按 --no-nav，未启动导航）"
    log "定位已就绪。要启动导航请执行:"
    log "  ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py"
    exit 0
fi

# ---------------------------------------------------------------
step "⑤ 启动导航"
# ---------------------------------------------------------------
log "导航以前台方式启动：Ctrl+C 只停导航，定位继续常驻"
log "日志里出现 'Managed nodes are active' 即为就绪，可在 RViz 发目标点"
exec ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py
