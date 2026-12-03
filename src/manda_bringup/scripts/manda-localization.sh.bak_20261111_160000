#!/bin/bash
# ================================================================
# manda-localization.sh — 基础定位常驻启动包装
#
# 供 systemd / 手工两用。职责：
#   1) 设置 ROS 环境与 ROS_DOMAIN_ID
#   2) 等待 CAN、雷达、IMU 设备就绪（不写死"睡 N 秒"）
#   3) exec 启动 localization.launch.py（由 systemd 负责异常重启）
#
# 用法:
#   bash manda-localization.sh
#   ROS_DOMAIN_ID=42 bash manda-localization.sh
# ================================================================
set -u

WORKSPACE="${WORKSPACE:-/nvme/sunrise/manda_cpy}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
DEVICE_TIMEOUT="${DEVICE_TIMEOUT:-60}"
CLOCK_TIMEOUT="${CLOCK_TIMEOUT:-90}"

log() {
    printf '[manda-localization] %s\n' "$*"
}

# ---- 系统时钟保护 ----
# 本机 RTC 掉电（hwclock 停在 1970-01-01），开机瞬间系统时间取自镜像/文件系统，
# chrony 收到第一个 NTP 包后才跳到真实时间（2026-10-20 实测跳变 4 个多月）。
# 若 ROS 节点在跳变前启动，TF 会先发布"过去"的时间戳；跳变发生时 tf2 检测到
# 时间倒退并清空 buffer，一直开着的跨主机 RViz 会因此被污染，持续报
# "Fixed Frame [map] does not exist" / "queue is full"。
# 所以启动任何 ROS 节点之前，先等时钟同步并稳定。
clock_synced() {
    if ! command -v timedatectl >/dev/null 2>&1; then
        return 0
    fi
    timedatectl show -p NTPSynchronized --value 2>/dev/null | grep -qi '^yes$'
}

clock_stable() {
    # system clock 与 monotonic clock 的增量一致 => 最近 2s 内没有发生跳变
    local t1 t2 u1 u2
    t1=$(date +%s)
    u1=$(cut -d. -f1 /proc/uptime)
    sleep 2
    t2=$(date +%s)
    u2=$(cut -d. -f1 /proc/uptime)
    [ $((t2 - t1)) -le $((u2 - u1 + 1)) ] &&
        [ $((t2 - t1)) -ge $((u2 - u1 - 1)) ]
}

wait_for_clock() {
    local start_up start_epoch deadline jump
    if clock_synced && clock_stable; then
        log "系统时钟已同步: $(date '+%F %T')"
        return 0
    fi

    start_up=$(cut -d. -f1 /proc/uptime)
    start_epoch=$(date +%s)
    deadline=$((start_up + CLOCK_TIMEOUT))
    log "等待系统时钟同步（最多 ${CLOCK_TIMEOUT}s，避开开机时钟跳变）…"

    while [ "$(cut -d. -f1 /proc/uptime)" -lt "$deadline" ]; do
        sleep 1
        if clock_synced && clock_stable; then
            jump=$(( $(date +%s) - start_epoch -
                     ( $(cut -d. -f1 /proc/uptime) - start_up ) ))
            if [ "$jump" -ne 0 ]; then
                log "检测到时钟跳变约 ${jump}s，已避开；当前: $(date '+%F %T')"
            else
                log "系统时钟已同步: $(date '+%F %T')"
            fi
            return 0
        fi
    done

    log "警告: ${CLOCK_TIMEOUT}s 内未等到时钟同步，继续启动"
    log "      若 RViz 报 Fixed Frame [map] does not exist，等时钟同步后重启 RViz"
    return 0
}

wait_for_clock

if [ ! -f "$ROS_SETUP" ]; then
    log "错误: 未找到 $ROS_SETUP"
    exit 1
fi
if [ ! -f "$WORKSPACE/install/setup.bash" ]; then
    log "错误: 未找到 $WORKSPACE/install/setup.bash，请先 colcon build"
    exit 1
fi

# ---- CAN 总线 ----
# 为什么这里必须能自己拉起 can0：
#   manda-localization.service 依赖 can0-activate.service，而该单元是
#   oneshot + RemainAfterExit，ExecStart 为
#       ip link set can0 type can bitrate 500000 && ip link set up can0
#   can0 已 UP 时第一条会返回 "Device or resource busy"(EBUSY)，ExecStart 失败
#   -> 单元 failed -> 启动定位直接报
#      "A dependency job for manda-localization.service failed"（与 sudo 无关）。
#   典型触发：建图时底盘已把 can0 拉起来，建图结束立刻初始化位姿。
# 所以：① 绝不把已经 UP 的口 down 掉；② 只在未 UP 时才写 bitrate；
#       ③ 最终必须确认 UP，否则明确报错，不静默放行。
run_ip() {
    if [ "$(id -u)" -eq 0 ]; then
        ip "$@"
    else
        sudo -n ip "$@" 2>/dev/null || ip "$@"
    fi
}

can_is_up() {
    ip -o link show can0 2>/dev/null | grep -q '<[^>]*\bUP\b'
}

ensure_can() {
    local deadline
    deadline=$(( $(cut -d. -f1 /proc/uptime) + DEVICE_TIMEOUT ))
    while [ "$(cut -d. -f1 /proc/uptime)" -le "$deadline" ]; do
        if can_is_up; then
            return 0
        fi
        if ip link show can0 >/dev/null 2>&1; then
            # 口存在但没 up：此时写 bitrate 是安全的
            run_ip link set can0 type can bitrate 500000 >/dev/null 2>&1 || true
            run_ip link set up can0 >/dev/null 2>&1 || true
        fi
        sleep 1
    done
    can_is_up
}

if ensure_can; then
    log "can0 已就绪（UP）"
else
    log "错误: can0 在 ${DEVICE_TIMEOUT}s 内没有出现/没有 UP"
    log "      USB-CAN 是否插好: lsusb | grep -i peak ; ip -br link show can0"
    log "      驱动模块: sudo modprobe peak_usb"
    log "      继续启动，但底盘里程计会缺失（由 systemd Restart 与后续重试兜底）"
fi

# ---- 地图自愈 ----
# 地图 yaml/pgm 被误删时，map_server 会让整个定位服务进入无限重启
# （日志只有一句 "默认地图不存在"，很难联想到这里）。
# 这里启动前检查 MANDA_MAP_FILE，缺失则从 runtime/maps 最新备份恢复，
# 并明确打印用了哪一份，避免"以为在用新图，其实在用旧图"。
MAP_FILE="${MANDA_MAP_FILE:-$WORKSPACE/src/wheeltec_robot_nav2/map/WHEELTEC.yaml}"

restore_map_if_missing() {
    [ -f "$MAP_FILE" ] && return 0
    local latest src_pgm dir base
    latest=$(ls -1t "$WORKSPACE"/runtime/maps/*.yaml 2>/dev/null | head -1 || true)
    if [ -z "${latest:-}" ]; then
        log "错误: 地图缺失且 runtime/maps 无备份: $MAP_FILE"
        return 1
    fi
    src_pgm="${latest%.yaml}.pgm"
    if [ ! -f "$src_pgm" ]; then
        log "错误: 备份缺少 pgm 文件: $src_pgm"
        return 1
    fi
    dir=$(dirname "$MAP_FILE")
    base=$(basename "$MAP_FILE" .yaml)
    mkdir -p "$dir" || return 1
    cp -f "$src_pgm" "$dir/$base.pgm" || return 1
    # yaml 的 image 字段必须指向同目录下的 pgm 名
    sed "s|^image:.*|image: $base.pgm|" "$latest" > "$dir/$base.yaml" || return 1
    log "⚠️ 地图缺失，已从备份恢复: $latest -> $dir/$base.yaml"
    log "   如这不是你要的地图，请重新建图并 manda map save"
    return 0
}

if ! restore_map_if_missing; then
    log "警告: 地图未就绪，定位很可能无法启动"
    log "      检查 MANDA_MAP_FILE 或重新建图（manda map start / save）"
fi

# ---- 设备就绪检查（2026-11-11 更新）----
# 原逻辑逐个等待 /dev/wheeltec_lidar 与 /dev/imu_usb，各最长 60 s。
# 车况已变：
#   · LSLIDAR X10 串口雷达已拆除 ⇒ /dev/wheeltec_lidar 永不出现，白等 60 s
#   · IMU 改用 /dev/serial/by-id/..._0002-if00-port0（udev 别名 imu_usb 是 0003，
#     本来就不匹配）⇒ /dev/imu_usb 也永不出现，再白等 60 s
#   合计每次启动白等 120 s，且日志把人往"设备没插"方向误导。
# 现在只做一次快速检查并给出可执行提示，不再阻塞启动。
IMU_BY_ID="/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0002-if00-port0"
if [ ! -e "$IMU_BY_ID" ]; then
    log "警告: IMU 串口未出现（$IMU_BY_ID）"
    log "      EKF 将自动降级为仅轮速；插好 IMU 后重启本服务即可恢复"
fi
if ! ip link show eth1 2>/dev/null | grep -q "state UP"; then
    log "警告: eth1 未 UP，Airy 3D 雷达可能收不到数据（检查网线与雷达供电）"
fi

# shellcheck disable=SC1090
set +u
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$WORKSPACE/install/setup.bash"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export RCUTILS_LOGGING_BUFFERED_STREAM="${RCUTILS_LOGGING_BUFFERED_STREAM:-1}"

cd "$WORKSPACE" || exit 1
log "ROS_DOMAIN_ID=$ROS_DOMAIN_ID workspace=$WORKSPACE"
exec ros2 launch wheeltec_nav2 base_localization.launch.py "$@"
