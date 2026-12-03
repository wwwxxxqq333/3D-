#!/bin/bash
# ================================================================
# manda-mapping.sh — 建图模式启动包装（与基础定位互斥）
#
# 你的原建图命令：
#   ros2 launch wheeltec_slam_toolbox online_async_launch.py
# 该文件会再起一套底盘+雷达+EKF，与常驻定位重复，并让 AMCL 与
# slam_toolbox 同时发布 map -> odom。本脚本改为：
#   1) 停掉基础定位服务（释放 CAN、串口和 map -> odom）
#   2) 用同一套硬件底座启动 slam_toolbox（硬件只起一份）
#   3) 本脚本退出后（Ctrl+C 或 systemctl stop），自动恢复基础定位
#
# 用法:
#   sudo systemctl start manda-mapping     # 推荐
#   bash manda-mapping.sh                  # 前台运行
#
# 建图完成后另开终端保存地图（会覆盖 WHEELTEC.yaml / WHEELTEC.pgm）:
#   ros2 launch wheeltec_nav2 save_map.launch.py
# ================================================================
set -u

WORKSPACE="${WORKSPACE:-/nvme/sunrise/manda_cpy}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
LOCALIZATION_UNIT="manda-localization.service"
MANAGED_BY_SYSTEMD="${MANAGED_BY_SYSTEMD:-0}"
CLOCK_TIMEOUT="${CLOCK_TIMEOUT:-90}"

log() {
    printf '[manda-mapping] %s\n' "$*"
}

# ---- 系统时钟保护 ----
# RTC 掉电时开机会先跑错误时间，chrony 同步后一次性跳变几个月。
# slam_toolbox 在跳变前启动会让地图/TF 时间戳错乱，故先等时钟同步。
clock_synced() {
    if ! command -v timedatectl >/dev/null 2>&1; then
        return 0
    fi
    timedatectl show -p NTPSynchronized --value 2>/dev/null | grep -qi '^yes$'
}

clock_stable() {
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
    log "等待系统时钟同步（最多 ${CLOCK_TIMEOUT}s）…"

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
    return 0
}

wait_for_clock

if [ ! -f "$ROS_SETUP" ] || [ ! -f "$WORKSPACE/install/setup.bash" ]; then
    log "错误: ROS 环境或工作区 install 不存在"
    exit 1
fi

# ---- 1) 停基础定位，避免重复驱动与双重 map->odom ----
if systemctl list-unit-files 2>/dev/null | grep -q "^${LOCALIZATION_UNIT}"; then
    if systemctl is-active --quiet "$LOCALIZATION_UNIT"; then
        log "停止基础定位: $LOCALIZATION_UNIT"
        systemctl stop "$LOCALIZATION_UNIT" || true
    fi
fi

# 等待 AMCL / map_server / 底盘 / 雷达进程真正退出
# ------------------------------------------------------------
# 2026-10-21 实测: 定位服务停止时 wit_ros2_imu 对 SIGTERM 无响应，
#   launch 要等满 10s 才升级 SIGKILL，加上其它节点收敛，整体常超过 30s。
#   原实现只等 30s 就 exit 1，导致"建图启动失败"，但用户其实什么都没做错。
# 现在改为: 先等 45s；仍不干净就再主动 stop 一次 unit（幂等）并再等 20s。
wait_drivers_exit() {
    local seconds="$1"
    for _ in $(seq 1 "$seconds"); do
        LEFT=$(pgrep -f 'chassis_bridge_node|nav2_amcl|nav2_map_server|lslidar_driver_node' 2>/dev/null | wc -l)
        [ "$LEFT" -eq 0 ] && return 0
        sleep 1
    done
    return 1
}

if ! wait_drivers_exit 45; then
    log "定位驱动仍在退出中，再主动停一次 $LOCALIZATION_UNIT 并继续等待"
    systemctl stop "$LOCALIZATION_UNIT" >/dev/null 2>&1 || true
    if ! wait_drivers_exit 20; then
        LEFT=$(pgrep -f 'chassis_bridge_node|nav2_amcl|nav2_map_server|lslidar_driver_node' 2>/dev/null | wc -l)
        log "错误: 仍有 $LEFT 个定位/驱动进程未退出，无法安全建图："
        pgrep -af 'chassis_bridge_node|nav2_amcl|nav2_map_server|lslidar_driver_node' | sed 's/^/    /'
        log "请先执行: bash $WORKSPACE/kill_all.sh"
        exit 1
    fi
fi

# ---- 2) 启动建图 ----
set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$WORKSPACE/install/setup.bash"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export RCUTILS_LOGGING_BUFFERED_STREAM="${RCUTILS_LOGGING_BUFFERED_STREAM:-1}"

cd "$WORKSPACE" || exit 1
log "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
log "开始建图。保存地图: ros2 launch wheeltec_nav2 save_map.launch.py"

cleanup() {
    # 只有由本脚本直接运行时才恢复；systemd 管理时由 Conflicts 处理。
    if [ "$MANAGED_BY_SYSTEMD" != "1" ]; then
        if systemctl list-unit-files 2>/dev/null | grep -q "^${LOCALIZATION_UNIT}"; then
            log "恢复基础定位: $LOCALIZATION_UNIT"
            sudo -n systemctl start "$LOCALIZATION_UNIT" 2>/dev/null \
                || log "自动恢复失败，请手工执行: sudo systemctl start ${LOCALIZATION_UNIT}"
        fi
    fi
}
trap cleanup EXIT INT TERM

exec ros2 launch wheeltec_nav2 slam_mapping.launch.py "$@"
