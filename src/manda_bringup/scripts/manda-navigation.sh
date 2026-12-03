#!/bin/bash
# ================================================================
# manda-navigation.sh — 导航按需启动包装
#
# 只启动规划/控制/行为树等导航模块，复用已在运行的基础定位系统。
# 停止本脚本不会关闭 AMCL、EKF、雷达或 pose_memory。
# ================================================================
set -u

WORKSPACE="${WORKSPACE:-/nvme/sunrise/manda_cpy}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
CLOCK_TIMEOUT="${CLOCK_TIMEOUT:-90}"

log() {
    printf '[manda-navigation] %s\n' "$*"
}

# ---- 系统时钟保护 ----
# RTC 掉电时开机会先跑错误时间，chrony 同步后一次性跳变几个月。
# 导航栈在跳变前启动会让 costmap/TF 时间戳错乱，故先等时钟同步。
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

set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$WORKSPACE/install/setup.bash"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

cd "$WORKSPACE" || exit 1
log "ROS_DOMAIN_ID=$ROS_DOMAIN_ID workspace=$WORKSPACE"

# 只做提示，不阻塞：定位缺失时 Nav2 生命周期激活会自行失败并报错。
if ! timeout 5 ros2 node list 2>/dev/null | grep -q '^/amcl$'; then
    log "警告: 未发现 /amcl，基础定位可能未启动"
    log "      请先启动: systemctl start manda-localization"
fi

exec ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py "$@"
