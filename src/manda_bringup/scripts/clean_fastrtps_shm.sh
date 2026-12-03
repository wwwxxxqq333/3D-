#!/bin/bash
# ================================================================
# clean_fastrtps_shm.sh — 清理 FastDDS 共享内存残留
#
# 现象
# ====
#   终端反复出现:
#     [RTPS_TRANSPORT_SHM Error] Failed init_port fastrtps_port17911:
#       open_and_lock_file failed -> Function open_port_internal
#     [RTPS_TRANSPORT_SHM Error] Failed init_port fastrtps_port17913: ...
#
# 原因
# ====
#   domain 42 的 SHM 端口是 fastrtps_port17911 / 17913 / 17915 …
#   （FastDDS 端口 = 7400 + 250 × domain_id + offset，42 → 17900 起）
#   当某个参与者被强杀时，它创建的 fastrtps_port<N> 主文件会被删掉，
#   但配套的 fastrtps_port<N>_el（事件锁）可能残留。之后新建的参与者
#   找不到主文件却看到 _el → open_and_lock_file failed。
#   效果只是"那个参与者退回 UDP 传输"，多数情况不影响通信；但会让
#   ros2 CLI 的 DDS 参与者初始化变慢/失败，进而把"AMCL 已 active"
#   误判成"未就绪"（2026-10-21 导航被无辜中止的真实原因）。
#
# 本脚本做什么
# ============
#   只删除**确认无人占用**的残留文件：
#     · 主文件已消失、只剩 _el 的 → 删 _el
#     · 主文件存在但超过 N 小时且无人占用 → 删（可选 --aggressive）
#   被任何进程 lsof 占用的文件一律跳过，绝不影响正在运行的节点。
#
# 用法
# ====
#   bash clean_fastrtps_shm.sh              # 保守清理（推荐，可随时跑）
#   bash clean_fastrtps_shm.sh --aggressive # 同时清掉陈旧的孤立主文件
#   bash clean_fastrtps_shm.sh --dry-run    # 只报告，不删除
# ================================================================
set -u

SHM_DIR="${SHM_DIR:-/dev/shm}"
AGGRESSIVE=0
DRY_RUN=0
STALE_HOURS="${STALE_HOURS:-6}"

for arg in "$@"; do
    case "$arg" in
        --aggressive) AGGRESSIVE=1 ;;
        --dry-run)    DRY_RUN=1 ;;
        -h|--help)    sed -n '2,40p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    esac
done

log() { printf '[clean-shm] %s\n' "$*"; }

holders() {
    # 打印占用该文件的进程数（0 = 无人占用）
    lsof -- "$1" 2>/dev/null | awk 'NR>1' | wc -l
}

removed=0
skipped=0

log "扫描 $SHM_DIR/fastrtps_*"
log "（被占用的文件会跳过，不会影响正在运行的 ROS 节点）"

# ---- 1) 只剩 _el、主文件已消失的孤儿锁文件 ----
for el in "$SHM_DIR"/fastrtps_*_el; do
    [ -e "$el" ] || continue
    base="${el%_el}"
    [ -e "$base" ] && continue          # 主文件还在，交给第 2 步
    if [ "$(holders "$el")" -gt 0 ]; then
        log "跳过（仍被占用）: $(basename "$el")"
        skipped=$((skipped + 1))
        continue
    fi
    if [ "$DRY_RUN" -eq 1 ]; then
        log "将删除孤儿锁文件: $(basename "$el")"
    else
        rm -f -- "$el" && log "已删除孤儿锁文件: $(basename "$el")"
    fi
    removed=$((removed + 1))
done

# ---- 2) 激进模式：无主的陈旧主文件 ----
if [ "$AGGRESSIVE" -eq 1 ]; then
    now=$(date +%s)
    for f in "$SHM_DIR"/fastrtps_port*; do
        [ -e "$f" ] || continue
        case "$f" in *_el) continue ;; esac
        age_h=$(( (now - $(stat -c %Y -- "$f")) / 3600 ))
        [ "$age_h" -lt "$STALE_HOURS" ] && continue
        if [ "$(holders "$f")" -gt 0 ]; then
            log "跳过（仍被占用，已 ${age_h}h）: $(basename "$f")"
            skipped=$((skipped + 1))
            continue
        fi
        if [ "$DRY_RUN" -eq 1 ]; then
            log "将删除陈旧文件（${age_h}h 无人用）: $(basename "$f")"
        else
            rm -f -- "$f" "$f_el" 2>/dev/null || true
            log "已删除陈旧文件（${age_h}h 无人用）: $(basename "$f")"
        fi
        removed=$((removed + 1))
    done
fi

log "完成：清理 $removed 个，跳过 $skipped 个被占用的"

if [ "$removed" -gt 0 ] && [ "$DRY_RUN" -eq 0 ]; then
    log ""
    log "建议重启一次定位服务，让所有参与者重建端口文件："
    log "  sudo systemctl restart manda-localization"
fi

# ---- 3) 顺带报告：是否有进程还占着别的域的 port 文件 ----
stale_daemon=$(pgrep -af 'ros2cli.daemon' | grep -v pgrep | wc -l)
if [ "$stale_daemon" -gt 0 ]; then
    log ""
    log "提示：发现 $stale_daemon 个 ros2 daemon 进程。若它们是在别的"
    log "ROS_DOMAIN_ID 下启动的，会一直占着那套 SHM 端口。可执行："
    log "  ros2 daemon stop        # 在当前 domain 下"
    log "或: pkill -f ros2cli.daemon"
fi

exit 0
