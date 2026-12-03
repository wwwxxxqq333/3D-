#!/bin/bash
# ================================================================
# prune_old_data.sh — 滚动清理，保持数据目录"动态平衡"
#
# 只处理本工程约定命名的文件，不碰任务航点主文件、不碰位姿当前记录：
#
#   1) waypoints/backups/current_position_*.json  仅保留最新 KEEP_BACKUPS 份
#   2) waypoints/*.json.tmp                       删除超过 1 小时的残留临时文件
#   3) runtime/pose_memory/.pose-memory-*.tmp     删除超过 1 小时的残留临时文件
#   4) runtime/pose_memory/pose_snapshot_*.json   删除超过 1 天的旧快照
#   5) ~/.ros/log 下超过 KEEP_LOG_DAYS 天的目录   删除
#
# 不删除：
#   - waypoints/current_position.json（任务航点主文件）
#   - runtime/pose_memory/last_pose.json 与 last_pose.backup.json
#
# 环境变量:
#   KEEP_BACKUPS=20    保留的航点备份份数
#   KEEP_LOG_DAYS=7    保留的 ROS 日志天数
#   DRY_RUN=1          只打印将删除的内容
# ================================================================
set -u

WORKSPACE="${WORKSPACE:-/nvme/sunrise/manda_cpy}"
KEEP_BACKUPS="${KEEP_BACKUPS:-20}"
KEEP_LOG_DAYS="${KEEP_LOG_DAYS:-7}"
DRY_RUN="${DRY_RUN:-0}"

WP_DIR="$WORKSPACE/src/waypoint_action_publisher/waypoints"
BACKUP_DIR="$WP_DIR/backups"
POSE_DIR="$WORKSPACE/runtime/pose_memory"
ROS_LOG_DIR="${HOME:-/home/sunrise}/.ros/log"

removed=0
failed=0

log() {
    printf '[prune] %s\n' "$*"
}

remove_file() {
    local path="$1"
    if [ "$DRY_RUN" = "1" ]; then
        log "将删除: $path"
        return
    fi
    if rm -f -- "$path" 2>/dev/null; then
        log "已删除: $path"
        removed=$((removed + 1))
    else
        log "删除失败: $path"
        failed=$((failed + 1))
    fi
}

remove_dir() {
    local path="$1"
    if [ "$DRY_RUN" = "1" ]; then
        log "将删除目录: $path"
        return
    fi
    if rm -rf -- "$path" 2>/dev/null; then
        log "已删除目录: $path"
        removed=$((removed + 1))
    else
        log "删除目录失败: $path"
        failed=$((failed + 1))
    fi
}

# ---- 1) 航点备份：滚动保留最新 N 份 ----
if [ -d "$BACKUP_DIR" ]; then
    mapfile -t backups < <(ls -1t "$BACKUP_DIR"/current_position_*.json 2>/dev/null || true)
    total="${#backups[@]}"
    if [ "$total" -gt "$KEEP_BACKUPS" ]; then
        log "航点备份 $total 份，超过保留上限 $KEEP_BACKUPS，清理 $((total - KEEP_BACKUPS)) 份"
        for path in "${backups[@]:$KEEP_BACKUPS}"; do
            remove_file "$path"
        done
    fi
fi

# ---- 2) 航点临时文件 ----
if [ -d "$WP_DIR" ]; then
    while IFS= read -r -d '' path; do
        remove_file "$path"
    done < <(find "$WP_DIR" -maxdepth 1 -type f -name '*.json.tmp' -mmin +60 -print0 2>/dev/null)
fi

# ---- 3) pose_memory 残留临时文件 ----
if [ -d "$POSE_DIR" ]; then
    while IFS= read -r -d '' path; do
        remove_file "$path"
    done < <(find "$POSE_DIR" -maxdepth 1 -type f -name '.pose-memory-*.tmp' -mmin +60 -print0 2>/dev/null)

    # ---- 4) pose_memory 旧快照（正常版本不生成，仅清历史遗留）----
    while IFS= read -r -d '' path; do
        remove_file "$path"
    done < <(find "$POSE_DIR" -maxdepth 1 -type f -name 'pose_snapshot_*.json' -mmin +1440 -print0 2>/dev/null)
fi

# ---- 5) ROS 日志目录 ----
if [ -d "$ROS_LOG_DIR" ]; then
    while IFS= read -r -d '' path; do
        remove_dir "$path"
    done < <(find "$ROS_LOG_DIR" -maxdepth 1 -mindepth 1 -type d -mtime +"$KEEP_LOG_DAYS" -print0 2>/dev/null)
fi

log "完成：删除 $removed 项，失败 $failed 项（KEEP_BACKUPS=$KEEP_BACKUPS, KEEP_LOG_DAYS=$KEEP_LOG_DAYS）"
exit 0
