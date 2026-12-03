#!/bin/bash
# ================================================================
# backup_map.sh — 保存地图后自动做一份带时间戳的备份
#
# 为什么需要
# ==========
# 2026-10-20 / 10-21 两次事故：刚建好并保存的 WHEELTEC.yaml / .pgm
# 在工作区里被意外删除（git status 显示 D），新地图彻底丢失，只能重跑建图。
# 地图文件本身是 git 跟踪文件，任何 git checkout/restore/clean 或误删操作
# 都可能把它带走，所以保存后必须立刻在**不受 git 管理**的目录留一份副本。
#
# 用法:
#   bash backup_map.sh /abs/path/WHEELTEC
#   （即传 map_saver_cli -f 的同一个前缀，不带扩展名）
#
# 产物:
#   runtime/maps/WHEELTEC_20261021-123700.yaml
#   runtime/maps/WHEELTEC_20261021-123700.pgm
#   其中 yaml 的 image 字段已改写为对应 pgm 的文件名，可直接用 map:= 加载。
# ================================================================
set -u

WORKSPACE="${WORKSPACE:-/nvme/sunrise/manda_cpy}"
DEST_DIR="${DEST_DIR:-$WORKSPACE/runtime/maps}"
KEEP="${KEEP:-10}"

SRC_PREFIX="${1:-}"
if [ -z "$SRC_PREFIX" ]; then
    echo "[backup_map] 用法: $0 /abs/path/WHEELTEC（不含扩展名）" >&2
    exit 2
fi
SRC_YAML="${SRC_PREFIX}.yaml"
SRC_PGM="${SRC_PREFIX}.pgm"

if [ ! -f "$SRC_YAML" ] || [ ! -f "$SRC_PGM" ]; then
    echo "[backup_map] 跳过：$SRC_YAML 或 $SRC_PGM 不存在" >&2
    exit 1
fi

mkdir -p "$DEST_DIR" || exit 1

BASE="$(basename "$SRC_PREFIX")"
STAMP="$(date +%Y%m%d-%H%M%S)"
DEST_BASE="$DEST_DIR/${BASE}_${STAMP}"

cp -f "$SRC_PGM" "${DEST_BASE}.pgm" || exit 1

# 改写 image 字段，保证备份 yaml 指向自己的 pgm（而不是原目录的）
sed -E "s#^([[:space:]]*image[[:space:]]*:).*#\1 ${BASE}_${STAMP}.pgm#" \
    "$SRC_YAML" > "${DEST_BASE}.yaml" || exit 1

echo "[backup_map] 已备份 -> ${DEST_BASE}.yaml / .pgm"

# 只保留最新 $KEEP 份（按时间戳命名的 yaml 计数）
LATEST_KEEP="$(ls -1t "$DEST_DIR"/${BASE}_*.yaml 2>/dev/null | tail -n +$((KEEP + 1)))"
if [ -n "$LATEST_KEEP" ]; then
    echo "$LATEST_KEEP" | while read -r old; do
        [ -z "$old" ] && continue
        rm -f -- "$old" "${old%.yaml}.pgm"
        echo "[backup_map] 清理旧备份: $(basename "$old")"
    done
fi

exit 0
