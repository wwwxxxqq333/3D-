#!/bin/bash
# ================================================================
# install_systemd.sh — 安装开机自启（需要 sudo 权限）
#
# 安装内容:
#   manda-localization.service   基础定位常驻，开机自启，异常自动重启
#   manda-navigation.service     导航按需启停，默认不随机启动
#   manda-data-retention.service 滚动清理（由 timer 触发）
#   manda-data-retention.timer   每 30 分钟检查一次
#
# 用法:
#   bash install_systemd.sh            # 安装并 enable 定位 + 清理定时器
#   bash install_systemd.sh --uninstall
# ================================================================
set -eu

UNIT_DIR="/etc/systemd/system"
# -P: 解析 symlink，--symlink-install 时也能回到 install 目录
SCRIPT_DIR="$(cd -P "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SHARE_DIR="$(cd -P "$SCRIPT_DIR/../share/manda_bringup" 2>/dev/null && pwd || true)"

# 兼容源码树直接运行
if [ -z "${SHARE_DIR:-}" ] || [ ! -d "$SHARE_DIR/systemd" ]; then
    SHARE_DIR="$(cd -P "$SCRIPT_DIR/.." && pwd)"
fi
UNIT_SRC="$SHARE_DIR/systemd"

if [ ! -d "$UNIT_SRC" ]; then
    echo "错误: 找不到 systemd 单元目录: $UNIT_SRC" >&2
    exit 1
fi

if [ "${1:-}" = "--uninstall" ]; then
    systemctl disable --now manda-data-retention.timer 2>/dev/null || true
    systemctl disable --now manda-navigation.service 2>/dev/null || true
    systemctl disable --now manda-mapping.service 2>/dev/null || true
    systemctl disable --now manda-localization.service 2>/dev/null || true
    rm -f "$UNIT_DIR"/manda-localization.service \
          "$UNIT_DIR"/manda-navigation.service \
          "$UNIT_DIR"/manda-mapping.service \
          "$UNIT_DIR"/manda-data-retention.service \
          "$UNIT_DIR"/manda-data-retention.timer
    # can0-activate.service 原本属于系统（本地创建，无 deb 包），
    # 安装时备份过旧版本，卸载时还原回去，不要留下残局。
    can_backup="$(ls -1t "$UNIT_DIR"/can0-activate.service.bak-* 2>/dev/null | head -1 || true)"
    if [ -n "${can_backup:-}" ]; then
        mv "$can_backup" "$UNIT_DIR/can0-activate.service"
        echo "已还原 can0-activate.service（来自 $can_backup）"
    else
        echo "提示: 保留幂等版 can0-activate.service（无旧版备份）"
    fi
    systemctl daemon-reload
    echo "已卸载 manda 开机自启单元"
    exit 0
fi

install -m 0644 "$UNIT_SRC/manda-localization.service" "$UNIT_DIR/"
install -m 0644 "$UNIT_SRC/manda-navigation.service" "$UNIT_DIR/"
install -m 0644 "$UNIT_SRC/manda-mapping.service" "$UNIT_DIR/"
install -m 0644 "$UNIT_SRC/manda-data-retention.service" "$UNIT_DIR/"
install -m 0644 "$UNIT_SRC/manda-data-retention.timer" "$UNIT_DIR/"

# ---- can0-activate.service ----
# 原版 ExecStart 在 can0 已 UP 时会 EBUSY 失败（oneshot 无法自愈），
# 造成 "A dependency job for manda-localization.service failed"。
# 这里安装幂等版本；第一次安装时备份原文件，便于还原。
if [ ! -f "$UNIT_SRC/can0-activate.service" ]; then
    echo "警告: 未找到 $UNIT_SRC/can0-activate.service，跳过（can0 需自行确保 UP）" >&2
else
    if [ -f "$UNIT_DIR/can0-activate.service" ] \
            && ! cmp -s "$UNIT_SRC/can0-activate.service" \
                        "$UNIT_DIR/can0-activate.service"; then
        if ! ls -1 "$UNIT_DIR"/can0-activate.service.bak-* >/dev/null 2>&1; then
            backup="$UNIT_DIR/can0-activate.service.bak-$(date +%Y%m%d-%H%M%S)"
            cp -a "$UNIT_DIR/can0-activate.service" "$backup"
            echo "已备份原 can0-activate.service -> $backup"
        fi
    fi
    install -m 0644 "$UNIT_SRC/can0-activate.service" "$UNIT_DIR/"
fi

systemctl daemon-reload
# 清掉历史 failed，避免旧的失败状态继续阻塞依赖启动
systemctl reset-failed can0-activate.service 2>/dev/null || true
systemctl enable can0-activate.service 2>/dev/null || true
systemctl enable manda-localization.service
systemctl enable manda-data-retention.timer
systemctl start manda-data-retention.timer

echo "已安装:"
echo "  systemctl start|stop|status|restart manda-localization"
echo "  systemctl start|stop|status          manda-navigation"
echo "  systemctl start|stop|status          manda-mapping   # 建图，与定位互斥"
echo "  systemctl start|status               can0-activate   # can0 幂等配置"
echo "  systemctl list-timers manda-data-retention.timer"
echo
echo "基础定位现在即可启动: sudo systemctl restart manda-localization"
