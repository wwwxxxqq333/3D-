#!/usr/bin/env bash
# 真机"只规划、不发速度"路径验证（阶段 A）。
#
# 用**原入口** wheeltec_nav2.launch.py 起 pct_scan 分支，但：
#   · executor_mode=none（后端绝不接受目标、绝不签发许可）
#   · execution_enabled=false
#   · 不起 sim_scene / sim_chassis / wheel_tracker（生产分支本来就不起）
#   · 不设 pct_scan_sim_scene
# 然后跑 pct_scan_preflight，逐项打印 PASS/FAIL。
#
# 安全边界：只读。不申请运动执行权、不发布任何速度。
# 清理只操作本脚本 setsid 启动的进程组（不使用无范围 pkill）。
set -uo pipefail
DEV=/nvme/sunrise/manda_cpy/runtime/pct_scan_dev
WS=/nvme/sunrise/manda_cpy
DOMAIN=${DOMAIN:-77}
TOMO=${TOMO:-/tmp/pct_scan/free.pickle}
MANIFEST=${MANIFEST:-/tmp/pct_scan/mg_free.json}
LOGDIR=${LOGDIR:-$DEV/logs/static_preview_$(date +%H%M%S)}
mkdir -p "$LOGDIR"

if pgrep -f "wheeltec_nav2.launch.py navigation_backend:=pct_scan" >/dev/null 2>&1; then
  echo "检测到遗留的 pct_scan 栈，本次拒绝启动（请先结束上一次运行）"
  pgrep -a -f "wheeltec_nav2.launch.py navigation_backend:=pct_scan" | head -3
  exit 3
fi

set +u
source /opt/ros/humble/setup.bash >/dev/null 2>&1
source "$WS/install/local_setup.bash" >/dev/null 2>&1
source "$DEV/ws/install/local_setup.bash" >/dev/null 2>&1
source "$DEV/env.sh" >/dev/null 2>&1
set -u
export ROS_DOMAIN_ID="$DOMAIN"

[[ -f "$TOMO" ]] || { echo "缺少 tomogram: $TOMO"; exit 2; }
[[ -f "$MANIFEST" ]] || { echo "缺少地图组: $MANIFEST"; exit 2; }

LPIDFILE="$LOGDIR/launch.pid"
cleanup() {
  if [[ -f "$LPIDFILE" ]]; then
    local p; p=$(cat "$LPIDFILE")
    kill -TERM -- "-$p" 2>/dev/null
    sleep 3
    kill -KILL -- "-$p" 2>/dev/null
    rm -f "$LPIDFILE"
  fi
}
trap cleanup EXIT
trap 'cleanup; exit 143' TERM INT HUP

setsid ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py \
  navigation_backend:=pct_scan ros_domain_id:="$DOMAIN" \
  executor_mode:=none execution_enabled:=false \
  pct_scan_tomogram:="$TOMO" map_group_manifest:="$MANIFEST" \
  > "$LOGDIR/launch.log" 2>&1 &
echo $! > "$LPIDFILE"

echo "[static-preview] domain=$DOMAIN executor_mode=none 日志=$LOGDIR"
echo "[static-preview] 注意：若用 test_model 地图（navigation_ready=false），"
echo "                 P8 会 FAIL、PCT 会拒绝加载该 tomogram（这是**正确**的安全门）。"
echo "                 只有实测地面 + navigation_ready=true 的地图组才能让 P6/P8 通过。"
sleep 25

ros2 run manda_pct_scan_backend pct_scan_preflight --ros-args \
  -p expect_domain:="$DOMAIN" -p sample_sec:=8.0 \
  -p map_group_manifest:="$MANIFEST" 2>&1 | tee "$LOGDIR/preflight.log"
RC=${PIPESTATUS[0]}

echo
echo "=== 关键断言：不允许任何速度发布者 ==="
# 话题**不存在**时 ros2 topic info 只输出告警，取不到 "Publisher count"。
# 在本阶段"没有发布者"与"没有该话题"安全含义相同（都发不出速度），
# 因此空结果一律按 0 处理。
count_pub() {
  local out
  out=$(ros2 topic info "$1" 2>/dev/null | awk '/Publisher count/{print $3}' | tr -d '[:space:]')
  echo "${out:-0}"
}
pub_cmd=$(count_pub /cmd_vel)
pub_cand=$(count_pub /cmd_vel_pct_scan_candidate)
echo "  /cmd_vel 发布者 = $pub_cmd"
echo "  /cmd_vel_pct_scan_candidate 发布者 = $pub_cand"
if [[ "$pub_cmd" -eq 0 && "$pub_cand" -eq 0 ]]; then
  echo "  结论：本路径确实不发任何速度（PASS）"
else
  echo "  结论：出现速度发布者，禁止用于真机（FAIL）"
  RC=1
fi

echo
echo "=== 域内节点 ==="
ros2 node list 2>/dev/null | sort | sed 's/^/  /'
echo "日志目录: $LOGDIR"
exit $RC
