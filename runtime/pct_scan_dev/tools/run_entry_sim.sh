#!/usr/bin/env bash
# 从**原入口**启动 pct_scan 分支（隔离测试域 77），取节点与接口证据。
set -uo pipefail
LOG=${LOG:-/tmp/entry_run}
rm -rf "$LOG"; mkdir -p "$LOG"

# colcon / ROS 的 setup 脚本在 nounset 下会因未定义变量直接退出，全部在 set +u 中 source
set +u
source /opt/ros/humble/setup.bash >/dev/null 2>&1
source /nvme/sunrise/manda_cpy/install/local_setup.bash >/dev/null 2>&1
source /nvme/sunrise/manda_cpy/runtime/pct_scan_dev/ws/install/local_setup.bash >/dev/null 2>&1
set -u

export ROS_DOMAIN_ID=77
export ROS_LOCALHOST_ONLY=0

setsid ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py \
  navigation_backend:=pct_scan ros_domain_id:=77 \
  executor_mode:="${EXECUTOR_MODE:-sim}" \
  execution_enabled:="${EXEC_ENABLED:-true}" \
  pct_scan_sim_scene:="${SCENE:-free}" \
  pct_scan_tomogram:="${TOMO:-/tmp/pct_scan/free.pickle}" \
  pct_scan_insert_sec:="${INSERT:--1}" \
  pct_scan_remove_sec:="${REMOVE:--1}" \
  > "$LOG/launch.log" 2>&1 &
LPID=$!

sleep "${WAIT:-25}"

echo "=== 启动日志（前 30 行）==="
sed -n '1,30p' "$LOG/launch.log"

echo
echo "=== 域内节点 ==="
timeout 15 ros2 node list 2>/dev/null | sort | tee "$LOG/nodes.txt"

echo
echo "=== /navigate_to_pose 相关服务 ==="
timeout 20 ros2 service list 2>/dev/null > "$LOG/all_services.txt"
grep navigate_to_pose "$LOG/all_services.txt" > "$LOG/services.txt" || true
[ -s "$LOG/services.txt" ] || echo "(无 navigate_to_pose 服务)"
echo "计数: $(wc -l < "$LOG/services.txt" 2>/dev/null || echo 0)"

echo
echo "=== 是否启动了四足闭环控制器 / Nav2 控制器 ==="
echo "closed_loop_controller: $(grep -c closed_loop_controller "$LOG/launch.log")"
echo "controller_server:      $(grep -c controller_server "$LOG/launch.log")"
echo "bt_navigator:           $(grep -c bt_navigator "$LOG/launch.log")"

echo
echo "=== 域确认 ==="
grep -m3 -E "ROS_DOMAIN_ID|隔离测试域" "$LOG/launch.log"

kill -TERM -- "-$LPID" 2>/dev/null
sleep 3
kill -KILL -- "-$LPID" 2>/dev/null
echo
echo "已停止（日志 $LOG）"
