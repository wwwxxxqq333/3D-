#!/usr/bin/env bash
# 从**原入口**起 pct_scan 仿真链，然后跑 action 端到端与动态障碍用例。
#
# 只在隔离测试域（默认 77）。不启动真实底盘、不操作 systemd 生产服务。
# 用法：
#   bash tools/run_entry_e2e.sh action       # action 端到端
#   bash tools/run_entry_e2e.sh dynamic      # 同一次运行内：行驶+插入+移除+到达
set -uo pipefail

DEV=/nvme/sunrise/manda_cpy/runtime/pct_scan_dev
WS=/nvme/sunrise/manda_cpy
CASE=${1:-action}
DOMAIN=${DOMAIN:-77}
LOGDIR=${LOGDIR:-$DEV/logs/e2e_${CASE}_$(date +%H%M%S)}
mkdir -p "$LOGDIR"

SCENE=${SCENE:-free}
EXECUTOR_MODE=${EXECUTOR_MODE:-sim}
EXEC_ENABLED=${EXEC_ENABLED:-true}
TOMO=${TOMO:-/tmp/pct_scan/${SCENE}.pickle}
INSERT=${INSERT:--1}
REMOVE=${REMOVE:--1}

# colcon/ROS setup 在 nounset 下会退出
set +u
source /opt/ros/humble/setup.bash >/dev/null 2>&1
source "$WS/install/local_setup.bash" >/dev/null 2>&1
source "$DEV/ws/install/local_setup.bash" >/dev/null 2>&1
# GTSAM/OSQP 第三方库（pct_planner 依赖 libmetis-gtsam.so 等）
source "$DEV/env.sh" >/dev/null 2>&1
set -u
export ROS_DOMAIN_ID="$DOMAIN"

if [[ ! -f "$TOMO" ]]; then
  ros2 run manda_pct_scan_backend scene_tomogram --scene "$SCENE" --out "$TOMO" \
    > "$LOGDIR/tomogram.log" 2>&1 || { echo "生成 tomogram 失败"; exit 2; }
fi

# 地图组：仿真用 test_model 组（结构可用 / navigation_ready=false）
MANIFEST=${MANIFEST:-$(dirname "$TOMO")/mg_$(basename "$TOMO" .pickle).json}
if [[ ! -f "$MANIFEST" ]]; then
  ros2 run manda_pct_scan_backend map_group create --out "$MANIFEST" \
    --map-id "sim_$(basename "$TOMO" .pickle)" --tomogram "$TOMO" \
    --frame camera_init --ground-source test_model \
    --extrinsic-source test_model --notes "simulation test model" \
    > "$LOGDIR/map_group.log" 2>&1 || { echo "地图组创建失败"; exit 2; }
fi
ros2 run manda_pct_scan_backend map_group verify --manifest "$MANIFEST" \
  > "$LOGDIR/map_group_verify.log" 2>&1 || true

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
# timeout/SIGTERM 也必须清理：只 trap EXIT 时，被 timeout 打断会漏掉整棵进程树，
# 下一次运行就会出现"两个 action server 抢同一个 /pct_scan/navigate_to_pose"。
trap cleanup EXIT
trap 'cleanup; exit 143' TERM INT HUP

# 上一次运行如果没清干净，先拒绝启动（避免双 action server 污染结果）
if pgrep -f "wheeltec_nav2.launch.py navigation_backend:=pct_scan" >/dev/null 2>&1; then
  echo "检测到遗留的 pct_scan 测试栈，清理由其所属进程组负责；本次拒绝启动"
  echo "（请先结束上一次运行，或使用新的 ROS_DOMAIN_ID）"
  pgrep -a -f "wheeltec_nav2.launch.py navigation_backend:=pct_scan" | head -3
  exit 3
fi

setsid ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py \
  navigation_backend:=pct_scan ros_domain_id:="$DOMAIN" \
  executor_mode:="$EXECUTOR_MODE" execution_enabled:="$EXEC_ENABLED" \
  pct_scan_sim_scene:="$SCENE" pct_scan_tomogram:="$TOMO" \
  map_group_manifest:="$MANIFEST" \
  pct_scan_insert_sec:="$INSERT" pct_scan_remove_sec:="$REMOVE" \
  > "$LOGDIR/launch.log" 2>&1 &
echo $! > "$LPIDFILE"

echo "[e2e] case=$CASE domain=$DOMAIN scene=$SCENE 插入=$INSERT 移除=$REMOVE"
echo "[e2e] 日志 $LOGDIR"

# 等 action 出现（最多 60 s）
for i in $(seq 1 60); do
  if ros2 action list 2>/dev/null | grep -q "pct_scan/navigate_to_pose"; then
    echo "[e2e] action 就绪（等待 ${i}s）"
    break
  fi
  sleep 1
done
ros2 action list > "$LOGDIR/actions.txt" 2>/dev/null || true
ros2 node list > "$LOGDIR/nodes.txt" 2>/dev/null || true

sleep 8   # 让 SCAN/PCT/场景稳定

case "$CASE" in
  action)
    python3 "$DEV/tools/action_e2e.py" --monitor 200 2>&1 | tee "$LOGDIR/e2e.log"
    RC=${PIPESTATUS[0]}
    ;;
  dynamic)
    python3 "$DEV/tools/run_dynamic_same_run.py" --out "$LOGDIR" 2>&1 \
      | tee "$LOGDIR/e2e.log" | tail -40
    RC=${PIPESTATUS[0]}
    ;;
  *)
    echo "未知 case: $CASE"; RC=2 ;;
esac

echo
echo "=== 动作/节点清单 ==="
cat "$LOGDIR/actions.txt" 2>/dev/null
echo "--- nodes ---"
cat "$LOGDIR/nodes.txt" 2>/dev/null
echo
echo "=== 是否有人向真实底盘速度入口发布 ==="
ros2 topic info /cmd_vel 2>/dev/null | grep -E "Publisher count" || echo "(/cmd_vel 无信息)"
echo "=== 候选话题 ==="
ros2 topic info /cmd_vel_pct_scan_candidate 2>/dev/null | grep -E "Publisher count"
exit $RC
