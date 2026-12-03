#!/usr/bin/env bash
# 故障注入场景驱动：起一条最小链路（SCAN + adapter + scene + 后端 + tracker），
# 然后由 run_fault_injection.py 逐个注入故障并取证。
set -uo pipefail

DEV=/nvme/sunrise/manda_cpy/runtime/pct_scan_dev
LOGDIR=${LOGDIR:-$DEV/logs/fault_$(date +%H%M%S)}
mkdir -p "$LOGDIR"

source "$DEV/env.sh" >/dev/null 2>&1
set +u
source /nvme/sunrise/manda_cpy/install/local_setup.bash >/dev/null 2>&1
set -u

PIDS=()
cleanup() {
  for p in "${PIDS[@]:-}"; do [[ -n "${p:-}" ]] && kill -TERM -- "-$p" 2>/dev/null; done
  sleep 1
  for p in "${PIDS[@]:-}"; do [[ -n "${p:-}" ]] && kill -KILL -- "-$p" 2>/dev/null; done
  PIDS=()
}
trap cleanup EXIT

setsid ros2 run scan_planner scan_planner_node --ros-args \
  --params-file "$DEV/src/plan_manage/config/planner.yaml" \
  -p use_sim_time:=false -p fsm.navi_mode:=3 \
  -p grid_map.frame_id:=camera_init \
  -p grid_map.cloud_is_world:=true -p grid_map.need_extrinsic:=false \
  -p grid_map.sensor_type:=lidar -p grid_map.map_sliding_en:=true \
  -p grid_map.ground_height:=-0.20 \
  -p manager.max_vel:=0.20 -p manager.max_acc:=0.20 \
  -p optimization.max_vel:=0.20 -p optimization.max_acc:=0.20 \
  -r body_pose:=body_pose -r sensor_pose:=sensor_pose \
  -r cloud:=/cloud_registered -r initial_path:=initial_path \
  > "$LOGDIR/scan.log" 2>&1 &
PIDS+=($!)

setsid ros2 run manda_pct_scan_adapter lio_scan_adapter --ros-args \
  -p odom_topic:=/Odometry > "$LOGDIR/adapter.log" 2>&1 &
PIDS+=($!)

setsid python3 "$DEV/tests/synthetic_scene_pub.py" free 90 camera_init \
  > "$LOGDIR/scene.log" 2>&1 &
PIDS+=($!)

setsid ros2 run manda_pct_scan_backend sim_chassis --ros-args \
  -p cmd_vel_topic:=/cmd_vel_pct_scan_candidate -p odom_topic:=/sim/odom \
  > "$LOGDIR/sim_chassis.log" 2>&1 &
PIDS+=($!)

setsid ros2 run manda_pct_scan_backend wheel_tracker --ros-args \
  -p odom_topic:=/sim/odom -p cmd_vel_topic:=/cmd_vel_pct_scan_candidate \
  -p enable_output:=true > "$LOGDIR/tracker.log" 2>&1 &
PIDS+=($!)

sleep 3
setsid ros2 run manda_pct_scan_backend pct_scan_backend --ros-args \
  -p execution_enabled:=false -p executor_mode:=none \
  -p map_group_manifest:=\"\" \
  > "$LOGDIR/backend.log" 2>&1 &
PIDS+=($!)

sleep 8
echo "[fault] 链路已起，开始注入（日志 $LOGDIR）"
python3 "$DEV/tools/run_fault_injection.py" --out "$LOGDIR/fault.json" 2>&1 \
  | tee "$LOGDIR/fault.log" | tail -20
RC=${PIPESTATUS[0]}

echo
echo "=== 后端状态变化（最后 6 条）==="
grep -oE "planning=[A-Z_]+;execution=[A-Z_]+" "$LOGDIR/backend.log" | tail -6
echo "=== 跟踪器停车原因 ==="
grep -E "停车" "$LOGDIR/tracker.log" | tail -5
exit $RC
