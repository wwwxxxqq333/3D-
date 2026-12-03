#!/usr/bin/env bash
# 运行中插入/移除障碍 → 轨迹是否随之改变。
#
# 时序：0~12 s 无障碍（基线）→ 12~30 s 障碍存在 → 30 s 后移除。
# 严格：不发 Twist；domain 77；只清理本脚本 setsid 启动的进程组。
set -uo pipefail

DEV=/nvme/sunrise/manda_cpy/runtime/pct_scan_dev
HOLD=${HOLD:-46}
INSERT=${INSERT:-12}
REMOVE=${REMOVE:-30}
LOGDIR=${LOGDIR:-$DEV/logs/dyn_$(date +%H%M%S)}
mkdir -p "$LOGDIR"

# shellcheck disable=SC1091
source "$DEV/env.sh" >/dev/null 2>&1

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

sleep 3
setsid python3 "$DEV/tests/dynamic_scene_pub.py" \
  --hold "$HOLD" --insert "$INSERT" --remove "$REMOVE" \
  > "$LOGDIR/scene.log" 2>&1 &
PIDS+=($!)

sleep 4
setsid python3 "$DEV/tests/publish_ref_path.py" camera_init \
  "0.00,0,-0.043;2.60,0,-0.043" "$HOLD" > "$LOGDIR/refpath.log" 2>&1 &
PIDS+=($!)

sleep 3
echo "[dyn] 障碍时序：0~${INSERT}s 无 → ${INSERT}~${REMOVE}s 有 → ${REMOVE}s 后移除"
python3 "$DEV/tools/run_dynamic_obstacle_test.py" --secs "$((HOLD - 10))" \
  --out "$LOGDIR" 2>&1 | tee "$LOGDIR/probe.log" | tail -40
RC=${PIPESTATUS[0]}

echo
echo "=== 障碍状态切换（场景发布器视角）==="
grep -E "障碍 (PRESENT|ABSENT)" "$LOGDIR/scene.log" | tail -4
echo "=== SCAN 是否因障碍重规划/拒绝 ==="
grep -cE "Reference path accepted" "$LOGDIR/scan.log"
grep -cE "Unable to generate global trajectory|A-star error|\[sweep\] collision" \
  "$LOGDIR/scan.log"
echo "  （上行=接受次数；下行=拒绝次数）"
exit $RC
