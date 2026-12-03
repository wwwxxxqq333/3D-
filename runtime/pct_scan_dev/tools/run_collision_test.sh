#!/usr/bin/env bash
# 行为级三维碰撞测试：合成点云 + 参考路线 → 独立几何检查 SCAN 的完整 Bspline。
#
# 严格：
#   · 不含 closed_loop_controller；不发任何 Twist；ROS_DOMAIN_ID=77
#   · 只清理本脚本用 setsid 启动的进程组，不用无范围 pkill
#   · 不再用 50 Hz 重发位姿伪造同步（SCAN 按点云时间戳匹配）
set -uo pipefail

DEV=/nvme/sunrise/manda_cpy/runtime/pct_scan_dev
REF=${REF:-"0.00,0,-0.043;2.60,0,-0.043"}
SCENE_HOLD=${SCENE_HOLD:-38}
MON_SECS=${MON_SECS:-18}
LOGDIR=${LOGDIR:-$DEV/logs/coll_$(date +%H%M%S)}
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

expect_for() {
  case "$1" in
    free|high_h120) echo must_pass ;;
    blocked)        echo must_reject ;;
    *)              echo allow_reject ;;
  esac
}

run_one() {
  local scene="$1"
  local out="$LOGDIR/$scene"
  local expect
  expect=$(expect_for "$scene")
  mkdir -p "$out"
  PIDS=()

  setsid ros2 run scan_planner scan_planner_node --ros-args \
    --params-file "$DEV/src/plan_manage/config/planner.yaml" \
    -p use_sim_time:=false -p fsm.navi_mode:=3 \
    -p grid_map.frame_id:=camera_init \
    -p grid_map.cloud_is_world:=true \
    -p grid_map.need_extrinsic:=false \
    -p grid_map.sensor_type:=lidar \
    -p grid_map.map_sliding_en:=true \
    -p grid_map.ground_height:=-0.20 \
    -p manager.max_vel:=0.20 -p manager.max_acc:=0.20 \
    -p optimization.max_vel:=0.20 -p optimization.max_acc:=0.20 \
    -r body_pose:=body_pose -r sensor_pose:=sensor_pose \
    -r cloud:=/cloud_registered -r initial_path:=initial_path \
    > "$out/scan.log" 2>&1 &
  PIDS+=($!)

  setsid ros2 run manda_pct_scan_adapter lio_scan_adapter --ros-args \
    -p odom_topic:=/Odometry \
    > "$out/adapter.log" 2>&1 &
  PIDS+=($!)

  sleep 3

  setsid python3 "$DEV/tests/synthetic_scene_pub.py" "$scene" "$SCENE_HOLD" camera_init \
    > "$out/scene.log" 2>&1 &
  PIDS+=($!)

  sleep 4

  setsid python3 "$DEV/tests/publish_ref_path.py" camera_init "$REF" 30 \
    > "$out/refpath.log" 2>&1 &
  PIDS+=($!)

  sleep 3

  python3 "$DEV/tests/check_bspline_traj.py" \
    --secs "$MON_SECS" --scene "$scene" --expect "$expect" \
    --params "$DEV/src/plan_manage/config/planner.yaml" \
    --rmin 0.50 --vmax 0.20 --amax 0.20 --ds 0.01 \
    --out "$out/check.json" 2>&1 | tee "$out/check.log" | tail -30
  local rc=${PIPESTATUS[0]}

  cleanup
  echo "----- 场景 $scene : expect=$expect check_rc=$rc -----"
  grep -E "场景|点云" "$out/scene.log" 2>/dev/null | head -2
  grep -iE "Unable|A\*|Failed|collision|EMERGENCY|Reference path" \
    "$out/scan.log" 2>/dev/null | head -5
  echo
  return $rc
}

echo "[coll] ROS_DOMAIN_ID=$ROS_DOMAIN_ID | ref=$REF"
echo "[coll] 足迹/高度参数来自 $DEV/src/plan_manage/config/planner.yaml"
echo "[coll] 日志: $LOGDIR"
echo

TOTAL=0
FAILED=0
declare -A RESULT
SCENE_LIST=${SCENES:-"free low_h010 hover_h035 high_h120 corner blocked"}
for s in $SCENE_LIST; do
  run_one "$s"
  rc=$?
  TOTAL=$((TOTAL + 1))
  if [[ $rc -eq 0 ]]; then RESULT[$s]=PASS
  elif [[ $rc -eq 2 ]]; then RESULT[$s]=INCOMPLETE
  else RESULT[$s]=FAIL; FAILED=$((FAILED + 1))
  fi
done

echo "================ 逐场景结论 ================"
for s in $SCENE_LIST; do
  printf '  %-12s %s\n' "$s" "${RESULT[$s]}"
done
echo "  （FAILED=$FAILED / $TOTAL；逐场景日志见 $LOGDIR/<scene>/）"
[[ $FAILED -eq 0 ]] && exit 0 || exit 1
