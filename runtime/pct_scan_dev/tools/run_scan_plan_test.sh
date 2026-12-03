#!/usr/bin/env bash
# 一轮完整的 SCAN 三维规划离线验证（干净环境，可重复跑）。
#
# 严格：不含 closed_loop_controller；不发任何 Twist；ROS_DOMAIN_ID=77。
# 清理只针对本脚本 setsid 启动的进程组，不再使用无范围 pkill。
# 轨迹检查使用独立的 de Boor 求值 + 原始 bag 点云体素碰撞，不看消息条数。
set -uo pipefail

DEV=/nvme/sunrise/manda_cpy/runtime/pct_scan_dev
BAG=${BAG:-/nvme/sunrise/manda_cpy/runtime/airy_maps/lio_20261111-211625_bag}
REF=${REF:-"-0.26,0,-0.043;1.5,1.5,-0.043"}
REF_HOLD=${REF_HOLD:-30}
SECS=${SECS:-18}
RATE=${RATE:-2.0}
GROUND_HEIGHT=${GROUND_HEIGHT:--0.20}
LOGDIR=${LOGDIR:-$DEV/logs/plan_$(date +%H%M%S)}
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

echo "[plan] ROS_DOMAIN_ID=$ROS_DOMAIN_ID | bag=$BAG | rate=$RATE"
echo "[plan] ground_height=$GROUND_HEIGHT | ref=$REF"
echo "[plan] 日志: $LOGDIR"

setsid ros2 run scan_planner scan_planner_node --ros-args \
  --params-file "$DEV/src/plan_manage/config/planner.yaml" \
  -p use_sim_time:=false \
  -p fsm.navi_mode:=3 \
  -p grid_map.frame_id:=camera_init \
  -p grid_map.cloud_is_world:=true \
  -p grid_map.need_extrinsic:=false \
  -p grid_map.sensor_type:=lidar \
  -p grid_map.map_sliding_en:=true \
  -p grid_map.ground_height:=$GROUND_HEIGHT \
  -p manager.max_vel:=0.20 -p manager.max_acc:=0.20 \
  -p optimization.max_vel:=0.20 -p optimization.max_acc:=0.20 \
  -r body_pose:=body_pose -r sensor_pose:=sensor_pose \
  -r cloud:=/cloud_registered -r initial_path:=initial_path \
  > "$LOGDIR/scan_planner.log" 2>&1 &
PIDS+=($!)

setsid ros2 run manda_pct_scan_adapter lio_scan_adapter --ros-args \
  -p odom_topic:=/Odometry \
  > "$LOGDIR/adapter.log" 2>&1 &
PIDS+=($!)

sleep 4

setsid ros2 bag play "$BAG" -r "$RATE" --loop \
  --topics /cloud_registered /Odometry \
  > "$LOGDIR/bag_player.log" 2>&1 &
PIDS+=($!)

sleep 6

setsid python3 "$DEV/tests/publish_ref_path.py" camera_init "$REF" "$REF_HOLD" \
  > "$LOGDIR/refpath.log" 2>&1 &
PIDS+=($!)

sleep 3

echo
echo "########## 阶段 A：占据栅格是否真的接收并更新点云 ##########"
python3 "$DEV/tests/monitor_scan_occupancy.py" 10 2>&1 | tee "$LOGDIR/monitor_occ.log" | tail -10
OCC_RC=${PIPESTATUS[0]}

echo
echo "########## 阶段 B：点云—位姿时间同步 ##########"
grep -E "cloud-pose sync|drop cloud" "$LOGDIR/scan_planner.log" | tail -4
echo "  （应有 |dt| 很小的记录；无同步记录 = INCOMPLETE）"

echo
echo "########## 阶段 C：独立全轨迹检查（de Boor + 原始 bag 体素）##########"
python3 "$DEV/tests/check_bspline_traj.py" \
  --secs "$SECS" --bag "$BAG" --expect allow_reject \
  --params "$DEV/src/plan_manage/config/planner.yaml" \
  --rmin 0.50 --vmax 0.20 --amax 0.20 --ds 0.01 \
  --out "$LOGDIR/check.json" 2>&1 | tee "$LOGDIR/check.log" | tail -35
CHK_RC=${PIPESTATUS[0]}

echo
echo "########## 关键告警（QoS / sensor_pose / 时间同步）##########"
grep -iE "incompatible QoS|no sensor_pose|drop cloud|Failed to initialize|FATAL" \
  "$LOGDIR/scan_planner.log" "$LOGDIR/adapter.log" 2>/dev/null | head -8
echo "  （无输出 = 无此问题）"

echo
echo "########## SCAN 规划日志摘要 ##########"
grep -iE "\[FSM\]|reference|Unable|A\*|Failed|replan|traj|EMERGENCY" \
  "$LOGDIR/scan_planner.log" 2>/dev/null | tail -14

echo
echo "[plan] 阶段 A exit=$OCC_RC  阶段 C exit=$CHK_RC"
echo "[plan] 日志目录: $LOGDIR"
[[ $OCC_RC -eq 0 && $CHK_RC -eq 0 ]] && exit 0 || exit 1
