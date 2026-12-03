#!/usr/bin/env bash
# 离线运行 SCAN（不含 closed_loop_controller），用现有 bag 回放喂实时点云。
# 严格：不启动任何底盘/驱动节点；不向 /cmd_vel 发任何东西；独立 ROS_DOMAIN_ID。
#
# 可调（环境变量）：SECS RATE GROUND_HEIGHT MAP_SIZE_Z LOCAL_RANGE_Z BAG LOGDIR
set -uo pipefail

DEV=/nvme/sunrise/manda_cpy/runtime/pct_scan_dev
BAG=${BAG:-/nvme/sunrise/manda_cpy/runtime/airy_maps/lio_20261111-211625_bag}
SECS=${SECS:-30}
RATE=${RATE:-2.0}
GROUND_HEIGHT=${GROUND_HEIGHT:--0.20}
MAP_SIZE_Z=${MAP_SIZE_Z:-5.0}
LOCAL_RANGE_Z=${LOCAL_RANGE_Z:-2.5}
LOGDIR=${LOGDIR:-$DEV/logs/run_$(date +%H%M%S)}
mkdir -p "$LOGDIR"

# shellcheck disable=SC1091
source "$DEV/env.sh" >/dev/null 2>&1
echo "[run] ROS_DOMAIN_ID=$ROS_DOMAIN_ID (生产=42)"
echo "[run] bag=$BAG rate=$RATE 监控 ${SECS}s"
echo "[run] ground_height=$GROUND_HEIGHT map_size_z=$MAP_SIZE_Z local_range_z=$LOCAL_RANGE_Z"
echo "[run] 日志: $LOGDIR"

PIDS=()
cleanup() {
  for p in "${PIDS[@]:-}"; do [[ -n "${p:-}" ]] && kill "$p" 2>/dev/null; done
  sleep 1
  for p in "${PIDS[@]:-}"; do [[ -n "${p:-}" ]] && kill -9 "$p" 2>/dev/null; done
  wait 2>/dev/null
}
trap cleanup EXIT

# 1) SCAN 主节点（只有它，没有 closed_loop_controller）
ros2 run scan_planner scan_planner_node --ros-args \
  --params-file "$DEV/src/plan_manage/config/planner.yaml" \
  -p use_sim_time:=false \
  -p fsm.navi_mode:=3 \
  -p grid_map.frame_id:=camera_init \
  -p grid_map.cloud_is_world:=true \
  -p grid_map.need_extrinsic:=false \
  -p grid_map.sensor_type:=lidar \
  -p grid_map.map_sliding_en:=true \
  -p grid_map.ground_height:=$GROUND_HEIGHT \
  -p grid_map.sliding_map_size_z:=$MAP_SIZE_Z \
  -p grid_map.local_update_range_z:=$LOCAL_RANGE_Z \
  -p manager.max_vel:=0.20 -p manager.max_acc:=0.20 \
  -p optimization.max_vel:=0.20 -p optimization.max_acc:=0.20 \
  -r body_pose:=body_pose -r sensor_pose:=sensor_pose \
  -r cloud:=/cloud_registered -r initial_path:=initial_path \
  > "$LOGDIR/scan_planner.log" 2>&1 &
PIDS+=($!)

# 2) 数据适配节点（/Odometry → body_pose/sensor_pose）
ros2 run manda_pct_scan_adapter lio_scan_adapter --ros-args \
  -p odom_topic:=/Odometry \
  -p extrinsic_status:=nominal_urdf \
  -p republish_rate_hz:=50.0 \
  > "$LOGDIR/adapter.log" 2>&1 &
PIDS+=($!)

sleep 3

# 3) bag 回放（只放需要的两个话题）
ros2 bag play "$BAG" -r "$RATE" \
  --topics /cloud_registered /Odometry \
  > "$LOGDIR/bag_player.log" 2>&1 &
PIDS+=($!)

sleep 2

# 4) 监控占据栅格是否真的在更新
python3 "$DEV/tests/monitor_scan_occupancy.py" "$SECS" 2>&1 | tee "$LOGDIR/monitor.log"
MON_RC=${PIPESTATUS[0]}

echo
echo "[run] monitor exit=$MON_RC"
echo "[run] 关键警告（应为空）："
grep -iE "no sensor_pose|incompatible QoS|Failed to initialize|FATAL" \
  "$LOGDIR/scan_planner.log" "$LOGDIR/adapter.log" 2>/dev/null | head -8
echo "  （以上无输出 = 无此问题）"
echo
echo "[run] 日志目录: $LOGDIR"

exit $MON_RC
