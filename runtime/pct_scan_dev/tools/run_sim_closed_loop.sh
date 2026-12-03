#!/usr/bin/env bash
# 仿真执行闭环：PCT 路线 → SCAN 轨迹 → 轮式跟踪 → 仿真底盘 → 位姿反馈 → 到达
#
# 严格隔离：
#   · 候选速度只走 /cmd_vel_pct_scan_candidate，**不接**真实底盘 /cmd_vel
#   · 仿真底盘只发 /sim/odom，不发 /odom_combined
#   · 不含 closed_loop_controller；domain 77；只清理本脚本的进程组
set -uo pipefail

DEV=/nvme/sunrise/manda_cpy/runtime/pct_scan_dev
SCENE=${SCENE:-corner}
START=${START:-"0,0,-0.043"}
GOAL=${GOAL:-"2.6,0,-0.043"}
MON_SECS=${MON_SECS:-55}
TOMO=${TOMO:-/tmp/pct_chain/$SCENE.pickle}
LOGDIR=${LOGDIR:-$DEV/logs/simloop_$(date +%H%M%S)}
mkdir -p "$LOGDIR"

# shellcheck disable=SC1091
# 注意：colcon 生成的 setup 脚本在 `set -u` 下会因未定义变量直接退出，
# 因此 source 期间临时关闭 nounset。
# env.sh 自身以 `set -u` 结尾，所以必须在它之后再关 nounset
source "$DEV/env.sh" >/dev/null 2>&1
set +u
source /nvme/sunrise/manda_cpy/install/local_setup.bash >/dev/null 2>&1
set -u

if [[ ! -f "$TOMO" ]]; then
  python3 "$DEV/tools/scene_to_tomogram.py" --scene "$SCENE" --out "$TOMO" \
    --ground-z -0.043 > "$LOGDIR/tomogram.log" 2>&1 || exit 2
fi

PIDS=()
cleanup() {
  for p in "${PIDS[@]:-}"; do [[ -n "${p:-}" ]] && kill -TERM -- "-$p" 2>/dev/null; done
  sleep 1
  for p in "${PIDS[@]:-}"; do [[ -n "${p:-}" ]] && kill -KILL -- "-$p" 2>/dev/null; done
  PIDS=()
}
trap cleanup EXIT

echo "[sim] scene=$SCENE start=$START goal=$GOAL"
echo "[sim] 日志: $LOGDIR"

# 1) SCAN 规划器（open_loop：不启动四足控制器）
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

# 2) 适配层（LIO→SCAN）
setsid ros2 run manda_pct_scan_adapter lio_scan_adapter --ros-args \
  -p odom_topic:=/Odometry > "$LOGDIR/adapter.log" 2>&1 &
PIDS+=($!)

# 3) 合成场景（点云 + 位姿）
setsid python3 "$DEV/tests/synthetic_scene_pub.py" "$SCENE" 70 camera_init \
  > "$LOGDIR/scene.log" 2>&1 &
PIDS+=($!)

# 4) 仿真底盘：订阅候选速度，发布 /sim/odom
setsid ros2 run manda_pct_scan_backend sim_chassis --ros-args \
  -p cmd_vel_topic:=/cmd_vel_pct_scan_candidate \
  -p odom_topic:=/sim/odom \
  -p init_xyz:="[0.0,0.0,-0.042]" \
  > "$LOGDIR/sim_chassis.log" 2>&1 &
PIDS+=($!)

# 5) 轮式跟踪器：读 /sim/odom 做反馈，写候选速度
setsid ros2 run manda_pct_scan_backend wheel_tracker --ros-args \
  -p cmd_vel_topic:=/cmd_vel_pct_scan_candidate \
  -p odom_topic:=/sim/odom \
  -p enable_output:=true \
  -p v_max:=0.20 -p wz_max:=0.40 -p r_min:=0.50 \
  > "$LOGDIR/tracker.log" 2>&1 &
PIDS+=($!)

sleep 4

# 6) PCT 规划器
setsid ros2 run pct_planner planner_node --ros-args \
  -p rsg_root:="$DEV" -p scene_name:=Plaza \
  -p tomogram_path:="$TOMO" -p frame_id:=camera_init \
  -p optimize_path:=false -p publish_tomogram:=false \
  -p enable_interactive_markers:=false -p snap_search_radius_cells:=1 \
  > "$LOGDIR/pct.log" 2>&1 &
PIDS+=($!)

sleep 5

# 7) 闭环观测器（同时发起点/终点）
setsid python3 "$DEV/tests/publish_pct_endpoints.py" camera_init "$START" "$GOAL" 45 \
  > "$LOGDIR/endpoints.log" 2>&1 &
PIDS+=($!)

# 轨迹有效 → 允许跟踪（模拟后端在校验通过后置位）
sleep 12
setsid bash -c "ros2 topic pub --once /traj_valid std_msgs/msg/Bool '{data: true}'" \
  > "$LOGDIR/traj_valid.log" 2>&1 &
# 等一会儿再置位（给 SCAN 出轨迹的时间）
PIDS+=($!)

sleep 2
echo "[sim] 置位 /traj_valid=true，开始跟踪"
setsid bash -c "ros2 topic pub --once /traj_valid std_msgs/msg/Bool '{data: true}'" \
  >> "$LOGDIR/traj_valid.log" 2>&1 &
PIDS+=($!)

sleep 3
ros2 run manda_pct_scan_backend sim_closed_loop --ros-args \
  --secs "$MON_SECS" --out "$LOGDIR/sim_closed_loop.json" 2>&1 \
  | tee "$LOGDIR/report.log" | tail -30
RC=${PIPESTATUS[0]}

echo
echo "=== 跟踪器状态（最后 8 条）==="
grep -E "停车|接收轨迹|到达|INFEASIBLE|不可行" "$LOGDIR/tracker.log" | tail -8
echo "=== 仿真底盘：是否真的动了 ==="
grep -oE "sim x=[-0-9.]+ y=[-0-9.]+ yaw=[-0-9.]+ vx=[-0-9.]+" "$LOGDIR/sim_chassis.log" \
  | awk 'NR%200==1' | tail -8
echo "=== 是否有任何发布者写 /cmd_vel ==="
ros2 topic info /cmd_vel 2>/dev/null | grep -E "Publisher count|Subscription count"
exit $RC
