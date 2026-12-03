#!/usr/bin/env bash
# PCT→SCAN 全链路测试（真实串联，不用手工 publish_ref_path 代替）。
#
# 链路：合成场景点云 → v2 tomogram → PCT 实际规划 /pct_path
#       → adapter 转发 initial_path → SCAN 更新点云地图并规划
#       → planning/bspline → 独立几何 + 轮式可行性检查
#
# 严格：不发 Twist；ROS_DOMAIN_ID=77；只清理本脚本 setsid 启动的进程组。
set -uo pipefail

DEV=/nvme/sunrise/manda_cpy/runtime/pct_scan_dev
SCENE=${SCENE:-corner}
START=${START:-"0,0,-0.043"}
GOAL=${GOAL:-"2.6,0,-0.043"}
MON_SECS=${MON_SECS:-18}
EXPECT=${EXPECT:-allow_reject}
LOGDIR=${LOGDIR:-$DEV/logs/chain_$(date +%H%M%S)}
TOMO=${TOMO:-/tmp/pct_chain/$SCENE.pickle}
mkdir -p "$LOGDIR"

# shellcheck disable=SC1091
source "$DEV/env.sh" >/dev/null 2>&1

if [[ ! -f "$TOMO" ]]; then
  python3 "$DEV/tools/scene_to_tomogram.py" --scene "$SCENE" --out "$TOMO" \
    --ground-z -0.043 > "$LOGDIR/tomogram.log" 2>&1 || {
      echo "[chain] 生成 tomogram 失败"; exit 2; }
fi

PIDS=()
cleanup() {
  for p in "${PIDS[@]:-}"; do [[ -n "${p:-}" ]] && kill -TERM -- "-$p" 2>/dev/null; done
  sleep 1
  for p in "${PIDS[@]:-}"; do [[ -n "${p:-}" ]] && kill -KILL -- "-$p" 2>/dev/null; done
  PIDS=()
}
trap cleanup EXIT

echo "[chain] scene=$SCENE start=$START goal=$GOAL expect=$EXPECT"
echo "[chain] tomogram=$TOMO"
echo "[chain] 日志: $LOGDIR"

# 1) SCAN（navi_mode=3，等 PCT 的路线）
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

# 2) adapter（LIO→SCAN）
setsid ros2 run manda_pct_scan_adapter lio_scan_adapter --ros-args \
  -p odom_topic:=/Odometry > "$LOGDIR/adapter.log" 2>&1 &
PIDS+=($!)

# 3) 合成场景（点云与 tomogram 同一几何）
setsid python3 "$DEV/tests/synthetic_scene_pub.py" "$SCENE" 45 camera_init \
  > "$LOGDIR/scene.log" 2>&1 &
PIDS+=($!)

sleep 4

# 4) PCT planner：加载 v2 tomogram，等 /initialpose + /goal_pose
setsid ros2 run pct_planner planner_node --ros-args \
  -p rsg_root:="$DEV" \
  -p scene_name:=Plaza \
  -p tomogram_path:="$TOMO" \
  -p frame_id:=camera_init \
  -p coord_mode:=identity \
  -p optimize_path:=false \
  -p publish_tomogram:=false \
  -p enable_interactive_markers:=false \
  -p snap_search_radius_cells:=1 \
  -p allow_unapproved_tomogram:=false \
  > "$LOGDIR/pct.log" 2>&1 &
PIDS+=($!)

sleep 6

# 5) 发起点/终点（PCT 自己规划）
setsid python3 "$DEV/tests/publish_pct_endpoints.py" camera_init "$START" "$GOAL" 25 \
  > "$LOGDIR/endpoints.log" 2>&1 &
PIDS+=($!)

sleep 5

echo
echo "########## 链路 A：PCT 是否真的产出路线 ##########"
grep -E "Trajectory with|Failed to generate|Planning from|rejected|Invalid" \
  "$LOGDIR/pct.log" | tail -6
echo "  /pct_path 消息数（adapter 视角）:"
grep -E "收到 PCT 参考路线" "$LOGDIR/adapter.log" | tail -2

echo
echo "########## 链路 B：SCAN 是否收到并接受该路线 ##########"
grep -E "Reference path reduced|Reference path accepted|Unable|geometry" \
  "$LOGDIR/scan.log" | tail -6

echo
echo "########## 链路 C：点云—位姿同步 ##########"
grep -E "cloud-pose sync|drop cloud" "$LOGDIR/scan.log" | tail -3

echo
echo "########## 链路 D：完整轨迹独立检查 ##########"
python3 "$DEV/tests/check_bspline_traj.py" \
  --secs "$MON_SECS" --scene "$SCENE" --expect "$EXPECT" \
  --params "$DEV/src/plan_manage/config/planner.yaml" \
  --rmin 0.50 --vmax 0.20 --amax 0.20 --ds 0.01 \
  --out "$LOGDIR/check.json" 2>&1 | tee "$LOGDIR/check.log" | tail -30
CHK_RC=${PIPESTATUS[0]}

echo
echo "########## 链路 E：PCT 路线与 SCAN 轨迹对比 ##########"
python3 - "$LOGDIR" <<'PY'
import json, os, sys
d = sys.argv[1]
p = os.path.join(d, 'check.json')
if not os.path.exists(p):
    print('  INCOMPLETE: 没有 check.json')
    raise SystemExit(0)
data = json.load(open(p))
print('  检查器总判定: %s' % data['verdict'])
print('  轨迹数: %d' % len(data['reports']))
for r in data['reports'][:3]:
    b = r.get('bounds')
    if b:
        print('  traj=%s x=%s y=%s z=%s 碰撞=%s'
              % (r['traj_id'], b['x'], b['y'], b['z'],
                 r['collision']['status']))
PY

echo
echo "[chain] 检查器 exit=$CHK_RC | 日志: $LOGDIR"
exit $CHK_RC
