# 接回原入口的最小改动清单（本轮只列，未改生产代码）

锁定的生产基线：`2e927df8`（tag V3.01），工作区干净。
生产文件已在 `runtime/pct_scan_dev/00_baseline_20261112/files/` 备份并留 sha256。

> **总原则**：用户入口一个都不新增。新后端只作为"内部后端"被原入口按参数选中。
> 不新建 `manda 3dnav start` 这类命令。

---

## 0. 后端接入方式对比（结论：选 B）

| 方式 | 做法 | 需要新增 | 是否占用同一个 action/控制出口 | 结论 |
|---|---|---|---|---|
| **A. Nav2 插件** | 写 `nav2_core::GlobalPlanner` 适配器调 PCT；写 `nav2_core::Controller` 适配器调 SCAN | 2 个 C++ 插件 + 对 **1.1.20 二进制头文件**编译 | `NavigateToPose` 仍归 `bt_navigator`；`/cmd_vel` 仍归 `velocity_smoother` | 入口最干净，但要和 1.1.20 ABI 对齐，工作量大 |
| **B. 兼容 NavigateToPose 的适配层** | 新增一个 action server 提供**同名但不同命名空间**的 `pct_scan/navigate_to_pose`，内部串 PCT→SCAN→轮式校验→现有 `ExecuteLeg`/`CrabToPose` 执行器 | 1 个 Python action server + 1 个适配节点 | **不能**与 `navigate_to_pose` 同名，否则两个 server 抢同一 action；`/cmd_vel` 仍只走 `velocity_smoother` / `manda_can_bridge` | **本轮选 B**：不改 Nav2 ABI，先验证算法链 |
| C. 完全新栈 | 直接跑 SCAN 的 `closed_loop_controller` | — | **会新增第二个 `/cmd_vel` 发布者**，违反现有单一出口约定 | ❌ 禁止 |

**硬约束**：B 方案下 `scan_planner` 只能以 `navi_mode:=2`（参考路线）+ **不启动 `closed_loop_controller`** 的方式运行；
速度指令一律由现有 `manda_multimode_navigation` / `velocity_smoother` 发出。

---

## 1. ① 三维建图 `online_async_launch.py`

文件：`src/wheeltec_robot_slam/wheeltec_slam_toolbox/launch/online_async_launch.py`

**是否需要改：本轮不需要。** 现有 `mapping_mode:=3d` 已产出：
- `/cloud_registered`、`/Odometry`（本适配节点的唯一输入）
- bag（`/cloud_registered /Odometry /tf /tf_static /path`）
- 会话指针 `runtime/airy_maps/.current_session.json`

若要补一条：`record` 的 topic 列表里加 `/tf` 已经够；**不需要加新话题**。
唯一可选改动（非必需）：把 `publish.path_en` 改回 true 以便同时得到 `/path`，
但 `airymap_bag.py` 已用 `/Odometry` 复算轨迹，**不建议改**。

---

## 2. ② 三维保存 `save_map.launch.py`

文件：`src/wheeltec_robot_nav2/launch/save_map.launch.py`（当前 `_save_3d()` 调 `map_group_save.py`）

最小改动：在 `_save_3d()` 末尾追加一步"生成 PCT tomogram"（失败不影响已有产物）。

```
新增参数（都有默认值，老用法不受影响）：
  tomogram_enable := true      # 3D 模式默认生成
  tomogram_stride := 3         # 抽样帧（207 帧 / 7.8M 点，3 是可接受折中）
  tomogram_out    := <bag_dir>/tomogram.pickle

新增动作：ExecuteProcess(cmd=[python3,
              <dev>/tools/airy_bag_to_tomogram.py,
              --bag <bag_dir>, --out <tomogram_out>, --stride <stride>])
```

注意：
- **不要**把 `res`/`voxels.npz` 那套逐帧体素逻辑改掉（它是 2D 导航地图来源）。
- tomogram 生成失败时 `save_map` 仍应 EXIT=0（2D 地图已成功），只打印告警。
- 生成脚本依赖 `numpy/scipy`（已装），**不依赖 open3d**（本轮实测）。

---

## 3. ③ 停止并恢复定位 `manda map stop`

文件：`src/manda_bringup/scripts/manda_modes.py`（`MAPPING_PATTERN` 已含 `lio_mapping\.launch\.py`）

**本轮不需要改。** 若 ② 新增了独立的 tomogram 生成进程，需要确认它不匹配
`MAPPING_PATTERN`（否则会被误判为"建图还在跑"）。建议 tomogram 生成放在
`ExecuteProcess` 且 launch 退出前完成，这样 `map stop` 看不到残留。

---

## 4. ④ 初始化坐标 `reset_origin.launch.py`

文件：`src/manda_bringup/launch/reset_origin.launch.py` + `manda_modes.resolve_initial_pose()`

**本轮不需要改（2D 通道）。** 三维通道需要的 z / 楼层语义**尚未实现**，
必须等"三维重定位"方案确定后再加，不能先加一个 z 参数就宣称三维定位。

已知事实（来自 `entry3d_test.meta.json`）：
- 2D 地图 `origin` 就是那次会话 `camera_init` 下的坐标 ⇒ 单层平地时
  `map` 与 `camera_init` 数值一致，**不需要 `map→camera_init` 桥**；
- 但 `pose_memory` 只存 x/y/yaw（`storage.py`），跨会话 z 无来源。

---

## 5. ⑤ 导航 `wheeltec_nav2.launch.py`

文件：`src/wheeltec_robot_nav2/launch/wheeltec_nav2.launch.py` + `param_manda.yaml`

最小改动（B 方案）：

```
新增 launch 参数：
  backend := nav2        # nav2 | pct_scan，默认 nav2 ⇒ 老行为完全不变

backend == pct_scan 时额外 Include：
  <dev>/launch/pct_scan_offline.launch.py
    ├─ pct_planner（rsg_root=<dev>/cartography, frame_id=map, path_topic=/pct_path）
    ├─ manda_lio_scan_adapter（/Odometry → body_pose/sensor_pose；
    │                          /cloud_registered → cloud；/pct_path → initial_path）
    └─ scan_planner（navi_mode:=3, cloud_is_world:=true, need_extrinsic:=false,
                     **不启动 closed_loop_controller**）
```

**禁止同时启动的两组**：
- `controller_server` 的 `FollowPath` **与** `scan_planner` 的 `closed_loop_controller`
  （后者会争 `/cmd_vel`）⇒ B 方案下 `closed_loop_controller` 永不启动。
- `pct_scan/navigate_to_pose` **与** `navigate_to_pose`
  （同名 action 会互相抢目标）⇒ 必须换命名空间。

保留不动：`stvl_layer`、`inflation_layer`、`HybridPlanner`（作为对比后端/回退）。

---

## 6. ⑥ 采点 `waypoint_recorder.launch.py`

文件：`src/waypoint_action_publisher/launch/waypoint_recorder.launch.py`
       + `src/waypoint_action_publisher/src/position_recorder.cpp`

**本轮不需要改。** 采点是纯 2D TF 采样。
若将来要三维航点，需在 `position_recorder.cpp` 的 `update_position()` 里补 z 与
`z_source`（记录 z 是来自地图高程还是固定 0），属于新功能，不是本轮前提。

---

## 7. ⑦ 多点导航 `waypoint_navigator.launch.py`

文件：`src/waypoint_action_publisher/launch/waypoint_navigator.launch.py`
       + `src/waypoint_action_publisher/src/json_nav_action_publisher.cpp:501`

**本轮不需要改**，但需要一个**新增**的启动参数：

```
新增：nav_action := navigate_to_pose   # navigate_to_pose | pct_scan_navigate_to_pose
```
`json_nav_action_publisher.cpp:501` 的 `create_client<NavigateToPose>(this, "navigate_to_pose")`
改成读参数即可（1 行）。这样 ⑦ 对 B 方案可用，且默认行为不变。

---

## 8. 保护链 `tools/localization_watchdog.py`

文件：`tools/localization_watchdog.py`（`DEACTIVATE_NODES` 在 446-447 行）

**必须改，但要按节点真实能力改。** `scan_planner_node` 是普通 `rclcpp::Node`
（不是 `nav2_util::LifecycleNode`），**没有 lifecycle 接口，不能 `deactivate`**。

因此正确做法是**进程级**而不是 lifecycle 级：

```
新增 GUARD_KILL_PATTERNS = ('scan_planner_node', 'closed_loop_controller',
                            'pct_planner', 'lio_scan_adapter')
```
保护触发时对它们 `SIGTERM`（不是 `ros2 lifecycle set ... deactivate`）。
同时监控新增话题：
```
/planning/bspline       STALE 1.0 s
/grid_map/occupancy     仅诊断，不作硬判据（与 voxel_grid 同类陷阱）
```

另一个必须注意的点：`scan_planner` 会自己按 10 ms 定时器发 `/cmd_vel`（仅当
`closed_loop_controller` 启动时）。既然 B 方案不启动它，`/cmd_vel` 发布者数量不变，
`motion_guard` 的既有判据（`/cmd_vel` 消息数 = 0）继续有效。

---

## 9. 门控 `manda_3d_gate.py` / `nav_bringup_gate.py`

文件：`src/manda_bringup/scripts/manda_3d_gate.py`（`check_post_activate`）
       `src/manda_bringup/scripts/nav_bringup_gate.py:84-105`

**本轮不改。** 现有 C 阶段判据是 `/rslidar_points` + 代价图更新，对 B 方案仍成立
（`/rslidar_points` 依旧由 Airy 驱动发布）。若将来切到 `cloud_is_world=true` 的
SCAN 占据栅格作为唯一障碍源，再增加 `/grid_map/occupancy` 判据。

---

## 汇总：必须新增/修改的文件

| # | 文件 | 类型 | 规模 |
|---|---|---|---|
| 1 | `runtime/pct_scan_dev/tools/airy_bag_to_tomogram.py` | 新增（已完成） | — |
| 2 | `runtime/pct_scan_dev/tools/wheel_feasibility.py` | 新增（已完成） | — |
| 3 | `runtime/pct_scan_dev/src_manda_adapter/manda_lio_scan_adapter.py` | 新增（已完成） | — |
| 4 | `runtime/pct_scan_dev/launch/pct_scan_offline.launch.py` | 新增 | 待写 |
| 5 | `runtime/pct_scan_dev/src_manda_adapter/pct_scan_nav_server.py` | 新增（action 适配层） | 待写 |
| 6 | `src/wheeltec_robot_nav2/launch/save_map.launch.py` | 追加 tomogram 步骤 + 3 个默认参数 | ~15 行 |
| 7 | `src/wheeltec_robot_nav2/launch/wheeltec_nav2.launch.py` | 加 `backend` 参数 + 条件 Include | ~20 行 |
| 8 | `src/waypoint_action_publisher/src/json_nav_action_publisher.cpp` | `create_client` 目标名参数化 | 1~3 行 |
| 9 | `tools/localization_watchdog.py` | 新增 `GUARD_KILL_PATTERNS` + SIGTERM 路径 | ~25 行 |
| 10 | `src/readme.1.md` | 加"后端选择"一节 | ~15 行 |

**不需要改**：① 建图 launch、③ map stop、④ reset_origin、⑥ 采点、门控三件套。


---

## 10. 本轮（第二次提交）对本清单的修正与落地

### 10.1 修正：`navi_mode` 是 **3** 不是 2

按源码实测（combo commit `1cf45a1c`，`scan_replan_fsm.h:41-46`）：

```
NAVI_MODE: 1=MANUAL_TARGET  2=PRESET_TARGET  3=REFERENCE_PATH
```

订阅 `initial_path` 的分支是 `NAVI_MODE::REFERENCE_PATH`，即 **3**。
`navi_mode=2` 走的是参数里的 `fsm.waypoints` 预设点序列，与本链无关。
（本文档第 5 节此前写作 2，已按源码改正。）

`ros2-community` 分支 `d0b921c9` 的枚举值相同（1/2/3），但**消息类型与桥接代码不同**，
不得混用。

### 10.2 已落地（新增文件）

| 文件 | 作用 |
|---|---|
| `launch/pct_scan_offline.launch.py` | 联合启动 PCT + adapter + scan_planner（**无 closed_loop_controller**） |
| `src/manda_pct_scan_adapter/manda_pct_scan_adapter/lio_scan_adapter.py` | 数据适配（body/sensor 位姿、initial_path） |
| `src/manda_pct_scan_adapter/manda_pct_scan_adapter/nav_server.py` | B 方案 action 适配层（`pct_scan/navigate_to_pose`） |
| `tools/run_scan_plan_test.sh` | 干净环境下的两阶段验证（占据栅格 + 轨迹） |
| `tools/run_collision_test.sh` | 5 个合成场景的行为级碰撞测试 |
| `tests/synthetic_scene_pub.py` | 可控几何的场景发生器 |
| `tests/publish_ref_path.py` | 参考路线发布 |
| `tests/monitor_scan_occupancy.py` | 占据栅格更新判据 |
| `tests/monitor_scan_bspline.py` | 三维局部轨迹判据 |

### 10.3 新发现的三个必须处理项

1. **`initial_path` 的 QoS 必须 RELIABLE + TRANSIENT_LOCAL**
   （`scan_replan_fsm.cpp:98`）。默认 VOLATILE 会一个消息都收不到。
2. **`grid_map.ground_height` 必须是世界系中地面 z**，不能留 0.0。
3. **`grid_map.body_height` 是"机身参考高度"，不是车高**
   （`scan_replan_fsm.cpp:358`：`wp(2) = pose.z + body_height`）。
   Go2 默认 0.4 对本车不适用，直接后果是**低矮障碍漏检**（见交付报告）。
   正确值必须现场实测后填入，本轮不猜。
4. 残留进程会留下旧 QoS 的 publisher，导致"QoS 不兼容"假故障。
   测试脚本必须先 `pkill` 兜底。

### 10.4 `scan_planner_node` 没有生命周期接口

它是普通 `rclcpp::Node`（`scan_planner_node.cpp:9`），保护链必须用
`SIGTERM` 进程级，不能 `ros2 lifecycle set ... deactivate`。
