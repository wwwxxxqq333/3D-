# manda_multimode_navigation

四驱四转向（4WID-4WIS）投喂机器人的**任务层多模式导航**：
`0x01` 阿克曼 / `0x02` 四轮同向斜移·横移 / `0x04` 原地旋转 的动态组合。

> **状态说明（务必先读）**
> 本包已在工控机上**编译通过**、**离线路测通过**、**dry-run 验证通过**。
> **尚未进行任何实车运动验证**；VCU 对 `0x02` 的“先转向后驱动”行为
> 也**尚未现场确认**。协议只承诺 `0x02` 支持四轮同向 ±90°，
> 并未承诺起步时序，代码里也没有对未承诺行为做任何假设。

---

## 1. 组成

| 可执行 | 作用 | 默认安全行为 |
|---|---|---|
| `crab_to_pose_node` | `CrabToPose` 动作服务：用实时位姿闭环输出 `Vx/Vy`（`Vz≡0`） | 未取得执行权 / 未确认 `0x02` / 预检不通过 → 立即拒绝 |
| `multimode_leg_executor` | `ExecuteLeg` 动作服务：生成候选 → 全车体扫掠预检 → 评分 → 执行 | `dry_run=true`：只评估、只打印，**不发任何模式或速度** |

依赖：

* `manda_motion_interfaces` — `MotionState` / `RequestMotionMode` /
  `AcquireMotionOwner` / `ReleaseMotionOwner` / `CrabToPose` / `ExecuteLeg`
* `manda_collision_check` — 车体扫掠检查（多边形**边+内部**采样、
  平移/旋转扫掠、`OccupancyGrid` 与 Nav2 代价图编码区分、`origin` 旋转、
  未知/越界策略）
* 底盘桥 `turn_on_wheeltec_robot_01` — `0x02` 状态机、`/cmd_vel_crab`、
  执行权仲裁、停车确认、`0x102` 轮角验证、`/chassis/motion_state`

---

## 2. 候选决策（`ExecuteLeg`）

每一段 `当前真实位姿 → 目标(x, y, task_yaw)` 都会比较：

| 编号 | 动作序列 |
|---|---|
| `A` | 阿克曼直达（终点朝向 = 任务朝向） |
| `B` | 保持当前 yaw 平移到目标 → 旋转到 `task_yaw` |
| `C` | 先旋转到 `task_yaw` → 保持该 yaw 平移 |
| `D*` | 旋转到候选中间 yaw → 平移 → 旋转到 `task_yaw`（中间 yaw 含两点连线朝向、其侧向、以及 ±45° 递增） |
| `E*` | 先旋转到候选出发朝向 → 阿克曼到点 → 到点转向 |
| `R` | 位置已到，只做必要旋转 |

先淘汰硬约束不满足者（空间、曲率、未知/越界、模式可用性），
再用**统一标量评分**排序：

```
score = 预计时间 + switch_penalty × 模式切换次数
      + 安全余量惩罚 + 曲率余量惩罚
```

同分用候选 `id` 决定先后 —— 满足严格弱序，`std::sort` 不会出现未定义行为
（旧实现用“两路径差 0.5 m 内比转角、否则比长度”的两两比较，不满足严格弱序）。

`dry_run` 会把**每一个**候选的优劣与淘汰原因都打印出来。

---

## 3. 运行

### 3.1 只看不动（默认，安全）

```bash
# 终端 1：正常启动底盘 + 定位 + Nav2（沿用原有入口，不要起第二套）
# 终端 2：
ros2 launch manda_multimode_navigation multimode.launch.py
# 默认 dry_run:=true allow_crab:=false execute:=false
```

提交一段评估（不会移动）：

```bash
ros2 action send_goal /execute_leg manda_motion_interfaces/action/ExecuteLeg "
target: {header: {frame_id: map}, pose: {position: {x: 6.073, y: 5.517}, orientation: {w: 1.0}}}
task_yaw: 1.429
max_speed: 0.0
timeout_sec: 60.0
allow_crab: false" --feedback
```

日志里会出现：

```
===== 候选决策 (start ... -> goal ...) =====
  [可行] B  score=... est=...s sw=... [crab=...][rot=+90.0°]
  [淘汰] A  score=inf ...  << /compute_path_to_pose 不可用
  [淘汰] C  ...  << 平移扫掠不通过: 平移扫掠: 站 0.880 ... 压到物理阻挡 cost=100
```

### 3.2 真正执行（现场验证之后）

```bash
# ① 底盘桥允许 0x02（默认 false）
ros2 param set /manda_can_bridge enable_crab_mode true
# ② 确认 VCU 起步行为后，才允许“未验证起步”（默认 false）
ros2 param set /manda_can_bridge crab_allow_unverified_start true
# ③ 协调器允许横移参与候选，并关掉 dry-run
ros2 launch manda_multimode_navigation multimode.launch.py \
    dry_run:=false allow_crab:=true execute:=true
```

### 3.3 接入 JSON 航点器

`json_waypoint_navigator` 新增参数（**默认关闭，行为与改造前完全一致**）：

```bash
ros2 run waypoint_action_publisher json_waypoint_navigator \
  --ros-args -p waypoints_file:=/abs/path/current_position.json \
             -p multimode_enable:=true \
             -p multimode_allow_crab:=true
```

开启后每个 `当前真实位姿 → 航点` 都交给协调器，
本节点**不再重复**做离站对齐与过门对正（避免两次旋转互相打架）。

---

## 4. 接口

### 4.1 动作

| 动作 | 用途 |
|---|---|
| `/execute_leg` (`ExecuteLeg`) | 任务层一段的多模式执行 / dry-run |
| `/crab_to_pose` (`CrabToPose`) | 受控横移到位（闭环、可取消） |

`CrabToPose` 结果码：

```
0 成功            1 目标非法        2 无 TF           3 无代价图
4 碰撞/扫掠失败   5 未能停稳        6 执行权被占用    7 模式被拒绝
8 模式确认超时    9 轮角未到位     10 车头漂移        11 无净进展
12 超时          13 已取消         14 急停/接管
```

`ERR_YAW_DRIFT` 的处理策略：**先停车**，由协调器用 `0x04` 校正车头后
重新预检再重试（最多 `yaw_retry_limit` 次）；**绝不在 `0x02` 中叠加 `Vz`**。

### 4.2 底盘服务

| 服务 | 说明 |
|---|---|
| `/chassis/acquire_motion_owner` | 申请唯一运动执行权，返回 `token` 与租约 |
| `/chassis/request_motion_mode` | 请求 `0x01/0x02/0x04`（需带 `token`） |
| `/chassis/release_motion_owner` | 交还执行权（先停车 → 显式回 `0x01` → 确认后才释放） |

服务都是**非阻塞**的：只发起请求，结果通过
`/chassis/motion_state`（`mode_ready` / `owner` / `stage` / `fb_seq` / `fb_age_sec`）确认。

### 4.3 话题

| 话题 | 说明 |
|---|---|
| `/cmd_vel` | Nav2 / velocity_smoother（`0x01`/`0x04` 链路） |
| `/cmd_vel_crab` | `CrabToPose` 专用（`0x02` 链路） |
| `/chassis/motion_mode` | 旧 4 字段状态（保持兼容，未改语义） |
| `/chassis/motion_state` | 新 `MotionState`：真实 CAN 反馈时间/序号、执行权、轮速轮角、故障位 |

---

## 5. 现场必须验证的项目（按顺序）

| # | 项目 | 判据 | 未通过时 |
|---|---|---|---|
| 1 | `01 ↔ 02` 切换（停车状态） | `0x401` 前后 ≥250 ms 无任何帧；`0x104` Byte6=02 且 Byte7=00 | 保持 `enable_crab_mode=false` |
| 2 | **VCU 起步时序**：发 `(0, +0.02)` 后 `0x102` 四轮是否**先**到 ±90°，车身**后**动 | 记录 `0x101/0x102/0x104` 时间对齐 | 保持 `crab_allow_unverified_start=false`（自动横移实际不可用），联系厂商确认固件 |
| 3 | 正/负横移 0.2~0.3 m | 尺量位移 vs `/odom_wheel` vs `/amcl_pose` 一致 | 标定 `vz_scale_*` / odom 协方差，不改验收容差 |
| 4 | 两个方向的斜移 | `Vx/Vy` 比例与车头保持符合预期 | 检查 `crab_allow_reverse_vx` 与符号约定 |
| 5 | 横移中停止 / 取消 / 断流 / 人工接管 | 首帧零速立即生效，不依赖 1 s 有效期 | 停机排查 |
| 6 | 单独 Spin 后显式回 `0x01` | `stage==ACTIVE_01` 且 `owner==NONE` | 停机排查 |
| 7 | 横移→旋转、旋转→横移、旋转→横移→旋转 | 每次切换都有停车确认 | 停机排查 |
| 8 | 窄通道/门洞 | 全车体扫掠（含内部）通过且有余量 | 不允许靠缩小 footprint 放行 |
| 9 | 两点往返、多点正序/反序 | 每段都用“上一步真实位姿”重判 | 记录动作 ID 与选中候选 |

记录项：CAN 帧、模式请求/确认、轮速轮角、`TF`、`odom`、`AMCL`、
原始代价图、footprint、候选表、选中/执行路径、动作 ID。日志需可时间对齐。

---

## 6. 明确的能力边界（第一版）

* 只在**已知、连续、可通行**的空间内做动作组合；不会自动寻找“合法调整位置”。
* 候选中间 yaw 是**离散近似搜索**，不宣称全局最优。
* 阿克曼候选的可行性来自真实规划器调用；但**规划成功 ≠ Nav2 随后会执行同一条路径**
  （`ComputePathToPose` 的试算路径只作为可行性依据）。
* 两点之间有池壁/设备/未知区域时，直接横移候选会被扫掠淘汰；
  若所有候选都失败，**停车并逐个报告原因**，不会“擦掉地图”或缩小车体蒙过去。

## 7. 参数

见 `config/multimode.yaml`。首轮值仅为**待标定起点**：

```
max_speed 0.05 m/s | position_tolerance 0.05 m | yaw_hold 5° | control 20 Hz
```
