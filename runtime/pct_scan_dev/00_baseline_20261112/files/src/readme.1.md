# manda 启动流程

> 工作区 `/nvme/sunrise/manda_cpy`。全部使用工程原有 launch / 服务入口。
> 详细排查命令见文末「调试章节」。

---

## 0. 每个终端先做

```bash
cd /nvme/sunrise/manda_cpy
source src/manda_bringup/scripts/manda-env.sh
```

它会设好 `ROS_DOMAIN_ID=42` 和 `MANDA_MAP_FILE`（来源 `src/manda_bringup/config/manda.env`）。
**不要**再手工 `export MANDA_MAP_FILE`，那边会与 manda.env 冲突。

---

## 1. 主流程（按顺序，对应模块 ①~⑥）

### ① 建图

```bash
# 三维（Airy + FAST-LIO2）
ros2 launch wheeltec_slam_toolbox online_async_launch.py mapping_mode:=3d

# 二维（slam_toolbox，原行为）
ros2 launch wheeltec_slam_toolbox online_async_launch.py
```

自动做：停导航 → 停后台定位 → 起一套驱动 → 开始建图（三维还会逐帧录 bag）。
低速走完全场后进第 ② 步。

### ② 保存

```bash
# 三维：完整三维地图组 + 导航二维图 + 元数据
ros2 launch wheeltec_nav2 save_map.launch.py mapping_mode:=3d name:=<名字>

# 二维：存 WHEELTEC.yaml / .pgm（原行为）
ros2 launch wheeltec_nav2 save_map.launch.py
```

三维会：结束录制 → 逐帧生成 → 校验 → 只有全过才报成功。
**不关建图会话、不动定位服务**。

### ③ 关闭建图，恢复后台定位

```bash
ros2 run manda_bringup manda map stop
```

也可以在①的终端按 Ctrl+C，效果相同（定位自动恢复，只恢复一次）。

### ④ 给初始位置

```bash
# 先看要不要做（已有一致位姿记忆时会说「不需要」）
ros2 run manda_bringup manda init

# 车在已知坐标
ros2 launch manda_bringup reset_origin.launch.py x:=-0.261 y:=-0.001 yaw:=0.0

# 车就停在建图起点（用地图组元数据推导值，不用手填）
ros2 launch manda_bringup reset_origin.launch.py from_map_start:=true
```

规则：**不猜**。不给坐标又没有可信记忆时会直接拒绝（退出码 1）并列出可选做法。

### ⑤ 导航

```bash
ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py
```

会自动带起断流保护。导航准入不过就不启动，阈值不降。

### ⑥ 采点（另开终端）

```bash
ros2 launch waypoint_action_publisher waypoint_recorder.launch.py
# 终端里按 r + 回车 → 保存当前位姿
#           c + 回车 → 清空已有航点
# 或 ros2 service call /save_position std_srvs/srv/Trigger
```

输出 `src/waypoint_action_publisher/waypoints/current_position.json`，历史自动备份。

### ⑦ 多点导航

```bash
ros2 launch waypoint_action_publisher waypoint_navigator.launch.py
# 换文件：waypoints_file:=/abs/path/xxx.json
```

---

## 2. 日常使用（同一张图、车没动过）

```bash
ros2 run manda_bringup manda status        # 看现状
ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py
```

不需要重新 `init`，pose_memory 会自动恢复位姿。

---

## 3. 换地图

```bash
# 1) 改 src/manda_bringup/config/manda.env 里的 MANDA_MAP_FILE
# 2) 重启定位让它加载新图
sudo systemctl restart manda-localization && sleep 40
# 3) 核对
ros2 run manda_bringup manda status        # 「运行中 /map」应与「地图规模」一致
# 4) 位姿重置（换图后旧记忆自动失效，按第 ④ 步做）
```

---

## 4. 停止

```bash
sudo systemctl stop manda-navigation       # 停导航
ros2 run manda_bringup manda map stop      # 停建图
sudo systemctl stop manda-localization     # 停定位（一般不需要）
bash kill_all.sh                           # 全清
```

停完确认车不会再动：

```bash
ros2 topic info /cmd_vel | grep "Publisher Count"   # 应为 0
```

> `Publisher Count: 0` 只说明当前没节点在发，不等于硬件锁。
> 硬件兜底是底盘 `manda_can_bridge` 的 `watchdog_timeout=0.5 s`。

---

## 5. 调试章节

<details>
<summary>状态总览</summary>

```bash
ros2 run manda_bringup manda status
```
关键行：`地图文件`、`地图来源`、`运行中 /map`、`立体避障(STVL)`、`pose_memory/ready`。
</details>

<details>
<summary>准入检查（不启动导航/建图）</summary>

```bash
# 建图准入（传感器/时间/外参/采集条件）
ros2 run manda_bringup wait_ready --mapping-admission \
  --fastlio-config $(ros2 pkg prefix manda_3d_perception)/share/manda_3d_perception/config/fastlio_airy.yaml
# 退出码 0 通过，7 未通过

# 导航准入（定位质量 + 3D 障碍源）
ros2 run manda_bringup wait_ready --timeout 60 \
  --require-pose-quality --require-3d-source
# 退出码 5 定位 / 6 3D 源
```
</details>

<details>
<summary>定位诊断</summary>

```bash
python3 tools/airy/diag_loc_residual.py --frames 3
```
给出射线分类（图外/未知/空闲/占据）与残差，与门控同一套计算。
判据：中位残差 < 0.060 m、贴合率 > 80%、已知占据占比 > 50%、车体 0/4 角在墙内。
</details>

<details>
<summary>断流保护</summary>

随导航自动运行（`enable_motion_guard`，默认 true）。触发后：
取消全部导航目标 + 停用 `controller_server`/`behavior_server`/`velocity_smoother`/`bt_navigator`，
并**持续锁存**（每 5 s 复核，防止被 lifecycle_manager 拉回）。**不自动恢复**。

```bash
# 关掉（排查时）
ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py enable_motion_guard:=false
# 单独跑
ros2 run manda_bringup localization_watchdog --watch --guard-motion
# 一次性体检
ros2 run manda_bringup localization_watchdog --once
```
</details>

<details>
<summary>地图组校验 / 查看</summary>

```bash
ros2 run manda_bringup manda map list
python3 src/manda_3d_perception/scripts/airymap_group.py verify --group-dir runtime/airy_maps/<名字>
```
</details>

<details>
<summary>常见问题</summary>

| 现象 | 处理 |
|---|---|
| 驱动数为 2 | 有孤儿进程，`pgrep -af <节点名>` 找出来杀掉 |
| `/Odometry` 频率偏高 | 两个同名发布者，`ros2 topic info /Odometry -v` 查 |
| `manda init` 退出码 1 | 位置未知，按提示给 `--x/--y/--yaw` 或 `from_map_start:=true` |
| 状态里有 `⚠ shell 覆盖` | `unset MANDA_MAP_FILE` |
| 导航起来又被 SHUTDOWN | 看 `nav_bringup_gate` 的 ❌ 行 |
| 导航跑着突然停 | 断流保护触发，看 `motion_guard` 的 `[保护]` 与 `[保护时序]` |
| FastDDS 报 `open_and_lock_file failed` | `bash src/manda_bringup/scripts/clean_fastrtps_shm.sh` 后重启定位 |
</details>

<details>
<summary>内部组件（一般不用直接调）</summary>

```bash
ros2 launch manda_3d_perception lio_mapping.launch.py    # 三维建图内部实现
ros2 run manda_bringup manda map start --3d              # 封装版（含准入）
ros2 run manda_bringup manda map save --3d               # 封装版
ros2 run manda_bringup manda nav start                   # 封装版（含准入）
ros2 run manda_bringup manda run                         # 导航+航点一条命令
```
</details>

---

## 6. 当前限制（现场未测，相关功能不能宣布通过）

| 项 | 现状 |
|---|---|
| `rslidar → imu_link` 外参 | `[0,0,0]` / 单位阵，未实测 |
| 原独立 IMU | 仅确认 0x55 协议，型号未核；实测 10.03 Hz |
| 整车最高点 | 未实测，`--z-max` 暂 0.50 m 为候选值 |
| 低矮障碍可见性 | 未验证（Airy 仰角从 0.37° 起） |
| 移动采集 / 实车避障 / 绕障 / 航点 / 模式回归 | 未验证 |

当前静止测试地图已知占据占比 48.9% < 50%，**导航准入 FAIL**。
这是地图覆盖不足（未知区 46.8%），只能靠受控移动采集解决，门槛不下调。
