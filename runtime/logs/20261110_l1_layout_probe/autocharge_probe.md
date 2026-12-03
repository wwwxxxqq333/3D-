# autocharge.zip 只读核查 + 三条线推进方案（2026-11-10）

- 性质：**只读**。解压到 `/tmp/ac_probe`，未写入工作区、未修改任何代码/配置。
- 结论摘要：
  1. IMU 板加回：**零改动**，插上即可（前提：USB 序列号仍为 0002）。
  2. `autocharge.zip`：**ROS1 catkin 包**，依赖 ROS1 `obstacle_detector`，硬编码 `forbot/*` 帧，
     靠反光贴强度编码识别充电桩支腿 → **不改代码在 ROS2 上跑不起来**。
  3. L1 驱动：可独立工作区编译运行，用 `ros2 run ... --ros-args -p` 覆盖参数，**零改动**；
     唯一悬案是波特率（驱动源码写死 2,000,000，无参数）。

---

## 一、autocharge.zip 内容（shape_extractor-master）

| 项 | 实测 |
|---|---|
| 构建系统 | catkin（`<buildtool_depend>catkin</buildtool_depend>`） |
| 头文件 | `ros/node_handle.h`、`ros::Duration`、`nh_.advertise`（ROS1 API） |
| 依赖 | `roscpp` `tf` `laser_geometry` + **`obstacle_detector`（ROS1，工作区没有）** |
| 输入话题 | `raw_obstacles`（`obstacle_detector/Obstacles`），**不是 `/scan`** |
| 输出话题 | `docking_point`(PoseStamped)、`table_legs`(PoseArray)、`table_legs_segments_exclude`(Obstacles) |
| 硬编码帧 | `src/shape_extractor.cpp:644/662/681/716/721` → **`forbot/odom`**、**`forbot/base_footprint`** |
| 识别原理 | 线段按 3 段切分，用 `intensity_threshold=160` 生成二值指纹，匹配 `intensity_bits_id` |
| 几何假设 | `desired_segment_length=0.21±0.03 m`；`desired_dist_between_legs=2.30±0.08 m`；`legs_to_docking_point_dist=0.763 m`；`segment_to_leg_dist=0.105 m` |
| 物理前提 | 充电桩两条支腿缠**图案化反光带**（论文方法，Scientific Reports 15:41343） |
| 启动方式 | `roslaunch shape_extractor shape_extractor.launch`（roslaunch = ROS1） |

### 在 ROS2 Humble 上的可运行性
- `colcon build` 无法编译（`ros/…` 头文件不存在、catkin 构建类型不存在）。
- 即使移植，也缺 `obstacle_detector` 的 ROS2 版本（工作区内 `find src -name "obstacle_detector*"` 为空）。
- `forbot/odom`、`forbot/base_footprint` 在本工程不存在（工作区内 grep `forbot` 为空）。
→ **属于"移植 + 换依赖 + 改帧名 + 硬件贴反光带"的独立立项，不是装个后置雷达就能用。**

### 强度字段可行性（好消息）
`src/wheeltec_lidar_ros2/lslidar_ros2/lslidar_driver/src/lslidar_x10_driver.cpp`：
```
398: output_scan.intensities.assign(ranges_size, INITIAL_INTENSITIE);
426: output_scan.intensities[index] = *iter_intensity;
```
X10 的 `LaserScan.intensities` **确实被填充**，强度编码回充在数据源上可行。

### 回充执行链（坏消息）
`grep -rniE "recharge|charge|0xA1|回充|充电" src/turn_on_wheeltec_robot_01` → **空**。
现役 CAN 桥 `manda_can_bridge.cpp` 无任何回充/充电控制（0x402 只有 Vx/Vy/Vz）。
带回充代码的是**未被任何现用 launch 引用**的旧串口包 `turn_on_wheeltec_robot`（`Send_Data.tx[2]=0xA1`）。
→ 即便检测出 `docking_point`，也只能当普通 Nav2 目标开过去，无法触发充电。

---

## 二、后置 2D 的"零改动"边界

`wheeltec_lidar.launch.py` + `wheeltec_param.yaml` + `lslidar_x10.yaml` 的耦合：
```
wheeltec_param.yaml : lidar_type: ls_M10_uart ; x10.lidar_port: /dev/wheeltec_lidar
lslidar_x10.yaml    : frame_id: "laser_link" ; laserscan_topic: "/scan"
                      serial_port: "/dev/lidar_usb"
```
同一份参数被单实例使用，**两个 X10 实例无法共存**（同 `/scan`、同 `laser_link`、同串口名）。
`wheeltec_lidar.launch.py` 里还有 `TimerAction(period=3.0)` 周期发雷达电机启动命令，也会重复。

### 最小改动集（**未执行，需批准**）
1. 新增 `src/turn_on_wheeltec_robot_01/config/lslidar_x10_rear.yaml`
   （`serial_port: /dev/lidar_rear`、`frame_id: laser_rear_link`、`laserscan_topic: /scan_rear`、
   前扇区 `angle_disable_min/max` 屏蔽 IMU 板与 L1 本体）
2. 新增 `src/turn_on_wheeltec_robot_01/launch/wheeltec_lidar_rear.launch.py`（只起 X10 节点，不带电机周期命令）
3. `src/wheeltec_robot_urdf_01/wheeltec_robot_urdf_01/urdf/manda.urdf`
   新增 `laser_rear_link` + fixed joint（**外参红线**，需实测）
4. 新增 `/etc/udev/rules.d/99-manda-lidar-rear.rules` → `SYMLINK+="lidar_rear"`（按序列号，禁止复用 `wheeltec_lidar`）

### 后置 2D 的自遮挡（必须同时解决）
- 原布局：X10 在 x=0.262，WIT IMU 在 x=0.185 → 间距 **0.077 m** < `min_range=0.15`，被自然滤掉。
- 后置后：IMU 板在 X10 **前方 0.447 m**，落在量程内 → 固定幽灵障碍。
- 若 L1 仍在原高度，L1 本体（底面 z≈0.36~0.3716）也会在前方约 0.52 m 处成幽灵。
- 零改动做不到，必须靠 `angle_disable`（前扇区致盲）或改高度/量程。

---

## 三、L1 驱动"零改动"接入方式

### 推荐布局（不污染 manda_cpy）
```
/nvme/sunrise/l1_ws/src/unitree_lidar_sdk/...   # 只放 unitree_lidar_ros2 与 unitree_lidar_sdk
cd /nvme/sunrise/l1_ws && colcon build
```
- `unitree_lidar_sdk/lib/aarch64/libunitree_lidar_sdk.a` 是**预编译静态库**，本机 aarch64 匹配。
- 独立工作区 = 不动 `manda_cpy/src` 的任何一个 CMakeLists。

### 不修改 `launch.py` 也能改参数（正解）
`launch.py` 里参数是硬编码 dict，命令行无法覆盖 → 但可以直接起节点：
```bash
source /nvme/sunrise/l1_ws/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 run unitree_lidar_ros2 unitree_lidar_ros2_node --ros-args \
  -p port:=/dev/lidar_l1 \
  -p cloud_frame:=unilidar_lidar \
  -p cloud_topic:=unilidar/cloud \
  -p imu_frame:=unilidar_imu \
  -p imu_topic:=unilidar/imu \
  -p cloud_scan_num:=18
```
全部是已 `declare_parameter` 的项，无代码改动。

### 波特率（唯一硬约束）
`include/unitree_lidar_ros2.h` 中：
```
lsdk_->initialize(cloud_scan_num_, port_, 2000000, rotate_yaw_bias_, ...)
```
**baudrate 未 declare_parameter，写死 2,000,000**。若实机是 4 Mbaud → 必须改源码。
CP2102 上限 2 Mbaud（CP2102N 3 Mbaud），4 Mbaud 需 CH343/FT232H 级别适配器。

### 点云密度（路线 A 生死判据，可在闸 3/4 实测）
`cloud_scan_num` 是**可调参数**，无需改代码：
```
cloud_scan_num = 18  -> 约 10 Hz，每帧最多 18 条竖直扫描，2D 投影射线数约 10~25 条/360°
cloud_scan_num = 54  -> 约 3.3 Hz，射线数约 3 倍
cloud_scan_num = 180 -> 约 1 Hz，射线数约 10 倍（但已不适合导航）
```
单帧 ±0.05 m 高度带内点数估算（垂直 90°/120 点 = 0.75°/点；3 m 处 ±0.05 m ≈ ±0.95°）：
每条约 1.3 点 × 18 条 ≈ **23 点/帧**，且非重复扫描有角向空洞。
→ 结论：单帧直接压 2D 无法达到 X10 的射线密度；要么累积多帧（降频），要么 2D 继续做导航。
必须在闸 3/4 用 `ros2 topic echo` 统计实测值后再决策。

---

## 四、建议执行顺序（每步都有通过判据）

| 步骤 | 动作 | 是否改文件 | 判据 |
|---|---|---|---|
| A1 | 断电 → 插回 WIT IMU USB → 上电 | 否 | `ls -l /dev/serial/by-id/` 出现 `..._0002-if00-port0` |
| A2 | `ros2 topic hz /imu/data_raw` | 否 | 有稳定频率，`frame_id=imu_link`，静止 wz≈0 |
| A3 | `systemctl restart manda-localization`（车静止） | 否 | `tools/localization_watchdog.py --once` IMU 段变 OK |
| B1 | L1 独立 12V + USB（断电插拔） | 否 | `dmesg` 出现串口枚举；记录 `idVendor/idProduct/serial` |
| B2 | 判断适配器是否支持 4 Mbaud | 否 | 适配器型号确认（CP2102→最高2M；CH343→可4M） |
| B3 | `/nvme/sunrise/l1_ws` 克隆 + `colcon build` | 否（新目录） | 编译通过 |
| B4 | `ros2 run ... -p port:=...` 起驱动 | 否 | `/unilidar/cloud` 约 10 Hz、`/unilidar/imu` 有数据 |
| B5 | 统计单帧高度带内点数与角向空洞 | 否（只读脚本） | 射线数 ≥ 导航所需（由设计师定阈值） |
| C1 | 后置 X10 机械安装 + 端口规划 | 否 | 机械/走线确认 |
| C2 | 起后置驱动（需新增 4 个文件） | **是** | 需书面批准 |
| C3 | 回充（shape_extractor 移植） | **是（大量）** | 独立立项 |

---

## 五、风险清单（本次新增）

1. `autocharge.zip` 是 ROS1，且依赖 ROS1 `obstacle_detector`；ROS2 无对应包 → 移植成本高。
2. 回充几何参数是按"支腿间距 2.30 m"的装配工位标定的，与家用/车用充电桩不匹配。
3. 回充需要物理贴反光带（图案化），且 `intensity_threshold=160` 需按 X10 实测强度分布重标。
4. CAN 桥无回充执行通路 → 检测到 docking_point 也无法触发充电。
5. L1 驱动写死 2 Mbaud；`initialize()` 无返回值检查（失败只会静默无数据）。
6. L1 点云时间戳来自雷达时钟，非主机 `now()`；本车曾因"TF 滞后于扫描时间戳"导致 AMCL 永久堵塞。
7. L1 的 IMU `orientation_covariance` 全 0；若要接 EKF 必须先修协方差（改代码）。
8. 两个 CP2102/CH343 设备都可能是 `serial=0001`（`wheeltec_lidar.rules` 与 `wheeltec_lidar2.rules`
   指向同一别名 `/dev/wheeltec_lidar`）→ 新增设备必须先按序列号分配独立别名。
