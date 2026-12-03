# 阶段 0 只读核查报告 — 3D 建图 + 3D 点云避障 + Nav2 地面导航

- 日期：2026-11-11
- 性质：**只读核查**。未修改源码/配置/launch/URDF/地图/服务，未安装、未编译、未启停服务、未改网络、未发运动指令。
- 本轮新增文件仅本日志目录。

---

## 0. 结论摘要（含一条否决性发现）

### ★ F-01 否决性发现：Airy 垂直 FOV = 0°~90°（朝上），看不到地面与低矮障碍

实测证据链（纯 UDP 抓包解码，未启动任何 ROS 节点）：

DIFOP（UDP 7788）96 路垂直标定角，按 `[uint8 sign][uint16 value BE]` 3 字节步长解出：
```
vert[0..5]   = 0.37, 0.49, 1.47, 2.51, 3.48, 4.43   (deg)
vert[90..95] = 83.70, 84.68, 85.81, 86.62, 87.62, 88.57
min = 0.37   max = 88.57   跨度 = 88.20   单调递增 100%
```
> 注：单个通道符号位为 1（负号），但数值 0.37 属于噪声级，整体 FOV 为 **从水平向上到近天顶**。

MSOP（UDP 6699）30 包解码，10,058 个有效点的 z 分布（雷达坐标系，+Z 向上）：
```
z: min=0.010  p1=0.068  p5=0.329  p50=2.592  p95=2.685  max=2.733
z < 0 的点占比      : 0.0%
z < 0.05 的点占比   : 0.9%
距离: min=1.59  p50=3.24  max=5.43
```
最近距离 1.59 m、大量点集中于 z≈2.6 m ⇒ 正对天花板；**没有任何负 z 点 ⇒ 地面完全不可见**。

官方手册 <airy用户手册.pdf> 第 9 页原文：
> Airy 的 FOV 在水平方向的角度范围是 0 ~ 360°,在垂直方向的角度范围是 0~90°，
> 角度间隔为约为 0.947° 分布。96 路通道与真实的垂直角度对应关系如图 2 所示。

规格表原文：
> 水平视场角 360° / 垂直视场角 0~90° / 垂直角分辨率 0.947° / 96 线
> 盲区 0.1 m / 帧率 10 Hz / 转速 600 / 出点数 856,320 pts/s

**后果（按当前"装在原 2D 位置 z≈0.36 m 直立安装"）**：
- 可见世界 = `z_abs ≥ 0.36 m`；碰撞高度带 `0 ~ 0.36 m` **完全不可见**
- 验收项 A（地面低矮箱体）**物理不可能通过**
- 验收项 B（悬空横杆，>0.36 m）可测
- 验收项 C（高处结构）可测
- FAST-LIO2 无地面约束 ⇒ **z/roll/pitch 弱可观测**，长时间建图会高程漂移

**可选出路（均需设计师书面裁定，本轮不执行）**：

| 方案 | 垂直覆盖 | 低矮箱体 | 悬空横杆 | 说明 |
|---|---|---|---|---|
| S1 保持直立，抬高 | 0.5 m 以上 | ❌ | ✅ | 只有上半空间可见 |
| S2 **倒装（roll=π）** | 雷达水平面以下全部 | ✅ | 若横杆低于雷达面则 ✅ | 需 TF roll=π、外参重定义 |
| S3 倒装 + 抬到 z≈0.55 m | 0 ~ 0.55 m | ✅ | ✅（<0.55 m） | **唯一能覆盖整个碰撞高度带的方案** |
| S4 倾斜（pitch≈-45°） | -45°~+45° 混合 | 部分 | 部分 | 两端都有盲区 |

⇒ 推荐 **S3**：倒装并抬高至车顶以上约 0.15~0.20 m，使雷达水平面 ≈ 0.52~0.57 m，
垂直可见 0~0.52 m，覆盖整车碰撞高度并留安全余量；同时地面可见 ⇒ FAST-LIO2 有地面约束。

---

## 1. 实际工程、节点、话题及 TF 链路

### 1.1 版本基线
```
ROS_DISTRO            = humble
OS                    = Ubuntu 22.04.5 LTS, aarch64, 6.1.158-rt58 PREEMPT_RT
Nav2 运行时           = /opt/ros/humble, 1.1.20-1jammy.20260607（二进制包）
Nav2 工作区源码       = src/navigation2-humble, 1.1.6  ← 版本不匹配，运行时不用它
ROS_DOMAIN_ID         = 42（systemd Environment）
安装方式              = colcon --symlink-install（install/*/share 指向 src/*）
```

### 1.2 当前常驻节点（`systemctl status manda-localization`，实测 `ros2 node list`）
```
/chassis_bridge_node        CAN 底盘 + /odom_wheel + /battery_state + /chassis/motion_state
/ekf_filter_node            robot_localization，odom_combined→base_footprint（world_frame=odom_combined）
/imu_driver                 wit_ros2_imu → /imu/data_raw（当前设备已拆，串口打开失败）
/robot_state_publisher      manda.urdf，静态 TF：base_link / laser_link / imu_link
/base_to_radar              static TF base_footprint→radar
/lslidar_driver_node        X10 → /scan（当前设备已拆，open serial 失败）
/map_server                 /map
/amcl                       map→odom_combined（当前无 /scan ⇒ 不发布）
/lifecycle_manager_localization
/pose_memory                /amcl_pose 持久化
/localization_watchdog      tools/localization_watchdog.py
```

### 1.3 实测 TF 状态
```
$ ros2 run tf2_ros tf2_echo map base_footprint
Invalid frame ID "map" passed to canTransform argument target_frame - frame does not exist
```
原因链（与历史记录一致）：`/scan` 无数据 → AMCL 无输入 → 不发布 `map→odom_combined`。
`odom_combined→base_footprint` 正常（watchdog 实测 21 ms / 85 帧）。

### 1.4 现有 TF 链（建图/定位/导航三种模式的实际发布者）

| 阶段 | map | odom_combined | base_footprint | 传感器的帧 |
|---|---|---|---|---|
| 建图（slam_toolbox） | slam_toolbox 发布 map→odom_combined | EKF 发布 odom_combined→base_footprint | robot_state_publisher | laser_link / imu_link / radar |
| 定位（AMCL，当前） | AMCL 发布 map→odom_combined | EKF 发布 | 同上 | 同上 |
| 导航（Nav2） | 不发布，仅消费 | 同上 | 同上 | 同上 |
| **FAST-LIO2（新增）** | 发布 **camera_init→body** | 不参与 | 不参与 | 无 |

**FAST-LIO2 的 frame 名与现有树完全不重叠**（`camera_init` / `body`），必须显式桥接，否则 TF 分裂成两棵树。

### 1.5 Airy 驱动现状
```
源码   src/rslidar-workspace/src/rslidar_sdk-v1.5.17/
已编译 install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node（symlink → build/）
配置   src/rslidar-workspace/src/rslidar_sdk-v1.5.17/config/config.yaml
```
配置实测值：
```yaml
msg_source: 1          lidar_type: RSAIRY
msop_port: 6699        difop_port: 7788      imu_port: 6688
min_distance: 0.2      max_distance: 200
use_lidar_clock: true  ←★ 用雷达时钟
dense_points: false    ts_first_point: true
start_angle: 0         end_angle: 360
ros_frame_id: rslidar
ros_send_point_cloud_topic: /rslidar_points
ros_send_imu_data_topic:    /rslidar_imu      ← 不使用
ros_recv_packet_topic:      /rslidar_packets
```
点云字段（`source_pointcloud_ros.hpp:305-320`，`POINT_TYPE=XYZIRT`，`strings` 已确认）：
```
x, y, z      FLOAT32
intensity    FLOAT32
ring         UINT16      (0..95)
timestamp    FLOAT64     ← 逐点【绝对时间·秒】，非相对偏移
```
QoS：`create_publisher<PointCloud2>(topic, 100)` = RELIABLE / KeepLast(100)。

网络实测：
```
eth0  DOWN  192.168.1.102/24          ← 与 eth1 重复 IP（隐患）
eth1  UP    192.168.1.102/24 + 192.168.127.10/24   ← 雷达接这里
wlan0 UP    192.168.110.128/24
can0  UP    bitrate 500000
ARP: 192.168.1.200 dev eth1 lladdr 08:48:57:15:da:22 STALE
DIFOP: lidar_ip=192.168.1.200  dest_ip=192.168.1.102  rpm=600 → 10.0 Hz
UDP 实测（3 s）: 6699 = 2240 pkt/s (384 点/包 = 860,160 点/s)
                 7788 = 1.3 pkt/s
                 6688 = 200 pkt/s (雷达内置 IMU，200 Hz，不使用)
eth1 收包速率  : 2445 pkt/s, 23 Mbit/s
```
驱动**未被任何 launch 引用**（`grep -rIln rslidar src/manda_bringup src/wheeltec_robot_nav2 src/turn_on_wheeltec_robot_01` 为空）。
`start.py` 内 `config_file` 硬编码 `/home/sunrise/manda/src/...`（本机不存在）⇒ 不可用。

### 1.6 原独立 IMU 现状
```
驱动   src/wit_ros2_imu/wit_ros2_imu/wit_ros2_imu.py（Python）
launch src/wit_ros2_imu/launch/wit_imu.launch.py
       port = /dev/serial/by-id/usb-Silicon_Labs_CP2102_..._0002-if00-port0
       baud = 9600
输出   /imu/data_raw，frame_id = imu_link
```
协议实测（`wit_ros2_imu.py:30-75`）：
- 11 字节/帧；`0x51`(加速度) / `0x52`(角速度) / `0x53`(姿态角) / `0x54`(磁场)
- **只在 `0x52` 帧才发布** ⇒ 每周期只发 1 条 `/imu/data_raw`
- 单位：加速度 `×16×9.8`（g→m/s²）；角速度 `×2000×π/180`（°/s→rad/s）；姿态角 ×180（→deg）
- 协方差：`angular_velocity_covariance[ii]=1e-3`；`orientation_covariance` 与
  `linear_acceleration_covariance` **全 = -1.0（无效）**

**波特率上限推算（关键）**：
```
9600 baud ⇒ 960 B/s
每周期 3~4 帧 × 11 B = 33~44 B
⇒ /imu/data_raw 理论上限 ≈ 22~29 Hz
```
驱动 `baud_map = {9600:B9600, 115200:B115200, 460800:B460800}` ⇒ 可提到 460800（需同时改 IMU 内部波特率）。

**对 FAST-LIO2 有害的三处逻辑**（`wit_ros2_imu.py:300-360`）：
1. `wz_out = wz_raw - self.bias_z_` — 预先扣零偏；FAST-LIO 自己估计 `b_gyr_cov`，二者叠加
2. `if abs(wz_out) < gyro_deadband_: wz_out = 0.0` — **角速度死区会抹掉 LIO 需要的微小转动**
3. 标定期间（约 2 s warmup + 50 样本 ≈ 4.9 s）发 `wz=0` 且协方差 1e6 ⇒ LIO 静止初始化会失败

好消息：`laserMapping.cpp` / `IMU_Processing.hpp` **不读消息里的协方差**，只用配置项
`acc_cov/gyr_cov` ⇒ 协方差 `-1` 不影响 LIO。

### 1.7 FAST-LIO2 现状
```
src/fast_lio/COLCON_IGNORE          ← 存在（被 colcon 跳过）
build/fast_lio, install/fast_lio    ← 不存在（从未编译）
src/livox_ros_driver2/COLCON_IGNORE ← 也存在，而 fast_lio 硬依赖它
```
依赖证据：
```
src/fast_lio/preprocess.h:5   #include <livox_ros_driver2/msg/custom_msg.hpp>
src/fast_lio/package.xml      <depend>livox_ros_driver2</depend>
```
⇒ **fast_lio 当前不可编译**：需同时启用 `livox_ros_driver2` 与 `fast_lio` 两个包。

可执行名：`fastlio_mapping`（`CMakeLists.txt:95`）。
启动：`ros2 launch fast_lio mapping.launch.py config_file:=<yaml>`（默认 `mid360.yaml`）。

点云 handler 分发表（`preprocess.cpp:74-90`，`lidar_type` 参数）：
```
0 = default_handler   pcl::PointXYZI  （只要 x,y,z,intensity；curvature=0，无逐点时间）
1 = avia_handler      livox CustomMsg
2 = velodyne_handler  velodyne_ros::Point {x,y,z,intensity,float time,uint16 ring}
3 = oust64_handler    ouster_ros::Point
4 = mid360_handler    livox LivoxPointXyzitl
```
唯一把 `lid_topic` 配成 `/rslidar_points` 的是 `config/velodyne.yaml`：
```yaml
lid_topic: "/rslidar_points"
imu_topic: "/rslidar_imu"      ←★ 用的是雷达内置 IMU（用户明确禁止）
lidar_type: 2                  ← velodyne_handler
scan_line: 32                  ←★ Airy 是 96 线
blind: 2.0                     ← 盲区 2 m，过大（Airy 盲区 0.1 m）
timestamp_unit: 2              ← 微秒
map_file_path: "/home/sunrise/manda/map.pcd"   ←★ 路径不存在
extrinsic_T: [0,0,0] / extrinsic_R: 单位阵      ← 未标定
```

## 2. 已核实事实与历史记录的差异

| # | 历史记录 / 假设 | 本次实测 | 影响 |
|---|---|---|---|
| D-01 | 3D 雷达垂直视场可用（沿用 L1 的 360°×90° 概念） | **Airy 垂直 0~90°，朝上，地面不可见** | 否决验收项 A，见 F-01 |
| D-02 | `velodyne.yaml` 可直接改 `imu_topic` 使用 | 还需改 `scan_line` 32→96、`blind` 2.0→0.1、`map_file_path`、外参 | 单改一行不够 |
| D-03 | FAST-LIO 只要删 COLCON_IGNORE 即可编译 | `livox_ros_driver2` 也被忽略，且是硬依赖 | 需同时启用两包 |
| D-04 | rslidar 点云可直接喂 FAST-LIO | 字段名 `timestamp` vs 需 `time`；且是**绝对时间** | 必须写适配代码 |
| D-05 | STVL 三维障碍层 | **未安装**（`ros2 pkg prefix spatio_temporal_voxel_layer` 失败，无 `libspatio*`） | 需改路线或编译 STVL |
| D-06 | 局部代价图用 2D ObstacleLayer | `local_costmap` 已经是 **`voxel_layer`**，只是 `data_type: LaserScan` | 只需改 data_type/topic |
| D-07 | 全局代价图也需要 3D | 全局是 `static_layer + obstacle_layer(LaserScan) + inflation_layer` | 需替换 obstacle_layer |
| D-08 | 多模式只看一张图 | `crab_to_pose` 用两套：`costmap_topic=/global_costmap/costmap`（预检）+ `run_costmap_topic=/local_costmap/costmap`（运行中）；`multimode_leg_executor.costmap_topic=/global_costmap/costmap` | **两张图都要接 3D** |
| D-09 | 机器有余量跑 LIO | `load average 6.58 / 5.60 / 5.19`，**6 核已满载**；1073 线程 | 新增 LIO 极可能压垮 |
| D-10 | `/PowerVoltage` 存在 | 不存在；电压在 `sensor_msgs/BatteryState @ /battery_state`（49.81 V） | 安全红线需更正 |
| D-11 | 生效地图 = `WHEELTEC.big.yaml` | `manda.env:26` 实际是 `MANDA_MAP_FILE=.../WHEELTEC.yaml`，`.big` 被注释 | 需核对 `WHEELTEC.yaml` 是否存在 |
| D-12 | Nav2 源码可改 | 运行时用 `/opt/ros/humble` **1.1.20**；工作区源码是 **1.1.6** | 改源码无效，只能用参数/插件 |

## 3. FAST-LIO2 + 原独立 IMU 的适配结论

**结论：可做，但需要 3 件"最小适配"，且 IMU 频率是硬短板。**

### 3.1 点云格式适配（必须写代码）

| 项 | rslidar 实发 | FAST-LIO `velodyne_ros::Point` 需要 | 差异 |
|---|---|---|---|
| 时间字段名 | `timestamp` | `time` | **不匹配** |
| 时间类型 | FLOAT64 | FLOAT32 | 不匹配 |
| 语义 | **逐点绝对时间**（≈1.79e9 s） | **相对帧起始的偏移** | **致命** |
| ring | UINT16 0..95 | UINT16 | 匹配 |

若强行用 `lidar_type: 2`：`pcl::fromROSMsg` 找不到 `time` 字段 ⇒ `time=0` ⇒
`given_offset_time=false` ⇒ 走"用 ring+yaw 反推时间"的老路径（`omega_l = 0.361*SCAN_RATE`，
是 Velodyne 360°/scan 的模型），对 Airy（0.4° 水平分辨率、非均匀）**会有畸变补偿误差**。

⇒ **必须新增一个转换节点**，`time = timestamp - header.stamp`（float32 相对秒）。
范围：单个 C++ 节点，约 120 行，只做字段搬运，不改任何现有包。

若仍用 `lidar_type: 0`（`default_handler`）可**零代码**跑通，但点云无逐点时间 ⇒ 无运动畸变补偿
（0.1 m/s 时一帧位移 0.01 m，影响小；1 m/s 时 0.1 m，影响明显）。

### 3.2 参数适配（只改新建 yaml，不动现有文件）
```
lid_topic:    /airy_points_for_lio     (转换节点输出)
imu_topic:    /imu/data_raw            (原独立 IMU，不用 /rslidar_imu)
lidar_type:   2                        (velodyne_handler)
scan_line:    96                        (原 32)
scan_rate:    10
timestamp_unit: 0                       (秒 —— 与转换节点输出一致时必须核实)
blind:        0.2                       (原 2.0；Airy 盲区 0.1 + 余量)
fov_degree:   360
det_range:    30
extrinsic_T / extrinsic_R               (必须实测，见 §8)
```

### 3.3 IMU 适配（三处必须处理，均属改现有代码，需批准）

| 问题 | 现象 | 处置 |
|---|---|---|
| 输出率 22~29 Hz | LIO 帧间（0.1 s）只有 2~3 个 IMU 样本，积分误差大、易振荡 | ①改 `baud` 9600→460800（1 行 launch）②用 WIT 上位机把 IMU 内部输出率设到 100~200 Hz |
| `wz` 死区 | 微小转动被抹平，LIO 航向更新受阻 | 给 `gyro_deadband_` 加参数或置 0（改 Python 1 处） |
| 标定期发 `wz=0`（约 5 s） | LIO 静止初始化失败 | 建图前先等 IMU 标定完成再启动 LIO（操作约束，零改动） |

**不允许**改用 `/rslidar_imu`（用户明令）；且它也**不能**用：`orientation_covariance` 未赋值，
`demand` 200 Hz 但加速度/角速度未标定，与雷达外参为 `{-0.0077,-0.0147,0.0067}` 且轴系翻转
（`Airy坐标系.png`：雷达 X ↔ IMU -Y，雷达 Y ↔ IMU -X，雷达 Z ↔ IMU -Z）。

### 3.4 编译结论
```
需启用：src/livox_ros_driver2/COLCON_IGNORE  → 移走
        src/fast_lio/COLCON_IGNORE          → 移走
依赖：PCL / Eigen / OpenMP（CMakeLists 已 find_package）
```
⇒ **必须编译**，与"本轮不编译"冲突，属闸 2 范畴。

## 4. 三维建图 / 定位 / 点云避障 / Nav2 的接口关系

### 4.1 数据流（建议架构）
```
Airy (UDP 6699) ─► rslidar_sdk_node ─┬─► /rslidar_points  (PointCloud2, ring, timestamp)
                                      └─► /rslidar_imu     (不使用)
                                             │
             ┌───────────────────────────────┴──────────────────┐
             │                                                  │
      [建图/定位支路]                                     [避障支路]
             │                                                  │
   airy_to_lio (time=stamp−header)                     （直接用原始点云）
             │                                                  │
     /airy_points_for_lio                                       │
             │                                                  ▼
   FAST-LIO2 (fastlio_mapping)                      Nav2 VoxelLayer
   + /imu/data_raw (原 IMU)                          observation_sources: cloud
             │                                       data_type: PointCloud2
   ┌─────────┴──────────┐                             min/max_obstacle_height
   │                    │                             z_voxels/z_resolution
/Odometry          /cloud_registered                        │
camera_init→body   (三维地图)                               ▼
   │                    │                            global/local costmap
   ▼                    ▼                                    │
 TF 桥接            保存 .pcd                          planner/controller
   │                                                + crab_to_pose / leg_executor
   ▼
 map→odom_combined（或 map→base_footprint）
   │
   ▼
 AMCL / Nav2（闸3 之后）
```

### 4.2 TF 发布关系（必须严格互斥）

| 阶段 | 谁发 `map→odom_combined` | 谁发 `odom_combined→base_footprint` | 谁发 `camera_init→body` |
|---|---|---|---|
| 闸2 建图 | **不发布**（FAST-LIO 只发 camera_init→body） | **停 EKF** 或 由桥接发布 | FAST-LIO |
| 闸3 定位 | 静态/动态修正 `map→camera_init`（由重定位模块给出） | 由桥接把 FAST-LIO 输出映射为 odom→base | FAST-LIO |
| 闸4~ 导航 | AMCL 不启动（用 LIO 位姿）**或** AMCL 用 3D 投影的 /scan | 同上 | FAST-LIO |

**红线**：任一时刻 `map` / `odom_combined` / `base_footprint` 每条边只能有一个发布者。
当前若同时启动 fast_lio + ekf，会出现两棵树（`camera_init/body` 与 `odom_combined/base_footprint`），
RViz 会显示模型消失或闪烁 —— 这是必须避免的。

### 4.3 "已有地图定位"（用户强调不得混淆）
`/cloud_registered` 保存的 `.pcd` 只是**点云**，不含位姿图。
在已保存地图中重新定位需要额外能力，**FAST-LIO2 本身不提供**：
- 方案 L1：用保存的点云做 NDT/GICP 全局对齐 → 得到 `map→camera_init` 修正
  （可用 `small_gicp`/`ndt_omp`，**本机未安装**，需新增依赖）
- 方案 L2：从三维地图切片生成 2D 图，继续用 AMCL 定位（复用现有工具
  `tools/relocalize_by_scan.py` 的全局搜索思路）
- 方案 L3：保存 LIO 位姿图（如 `interactive_slam`），本机未安装

⇒ **闸 3 需要设计师选型；本轮无法给出"已完成"结论。**

### 4.4 三维地图 → 二维导航图
`pcd_save_en: true` + `interval: -1` ⇒ 所有帧存成单个 `.pcd`（`map_file_path`）。
生成 2D 图有三种方式（均不改现有代码）：
1. `pcl_ros` + `pointcloud_to_laserscan` 离线切片 → 再用 `map_server` 的 `map_saver`
2. 用现成 `tools/` 脚本风格写离线切片（新增脚本）
3. 直接用 slam_toolbox 的 2D 结果（**但那就不是三维建图了，不满足目标 1**）

关键约束：2D 图的 `origin` / `resolution` / 尺度必须与 3D 点云同一坐标系，且**不得覆盖**现有
`WHEELTEC.yaml`（红线：已有地图不得改写）。

## 5. 拟修改文件清单（**全部未执行**）

### 5.1 新增包 `src/manda_3d_perception/`（全新，不动任何现有包）

| 绝对路径 | 作用 | 类型 |
|---|---|---|
| `/nvme/sunrise/manda_cpy/src/manda_3d_perception/README.md` | 新 readme（独立，不覆盖旧 readme） | 新增 |
| `.../package.xml` | 包描述；依赖 `rclcpp` `sensor_msgs` `pcl_conversions` `pcl_ros` | 新增 |
| `.../CMakeLists.txt` | 只编译 1 个节点 `airy_to_lio` | 新增 |
| `.../src/airy_to_lio.cpp` | 点云适配：`timestamp(绝对,float64)` → `time(相对,float32)`，保留 `ring` | 新增 |
| `.../config/fastlio_airy.yaml` | FAST-LIO2 参数（96 线 / 原 IMU / 外参） | 新增 |
| `.../config/costmap_3d_patch.yaml` | Nav2 代价图 3D 障碍层片段（供 include 或手工合并） | 新增 |
| `.../launch/lio_mapping.launch.py` | 闸 2：rslidar + IMU + airy_to_lio + fastlio + TF 桥 | 新增 |
| `.../launch/obstacle_3d.launch.py` | 闸 5：只把点云接入代价图（不启 LIO） | 新增 |
| `.../launch/lio_relocalize.launch.py` | 闸 3：在已保存地图中定位（待选型后实现） | 新增 |

### 5.2 需要改动的现有文件（**红线，需书面批准**）

| 绝对路径 | 改动 | 原因 | 风险 |
|---|---|---|---|
| `src/wheeltec_robot_nav2/param/wheeltec_params/param_manda.yaml` | `local_costmap.voxel_layer` 增 `cloud` 源（`data_type: PointCloud2`）；`global_costmap.obstacle_layer` → `voxel_layer` + PointCloud2 | 3D 点云必须进两张图（D-08） | **高**（导航核心参数） |
| `src/livox_ros_driver2/COLCON_IGNORE` | 移走（改名为 `.bak_20261111`） | fast_lio 硬依赖 | 低 |
| `src/fast_lio/COLCON_IGNORE` | 移走 | 才能编译 | 低 |
| `src/wit_ros2_imu/launch/wit_imu.launch.py` | `baud` 9600→460800 | LIO 需要 ≥100 Hz | 中（影响 EKF 输入） |
| `src/wit_ros2_imu/wit_ros2_imu/wit_ros2_imu.py` | `gyro_deadband_` 参数化并默认 0 | LIO 需要真实微小角速度 | 中（EKF 可能抖） |
| `src/wheeltec_robot_urdf_01/.../urdf/manda.urdf` | 新增 `airy_link` + fixed joint | 3D 雷达外参（红线） | **高** |

### 5.3 明确不改（避免误伤）
- `ekf.yaml`（EKF 标定，红线）
- 轮速标定、`manda_param.yaml`
- 现有地图 `WHEELTEC*.yaml/pgm`
- Nav2 核心源码（运行时是 1.1.20 二进制，改了也无效 —— D-12）
- `autocharge.zip`（排除）
- 宇树 L1 相关（排除）

## 6. 各阶段命令、预期输出、通过条件、失败检查

### 闸 0：数据/版本/启动链（本轮已完成，结论见 §1、§2）

### 闸 1：雷达 + 原 IMU 数据验证
```bash
# 1) 雷达
source /opt/ros/humble/setup.bash; source /nvme/sunrise/manda_cpy/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 run rslidar_sdk rslidar_sdk_node --ros-args \
  -p config_path:=/nvme/sunrise/manda_cpy/src/rslidar-workspace/src/rslidar_sdk-v1.5.17/config/config.yaml
# 另开
ros2 topic hz /rslidar_points                      # 期望 ≈10 Hz
ros2 topic echo /rslidar_points --field header.frame_id --once   # rslidar
ros2 topic echo /rslidar_points --field width --once             # ≈86000/帧
```
**通过**：hz 9.5~10.5；frame_id=rslidar；单帧点数 ≥60000。
**失败检查**：①无数据→查 `ip neigh`、`dest_ip` 是否 = 本机 eth1 IP ②点数 0→查 `min_distance`
③帧率减半→查 `eth0` 双 IP 干扰。

```bash
# 2) IMU（需先插回设备）
ros2 topic hz /imu/data_raw                        # 期望 20~29 Hz（9600 baud 上限）
ros2 topic echo /imu/data_raw --field linear_acceleration --once
ros2 topic echo /imu/data_raw --field angular_velocity --once
```
**通过**：hz ≥20；静止 `az ≈ +9.8`（重力在 Z 正方向才算坐标方向正确）；`|wz| < 0.01 rad/s`。
**失败检查**：`az ≈ -9.8` ⇒ 轴系反了，需记录（不改，先回报）；
协方差 `-1` 属已知（不影响 LIO）。

```bash
# 3) 时间基（必须做）
ros2 topic echo /rslidar_points --field header.stamp --once   # 与 date +%s.%N 比
date +%s.%N
```
**通过**：`|stamp − now| < 0.5 s` 且连续帧单调递增。
**失败检查**：偏差 > 数秒 ⇒ `use_lidar_clock` 改 `false`（需批准）。

### 闸 2：FAST-LIO2 三维建图与保存
```bash
# 前置（需批准）
mv src/livox_ros_driver2/COLCON_IGNORE src/livox_ros_driver2/COLCON_IGNORE.bak_20261111
mv src/fast_lio/COLCON_IGNORE        src/fast_lio/COLCON_IGNORE.bak_20261111
colcon build --symlink-install --packages-select livox_ros_driver2 rslidar_msg rslidar_sdk fast_lio manda_3d_perception
```
```bash
ros2 launch manda_3d_perception lio_mapping.launch.py
ros2 topic hz /Odometry                 # 期望 ≈10 Hz
ros2 topic hz /cloud_registered         # 期望 ≈10 Hz
ros2 run tf2_ros tf2_echo camera_init body   # 应持续有输出
```
**通过**：`/Odometry` 10 Hz；静止 60 s 内 `body` 位置漂移 < 0.05 m；
`/Laser_map` 点数随时间增长；退出后 `map_file_path` 生成 `.pcd` 且 >10 MB。
**失败检查**：①`/Odometry` 卡住→IMU 未就绪（等标定完再启动）②点云糊→`time` 适配错误
③z 发散→无地面约束（F-01，倒装后应改善）④进程 OOM→`load average` 已 6.58，需先降负载。

### 闸 3：已有地图定位及 TF 衔接（**选型未定，本轮只列判据**）
**通过**：冷启动后 `map→base_footprint` 可达；与上次断电前位姿差 < 0.2 m / 2°；
`ros2 run tf2_ros tf2_echo map base_footprint` 持续输出。
**失败检查**：两条 TF 链同时存在（`camera_init` 与 `odom_combined` 各自为根）⇒ 桥接错误。

### 闸 4：导航地图生成
**通过**：生成的 `.yaml`/`.pgm` 与三维点云同原点、同尺度（抽查 3 个已知墙角，误差 < 0.1 m）；
**不覆盖**原有 `WHEELTEC*.yaml`。

### 闸 5：三维点云障碍层及静止测试
```bash
ros2 launch manda_3d_perception obstacle_3d.launch.py   # 或用改好的 nav2 参数重启
ros2 topic info /local_costmap/voxel_grid --verbose     # publish_voxel_map: True 时存在
ros2 topic hz /local_costmap/costmap                    # 期望 ≈2 Hz（publish_frequency）
```
**通过**：`ros2 topic echo /local_costmap/costmap` 中障碍位置随实体障碍移动；
`min_height/max_height` 与实车碰撞高度一致。

### 闸 6：Nav2 与多模式验证
**通过**：`crab_to_pose` 预检（读 `/global_costmap/costmap`）与运行中复检
（读 `/local_costmap/costmap`）**都能**看到立体障碍并拒绝；`multimode_leg_executor` 同样。

### 闸 7：启动固化与回退
**通过**：全流程启动脚本可一键复现；回退步骤逐条验证过。

## 7. 立体避障证据链采集办法

对每个测试障碍，按 7 环取证（缺一环即判未通过）：

| 环节 | 采集命令 | 判据 |
|---|---|---|
| ① 真实位置/尺寸/高度 | 卷尺 + 记录表（含雷达安装高度） | 三项都有数值 |
| ② 原始点云有回波 | `ros2 topic echo /rslidar_points --once` 后用 `python3 -c` 统计障碍包围盒内点数 | 点数 > 100 |
| ③ 预处理后仍保留 | 同上，针对转换后/过滤后话题 | 点数 > 50 |
| ④ 障碍层收到 PointCloud2 | `ros2 topic info /rslidar_points --verbose`（看 subscription count）+ `ros2 topic hz` | 订阅数 ≥1 |
| ⑤ 代价图变化 | `ros2 topic echo /local_costmap/costmap --once` 取障碍处索引，前后对比 | cost 由 0 → ≥253 |
| ⑥ 规划/控制响应 | `ros2 topic echo /plan`、`/cmd_vel`、`/chassis/motion_state` | 有绕行或零速 |
| ⑦ 移走后更新 | 移开后再取同一索引 | cost 回落（raytrace 生效） |

**悬空横杆专项**（验收 B）：
- 必须记录横杆底面高度 `h_bar`
- 必须证明 `h_bar` **不在**原单层 `/scan` 平面内：`|h_bar − 0.3716| > 0.15 m`
- 必须证明 `/scan`（若有）在该方位**无回波**，而 `/rslidar_points` **有回波**
- 必须证明代价图在横杆投影位置变化

**禁止**：仅凭 RViz 截图、仅凭 yaml 里写了插件、仅凭话题存在，判定通过。

## 8. 必须补测的参数与测量方法

| # | 参数 | 测量方法 | 阻塞闸 |
|---|---|---|---|
| M-01 | **雷达安装姿态与高度**（决定 F-01） | 卷尺量底部安装面到车顶/地面；用水平仪确认是否直立；或看 `/rslidar_points` 在 RViz 中 z 分布 | 闸2/5 |
| M-02 | `laser_link → rslidar` 平移 | 卷尺量雷达光心相对车体前/左/上 | 闸1/2 |
| M-03 | `airylink → imu_link` 旋转+平移 | 相对位姿标定（LI-Init 或手测） | 闸2 |
| M-04 | IMU 轴向（`az` 符号） | `ros2 topic echo /imu/data_raw` 静止看 `az` | 闸2 |
| M-05 | IMU 实际输出率与波特率上限 | `ros2 topic hz /imu/data_raw`；改 baud 后再测 | 闸2 |
| M-06 | 雷达-IMU 时间偏差 | `time_offset_lidar_to_imu` 标定 / 比对 stamp | 闸2 |
| M-07 | 车体碰撞高度范围 | 车体尺寸 0.73×0.50×0.36（URDF 已给）+ 载荷实测 | 闸5 |
| M-08 | CPU/内存余量 | 启动 LIO 后 `uptime` / `top` / `ros2 topic hz` 看 TF 延迟 | 闸2 |
| M-09 | 电压阈值 | `/battery_state.voltage`（当前 49.81 V） | 全部车载闸 |
| M-10 | 2D 图与 3D 图配准误差 | 抽 3 个墙角比对 | 闸4 |

## 9. 未解决问题与回退办法

### 仍未解决
1. **F-01 安装姿态**：直立装看不到低矮障碍，必须设计师裁定 S1~S4。
2. **STVL 路线**：未安装；是编译 STVL 还是用 Nav2 原生 VoxelLayer（推荐后者，零依赖）。
3. **定位选型**：闸 3 用 NDT/small_gicp 还是 2D 切片 + AMCL。
4. **性能**：`load average 6.58/6`，LIO 极可能跑不动；需先降负载（停 VS Code server 等）。
5. **IMU 频率**：22~29 Hz 对 LIO 偏低，是否批准改波特率 + 改硬件输出率。
6. **`/PowerVoltage` → `/battery_state`** 更正与阈值。
7. **`WHEELTEC.yaml`** 是否存在（`manda.env` 指向它）。

### 回退办法（每条改动都要能一键回退）
| 改动 | 回退 |
|---|---|
| 移走 COLCON_IGNORE | `mv *.bak_20261111 COLCON_IGNORE` |
| 新增 `manda_3d_perception` | 删目录 + `rm -rf build/install/manda_3d_perception` |
| 改 `param_manda.yaml` | `cp param_manda.yaml.bak_<ts> param_manda.yaml` + 重启 nav2 |
| 改 `wit_imu.launch.py` / `wit_ros2_imu.py` | 同 `.bak_<ts>` 覆盖 |
| 改 `manda.urdf` | 同 `.bak_<ts>`；`robot_state_publisher` 重启 |

### 本轮明确未做（避免误报）
- 未编译任何包
- 未启停任何服务
- 未改网络（`eth0` 双 IP 未处理）
- 未插拔设备
- 未发送任何速度/导航目标
- 未创建 `src/manda_3d_perception/`（仅给出设计）
