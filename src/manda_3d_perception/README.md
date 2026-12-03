# manda_3d_perception

manda 小车的 3D 感知层。**已接入整体框架**（2026-11-11），不是独立工具。

---

## 一句话

RoboSense Airy（网口 3D 雷达）发布的是「逐点**绝对**时间 `timestamp`(float64)」，
而现有 2D 导航栈需要 `/scan`（`LaserScan`, `frame=laser_link`）。
本包补上这条链，让 **`ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py` 无需任何改动就能用 3D 雷达**。

```
UDP 6699 (Airy)
   └─► rslidar_sdk_node ──► /rslidar_points  (PointCloud2, 96线, 10Hz)
            ├─► pointcloud_to_laserscan ──► /scan_be  (best_effort)
            │        └─► scan_qos_relay ──► /scan   (reliable, frame=laser_link)
            │                                  └─► AMCL / slam_toolbox / costmap
            └─► airy_to_lio_node ──► /airy_points_for_lio  (time=相对秒, 给 FAST-LIO2)
```

---

## 接入点（改了哪些现有文件）

| 文件 | 改动 | 备份 |
|---|---|---|
| `src/wheeltec_robot_nav2/launch/robot_base.launch.py` | 新增 `use_airy`（默认 true）/ `use_x10_lidar`（默认 false）/ 切片高度带等参数，Include 本包 `airy_sensors.launch.py` | `.bak_20261111_150000` |
| `src/wheeltec_robot_nav2/param/wheeltec_params/param_manda.yaml` | `global_costmap` 的 `obstacle_layer` → `voxel_layer`；两图都预留 `cloud` 段（默认不启用，见下） | `.bak_20261111_150000` |
| `src/manda_bringup/scripts/manda-localization.sh` | 去掉对已拆除设备 `wheeltec_lidar` / `imu_usb` 的 120 s 白等，改快速检查 | 无（回退用 git checkout） |
| `src/manda_bringup/scripts/manda_modes.py` | 门控里 `lslidar_driver_node` → `LIDAR_PATTERN`（兼容 `rslidar_sdk_node`），否则导航被"驱动数量异常"拒绝 | `.bak_20261111_150000` |
| `src/manda_bringup/scripts/manda.py` | 状态显示同步改名 | `.bak_20261111_150000` |

**因此这些入口现在都自动带 3D 雷达：**

```bash
sudo systemctl restart manda-localization        # 定位服务（含 Airy 链）
ros2 launch wheeltec_nav2 base_localization.launch.py
ros2 launch wheeltec_nav2 slam_mapping.launch.py  # 建图
sudo systemctl start manda-mapping
ros2 run manda_bringup manda map start            # 模块①
ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py # 导航（模块⑤）
ros2 run manda_bringup manda run
```

---

## 文件作用

```
manda_3d_perception/
├── README.md                         本文件
├── package.xml / CMakeLists.txt
├── include/manda_3d_perception/
│   └── airy_time_core.hpp            时间逻辑接口（不依赖 rclcpp，可单测）
├── src/
│   ├── airy_time_core.cpp            t0 选择 / 相对时间 / 单调性 / 回绕
│   ├── airy_to_lio_node.cpp          PointCloud2 适配（给 FAST-LIO2）
│   └── scan_qos_relay_node.cpp       QoS 中继（★ 必需，见下）
├── test/test_airy_time_core.cpp      22 项 gtest
├── config/
│   ├── rslidar_airy.yaml             ★ Airy 雷达配置（关键：use_lidar_clock=false）
│   ├── airy_to_lio.yaml              适配节点参数
│   └── fastlio_airy_DRAFT.yaml       FAST-LIO2 参数【草案，外参待测，不要上线】
└── launch/
    ├── airy_sensors.launch.py        ★ 主入口：雷达 + TF + /scan + 适配
    └── airy_to_lio.launch.py         单独起适配节点（调试用）

诊断工具在仓库根的 tools/airy/（不在包内）：
  probe_pc2.py  probe_pc2_deep.py  diag_monotonic.py  verify_passthrough.py
  coverage_stats.py  imu_stats.py  raw_imu_probe.py  costmap_3d_checker.py
```

---

## 两个必须记住的关键修复

### 1. `use_lidar_clock: false`（否则定位完全不可用）

`config/rslidar_airy.yaml` 里：

```yaml
use_lidar_clock: false   # 原工程那份 config.yaml 是 true
```

原工程 `src/rslidar-workspace/.../config.yaml` 是 `true`（用雷达内部时钟，
实测约 5744 s），与主机 Unix 时间差 **1.79e9 s**。AMCL 的 tf2 MessageFilter
持续报：

```
frame 'laser_link' at time 5744.000 for reason
'the timestamp on the message is earlier than all the data in the transform cache'
```

⇒ **全部扫描被丢弃，`map→odom` 永不发布，导航起不来**。
这与 2026-10-29 那次定位死锁是同一模式。

### 2. `scan_qos_relay_node`（否则工具链全部收不到 /scan）

`pointcloud_to_laserscan`（Humble）用 `SensorDataQoS`(**best_effort**) 发布。
而本工程原有工具（`localization_watchdog`、`pose_memory`、
`tools/check_scan_map_fit.py`）都以 **reliable** 订阅——因为原 X10 驱动是 reliable。

实测报错：

```
New publisher discovered on topic '/scan', offering incompatible QoS.
Last incompatible policy: RELIABILITY
```

于是看门狗误报"从未收到帧数=0"。
`scan_qos_relay_node` 把 `/scan_be`(best_effort) 转成 `/scan`(reliable)，
一个字段都不改。

---

## 实测数据（2026-11-11）

| 项 | 值 |
|---|---|
| 点云帧率 | 8.7~9.9 Hz，间隔 100 ms |
| 点云规模 | 96×900 = 86400 点/帧，`point_step=26` |
| `/scan` 帧率 | 8.9 Hz，720 束 @0.5° |
| `/scan` 有效点 | 窄带(±4cm) **268/720 = 37%**；宽带([-0.10,0.35]) **617/720 = 86%** |
| `/scan` frame | `laser_link`（下游零改动） |
| 适配节点延迟 | 7.3~7.8 ms/帧（86400 点） |
| CPU | 雷达 12.7% + 适配 7.3%；系统 idle 72% |
| 代价图占用（关闭 cloud 后） | 0%（恢复干净） |

---

## ⚠ 当前硬件姿态下的已知限制（必须读）

**雷达是直立安装、垂直视场 0.37°~88.57°（朝上）。**

实测后果：

| 现象 | 数据 | 结论 |
|---|---|---|
| 地面不可见 | z<0 的点占 **0.00%** | 地面/低矮箱体物理不可见 |
| z 中位数 2.65 m | 66% 的点在天花板 | 视场主要朝上 |
| 定位不可信 | `check_scan_map_fit.py` 中位残差 **0.492 m**（<0.10m 仅 19%） | **禁止动车** |
| 3D 进代价图会围死车 | 3 m 窗口占用 **50.9%** | **默认已关闭 cloud 源** |

因此 `param_manda.yaml` 里 **3D 点云源默认关闭**：

```yaml
observation_sources: "scan"        # ★ 启用 3D: 改成 "scan cloud"
```

**启用 3D 障碍源的三个前置条件**：
1. 雷达改为**倒装并抬到 z≈0.55 m**（垂直可见 0~0.52 m，覆盖碰撞高度带），或至少确认水平方向有足够近场回波；
2. `python3 tools/check_scan_map_fit.py` 中位残差 **< 0.06 m**；
3. 启用后 `local_costmap` 占用率回到**个位数 %**。

在此之前请勿发送任何导航目标。

---

## 怎么用

```bash
# 正常流程（3D 雷达自动生效）
sudo systemctl restart manda-localization
ros2 run manda_bringup manda nav start        # 或 manda run

# 单独调试感知链
ros2 launch manda_3d_perception airy_sensors.launch.py
ros2 launch manda_3d_perception airy_sensors.launch.py enable_scan:=false
ros2 launch manda_3d_perception airy_sensors.launch.py \
     scan_min_height:=-0.10 scan_max_height:=0.35

# 诊断
python3 tools/airy/probe_pc2.py /rslidar_points 2
python3 tools/airy/coverage_stats.py /rslidar_points 20
python3 tools/airy/verify_passthrough.py /rslidar_points /airy_points_for_lio 4
python3 tools/airy/costmap_3d_checker.py --timeout 25
```

编译：

```bash
colcon build --symlink-install --packages-select manda_3d_perception
build/manda_3d_perception/test_airy_time_core     # 22 tests
```

---

## 回退

```bash
cd /nvme/sunrise/manda_cpy
BK=.bak_20261111_150000
cp -p src/wheeltec_robot_nav2/launch/robot_base.launch.py$BK            src/wheeltec_robot_nav2/launch/robot_base.launch.py
cp -p src/wheeltec_robot_nav2/param/wheeltec_params/param_manda.yaml$BK src/wheeltec_robot_nav2/param/wheeltec_params/param_manda.yaml
cp -p src/manda_bringup/scripts/manda_modes.py$BK                       src/manda_bringup/scripts/manda_modes.py
cp -p src/manda_bringup/scripts/manda.py$BK                             src/manda_bringup/scripts/manda.py
git -C src checkout -- manda_bringup/scripts/manda-localization.sh
sudo systemctl restart manda-localization
```

彻底移除：`rm -rf src/manda_3d_perception build/manda_3d_perception install/manda_3d_perception`

---

## 未做

- 未编译 `fast_lio` / `livox_ros_driver2`（`COLCON_IGNORE` 未动）
- 未启动 FAST-LIO2，未接管任何定位 TF
- 未改 `ekf.yaml` / URDF / 地图 / IMU 波特率
- 未移动 `COLCON_IGNORE`
- 未发送任何速度或导航目标
