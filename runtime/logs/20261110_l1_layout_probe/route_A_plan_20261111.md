# 2026-11-11 L1 建图导航：布局确认与改动预演（未执行任何修改）

## 一、确认后的硬件布局

| 项 | 状态 |
|---|---|
| L1 3D 雷达 | 装在**原 2D 雷达（X10）的位置**，即 `laser_link`：x=0.262, z=0.3716（距车头端面 103 mm，距车顶 11.6 mm） |
| WIT IMU 板 | 仍在原位，沿 **-x 后移 30 mm**：`0.18515` → `0.15515` |
| 后置 2D 雷达 / 自动充电 | **本次不考虑** |
| 导航栈 | 仍为 2D（slam_toolbox 建图 / AMCL 定位 / Nav2 规划控制） |

## 二、IMU 后移 3 cm 的影响（核实结论）

`src/turn_on_wheeltec_robot_01/config/ekf.yaml`：
```
imu0: /imu/data_raw
imu0_config: [false,false,false, false,false,false, false,false,false,
              false,false,true,  false,false,false]      # 仅 yaw 角速度
```
- robot_localization 融合**角速度**时不依赖传感器安装位置 ⇒ **后移 3 cm 对 EKF 输出、里程计、定位、建图无影响**。
- 受影响的只有 TF `imu_link` 的位置（rviz 显示、未来 3D SLAM 外参）。
- `manda.urdf` 与 `manda.xacro` 两份都写着 `imu_joint origin xyz="0.18515 0 0.3716"`；
  实际加载的是 `manda.urdf`（`robot_mode_description.launch.py` 明确引用 `manda.urdf`）。
- **建议：本阶段不改 URDF**（零风险），等 L1 外参一起改一次，避免两次改外参、两次验证。

## 三、两条技术路线的现状

### 路线 A：L1 → `pointcloud_to_laserscan` → `/scan`（frame=`laser_link`）→ 现有 2D 栈
现成可用，**`manda_cpy` 可零文件改动**：
1. 原 X10 驱动因设备已拆而自然失败（实测 `Error: Unable to open serial port: /dev/wheeltec_lidar`），**不占用 `/scan`**。
2. L1 驱动在独立工作区 `/nvme/sunrise/l1_ws`，不污染 `manda_cpy/src`。
3. `pointcloud_to_laserscan` 全部参数可命令行给。
4. `laser_link → unilidar_lidar` 的 static TF 可用 `static_transform_publisher` 命令行发。
5. 下游消费方（已核实）：
   - `mapper_params_online_async.yaml`: `scan_topic: /scan`, `max_laser_range: 25.0`, `resolution: 0.05`, `odom_frame: odom_combined`
   - `param_manda.yaml:66` `scan_topic: scan`；`:896-902` local costmap `observation_sources: scan`, `topic: /scan`, `data_type: LaserScan`
   ⇒ 只要 `/scan` 的 **frame_id 仍是 `laser_link`**，建图/定位/导航全部不用改。

### 路线 B：3D SLAM（Point-LIO / FAST-LIO）
- `src/fast_lio` 存在但**带 `COLCON_IGNORE`（被禁用）**，依赖 `livox_ros_driver2`，
  `config/` 只有 `avia/horizon/mid360/ouster64/velodyne`，**无 unilidar 配置**，
  且未被任何 launch 接线（`grep fast_lio src/manda_bringup src/wheeltec_robot_nav2` 为空）。
- 即使跑通 3D 里程计，Nav2 仍需 2D 栅格图 ⇒ 还要额外投影/转换。
⇒ **路线 B 属新立项，本阶段不碰。**

## 四、零改动验证命令（可执行，但本次未执行）

```bash
# 终端 1：L1 驱动（独立工作区）
source /nvme/sunrise/l1_ws/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 run unitree_lidar_ros2 unitree_lidar_ros2_node --ros-args \
  -p port:=/dev/l1_usb \
  -p cloud_topic:=unilidar/cloud -p cloud_frame:=unilidar_lidar \
  -p imu_topic:=unilidar/imu     -p imu_frame:=unilidar_imu \
  -p cloud_scan_num:=18

# 终端 2：static TF（数值必须实测，禁止估算上线）
ros2 run tf2_ros static_transform_publisher \
  --x <实测> --y <实测> --z <实测> --roll 0 --pitch 0 --yaw 0 \
  --frame-id laser_link --child-frame-id unilidar_lidar

# 终端 3：压成 2D /scan
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
  -r cloud_in:=/unilidar/cloud -r scan:=/scan \
  -p target_frame:=laser_link \
  -p min_height:=<待定> -p max_height:=<待定> \
  -p angle_min:=-3.14159 -p angle_max:=3.14159 -p angle_increment:=0.00873 \
  -p range_min:=0.15 -p range_max:=25.0 -p scan_time:=0.1 \
  -p queue_size:=10 -p use_inf:=true -p transform_tolerance:=0.05
```

## 五、核心风险：自遮挡（必须设计师裁定）

```
车体顶面绝对 z = 0.36；laser_link z = 0.3716
L1 原点 = 底部安装面中心（+X 与出线相反，+Z 向上）
若 L1 底部装在车顶平面 ⇒ unilidar_lidar 原点 z ≈ 0.36
车顶相对 laser_link 的 z = 0.36 - 0.3716 = -0.0116
pointcloud_to_laserscan 默认 min_height=-0.05, max_height=+0.05（相对 target_frame）
⇒ 车顶必然落入高度带 ⇒ 投影成一圈自造障碍（后向最远 0.73-0.262+0.25 ≈ 0.63 m）
```

出路与代价：
| 方案 | 代价 |
|---|---|
| 高度带上移到 `[+0.06, +0.20]`（相对 laser_link） | 扫描平面升到 0.43~0.57 m；0.43 m 以下障碍不可见（椅腿、托盘、充电桩下沿） |
| 物理抬高 L1 ≥ 0.2 m | 扫描平面更高；整车最高点 ≈ 0.66 m；需确认限高 |
| `range_min=0.7` | 0.7 m 内全盲，窄走廊不可用 ⇒ **不可取** |

⇒ **闸 3 第一件事：量自车点分布**（统计原点 <0.7 m 的点在 z 上的直方图，找出无自车点的 z 区间）。

## 六、密度判据（沿用 11-10 推算，需实测确认）

```
官方：21600 点/s、周向 11 Hz、竖直 180 Hz、非重复扫描
SDK：ScanUnitree.points[120]、cloud_scan_num 默认 18
⇒ 180 条扫描/s × 120 点 = 21600 点/s（自洽）
⇒ cloud_scan_num=18 → 约 10 Hz，每帧 ≤2160 点、18 条竖直扫描
⇒ 水平 2D 投影射线数上限 ≈ 18 条/360°（±0.05 m 带内约 23 点/帧）
对比：X10 单圈数百点
```
可用下限建议（待设计师确认）：**≥100 条有效射线/帧**；达不到则调大 `cloud_scan_num`
（54 → ≈3.3 Hz；180 → ≈1 Hz），或改路线。

## 七、需要设计师裁定的死值

1. `min_height` / `max_height`（相对 `laser_link`）
2. `laser_link → unilidar_lidar` 的 x/y/z（实测值）
3. L1 波特率 2 Mbaud（驱动写死）还是 4 Mbaud（需改源码 + 换适配器）
4. `angle_increment` / `range_min` / `range_max`
5. 射线数下限阈值
6. IMU 外参是否本阶段同步修改（建议否）
7. `cloud_scan_num` 取值
