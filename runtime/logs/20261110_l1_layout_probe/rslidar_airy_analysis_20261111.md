# 2026-11-11 3D 雷达（网口）接入分析 — 只读，未修改任何配置/代码

## 一、实测型号与规格（硬证据）

雷达**已在网络上并对主机发包**，无需猜测型号。

### DIFOP 包解析（UDP 7788）
```
id       = a5 ff 00 5a 11 11 55 55
len      = 1248
rpm(BE)  = 600            -> 10.0 Hz 帧率
lidar_ip = 192.168.1.200
dest_ip  = 192.168.1.102  (本机 eth1)
mac      = 08:48:57:15:da:22   (RoboSense OUI)
fov      = start 0.00°  end 411.00°
```

与 `src/rslidar-workspace/src/rslidar_sdk-v1.5.17/src/rs_driver/.../decoder_RSAIRY.hpp` 逐项比对：

| 源码常量 | 值 | 实测 | 结论 |
|---|---|---|---|
| difop id | `{0xA5,0xFF,0x00,0x5A,0x11,0x11,0x55,0x55}` | `a5 ff 00 5a 11 11 55 55` | ✅ 一致 |
| msop/difop len | 1248 | 1248 | ✅ 一致 |
| laser number | 96 | —（96 线） | ✅ |
| blocks × channels | 8 × 48 = 384 点/包 | 448 字节数据/1248 | ✅ |
| imu len | 51 | 51 | ✅ |
| msop/difop/imu port | 6699 / 7788 / 6688 | 均在发包 | ✅ 一致 |

⇒ **型号 = RoboSense Airy（RSAIRY）**，网口，96 线。

### 数据流实测（3 秒采样）
```
port 6699 (MSOP): packets=6720  bytes=8386560  -> 2240 pkt/s
port 7788 (DIFOP): packets=4    bytes=4992     -> 1.3 pkt/s
port 6688 (IMU):   packets=601  bytes=30651    -> 200 pkt/s (200 Hz)
```
- `2240 pkt/s × 384 点/包 = 860,160 点/秒`
- `860,160 / 10 Hz ≈ 86,016 点/帧`

## 二、驱动现状（已存在、已编译、未接线）

```
src/rslidar-workspace/src/rslidar_sdk-v1.5.17/
install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node -> build/rslidar_sdk/rslidar_sdk_node
install/rslidar_msg/
```

`config/config.yaml` 关键项（现状）：
```yaml
msg_source: 1                       # 在线雷达
lidar_type: RSAIRY
msop_port: 6699
difop_port: 7788
imu_port: 6688
min_distance: 0.2
max_distance: 200
use_lidar_clock: true               # ★ 用雷达时钟
dense_points: false                 # 保留 NaN
ts_first_point: true
start_angle: 0
end_angle: 360
ros_frame_id: rslidar
ros_send_point_cloud_topic: /rslidar_points
ros_send_imu_data_topic: /rslidar_imu
```

未接线证据：
```bash
grep -rIln "rslidar" src/manda_bringup src/wheeltec_robot_nav2 src/turn_on_wheeltec_robot_01 src/manda_description
# -> 空
```

`start.py` 里的路径是**错的**（`/home/sunrise/manda/src/...`），本机实际为
`/nvme/sunrise/manda_cpy/src/...`，因此不能用 `start.py`，须用 `ros2 run` + `-p config_path`。

`node/rslidar_sdk_node.cpp:97`：
```cpp
std::string path = nd->declare_parameter<std::string>("config_path", "");
```
且未传时用 `PROJECT_PATH/config/config.yaml`（`PROJECT_PATH = ${PROJECT_SOURCE_DIR}`）
⇒ **不传参数也能找到源码里的配置文件**。

发布 QoS（`source_pointcloud_ros.hpp:473`）：
```cpp
pub_ = node_ptr_->create_publisher<sensor_msgs::msg::PointCloud2>(ros_send_topic, 100);
```
= RELIABLE + KeepLast(100)；`pointcloud_to_laserscan` 订阅 `SensorDataQoS`(best_effort)
⇒ publisher reliable ≥ subscriber best_effort，**QoS 兼容**。

`ENABLE_IMU_DATA_PARSE` 默认 ON（`CMakeLists.txt:48`），只额外发布 `/rslidar_imu`，
**不订阅即无副作用**，无需重新编译。

## 三、结论变更：路线 A 对这台雷达可行

| 指标 | 宇树 L1（11-10 分析） | RoboSense Airy（本次实测） |
|---|---|---|
| 接口 | USB 串口 / udev | **以太网 / IP** |
| 点频 | 21,600 点/s | **860,160 点/s（40×）** |
| 每帧 | ≤2,160 点 / 18 条竖直扫描 | **≈86,000 点 / 96 线** |
| 10 Hz 单帧 2D 射线 | 约 18 条/360° ⇒ 致命 | **数百条/360° ⇒ 充足** |
| 驱动 | 需克隆 + 编译 | **已在工作区且已编译** |
| 时间戳 | 雷达时钟 | 雷达时钟（`use_lidar_clock: true`） |

⇒ 11-10 针对 L1 得出的“单帧压 2D 密度不足、路线 A 不成立”结论，**对这台雷达不适用**。
路线 A（3D → 高度滤波 → `pointcloud_to_laserscan` → `/scan` → 现有 2D 栈）**成立**。

## 四、网络层需要处理的事（非 ROS 代码）

```
eth0  DOWN  192.168.1.102/24                          <-- 与 eth1 重复 IP
eth1  UP    192.168.1.102/24 + 192.168.127.10/24      <-- 雷达接这里
ARP: 192.168.1.200 dev eth1 lladdr 08:48:57:15:da:22 STALE
```

1. **双网卡同 IP**：`eth0` 与 `eth1` 都是 `192.168.1.102/24`。雷达 `dest_ip` 固定为
   `192.168.1.102`，数据从 `eth1` 进入。若 `eth0` 被 UP（插网线/唤醒），Linux 可能把
   回包/ARP 走错网卡，表现为“时好时坏”。建议移除 `eth0` 上的 `192.168.1.102`，
   或把雷达单独放一个网段。
2. **`dest_ip` 硬绑定**：雷达只往 `192.168.1.102` 发包。主机 IP 一旦变化，数据立刻中断，
   且驱动不会报错，只表现为“节点起来了没点云”。
3. 雷达**不响应 ICMP**：`ping 192.168.1.200` 报 `Destination Host Unreachable` 属正常，
   判断连通性应用 `ip neigh` 或直接探 UDP 6699。

## 五、零改动验证命令（本次未执行）

```bash
source /opt/ros/humble/setup.bash
source /nvme/sunrise/manda_cpy/install/setup.bash
export ROS_DOMAIN_ID=42

# 1) 3D 雷达驱动（不改 config.yaml）
ros2 run rslidar_sdk rslidar_sdk_node --ros-args \
  -p config_path:=/nvme/sunrise/manda_cpy/src/rslidar-workspace/src/rslidar_sdk-v1.5.17/config/config.yaml

# 2) static TF：3D 雷达装在原 2D 位置，复用 laser_link
ros2 run tf2_ros static_transform_publisher \
  --x <实测> --y <实测> --z <实测> --roll 0 --pitch 0 --yaw 0 \
  --frame-id laser_link --child-frame-id rslidar

# 3) 压成 2D /scan
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
  -r cloud_in:=/rslidar_points -r scan:=/scan \
  -p target_frame:=laser_link \
  -p min_height:=<待定> -p max_height:=<待定> \
  -p angle_min:=-3.14159 -p angle_max:=3.14159 -p angle_increment:=0.00873 \
  -p range_min:=0.15 -p range_max:=25.0 -p scan_time:=0.1 \
  -p queue_size:=10 -p use_inf:=true -p transform_tolerance:=0.05
```

下游消费方（已核实）无需改动：
- `mapper_params_online_async.yaml`：`scan_topic: /scan`、`max_laser_range: 25.0`、`resolution: 0.05`、`odom_frame: odom_combined`
- `param_manda.yaml:66` `scan_topic: scan`；`:896-902` local costmap `observation_sources: scan` / `topic: /scan` / `data_type: LaserScan`

## 六、自遮挡（与 L1 的本质区别）

```
车顶绝对 z = 0.36；laser_link z = 0.3716
若 3D 雷达底部装在车顶平面 => 其原点 z ≈ 0.36
相对 laser_link：车顶 z ≈ -0.0116  => 落入默认高度带 [-0.05,+0.05] => 自遮挡
```
但 Airy 有 **96 线覆盖垂直大角度**：
- 上移高度带到 `[+0.06,+0.20]`，带内仍有约 15 条线 × 每帧水平点数 ⇒ 2D 射线依然充足
- L1 只有 18 条竖直扫描，上移后几乎无射线 ⇒ L1 不行、Airy 可行

⇒ 自遮挡**不再是否决项**，但 `min_height/max_height` 仍必须实测确定。

## 七、时间基（最大风险，且比 L1 更明确）

`config.yaml` 中 `use_lidar_clock: true`。`rs_driver` 文档原文：
> `use_lidar_clock` = `true` 时，使用雷达产生的时间戳，这个时间戳在 Packet 中保存。
> 这种情况下，一般已经使用时间同步协议对雷达做时间同步。

本车 2026-10-29 真实事故：EKF TF 滞后于扫描时间戳 → AMCL `message_filter` 永久堵塞
→ 从不发布 `map→odom` → RViz 无地图/车模，全程无显式报错。

⇒ 闸 3 必须比对 `header.stamp` 与主机 `date +%s.%N` 的偏差；偏差大则把
`use_lidar_clock` 改 `false`（属改配置文件，需批准）。

## 八、待设计师裁定

1. `min_height` / `max_height`（相对 `laser_link`）
2. `laser_link → rslidar` 的 `x/y/z`（执行层实测后回报核准）
3. `use_lidar_clock` 是否改 `false`
4. `range_min` / `range_max` / `angle_increment` / `scan_time`
5. `eth0` 上的 `192.168.1.102` 是否移除（网络配置，非 ROS）
6. 86k 点/帧的 CPU 负载是否需要降采样（加节点属新改动，非零改动）
7. 是否同意把 `/rslidar_imu` 保持发布但无人订阅（无需重编译）
