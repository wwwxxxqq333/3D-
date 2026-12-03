# 2026-11-10 L1 改造布置只读核查（阶段 0 前置）

- 性质：**只读调查**。未修改任何源码/配置/标定/地图；仅新增本日志文件。
- 环境：`ROS_DISTRO=humble`，Ubuntu 22.04.5 LTS，aarch64，`ROS_DOMAIN_ID=42`
- 现场：2D 雷达与 WitMotion IMU 已拆；L1 当前未接（系统中无任何 ttyUSB/ttyACM）

---

## C1 环境、设备枚举、权限（闸 0）

命令：
```bash
echo "$ROS_DISTRO"; lsb_release -a; uname -a
ls -d src/*unilidar* src/*unitree* 2>/dev/null
ls -l /dev/ttyUSB* /dev/ttyACM*
groups
```

输出（原文摘要）：
```
humble
Ubuntu 22.04.5 LTS / jammy
Linux ubuntu 6.1.158-rt58-DR-4.0.5-2605072025 ... aarch64
NO unilidar/unitree package in src
NO ttyUSB/ttyACM
sunrise disk kmem dialout sudo audio video ...
```

命令：
```bash
ls -1 /etc/udev/rules.d/; grep -rn "ttyUSB\|ttyACM" /etc/udev/rules.d/
systemctl list-unit-files | grep -i -E "manda|wheeltec|robot|lidar|imu"
ls -l /dev/wheeltec_* /dev/imu_usb /dev/ttyUSB*
```

输出（原文摘要）：
```
/etc/udev/rules.d/wheeltec_lidar.rules:
KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60",
  ATTRS{serial}=="0001", MODE:="0777", GROUP:="dialout", SYMLINK+="wheeltec_lidar"
/etc/udev/rules.d/wheeltec_lidar2.rules:
KERNEL=="ttyCH343USB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",
  ATTRS{serial}=="0001", ... SYMLINK+="wheeltec_lidar"
/etc/udev/rules.d/wheeltec_imu.rules:
KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60",
  ATTRS{serial}=="0003", ... SYMLINK+="wheeltec_IMU"
ls: cannot access '/dev/wheeltec_*': No such file or directory
ls: cannot access '/dev/imu_usb': No such file or directory
ls: cannot access '/dev/ttyUSB*': No such file or directory
```

命令：
```bash
dmesg | grep -iE "cp210|ch34|ftdi|ttyUSB|ttyACM|usb .*Serial"
lsusb
```

输出（原文）：
```
[    4.060850] peak_usb 3-1:1.0: PEAK-System PCAN-USB adapter hwrev 84 serial FFFFFFFF (1 channel)
Bus 003 Device 002: ID 0c72:000c PEAK System PCAN-USB
（其余均为 root hub）
```

结论：闸 0 的 ROS/系统/权限部分通过；**L1 串口枚举未通过（当前无任何 USB 串口设备）**。

---

## C2 EKF / 启动链现状

命令：
```bash
cat src/turn_on_wheeltec_robot_01/config/ekf.yaml
sed -n '1,120p' src/turn_on_wheeltec_robot_01/launch/wheeltec_ekf.launch.py
sed -n '1,80p' src/manda_bringup/scripts/manda-localization.sh
systemctl cat manda-localization.service
```

关键原文：
```
odom0: /odom_wheel
imu0: /imu/data_raw
two_d_mode: true
imu0_config: [false,false,false, false,false,false, false,false,false,
              false,false,true,  false,false,false]      # 仅 yaw 角速度
use_imu 默认 true -> ekf.yaml；use_imu=false -> ekf_no_imu.yaml
manda-localization.service 未传 use_imu（即 true）
```

---

## C3 运行时状态（只读）

命令：
```bash
source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=42
ros2 daemon stop; ros2 node list; ros2 topic list
journalctl -u manda-localization.service -n 60 --no-pager
python3 tools/localization_watchdog.py --once
ros2 topic echo /battery_state --once
ros2 topic echo /PowerVoltage --once
ros2 topic list | grep -i unilidar
```

关键原文：
```
[lslidar_driver_node-6] Error: Unable to open serial port: /dev/wheeltec_lidar: No such file or directory
[imu_driver] Serial port opening failure: [Errno 2] No such file or directory:
  '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0002-if00-port0'
[chassis_bridge_node] Battery: 49.8V -0.9A SOC=97% mode=2 estop=0

watchdog:
  [MISSING] 雷达 /scan                 从未收到 帧数=0
  [OK     ] 轮速 /odom_wheel           1 ms 帧数=145
  [MISSING] IMU /imu/data_raw          从未收到 帧数=0
  [OK     ] EKF odom_combined→base_footprint 21 ms 帧数=85
  [MISSING] AMCL map→odom_combined     从未收到 帧数=0
  结论: AMCL 无输出且 /scan 停更：AMCL 没输入可用，先修雷达。

/battery_state: voltage 49.80999755859375, percentage 0.97, power_supply_status 1
/PowerVoltage: WARNING: topic [/PowerVoltage] does not appear to be published yet
unilidar 话题：无
```

---

## C4 代码/配置事实（外参与端口）

命令：
```bash
grep -n "laser_joint\|imu_joint\|laser_link\|imu_link" -A6 manda.urdf
grep -n "lidar_type\|lidar_port\|angle_disable" wheeltec_param.yaml
sed -n '1,40p' lslidar_x10.yaml
cat src/wit_ros2_imu/launch/wit_imu.launch.py
grep -rniE "recharge|charge|回充|充电" src/turn_on_wheeltec_robot_01
```

关键原文：
```
laser_joint: origin xyz="0.262 0 0.3716"   # 车头端面 x=+0.365；车顶 z=0.36
imu_joint:   origin xyz="0.18515 0 0.3716"
body: 0.73 x 0.50 x 0.12, 中心 z=0.30 -> 顶面 0.36；前端面 +0.365、后端面 -0.365

wheeltec_param.yaml: lidar_type: ls_M10_uart; x10.lidar_port: /dev/wheeltec_lidar
lslidar_x10.yaml: frame_id: "laser_link"; laserscan_topic: "/scan"; min_range: 0.15
wit_imu.launch.py: port=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0002-if00-port0, baud=9600
CAN 桥：无 recharge/charge/回充 实现；电池发布为 sensor_msgs/BatteryState @ /battery_state
旧串口驱动 turn_on_wheeltec_robot 有回充代码，但未被任何现用 launch 引用
```

---

## C5 L1 官方资料（外部取证，2026-11-10）

- 产品页 <https://www.unitree.com/LiDAR>：
  - FOV 360°×90°；近处盲区 0.05 m；30 m @90% 反射率（L1 RM）
  - **有效频率 21600 点/秒**（采样 43200 点/秒）
  - **周向扫描频率 11 Hz；竖直扫描频率 180 Hz**
  - 扫描方式：非接触无刷转镜扫描，**非重复扫描**
  - IMU：3 轴加速度 + 3 轴陀螺仪（6 轴）；6 W；230 g；75×75×65 mm；Class 1
- SDK/ROS2 仓库 <https://github.com/unitreerobotics/unilidar_sdk>：
  - `unitree_lidar_ros2` 默认：`unilidar/cloud` + `unilidar_lidar`，`unilidar/imu` + `unilidar_imu`
  - 参数仅 `port / rotate_yaw_bias / range_scale / range_bias / range_max /
    range_min / cloud_frame / cloud_topic / cloud_scan_num / imu_frame / imu_topic`
  - **节点内写死 `lsdk_->initialize(cloud_scan_num_, port_, 2000000, ...)`，无 baudrate 参数**
  - IMU 直接转发 `imu.quaternion`，**orientation_covariance 未赋值（全 0）**
  - 点云时间戳取 `cloud.stamp`（雷达时钟），不是主机 `now()`
  - `ScanUnitree.points[120]`（一条扫描最多 120 点）；`cloud_scan_num` 默认 18
  - IMU 原点相对雷达原点 `[-0.007698, -0.014655, 0.00667] m`，轴与点云系平行
  - 坐标系：原点在**底部安装面中心**；+X 与出线方向相反；+Z 向上
- SDK README 示例：`cloud size = 278`；首 10 点方位角基本不变、距离递增（一条竖直扫描）

### 密度推算（用于风险评估，非结论）
```
180 条扫描/s × 120 点/条 = 21600 点/s（与官方“有效频率”一致）
cloud_scan_num=18 -> 一帧约 0.1 s -> 每帧 ≤ 2160 点
一条扫描 = 一次单调仰角扫掠 => 任意水平切片与每条扫描最多交 1 点
=> 单帧压成水平 2D 的射线数上限 ≈ 18 条/360°（约 20° 一条）
=> 若按“2160 点均匀铺满 360°×90°”估算，±3° 高度带也只有约 144 点，且非重复扫描有角向空洞
```

---

## C6 闸门状态

| 闸 | 状态 | 证据 |
|---|---|---|
| 闸 0 | **部分未通过** | ROS/OS/权限 OK；L1 串口未枚举（无 ttyUSB） |
| 闸 1 | **无法核实** | 仓库内无 L1 驱动包、无 PC 四闸方案/日志 |
| 闸 2 | **阻塞** | `src/` 无 unitree/unilidar 包；且官方节点写死 2 Mbaud，任务书写 4 Mbaud |
| 闸 3/4 | **未开始** | 无 `/unilidar/*` 话题 |
