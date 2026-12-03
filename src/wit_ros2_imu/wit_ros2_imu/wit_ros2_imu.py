import time
import math
import os
import termios
import struct
import numpy as np
import threading
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu

key = 0
flag = 0
buff = {}
angularVelocity = [0, 0, 0]
acceleration = [0, 0, 0]
magnetometer = [0, 0, 0]
angle_degree = [0, 0, 0]


# 定义IMU驱动节点类
def hex_to_short(raw_data):
    return list(struct.unpack("hhhh", bytearray(raw_data)))


def check_sum(list_data, check_data):
    return sum(list_data) & 0xff == check_data


def handle_serial_data(raw_data):
    global buff, key, angle_degree, magnetometer, acceleration, angularVelocity, pub_flag
    # manda V2.03: 只在实际收到 0x52 (陀螺角速度) 帧时才发布 IMU 消息。
    #   旧实现收到 0x51/0x52/0x53 任一帧都发布 → 同一陀螺角速度值被重复发布、
    #   带新时间戳, 导致 EKF 对 yaw_vel 重复加权/时间对齐错误。
    #   0x51(加速度)/0x53(姿态角)只更新缓存, 不触发发布。
    publish_now = False
    buff[key] = raw_data

    key += 1
    if buff[0] != 0x55:
        key = 0
        return
    if key < 11:
        return
    else:
        data_buff = list(buff.values())
        if buff[1] == 0x51:
            if check_sum(data_buff[0:10], data_buff[10]):
                acceleration = [hex_to_short(data_buff[2:10])[i] / 32768.0 * 16 * 9.8 for i in range(0, 3)]
                # 只更新加速度缓存, 不发布
        elif buff[1] == 0x52:
            if check_sum(data_buff[0:10], data_buff[10]):
                angularVelocity = [hex_to_short(data_buff[2:10])[i] / 32768.0 * 2000 * math.pi / 180 for i in range(0, 3)]
                # 只有真实角速度更新后才发布
                publish_now = True
        elif buff[1] == 0x53:
            if check_sum(data_buff[0:10], data_buff[10]):
                angle_degree = [hex_to_short(data_buff[2:10])[i] / 32768.0 * 180 for i in range(0, 3)]
                # 只更新姿态角缓存, 不发布
        elif buff[1] == 0x54:
            if check_sum(data_buff[0:10], data_buff[10]):
                magnetometer = hex_to_short(data_buff[2:10])
        else:
            buff = {}
            key = 0

        buff = {}
        key = 0
        return publish_now
        # if angle_flag:
        #     stamp = rospy.get_rostime()
        #
        #     imu_msg.header.stamp = stamp
        #     imu_msg.header.frame_id = "base_link"
        #
        #     mag_msg.header.stamp = stamp
        #     mag_msg.header.frame_id = "base_link"
        #
        #     angle_radian = [angle_degree[i] * math.pi / 180 for i in range(3)]
        #     qua = quaternion_from_euler(angle_radian[0], angle_radian[1], angle_radian[2])
        #
        #     imu_msg.orientation.x = qua[0]
        #     imu_msg.orientation.y = qua[1]
        #     imu_msg.orientation.z = qua[2]
        #     imu_msg.orientation.w = qua[3]
        #
        #     imu_msg.angular_velocity.x = angularVelocity[0]
        #     imu_msg.angular_velocity.y = angularVelocity[1]
        #     imu_msg.angular_velocity.z = angularVelocity[2]
        #
        #     imu_msg.linear_acceleration.x = acceleration[0]
        #     imu_msg.linear_acceleration.y = acceleration[1]
        #     imu_msg.linear_acceleration.z = acceleration[2]
        #
        #     mag_msg.magnetic_field.x = magnetometer[0]
        #     mag_msg.magnetic_field.y = magnetometer[1]
        #     mag_msg.magnetic_field.z = magnetometer[2]
        #
        #     imu_pub.publish(imu_msg)
        #     mag_pub.publish(mag_msg)


def get_quaternion_from_euler(roll, pitch, yaw):
    """
    Convert an Euler angle to a quaternion.

    Input
      :param roll: The roll (rotation around x-axis) angle in radians.
      :param pitch: The pitch (rotation around y-axis) angle in radians.
      :param yaw: The yaw (rotation around z-axis) angle in radians.

    Output
      :return qx, qy, qz, qw: The orientation in quaternion [x,y,z,w] format
    """
    qx = np.sin(roll / 2) * np.cos(pitch / 2) * np.cos(yaw / 2) - np.cos(roll / 2) * np.sin(pitch / 2) * np.sin(
        yaw / 2)
    qy = np.cos(roll / 2) * np.sin(pitch / 2) * np.cos(yaw / 2) + np.sin(roll / 2) * np.cos(pitch / 2) * np.sin(
        yaw / 2)
    qz = np.cos(roll / 2) * np.cos(pitch / 2) * np.sin(yaw / 2) - np.sin(roll / 2) * np.sin(pitch / 2) * np.cos(
        yaw / 2)
    qw = np.cos(roll / 2) * np.cos(pitch / 2) * np.cos(yaw / 2) + np.sin(roll / 2) * np.sin(pitch / 2) * np.sin(
        yaw / 2)

    return [qx, qy, qz, qw]


class IMUDriverNode(Node):
    def __init__(self):
        super().__init__('imu_driver_node')

        # 从 launch 参数中读取 port 和 baud
        self.declare_parameter('port', '/dev/imu_usb')
        # ★ 2026-11-24：默认波特率 9600 -> 115200
        #   实测该 IMU 工作在 115200（0x55 帧头 287 个/1.5s）；9600 下 0 帧头。
        #   launch 也会显式传 baud，这里同步改默认值避免单独跑时又用错值。
        self.declare_parameter('baud', 115200)
        # manda: yaw 极性开关 (V2.03 实车左转标定修正)
        #   实测 base_footprint→imu_link TF 的 RPY=(0,0,0) 无翻转,
        #   且左转时 odom_wheel.vz>0 而旧代码取反后 imu.wz<0 → 多取反了一次。
        #   因此默认 false = 不取反 (原厂方向), 车左转(逆时针)时 wz 应为正。
        #   true  = 取反 (仅当 IMU 物理装反时使用)
        self.declare_parameter('invert_yaw', False)
        port_name = self.get_parameter('port').get_parameter_value().string_value
        baud_rate = self.get_parameter('baud').get_parameter_value().integer_value
        self.invert_yaw_ = self.get_parameter('invert_yaw').get_parameter_value().bool_value

        self.get_logger().info(
            f"IMU 配置: port={port_name}, baud={baud_rate}, "
            f"invert_yaw={self.invert_yaw_}"
        )

        # 初始化IMU消息
        self.imu_msg = Imu()
        self.imu_msg.header.frame_id = 'imu_link'
        # manda 修复: 填充协方差, 否则 robot_localization EKF 会把 IMU 数据当"绝对准确",
        # 对陀螺零偏/噪声极度敏感 → 航向震荡 → 雷达点云乱窜。
        # 3x3 对角线: [x, y, z] 角速度协方差 (rad^2/s^2)
        self.imu_msg.angular_velocity_covariance[0] = 1.0e-3   # wx
        self.imu_msg.angular_velocity_covariance[4] = 1.0e-3   # wy
        self.imu_msg.angular_velocity_covariance[8] = 1.0e-3   # wz (yaw_vel)
        # 姿态/加速度协方差: EKF 配置中不融合这些量, 置为 -1 表示无效
        for i in range(9):
            self.imu_msg.orientation_covariance[i] = -1.0
            self.imu_msg.linear_acceleration_covariance[i] = -1.0

        # ============================================================
        # manda V2.14: z 轴陀螺零偏启动标定（加固版）
        # ------------------------------------------------------------
        # 背景: V2.13 在串口一打开就立刻采样 50 帧。实测出现过一次
        #   日志 bias=-0.066515 rad/s (-3.81 deg/s)
        # 但标定后稳态 raw wz≈0 -> 输出恒为 +3.81 deg/s,
        # EKF 融合 yaw_vel 后静止时 odom 持续旋转(~1 deg/s),
        # AMCL(update_min_a 大) 跟着漂 -> RViz 里小车/点云一直在转。
        # 根因: 上电最初几秒陀螺输出存在瞬态, 被当成了真实零偏。
        # 对策:
        #   1. 先丢弃上电后 bias_warmup_s_ 秒内的数据（等瞬态过去）
        #   2. 采样后校验: |bias| 过大或样本标准差过大(车在动) -> 作废重标
        #   3. 连续 bias_max_attempts_ 次不合格 -> 判定 IMU 角速度不可信,
        #      对外发布 wz=0 并把协方差抬到 1e6, 让 EKF 自动忽略该通道
        #      （等价于只用轮速, 绝不会再把车转起来）
        #   4. 标定期间同样发布 0 + 大协方差, 不污染 EKF
        # ⚠ 启动后前约 8 秒仍应保持车辆静止, 否则会重标一次(最多 3 次)
        # ============================================================
        self.bias_n_samples_ = 50      # 目标采样帧数
        self.bias_min_samples_ = 10    # 至少多少帧才认可用作标定
        self.bias_timeout_ = 8.0       # s: 超出此时间即使帧数不足也结束
        self.gyro_deadband_ = 0.002    # rad/s: 扣零偏后的静止死区
        self.bias_warmup_s_ = 2.0      # s: 丢掉上电后前 2 秒的瞬态
        self.bias_valid_max_ = 0.02    # rad/s: |bias| 超过 1.15 deg/s 判为不可信
        self.bias_max_std_ = 0.01      # rad/s: 采样标准差超过 0.57 deg/s 判为车在动
        self.bias_max_attempts_ = 3    # 最多重标次数
        self.bias_attempt_ = 0         # 已失败次数
        self.bias_samples_ = []        # 已采样的 raw wz
        self.bias_t_first_ = None      # 收到第一帧的时刻(算 warmup)
        self.bias_t_start_ = None      # 标定开始时刻
        self.bias_z_ = None            # None = 尚未标定完成
        self.gyro_ok_ = True           # False = 标定彻底失败, EKF 应忽略 IMU 角速度

        # 创建IMU数据发布器
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)

        # 启动IMU驱动线程
        # manda V2.25 (2026-11-11): 加可停止标志 + daemon。
        #   旧实现 driver_loop 是 `while True` 里阻塞 os.read，没有任何退出条件：
        #   SIGTERM 后主线程 spin 结束、rclpy 关掉，但读线程仍卡在 os.read 上
        #   → launch 等 10 s 后升级 SIGKILL（日志里那串
        #   "imu read error: cannot use Destroyable..." 就是关停后还在发布造成的）。
        #   结果：建图 Ctrl+C 收不干净，OnShutdown 恢复定位也可能来不及执行。
        self._running = True
        self.driver_thread = threading.Thread(target=self.driver_loop, args=(port_name, baud_rate))
        self.driver_thread.daemon = True
        self.driver_thread.start()

    def driver_loop(self, port_name, baud_rate):
        # 打开串口 - 使用 os.open 而非 pyserial 以避开 CP2102 兼容性 bug
        try:
            # 解决 pyserial + CP2102 的 "device reports readiness to read but returned no data" 问题
            # 方法：直接用 os.open + termios 配置串口，然后循环用 os.read 读取
            self.fd = os.open(port_name, os.O_RDWR | os.O_NOCTTY)
            # 配置串口参数
            attrs = termios.tcgetattr(self.fd)
            # 设置波特率
            baud_map = {9600: termios.B9600, 115200: termios.B115200, 460800: termios.B460800}
            baud_const = baud_map.get(baud_rate, termios.B9600)
            attrs[4] = baud_const  # ispeed
            attrs[5] = baud_const  # ospeed

            # ============================================================
            # manda V2.13: 修正 termios 各位写错数组下标的问题
            # ------------------------------------------------------------
            # termios.tcgetattr 返回:
            #   [0]=iflag  [1]=oflag  [2]=cflag  [3]=lflag  [4]=ispeed  [5]=ospeed  [6]=cc
            # 旧代码把 CSIZE/CS8/PARENB/CSTOPB/CRTSCTS 以及 CREAD/CLOCAL 全部
            # 写进了 attrs[3](lflag) —— 而这些位都属于 cflag(attrs[2])。后果:
            #   ① cflag 中 CRTSCTS 从未被清除 -> 硬件流控可能仍开着(读阻塞风险)
            #   ② CREAD 没设进 cflag -> 接收器可能未使能
            #   ③ lflag 里塞了 cflag 位 -> 行规范(ICANON/ECHO)其实没被关掉
            # 现按正确下标重写:
            # ============================================================
            # --- iflag (1): 关掉所有输入变换 ---
            attrs[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK |
                          termios.ISTRIP | termios.INLCR | termios.IGNCR |
                          termios.ICRNL | termios.IXON)
            # --- oflag (1): 关掉输出处理 ---
            attrs[1] &= ~termios.OPOST
            # --- cflag (2): 8N1 + 无流控 + 使能接收 ---
            attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB |
                          termios.CRTSCTS)
            attrs[2] |= termios.CS8
            attrs[2] |= (termios.CREAD | termios.CLOCAL)
            # --- lflag (3): 彻底原始模式, 关行规范/回显/信号 ---
            attrs[3] = 0
            # 读超时：VMIN=0 + VTIME=1 ⇒ os.read 最多阻塞 100 ms 就返回，
            # 这样 driver_loop 每 100 ms 有机会检查 _running，能干净退出。
            # 旧值 VMIN=1/VTIME=0 是「无数据就永久阻塞」，导致 SIGTERM 收不掉。
            attrs[6][termios.VTIME] = 1
            attrs[6][termios.VMIN] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            self.get_logger().info("\033[32mSerial port opened successfully (native fd mode)...\033[0m")
        except Exception as e:
            self.get_logger().error(f"Serial port opening failure: {e}")
            exit(0)

        # 循环读取IMU数据 - 使用 os.read 逐字节读取
        buffer = bytearray()
        while self._running and rclpy.ok():
            try:
                # 读取一块数据（VMIN=0/VTIME=1 ⇒ 无数据时约 100 ms 返回 b""）
                chunk = os.read(self.fd, 256)
                if not chunk:
                    continue
                # 逐字节处理
                for b in chunk:
                    if not self._running:
                        break
                    tag = handle_serial_data(b)
                    if tag:
                        self.imu_data()
            except Exception as e:
                if not self._running:
                    break
                # 关停后 rclpy 已销毁，发布必然抛
                # "cannot use Destroyable because destruction was requested"，
                # 这属于正常收尾，不再刷 ERROR。
                if 'Destroyable' in str(e) or not rclpy.ok():
                    break
                self.get_logger().error(f"imu read error: {e}")
                time.sleep(0.1)
        # 线程收尾：关掉 fd，让下一次启动能重新打开
        try:
            if getattr(self, 'fd', None) is not None:
                os.close(self.fd)
        except OSError:
            pass
        self.get_logger().info("IMU 读线程已退出，串口已释放")

    def imu_data(self):
        # handle_serial_data() 已经将 acceleration 转为 m/s²，angularVelocity 转为 rad/s
        # 这里直接使用，不做二次缩放
        accel_x, accel_y, accel_z = float(acceleration[0]), float(acceleration[1]), float(acceleration[2])
        gyro_x, gyro_y, gyro_z   = float(angularVelocity[0]), float(angularVelocity[1]), float(angularVelocity[2])

        # yaw 极性: 由 invert_yaw 参数控制 (V1.06 修正为取反, 可实车验证切换)
        yaw_sign = -1.0 if self.invert_yaw_ else 1.0
        wz_raw = yaw_sign * gyro_z

        # ============================================================
        # manda V2.14: 零偏标定 + 死区 (状态机)
        # ------------------------------------------------------------
        # 阶段0 warmup : 丢弃上电瞬态, 发 0 + 大协方差
        # 阶段A 采集  : 累计 wz_raw, 发 0 + 大协方差
        # 阶段B 已标定: wz = wz_raw - bias, 再经死区, 协方差 1e-3
        # 阶段C 失败  : 发 0 + 大协方差, EKF 自动忽略
        # ============================================================
        now_s = time.time()
        if self.bias_t_first_ is None:
            self.bias_t_first_ = now_s

        if self.bias_z_ is None:
            if now_s - self.bias_t_first_ < self.bias_warmup_s_:
                # ---- 阶段0: 上电瞬态, 直接丢弃 ----
                wz_out = 0.0
            else:
                # ---- 阶段A: 采样 ----
                if self.bias_t_start_ is None:
                    self.bias_t_start_ = now_s
                    self.get_logger().info(
                        "\033[33m开始 z 轴陀螺零偏标定，请保持车辆完全静止\033[0m"
                    )
                self.bias_samples_.append(wz_raw)
                elapsed = now_s - self.bias_t_start_
                enough = len(self.bias_samples_) >= self.bias_n_samples_
                timed_out = elapsed >= self.bias_timeout_
                if enough or (timed_out and len(self.bias_samples_) >= self.bias_min_samples_):
                    n = len(self.bias_samples_)
                    mean = sum(self.bias_samples_) / n
                    std = math.sqrt(sum((v - mean) ** 2 for v in self.bias_samples_) / n)
                    self.bias_samples_ = []
                    if abs(mean) <= self.bias_valid_max_ and std <= self.bias_max_std_:
                        self.bias_z_ = mean
                        self.get_logger().info(
                            f"\033[32mz 轴陀螺零偏标定完成: bias={mean:+.6f} rad/s "
                            f"({mean * 180.0 / math.pi:+.4f} deg/s), "
                            f"std={std:.6f}, 样本={n}, 耗时={elapsed:.2f}s\033[0m"
                        )
                    else:
                        # 样本异常: 要么上电瞬态没散, 要么标定时车在动
                        self.bias_attempt_ += 1
                        self.get_logger().warn(
                            f"\033[33mz 轴零偏标定结果不可信: bias={mean:+.6f} rad/s "
                            f"({mean * 180.0 / math.pi:+.4f} deg/s), std={std:.6f}, "
                            f"第 {self.bias_attempt_}/{self.bias_max_attempts_} 次 -> "
                            f"丢弃本次结果, 重新标定(请保持车辆静止)\033[0m"
                        )
                        self.bias_t_start_ = None
                        if self.bias_attempt_ >= self.bias_max_attempts_:
                            self.gyro_ok_ = False
                            self.bias_z_ = 0.0
                            self.get_logger().error(
                                "\033[31mz 轴陀螺标定连续失败, 判定 IMU 角速度不可信: "
                                "对外发布 wz=0 并抬高协方差, EKF 将忽略该通道"
                                "(等价于只用轮速里程计)\033[0m"
                            )
                # 标定期间对外发 0 角速度
                wz_out = 0.0
        else:
            # ---- 阶段B: 扣零偏 + 死区 ----
            wz_out = wz_raw - self.bias_z_
            if abs(wz_out) < self.gyro_deadband_:
                wz_out = 0.0

        # 未标定完成或标定失败时, 把方差抬到 1e6, EKF 会几乎完全忽略该观测量
        gyro_cov_z = 1.0e-3 if (self.bias_z_ is not None and self.gyro_ok_) else 1.0e6

        # 更新IMU消息
        self.imu_msg.header.stamp = self.get_clock().now().to_msg()
        self.imu_msg.linear_acceleration.x = accel_x
        self.imu_msg.linear_acceleration.y = accel_y
        self.imu_msg.linear_acceleration.z = accel_z
        self.imu_msg.angular_velocity.x = gyro_x
        self.imu_msg.angular_velocity.y = gyro_y
        self.imu_msg.angular_velocity.z = wz_out
        self.imu_msg.angular_velocity_covariance[8] = gyro_cov_z

        angle_radian = [angle_degree[i] * math.pi / 180 for i in range(3)]
        # yaw 极性: 与 yaw_vel 保持一致
        angle_radian[2] = yaw_sign * angle_radian[2]

        qua = get_quaternion_from_euler(angle_radian[0], angle_radian[1], angle_radian[2])

        self.imu_msg.orientation.x = qua[0]
        self.imu_msg.orientation.y = qua[1]
        self.imu_msg.orientation.z = qua[2]
        self.imu_msg.orientation.w = qua[3]

        # 发布IMU消息
        self.imu_pub.publish(self.imu_msg)

    def compute_orientation(self, wx, wy, wz, ax, ay, az, dt):
        # 计算旋转矩阵
        Rx = np.array([[1, 0, 0],
                       [0, math.cos(ax), -math.sin(ax)],
                       [0, math.sin(ax), math.cos(ax)]])
        Ry = np.array([[math.cos(ay), 0, math.sin(ay)],
                       [0, 1, 0],
                       [-math.sin(ay), 0, math.cos(ay)]])
        Rz = np.array([[math.cos(wz), -math.sin(wz), 0],
                       [math.sin(wz), math.cos(wz), 0],
                       [0, 0, 1]])
        R = Rz.dot(Ry).dot(Rx)

        # 计算欧拉角
        roll = math.atan2(R[2][1], R[2][2])
        pitch = math.atan2(-R[2][0], math.sqrt(R[2][1] ** 2 + R[2][2] ** 2))
        yaw = math.atan2(R[1][0], R[0][0])

        return roll, pitch, yaw


def main():
    # 初始化ROS 2节点
    rclpy.init()
    node = IMUDriverNode()

    # 运行ROS 2节点
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # ★ 先让读线程退出并释放串口，再销毁节点，
        #   否则线程会在节点销毁后继续 publish（刷 ERROR + 卡住退出）。
        node._running = False
        try:
            node.driver_thread.join(timeout=2.0)
        except Exception:  # noqa: BLE001
            pass

    # 停止ROS 2节点
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
