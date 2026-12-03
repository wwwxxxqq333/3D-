"""
wit_imu.launch.py — 十轴 IMU 单独启动
发布 /imu/data_raw (sensor_msgs/Imu)
用法:
  ros2 launch wit_ros2_imu wit_imu.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='wit_ros2_imu',
            executable='wit_ros2_imu',
            name='imu_driver',
            # ★ 2026-11-24：baud 9600 -> 115200（实测修正）★
    # ------------------------------------------------------------
    # 原配置 9600 时驱动能成功打开串口（日志 "Serial port opened
    # successfully"），但一个字节也解析不出来 → /imu/data_raw 长期 0 帧
    # （历史日志 2026-06-05 起就已如此）。
    # 直接在同一条串口上用不同波特率试读 1.5 s，统计 WIT 帧头 0x55：
    #     9600    → 285 字节，0x55 帧头 0 个      （全是乱码）
    #     115200  → 3135 字节，0x55 帧头 287 个   ← 实际波特率
    #     230400  → 4106 字节，0 个
    #     460800  → 5689 字节，0 个
    # ⇒ IMU 实际工作在 115200，驱动却是 9600，帧头根本对不上，
    #   handle_serial_data() 永远识别不了帧 → 不发布。
    parameters=[{'port': '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0002-if00-port0'},
                {'baud': 115200}, {'invert_yaw': False}],
            remappings=[('/wit/imu', '/imu/data_raw')],
            output='screen'
        ),
    ])
