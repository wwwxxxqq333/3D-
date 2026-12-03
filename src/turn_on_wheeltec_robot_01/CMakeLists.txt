cmake_minimum_required(VERSION 3.8)
project(turn_on_wheeltec_robot_01)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
# 2026-10-26: 多模式运动接口（状态广播 / 执行权 / 模式请求）
find_package(manda_motion_interfaces REQUIRED)

include_directories(include)
# 共享纯头文件（crab_capability.hpp）：ament_target_dependencies 只带 rosidl
# 生成的目录，普通 include/ 需要显式加入，否则找不到。
include_directories(${manda_motion_interfaces_INCLUDE_DIRS})

add_executable(chassis_bridge_node
  src/main.cpp
  src/manda_can_bridge.cpp
)
ament_target_dependencies(chassis_bridge_node
  rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs tf2 tf2_ros
  manda_motion_interfaces
)

install(TARGETS
  chassis_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

# ============================================================
# 2026-10-28: 0x02 蟹形四轮转角 / 起步时序 标定入口
# ------------------------------------------------------------
# 低速（默认 0.02 m/s）、短距（0.15 m）、限时（8 s）单次测量，
# 不修改任何持久化配置，只输出建议值。
# 用法：
#   ros2 run turn_on_wheeltec_robot_01 calibrate_crab_dir \
#       --ros-args -p dry_run:=true      # 只检查不动车
# 为什么用 RENAME：ros2 run 的可执行名不带 .py，现场命令短、不依赖扩展名。
# ============================================================
install(PROGRAMS scripts/calibrate_crab_dir.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME calibrate_crab_dir
)

install(DIRECTORY
  launch config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # 2026-10-26: 运动策略离线单测（不连接 CAN，不需要硬件）
  #   CAN 正负 Vy 大端编码 / 纯横移不被 Vx 门槛归零 / 合速度等比限幅 /
  #   方向突变先减速 / 0x102 轮角等价判定
  add_executable(test_motion_policy test/test_motion_policy.cpp)
  target_include_directories(test_motion_policy PRIVATE include)
  add_test(NAME motion_policy COMMAND test_motion_policy)
  install(TARGETS test_motion_policy DESTINATION lib/${PROJECT_NAME})

  # 2026-10-26: 状态机守卫离线单测
  #   静默窗口 / 只接受请求后新反馈 / 停车超时=失败 /
  #   执行权租约与令牌失效 / 首帧零速立即清空待发 / 0x02 入口决策
  add_executable(test_bridge_guard test/test_bridge_guard.cpp)
  target_include_directories(test_bridge_guard PRIVATE include)
  add_test(NAME bridge_guard COMMAND test_bridge_guard)
  install(TARGETS test_bridge_guard DESTINATION lib/${PROJECT_NAME})

  # 2026-10-26: CAN 输出帧序列（模拟 CAN 后端）
  #   静默窗口内所有发送入口都被拦 / 停车与模式超时后只有零速 /
  #   旧反馈不能激活 / 租约过期与取消后旧指令不复活 / 首帧停车立即生效
  add_executable(test_can_tx_sequence test/test_can_tx_sequence.cpp)
  target_include_directories(test_can_tx_sequence PRIVATE include)
  add_test(NAME can_tx_sequence COMMAND test_can_tx_sequence)
  install(TARGETS test_can_tx_sequence DESTINATION lib/${PROJECT_NAME})

  # 2026-10-28: 任意方向平移（含斜移）的 Vx/Vy 语义
  #   断言：方向不被改写成 90° / 合速度限幅等比（方向零失真）/
  #         所需轮角 0~90° 映射 / 方向锥用实际方向 /
  #         比例式指令方向精度（含 71.6° 与 84° 实需）/
  #         有效轮角=0 时全向拒绝
  add_executable(test_crab_any_direction test/test_crab_any_direction.cpp)
  target_include_directories(test_crab_any_direction PRIVATE include)
  add_test(NAME crab_any_direction COMMAND test_crab_any_direction)
  install(TARGETS test_crab_any_direction DESTINATION lib/${PROJECT_NAME})

  # 2026-10-29: 运动交接 / Spin 独占（本轮复核要求的三项针对性验证）
  #   ① 申请执行权失败 ⇒ 不切模式、不发非零速度
  #   ② Spin 独占：Nav2 速度/零速不干扰；Spin 自己的零速能停车
  #   ③ 模式恢复超时或反馈过期 ⇒ 停车报失败，绝不返回 SUCCESS
  #   判定全部调用生产代码里的纯函数（spinOwnerGate / spinChannelEntry /
  #   evaluateHandoff / OwnerArbiter），不是另写一套模拟。
  add_executable(test_motion_handoff test/test_motion_handoff.cpp)
  target_include_directories(test_motion_handoff PRIVATE include)
  add_test(NAME motion_handoff COMMAND test_motion_handoff)
  install(TARGETS test_motion_handoff DESTINATION lib/${PROJECT_NAME})

  # 2026-10-29: 释放请求幂等 + 停稳/回切能完成
  #   按桥的真实调用顺序驱动 decideReleaseRequest + StopConfirmation +
  #   ModeReqTracker；先复现"每 100 ms 重发 ⇒ 停稳窗口永远凑不满"的
  #   现场缺陷（PID 79757 的 81 次请求），再验证修复后只进入一次。
  add_executable(test_release_idempotency test/test_release_idempotency.cpp)
  target_include_directories(test_release_idempotency PRIVATE include)
  add_test(NAME release_idempotency COMMAND test_release_idempotency)
  install(TARGETS test_release_idempotency DESTINATION lib/${PROJECT_NAME})

  # 0x04 进入/保持/退出判定：对应"一条导航目标内 0x04 进出 5 次、
  # 净转角≈0 → Failed to make progress"的现场缺陷
  add_executable(test_spin_control test/test_spin_control.cpp)
  target_include_directories(test_spin_control PRIVATE include)
  add_test(NAME spin_control COMMAND test_spin_control)
  install(TARGETS test_spin_control DESTINATION lib/${PROJECT_NAME})
endif()

ament_package()
