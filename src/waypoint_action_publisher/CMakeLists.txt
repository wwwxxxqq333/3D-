cmake_minimum_required(VERSION 3.8)
project(waypoint_action_publisher)

# 查找所有需要的依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
# 2026-11-30: 发目标前查 nav2 节点的 lifecycle 状态（只信 active，不信 action server 存在）
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
# 2026-10-26: 车体扫掠检查（边+内部采样、编码区分、origin 旋转）
find_package(manda_collision_check REQUIRED)
# 2026-10-26: 多模式任务层动作接口
find_package(manda_motion_interfaces REQUIRED)

# 如果你已安装系统级的 nlohmann-json3-dev，可以这样找到它：
find_package(nlohmann_json REQUIRED)

# 包含自定义头文件目录
include_directories(include)
# 2026-11-01: 本包直接 include manda_motion_interfaces/xxx.hpp（纯头文件，
# 由该包 install(DIRECTORY include/ DESTINATION include) 安装到 include/ 根下）。
# ament_target_dependencies 只带来 rosidl 生成的 include/<pkg> 子目录，
# 不含 include/ 根，因此与 manda_multimode_navigation 一样显式补上。
include_directories(${manda_motion_interfaces_INCLUDE_DIRS})

# 两个节点共用的依赖集合
set(COMMON_DEPS
  rclcpp
  rclcpp_action
  geometry_msgs
  nav2_msgs
  lifecycle_msgs
  nav_msgs
  std_srvs
  tf2
  tf2_ros
  tf2_geometry_msgs
  manda_motion_interfaces
)

# 第一个可执行文件：json_nav_action_publisher.cpp
add_executable(json_waypoint_navigator src/json_nav_action_publisher.cpp)
target_link_libraries(json_waypoint_navigator
  nlohmann_json::nlohmann_json
  manda_collision_check::manda_collision_check)
ament_target_dependencies(json_waypoint_navigator ${COMMON_DEPS})

# 第二个可执行文件：position_recorder.cpp
add_executable(position_recorder src/position_recorder.cpp)
target_link_libraries(position_recorder nlohmann_json::nlohmann_json)
ament_target_dependencies(position_recorder ${COMMON_DEPS})
# 默认航点目录：包源码目录下的 waypoints/
# 放在源码树而非 install/，避免 colcon build 清空数据；
# 运行时可用参数 waypoints_file / save_directory 覆盖。
set(WAYPOINTS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/waypoints")
file(MAKE_DIRECTORY "${WAYPOINTS_DIR}")
target_compile_definitions(json_waypoint_navigator PRIVATE
  WP_DEFAULT_WAYPOINTS_DIR="${WAYPOINTS_DIR}")
target_compile_definitions(position_recorder PRIVATE
  WP_DEFAULT_WAYPOINTS_DIR="${WAYPOINTS_DIR}")

# 安装可执行文件
install(TARGETS
  json_waypoint_navigator
  position_recorder
  DESTINATION lib/${PROJECT_NAME}
)

# 安装 launch 文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# ============================================================
# 2026-10-28: 单段近距离验证入口
# ------------------------------------------------------------
# 只发一个 /execute_leg 目标，不改动任何航点文件：
#   起点用实时 TF（不接受伪造起点）
#   决策/扫掠/能力闸门全在生产链路里
# 用法:
#   ros2 run waypoint_action_publisher near_leg_test \
#       --ros-args -p target_x:=.. -p target_y:=.. -p target_yaw_deg:=..
#   ros2 run waypoint_action_publisher near_leg_test \
#       --ros-args -p waypoints_file:=/abs/x.json -p index:=4
# ============================================================
install(PROGRAMS scripts/near_leg_test.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME near_leg_test
)

# 安装一份航点目录副本（仅作模板参考，真实数据在源码树 waypoints/）
install(DIRECTORY waypoints
  DESTINATION share/${PROJECT_NAME}
)

# 如有需要，安装自定义头文件
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

# 测试设置（可选）
if(BUILD_TESTING)
  # 本包现有代码未按 ROS 2 风格整体格式化（与 manda_multimode_navigation 同策略）：
  # 关闭风格类 lint，只保留功能测试，避免"新增代码引入新的失败项"。
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_lint_cmake_FOUND TRUE)
  set(ament_cmake_flake8_FOUND TRUE)
  set(ament_cmake_pep257_FOUND TRUE)
  find_package(ament_lint_auto QUIET)
  if(ament_lint_auto_FOUND)
    ament_lint_auto_find_test_dependencies()
  endif()

  # 2026-10-28: 近距离分支入口判定（纯函数，无 ROS 依赖）
  # 覆盖：远距保持原流程 / 近距同朝向 / 近距异朝向 / 无位姿回退 /
  #       阈值可配与边界 / 角度差归一化
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_near_branch test/test_near_branch.cpp)
  target_include_directories(test_near_branch PRIVATE include)
  if(TARGET test_near_branch)
    add_test(NAME near_branch COMMAND test_near_branch)
  endif()

  # ★ 2026-12-02: 启动门 / 发送前复核（纯逻辑，无 ROS 依赖）
  #   覆盖：等待 TF 期间导航被暂停不得放行 / 锁存后传感器恢复也不得发目标 /
  #         STARTING 与 FAIL 不算就绪 / 人工重启后正常准入
  #   用 add_executable + add_test（printf 自检，非 gtest）——
  #   与本工程其它 printf 自检保持一致，避免 colcon 因缺 gtest XML 误报失败。
  add_executable(test_startup_gate test/test_startup_gate.cpp)
  target_include_directories(test_startup_gate PRIVATE include)
  add_test(NAME startup_gate COMMAND test_startup_gate)

  # ★ 2026-12-02: 末端“位置/朝向两阶段”纯逻辑
  #   覆盖 3cm/3° 阈值、XY≤3cm 停阿克曼、停稳/交接前置、
  #   旋转后复检与有限次蟹行、取消/故障不得切换模式。
  ament_add_gtest(test_terminal_precision test/test_terminal_precision.cpp)
  target_include_directories(test_terminal_precision PRIVATE include)
  if(TARGET test_terminal_precision)
    add_test(NAME terminal_precision COMMAND test_terminal_precision)
  endif()

  # ★ 2026-12-03: 末端蟹行失败归类 / 临时 TF 断流重试决策
  #   覆盖 “临时 TF 可重试”、“锁存/急停/接管/定位跳变必须终止”、
  #   “内部 1.5cm 未达但 3cm 验收已过 ⇒ 允许完成航点”。
  ament_add_gtest(test_terminal_retry test/test_terminal_retry.cpp)
  target_include_directories(test_terminal_retry PRIVATE include)
  if(TARGET test_terminal_retry)
    add_test(NAME terminal_retry COMMAND test_terminal_retry)
  endif()
endif()

# 最后打包
ament_package()