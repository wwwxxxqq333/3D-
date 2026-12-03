cmake_minimum_required(VERSION 3.8)
project(manda_3d_perception)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
# 自车包络过滤需要按点云时间戳做坐标变换
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
# cloud_to_scan 需要 tf2_sensor_msgs::doTransform
find_package(tf2_sensor_msgs REQUIRED)
# perception_health_node 发布 diagnostic_msgs/DiagnosticArray
find_package(diagnostic_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# --- 纯逻辑库：可单测，不依赖 ROS 图 -------------------------------------
add_library(airy_time_core SHARED
  src/airy_time_core.cpp
)
target_include_directories(airy_time_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# --- 适配节点 -------------------------------------------------------------
add_executable(airy_to_lio_node
  src/airy_to_lio_node.cpp
)
target_link_libraries(airy_to_lio_node airy_time_core)
ament_target_dependencies(airy_to_lio_node
  rclcpp sensor_msgs std_msgs
)

# --- QoS 中继（best_effort -> reliable，保住原工具链）-------------------
add_executable(scan_qos_relay_node
  src/scan_qos_relay_node.cpp
)
ament_target_dependencies(scan_qos_relay_node
  rclcpp sensor_msgs
)

# --- 点云 QoS 中继（reliable -> best_effort，保住下游满帧率）-------------
# 2026-11-24 实测：rslidar_sdk 以 RELIABLE 发布 /rslidar_points，
# 而 pointcloud_to_laserscan / nav_cloud_self_filter / watchdog 都是
# BEST_EFFORT 订阅 ⇒ 只能收到 4.60~7.03 Hz（RELIABLE 订阅 9.53 Hz）。
# 本节点用 RELIABLE 订阅、BEST_EFFORT 发布，实测下游恢复到 9.97 Hz。
# 只搬 QoS：frame_id / stamp / XYZIRT 字段全部原样保留。
add_executable(cloud_qos_relay_node
  src/cloud_qos_relay_node.cpp
)
ament_target_dependencies(cloud_qos_relay_node
  rclcpp sensor_msgs
)

# --- 导航专用自车点云过滤（/rslidar_points -> /rslidar_points_nav）-------
# 只删除【车体包络内】的回波，车体外近距障碍全部保留。
# 原始 /rslidar_points 不受影响，AMCL / FAST-LIO / 建图链路照旧。
add_executable(nav_cloud_self_filter_node
  src/nav_cloud_self_filter_node.cpp
)
ament_target_dependencies(nav_cloud_self_filter_node
  rclcpp sensor_msgs std_msgs geometry_msgs tf2 tf2_ros
)

# --- 点云 -> 二维扫描（替代 stock pointcloud_to_laserscan）----------------
# stock 节点在 /opt/ros/humble 里是二进制，订阅 QoS 写死 best_effort，
# 而雷达以 RELIABLE 发布 ==> 两个有损 hop，/scan 只有 8.3~9.7 Hz。
# 本节点算法与 Humble 版逐行对齐，只把 QoS 改成 RELIABLE 进 / RELIABLE 出。
add_executable(cloud_to_scan_node
  src/cloud_to_scan_node.cpp
)
ament_target_dependencies(cloud_to_scan_node
  rclcpp sensor_msgs tf2 tf2_ros tf2_sensor_msgs
)

# --- 感知链健康汇总（C++ 侧，给 Python 看门狗喂小消息）------------------
add_executable(perception_health_node
  src/perception_health_node.cpp
)
target_include_directories(perception_health_node PRIVATE include)
ament_target_dependencies(perception_health_node
  rclcpp sensor_msgs nav_msgs diagnostic_msgs builtin_interfaces tf2 tf2_ros
)

install(TARGETS airy_to_lio_node scan_qos_relay_node
  nav_cloud_self_filter_node cloud_qos_relay_node
  cloud_to_scan_node perception_health_node
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS airy_time_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

# --- 测试 -----------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_airy_time_core
    test/test_airy_time_core.cpp
  )
  target_link_libraries(test_airy_time_core airy_time_core)

  ament_add_gtest(test_perception_health_utils
    test/test_perception_health_utils.cpp
  )
  target_include_directories(test_perception_health_utils PRIVATE include)
endif()

ament_package()
