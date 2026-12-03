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

install(TARGETS airy_to_lio_node scan_qos_relay_node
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
endif()

ament_package()
