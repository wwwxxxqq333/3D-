cmake_minimum_required(VERSION 3.8)
project(manda_controller_plugins)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)

# --- 行为树插件依赖（MandaHealthGate）---
find_package(nav2_behavior_tree REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(diagnostic_msgs REQUIRED)
# --- MandaSafeRotate（恢复旋转角度选择 + 执行）依赖 ---
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(manda_collision_check REQUIRED)
find_package(manda_motion_interfaces REQUIRED)



# 插件实现（供 pluginlib 动态加载）
add_library(${PROJECT_NAME} SHARED
  src/pose_progress_checker.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp rclcpp_lifecycle geometry_msgs nav2_core nav2_util pluginlib
)

pluginlib_export_plugin_description_file(
  nav2_core plugins/plugins.xml)

# --- 行为树插件库（供 bt_navigator 的 plugin_lib_names 加载）--------------
# 单独建一个 .so，避免行为树插件把 nav2_behavior_tree / bt_cpp_v3 的依赖
# 带进 nav2_core 控制器插件库里。
add_library(manda_bt_plugins SHARED
  src/health_gate_bt_node.cpp
  src/safe_rotate_bt_node.cpp
  src/bt_plugins_register.cpp
)
# 与 controller 插件库一致：BT 插件也要能看到 include/ 下的头
target_include_directories(manda_bt_plugins PRIVATE include)
# ★ 2026-12-02：本包直接 include manda_motion_interfaces/xxx.hpp（纯头文件，
#   由该包 install(DIRECTORY include/ DESTINATION include) 安装到 include/ 根下）。
#   ament_target_dependencies 只带来 rosidl 生成的 include/<pkg> 子目录，
#   不含 include/ 根，必须显式补上（与 waypoint_action_publisher 同一做法）。
target_include_directories(manda_bt_plugins PRIVATE
  ${manda_motion_interfaces_INCLUDE_DIRS})
# ★ 必须定义 BT_PLUGIN_EXPORT，否则 BT_REGISTER_NODES 展开成 static 函数，
#   bt_navigator 会报
#     ERROR loading library [libmanda_bt_plugins.so]:
#     can't find symbol [BT_RegisterNodesFromPlugin]
#   见 /opt/ros/humble/include/behaviortree_cpp_v3/bt_factory.h:84-93。
target_compile_definitions(manda_bt_plugins PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(manda_bt_plugins
  rclcpp diagnostic_msgs nav2_behavior_tree behaviortree_cpp_v3
  nav2_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs manda_motion_interfaces
)
target_link_libraries(manda_bt_plugins manda_collision_check::manda_collision_check)
pluginlib_export_plugin_description_file(
  nav2_behavior_tree plugins/bt_plugins.xml)

install(TARGETS ${PROJECT_NAME} manda_bt_plugins
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY plugins
  DESTINATION share/${PROJECT_NAME}
)

# ---------------- 测试 ----------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # 判定逻辑测试：与运行时同一份 progressed() 实现。
  # ⚠ 本文件是 printf 自检（全部 PASS 时 return 0），**不是 gtest**。
  #   若用 ament_add_gtest 注册，run_test.py 会传 --gtest_output=xml，
  #   而程序不产生 XML ⇒ 被报成 “missing_result”的“失败”（假红）。
  #   所以这里用普通可执行文件 + add_test。
  add_executable(test_pose_progress_checker test/test_pose_progress_checker.cpp)
  if(TARGET test_pose_progress_checker)
    target_include_directories(test_pose_progress_checker PRIVATE include)
    target_link_libraries(test_pose_progress_checker ${PROJECT_NAME})
    ament_target_dependencies(test_pose_progress_checker
      rclcpp rclcpp_lifecycle geometry_msgs nav2_core)
    add_test(NAME pose_progress_checker COMMAND test_pose_progress_checker)
  endif()

  # 冒烟：用真实 pluginlib 加载一次，确认 controller_server 能实例化。
  # 只"编译通过"不等于能加载（导出宏 / plugins.xml / 安装路径任一缺失都会失败）。
  ament_add_gtest(test_plugin_load test/test_plugin_load.cpp)
  if(TARGET test_plugin_load)
    target_include_directories(test_plugin_load PRIVATE include)
    target_link_libraries(test_plugin_load ${PROJECT_NAME})
    ament_target_dependencies(test_plugin_load
      rclcpp rclcpp_lifecycle nav2_core pluginlib)
    # ★ 2026-12-02：ament_add_gtest 已注册同名 CTest；不要再 add_test 跑第二遍
    #   （同一 XML 会被两个进程竞争写，偶发 “did not generate a result file”）。
  endif()

  # 恢复旋转候选选择（纯逻辑，无 ROS 依赖）
  ament_add_gtest(test_safe_rotate_search test/test_safe_rotate_search.cpp)
  if(TARGET test_safe_rotate_search)
    target_include_directories(test_safe_rotate_search PRIVATE include)
  endif()

  # 旋转/核验判定纯逻辑
  ament_add_gtest(test_rotate_core_logic test/test_rotate_core_logic.cpp)
  if(TARGET test_rotate_core_logic)
    target_include_directories(test_rotate_core_logic PRIVATE include)
  endif()

  # 旋转扫掠被阻挡（合成代价图）
  ament_add_gtest(test_safe_rotate_blocked test/test_safe_rotate_blocked.cpp)
  if(TARGET test_safe_rotate_blocked)
    target_include_directories(test_safe_rotate_blocked PRIVATE include)
    target_link_libraries(test_safe_rotate_blocked manda_collision_check::manda_collision_check)
    ament_target_dependencies(test_safe_rotate_blocked nav_msgs)
  endif()

  # 行为树插件真实加载（dlopen + 建树）
  ament_add_gtest(test_bt_plugin_load test/test_bt_plugin_load.cpp)
  if(TARGET test_bt_plugin_load)
    target_include_directories(test_bt_plugin_load PRIVATE include)
    ament_target_dependencies(test_bt_plugin_load
      rclcpp geometry_msgs behaviortree_cpp_v3)
  endif()

  # 旋转途中取消：实测零速落地 + OWNER_SPIN 释放（假底盘服务端）
  ament_add_gtest(test_rotate_cancel test/test_rotate_cancel.cpp)
  if(TARGET test_rotate_cancel)
    target_include_directories(test_rotate_cancel PRIVATE include)
    ament_target_dependencies(test_rotate_cancel
      rclcpp geometry_msgs nav_msgs diagnostic_msgs tf2_ros
      manda_motion_interfaces behaviortree_cpp_v3)
  endif()

  # 执行权申请/释放语义：延迟响应、申请失败、他人持有、旋转中断
  # ★ 关键：本测试**不 spin 黑板上的 node**，复现真机上 "BT 节点不被
  #   executor spin" 的条件，从而验证 BT 插件自带的 callback group。
  ament_add_gtest(test_owner_service_semantics
    test/test_owner_service_semantics.cpp)
  if(TARGET test_owner_service_semantics)
    target_include_directories(test_owner_service_semantics PRIVATE include)
    ament_target_dependencies(test_owner_service_semantics
      rclcpp geometry_msgs nav_msgs diagnostic_msgs tf2_ros
      manda_motion_interfaces behaviortree_cpp_v3)
  endif()

  # 三模式统一入口：近距离接管 / 回退 / 急停阻断 / 递归防护
  ament_add_gtest(test_near_branch_router test/test_near_branch_router.cpp)
  if(TARGET test_near_branch_router)
    target_include_directories(test_near_branch_router PRIVATE include)
    ament_target_dependencies(test_near_branch_router
      rclcpp rclcpp_action geometry_msgs tf2_ros
      manda_motion_interfaces behaviortree_cpp_v3)
  endif()

  # 行为树 XML ↔ plugin_lib_names / 端口名 / 关键阈值 交叉检查（纯 Python）
  ament_add_pytest_test(test_bt_xml_plugin_names test/test_bt_xml_plugin_names.py)
endif()

ament_package()
