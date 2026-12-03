cmake_minimum_required(VERSION 3.8)
project(manda_multimode_navigation)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(manda_motion_interfaces REQUIRED)
find_package(manda_collision_check REQUIRED)

include_directories(include)
# 共享纯头文件（crab_capability.hpp）：协调器 / crab_to_pose / 底盘桥
# 必须用同一份蟹形能力计算，这里显式加入导出的 include 目录。
include_directories(${manda_motion_interfaces_INCLUDE_DIRS})

set(COMMON_DEPS
  rclcpp rclcpp_action geometry_msgs nav_msgs nav2_msgs
  tf2 tf2_ros tf2_geometry_msgs
  manda_motion_interfaces manda_collision_check
)

# 受控横移执行器（0x02 闭环）
add_executable(crab_to_pose_node src/crab_to_pose_node.cpp)
target_link_libraries(crab_to_pose_node manda_collision_check::manda_collision_check)
ament_target_dependencies(crab_to_pose_node ${COMMON_DEPS})

# 点间多模式协调器（候选决策 + 执行 + dry-run）
add_executable(multimode_leg_executor src/leg_executor_node.cpp)
target_link_libraries(multimode_leg_executor manda_collision_check::manda_collision_check)
ament_target_dependencies(multimode_leg_executor ${COMMON_DEPS})

install(TARGETS
  crab_to_pose_node
  multimode_leg_executor
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # 本仓库现有代码未按 ROS 2 代码风格整体格式化（uncrustify/cpplint 全量报错）。
  # 新包不引入"新增失败"：关闭风格类 lint，只保留功能测试。
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_lint_cmake_FOUND TRUE)
  set(ament_cmake_flake8_FOUND TRUE)
  set(ament_cmake_pep257_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # 候选生成/评分离线单测（不连接机器人）
  add_executable(test_leg_candidates test/test_leg_candidates.cpp)
  target_include_directories(test_leg_candidates PRIVATE include)
  add_test(NAME leg_candidates COMMAND test_leg_candidates)
  install(TARGETS test_leg_candidates DESTINATION lib/${PROJECT_NAME})

  # 途中进展监督离线单测（纯逻辑，无 ROS 依赖）
  # 覆盖：正常绕障不误判 / 原地来回必触发 / 重规划长度跳变不误判
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_leg_supervisor test/test_leg_supervisor.cpp)
  target_include_directories(test_leg_supervisor PRIVATE include)
  if(TARGET test_leg_supervisor)
    add_test(NAME leg_supervisor COMMAND test_leg_supervisor)
  endif()

  # 失败方案记忆离线单测（纯逻辑）
  # 覆盖：只禁同一方案 / 换目标换起点可重试 / 地图变化可重评 / 冷却退避与过期
  ament_add_gtest(test_failure_memory test/test_failure_memory.cpp)
  target_include_directories(test_failure_memory PRIVATE include)
  if(TARGET test_failure_memory)
    add_test(NAME failure_memory COMMAND test_failure_memory)
  endif()

  # 曲率估计与 0.02 m 容差的标定测试（已知半径圆弧做标尺）
  ament_add_gtest(test_path_curvature test/test_path_curvature.cpp)
  target_include_directories(test_path_curvature PRIVATE include)
  if(TARGET test_path_curvature)
    add_test(NAME path_curvature COMMAND test_path_curvature)
  endif()

  # 蟹形方向锥 + 多段横移折线（对应 2026-10-27 现场 WP3→WP4 失败）
  ament_add_gtest(test_crab_cone test/test_crab_cone.cpp)
  target_include_directories(test_crab_cone PRIVATE include)
  if(TARGET test_crab_cone)
    add_test(NAME crab_cone COMMAND test_crab_cone)
  endif()

  # 蟹形能力边界（协议 ±90° vs 阿克曼 max_steer_angle 45°）
  ament_add_gtest(test_crab_capability test/test_crab_capability.cpp)
  target_include_directories(test_crab_capability PRIVATE include)
  if(TARGET test_crab_capability)
    add_test(NAME crab_capability COMMAND test_crab_capability)
  endif()

  # TF 新鲜度判定（两段分判 + 时间戳推进 + 时间戳回退）
  # 现场那次 "AMCL 队列被堵死、永不恢复" 的唯一可自动发现手段
  # ★ 2026-12-02：这两个文件是 printf 自检（无 gtest 用例），必须用
  #   add_executable + add_test 注册；ament_add_gtest 会因“未生成 gtest XML”
  #   把实际全部通过的自检误报为 Failed。
  add_executable(test_tf_advance test/test_tf_advance.cpp)
  target_include_directories(test_tf_advance PRIVATE include)
  add_test(NAME tf_advance COMMAND test_tf_advance)

  # 旋转被拒的现场存证（production 代码 = 被测代码）
  # 只核对事实：字段是否忠实反映输入、PGM 是否可离线重放、失败是否显式
  add_executable(test_rotation_forensics test/test_rotation_forensics.cpp)
  target_include_directories(test_rotation_forensics PRIVATE include)
  add_test(NAME rotation_forensics COMMAND test_rotation_forensics)

  # ★ 2026-12-02：运动保护许可（锁存后拒绝新蟹行目标 / 粘滞清除契约）
  ament_add_gtest(test_motion_permission test/test_motion_permission.cpp)
  target_include_directories(test_motion_permission PRIVATE include)
  if(TARGET test_motion_permission)
    add_test(NAME motion_permission COMMAND test_motion_permission)
  endif()

  # 调整区旋转区间（实际转角 vs 整圈）+ 受控地图上的 Z* 正例/反例
  ament_add_gtest(test_zone_search test/test_zone_search.cpp)
  target_include_directories(test_zone_search PRIVATE include)
  target_link_libraries(test_zone_search manda_collision_check::manda_collision_check)
  ament_target_dependencies(test_zone_search nav_msgs)
  if(TARGET test_zone_search)
    add_test(NAME zone_search COMMAND test_zone_search)
  endif()

  # 近距离优先"保持车身朝向平移"策略（复核第 1 条）
  # 核心断言：策略胜出不依赖评分数值
  ament_add_gtest(test_crab_preference test/test_crab_preference.cpp)
  target_include_directories(test_crab_preference PRIVATE include)
  if(TARGET test_crab_preference)
    add_test(NAME crab_preference COMMAND test_crab_preference)
  endif()

  # 2026-10-28: 受限近距离分支的候选集合
  # near_branch_only=true 时只允许 B（保持出发朝向）/ C（先转后移）/ R，
  # 不得出现 ACKERMANN（否则规划器失败会阻断近距段），
  # 也不得多出多段横移 / 中途朝向 / 旋转区候选。
  # 用 add_executable + add_test（与 test_leg_candidates 同风格）：
  # 本文件用自建 check() 输出，不注册 gtest 用例，
  # 走 ament_add_gtest 会因 XML 里 0 个用例被判失败。
  add_executable(test_near_branch_candidates
    test/test_near_branch_candidates.cpp)
  target_include_directories(test_near_branch_candidates PRIVATE include)
  add_test(NAME near_branch_candidates
    COMMAND test_near_branch_candidates)
  install(TARGETS test_near_branch_candidates DESTINATION lib/${PROJECT_NAME})

  # 蟹行执行许可闸门（复核第 7 条）
  # 覆盖三场景：未验证实跑被拒 / 未验证可 dry-run / 已验证通过；
  # 另加所需轮角覆盖、三处实测一致性、纯阿克曼不拦
  ament_add_gtest(test_crab_exec_gate test/test_crab_exec_gate.cpp)
  target_include_directories(test_crab_exec_gate PRIVATE include)
  if(TARGET test_crab_exec_gate)
    add_test(NAME crab_exec_gate COMMAND test_crab_exec_gate)
  endif()
endif()

ament_package()
