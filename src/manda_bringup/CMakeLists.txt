cmake_minimum_required(VERSION 3.8)
project(manda_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(DIRECTORY systemd config rviz launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/manda-localization.sh
  scripts/manda-navigation.sh
  scripts/prune_old_data.sh
  scripts/manda-mapping.sh
  scripts/install_systemd.sh
  scripts/manda-env.sh
  scripts/check_map.sh
  scripts/check_ros.sh
  scripts/check_mapping.sh
  scripts/start_navigation.sh
  scripts/backup_map.sh
  scripts/clean_fastrtps_shm.sh
  DESTINATION lib/${PROJECT_NAME}
)

# 去掉 .py 后缀，方便 ros2 run manda_bringup seed_initial_pose
install(PROGRAMS scripts/seed_initial_pose.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME seed_initial_pose
)

install(PROGRAMS scripts/map_scan_match.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME map_scan_match
)

# 地图一致性校验（内容/分辨率/原点），供导航与 reset_origin 调用
install(PROGRAMS scripts/check_map_match.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME check_map_match
)

# 定位就绪探针（rclpy 直连，比 ros2 topic echo 稳定）
install(PROGRAMS scripts/wait_topics.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME wait_topics
)

# TF / 话题冲突检测（仿真与实车同域时排查刷屏与 RViz RobotModel 报错）
install(PROGRAMS scripts/check_tf_conflict.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME check_tf_conflict
)

# 导航前就绪门控（rclpy 直连，不依赖 ros2 CLI / daemon）
install(PROGRAMS scripts/wait_ready.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME wait_ready
)

# 3D 模式专用准入检查（定位质量 / 3D 障碍源）
# 必须保留 .py 后缀，便于 wait_ready 以 `import manda_3d_gate` 引它
# （PROGRAMS 会去掉后缀，那样就无法 import）。
install(FILES scripts/manda_3d_gate.py
  DESTINATION lib/${PROJECT_NAME}
)

# 统一地图组（三维 PCD + 导航二维图 + 元数据）
install(PROGRAMS scripts/airymap_group.py
  DESTINATION lib/${PROJECT_NAME}
)

# 上一份导航的 lifecycle 服务是否已从 DDS 图消失
# （进程退出 ≠ 端点消失；残留端点会让新 lifecycle_manager 的 get_state
#   2 秒超时 → Aborting bringup → 整栈停在 inactive，代价地图不发布）
install(PROGRAMS scripts/wait_nav_services_gone.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME wait_nav_services_gone
)

# nav2 bringup 门控：等 7 个节点真实应答 get_state 后再触发 STARTUP，
# 失败自动 SHUTDOWN → 重试，彻底消除 lifecycle_manager 的 2 秒超时窗口
install(PROGRAMS scripts/nav_bringup_gate.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME nav_bringup_gate
)

# 模块化入口（去掉 .py 后缀，方便 ros2 run manda_bringup manda）
# 每个子命令对应一个独立模块，可单独运行、单独重跑
install(PROGRAMS scripts/manda.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME manda
)

# 模式切换 / 就绪校验公共库，供各个 launch 以 share/python 方式 import
install(FILES scripts/manda_modes.py
  DESTINATION share/${PROJECT_NAME}/python
)

# 断流保护（定位/传感器健康守护 + 可选运动许可撤销）
# ★ 2026-11-11 七轮：把它纳入包安装，才能由正式导航 launch 直接拉起，
#   不必再手工 `python3 tools/localization_watchdog.py --watch --guard-motion`。
#   源码仍保留在 tools/（systemd 单元与 manda_watchdog.sh 沿用该路径），
#   这里只做"安装一份到 install 空间"。
install(PROGRAMS ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/localization_watchdog.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME localization_watchdog
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_scan_stream_monitor test/test_scan_stream_monitor.py)
  # 数据"时间有效性"判据：绝对偏差 / 时间基漂移 / 时间戳冻结
  ament_add_pytest_test(test_source_time_validity test/test_source_time_validity.py)
  # ★ 2026-12-02：定位准入判定的纯逻辑回归（多帧 + 多指标一致）
  ament_add_pytest_test(test_pose_admission test/test_pose_admission.py)
  # ★ 2026-12-02：motion_guard 静止稳定性不得在行驶/旋转时误触发
  ament_add_pytest_test(test_watchdog_motion_gate
                        test/test_watchdog_motion_gate.py)
  # ★ 2026-12-02：运动保护状态机（STARTING/READY/FAULT_LATCHED）与去重 PAUSE
  ament_add_pytest_test(test_guard_state_machine test/test_guard_state_machine.py)
  # ★ 2026-12-02：运动区间 / 旋转反馈异常（正常旋转不得判漂移）
  ament_add_pytest_test(test_motion_clock test/test_motion_clock.py)
  # ★ 2026-12-02：最终验收 3cm/3° 单一来源（launch 不得再覆盖旧值）
  ament_add_pytest_test(test_launch_tolerances test/test_launch_tolerances.py)
  # ★ 2026-12-03：扫描-位姿时间对齐（禁止用最新位姿配历史扫描）
  #   现场：/scan 到达龄期 412 ms + 车速 0.16 m/s ⇒ 假残差 71 mm
  #   ⇒ 误判 AMCL 收敛错 ⇒ 锁存整条导航栈
  ament_add_pytest_test(test_scan_time_align test/test_scan_time_align.py)
  # ★ 2026-12-03：到点后禁止再发 NavigateToPose（旧“位置精修”已删除）
  #   现场 15:18：剩余 4.9 cm 用 DUBIN(R_min=0.5) 无法规划 ⇒ 恢复动作把车开出 3 m
  ament_add_pytest_test(test_no_ackermann_refine
                        test/test_no_ackermann_refine.py)

endif()

ament_package()
