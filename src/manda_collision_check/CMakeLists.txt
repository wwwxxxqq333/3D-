cmake_minimum_required(VERSION 3.8)
project(manda_collision_check)

find_package(ament_cmake REQUIRED)
find_package(nav_msgs REQUIRED)

# header-only 库
add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
)
install(EXPORT export_${PROJECT_NAME}
  DESTINATION share/${PROJECT_NAME}/cmake
  FILE ${PROJECT_NAME}Targets.cmake
)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(nav_msgs)
ament_export_include_directories(include)

if(BUILD_TESTING)
  # 离线自检（assert 风格，不依赖 gtest，可直接 colcon test 或手动执行）
  add_executable(test_sweep_check test/test_sweep_check.cpp)
  target_link_libraries(test_sweep_check ${PROJECT_NAME})
  ament_target_dependencies(test_sweep_check nav_msgs)
  add_test(NAME sweep_check COMMAND test_sweep_check)
endif()

ament_package()
