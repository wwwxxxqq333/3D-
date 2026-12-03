cmake_minimum_required(VERSION 3.8)
project(manda_motion_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotionState.msg"
  "srv/RequestMotionMode.srv"
  "srv/AcquireMotionOwner.srv"
  "srv/ReleaseMotionOwner.srv"
  "action/CrabToPose.action"
  "action/ExecuteLeg.action"
  DEPENDENCIES std_msgs geometry_msgs action_msgs
)

# 纯头文件（crab_capability.hpp 等）：让协调器、crab_to_pose、
# 底盘桥用**同一份**蟹形能力计算，避免三处各写一套导致静默截断。
install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
