cmake_minimum_required(VERSION 3.8)
project(adas_interfaces)

find_package(ament_cmake REQUIRED)

if(APPLE)
  # The Python type-support extensions are installed in lib/python3.X/site-packages/adas_interfaces/ and
  # must find the generated libraries in lib/ even when macOS SIP strips DYLD_LIBRARY_PATH (processes
  # started through /bin/sh or /usr/bin/env). Linux resolves them through LD_LIBRARY_PATH as usual.
  set(CMAKE_INSTALL_RPATH "@loader_path;@loader_path/../../..")
endif()
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TrackedObstacle.msg"
  "msg/TrackedObstacleArray.msg"
  "msg/RouteState.msg"
  "msg/CandidateTrajectory.msg"
  "msg/LocalPlan.msg"
  "msg/ChecklistItem.msg"
  "msg/BehaviorState.msg"
  "msg/MotionRestriction.msg"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs nav_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
