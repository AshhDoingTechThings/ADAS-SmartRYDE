cmake_minimum_required(VERSION 3.10)
project(adas_gazebo_bringup)
find_package(ament_cmake REQUIRED)

set(WS_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)
install(DIRECTORY launch rviz config behavior_trees DESTINATION share/${PROJECT_NAME})
# Workspace-level, single-source-of-truth assets
install(DIRECTORY ${WS_ROOT}/config/ DESTINATION share/${PROJECT_NAME}/ws_config)
install(DIRECTORY ${WS_ROOT}/maps/ DESTINATION share/${PROJECT_NAME}/maps)
install(DIRECTORY ${WS_ROOT}/worlds/ DESTINATION share/${PROJECT_NAME}/worlds)
install(DIRECTORY ${WS_ROOT}/models/ DESTINATION share/${PROJECT_NAME}/models)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_launch_and_config test/test_launch_and_config.py TIMEOUT 120)
endif()
ament_package()
