cmake_minimum_required(VERSION 3.10)
project(adas_vehicle_description)
find_package(ament_cmake REQUIRED)

# The workspace-level config/ directory is the single source of truth for
# vehicle and sensor parameters; it is installed into this package's share.
set(WS_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)
install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})
install(FILES ${WS_ROOT}/config/vehicle_dimensions.yaml ${WS_ROOT}/config/sensors.yaml
        DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_urdf test/test_urdf.py TIMEOUT 120)
endif()
ament_package()
