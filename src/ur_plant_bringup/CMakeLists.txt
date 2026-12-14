cmake_minimum_required(VERSION 3.5)

project(ur_plant_bringup)

find_package(ament_cmake REQUIRED)
find_package(ur_plant_description REQUIRED)
find_package(ur_plant_world REQUIRED)
find_package(ur_plant_sensors REQUIRED)
find_package(ur_plant_controller REQUIRED)

# Joint-state relay for the open-loop observation mode (start_servo:=false).
install(PROGRAMS
  scripts/joint_state_relay.py
  DESTINATION lib/${PROJECT_NAME})

# Install project launch files
install(
  DIRECTORY
    launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Install project configuration files
install(
  DIRECTORY
    config/
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
