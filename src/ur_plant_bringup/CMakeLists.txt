cmake_minimum_required(VERSION 3.5)

project(ur_plant_bringup)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ur_plant_description REQUIRED)
find_package(ur_plant_world REQUIRED)
find_package(ur_plant_sensors REQUIRED)

# plant_servo (stage-2 true fix): the in-plant controller replacing the
# gz_ros2_control stack's scaled JTC + JSB. Gazebo transport carries the
# control path (effort_override out, joint state in); gz deps are resolved
# via the vendor prefixes (template pattern, like ur_plant_world).
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(gz-transport13 REQUIRED)

add_executable(plant_servo src/plant_servo.cpp)
target_link_libraries(plant_servo
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${control_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${trajectory_msgs_TARGETS}
  yaml-cpp::yaml-cpp
  ament_index_cpp::ament_index_cpp
  gz-transport13::gz-transport13)

install(TARGETS plant_servo
  DESTINATION lib/${PROJECT_NAME})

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
