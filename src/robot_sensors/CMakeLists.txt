cmake_minimum_required(VERSION 3.20)
project(robot_sensors)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces_core REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(robot_utils REQUIRED)

add_executable(laser_filter_node src/laser/laser_filter_node.cpp)
target_include_directories(laser_filter_node PRIVATE include)
ament_target_dependencies(laser_filter_node rclcpp sensor_msgs diagnostic_msgs diagnostic_updater robot_utils)

add_executable(imu_filter_node src/imu/imu_filter_node.cpp)
ament_target_dependencies(imu_filter_node rclcpp sensor_msgs diagnostic_msgs diagnostic_updater robot_utils)

add_executable(fake_scan_node src/sim/fake_scan_node.cpp)
ament_target_dependencies(fake_scan_node rclcpp sensor_msgs robot_utils)

add_executable(imu_100d4_parser_node src/imu/imu_100d4_parser_node.cpp)
target_include_directories(imu_100d4_parser_node PRIVATE include)
ament_target_dependencies(imu_100d4_parser_node rclcpp sensor_msgs std_msgs std_srvs robot_utils)

install(TARGETS laser_filter_node imu_filter_node fake_scan_node imu_100d4_parser_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(imu_100d4_parser_test test/imu_100d4_parser_test.cpp)
  target_include_directories(imu_100d4_parser_test PRIVATE include)
  ament_add_gtest(laser_filter_test test/laser_filter_test.cpp)
  target_include_directories(laser_filter_test PRIVATE include)
endif()

ament_package()
