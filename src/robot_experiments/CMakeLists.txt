cmake_minimum_required(VERSION 3.20)
project(robot_experiments)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces_core REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(robot_utils REQUIRED)

add_executable(experiment_runner_node src/nodes/experiment_runner_node.cpp)
target_include_directories(experiment_runner_node PRIVATE include)
ament_target_dependencies(experiment_runner_node robot_interfaces_core rclcpp nav_msgs geometry_msgs std_msgs visualization_msgs robot_utils)

install(TARGETS experiment_runner_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY paths results
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(experiment_metrics_test test/experiment_metrics_test.cpp)
  target_include_directories(experiment_metrics_test PRIVATE include)
endif()

ament_package()
