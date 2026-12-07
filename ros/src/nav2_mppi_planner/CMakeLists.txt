cmake_minimum_required(VERSION 3.16)
project(nav2_mppi_planner CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(robot_control REQUIRED)
find_package(robot_model REQUIRED)

# ---------------------------------------------------------------------------
# Core helpers (pure ESDF->cost mapping lives in a header; goal checker and the
# LocalTrajectory / TwistStamped conversion are unit tested).
# ---------------------------------------------------------------------------
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../modules/mppi_core
  ${CMAKE_CURRENT_BINARY_DIR}/orion_mppi_core)

add_library(nav2_mppi_planner_core STATIC
  src/goal_checker.cpp)
target_include_directories(nav2_mppi_planner_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(nav2_mppi_planner_core
  rclcpp
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav2_util
  geometry_msgs
  nav_msgs
  robot_control
  tf2)
target_link_libraries(nav2_mppi_planner_core mppi_core)

# ---------------------------------------------------------------------------
# nav2_costmap_2d layer plugin: local ESDF image -> lethal obstacle cells.
# ---------------------------------------------------------------------------
add_library(nav2_mppi_planner_esdf_layer SHARED src/esdf_layer.cpp)
target_include_directories(nav2_mppi_planner_esdf_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(nav2_mppi_planner_esdf_layer
  rclcpp
  nav_msgs
  nav2_costmap_2d
  nav2_util
  pluginlib)
target_link_libraries(nav2_mppi_planner_esdf_layer mppi_core ${nav2_costmap_2d_LIBRARIES})

# Jazzy pluginlib registry: make the layer discoverable by the
# "nav2_costmap_2d" class loader (LayeredCostmap uses that package name).
pluginlib_export_plugin_description_file(nav2_costmap_2d plugins.xml)

# ---------------------------------------------------------------------------
# The local planner node (differential-drive dynamic-window controller).
# ---------------------------------------------------------------------------
add_executable(local_planner_nav2
  src/local_planner_node.cpp
  src/main.cpp)
ament_target_dependencies(local_planner_nav2
  rclcpp
  rclcpp_lifecycle
  lifecycle_msgs
  nav_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  visualization_msgs
  tf2
  tf2_ros
  nav2_core
  nav2_util
  nav2_costmap_2d
  pluginlib
  robot_control
  robot_model)
# nav2_mppi_planner_esdf_layer is linked so the node can dynamic_cast the loaded plugin to
# EsdfLayer; pluginlib loads the very same .so at runtime.
target_link_libraries(local_planner_nav2
  nav2_mppi_planner_core
  nav2_mppi_planner_esdf_layer
  ${nav2_costmap_2d_LIBRARIES})

# ---------------------------------------------------------------------------
# Install
# ---------------------------------------------------------------------------
install(TARGETS local_planner_nav2 nav2_mppi_planner_esdf_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS nav2_mppi_planner_core
  ARCHIVE DESTINATION lib)
install(DIRECTORY include/
  DESTINATION include)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/demo_esdf_path_publisher.py
  scripts/demo_kinematic_sim.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # rclcpp::init() writes a log file; the sandboxed HOME is read-only, so point the
  # logger at the (writable) build directory instead of ~/.ros/log.
  file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/test_ros_log)
  ament_add_gtest(test_goal_checker test/test_goal_checker.cpp
    ENV ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_ros_log)
  target_link_libraries(test_goal_checker nav2_mppi_planner_core)
  ament_target_dependencies(test_goal_checker
    rclcpp rclcpp_lifecycle nav2_core geometry_msgs tf2)
endif()

ament_export_include_directories(include)
ament_export_libraries(nav2_mppi_planner_core mppi_core)
ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  geometry_msgs
  nav_msgs
  robot_control
  robot_model)
ament_package()
