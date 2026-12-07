cmake_minimum_required(VERSION 3.16)

# Sampling/evaluation helpers shared by the local planner node and tests.
# esdf_costmap.hpp is header-only; only trajectory_utils.cpp needs a library.
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(robot_control REQUIRED)

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../path_ops
  ${CMAKE_CURRENT_BINARY_DIR}/orion_path_ops)

add_library(mppi_core STATIC src/trajectory_utils.cpp)
target_include_directories(mppi_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(mppi_core
  builtin_interfaces
  geometry_msgs
  nav_msgs
  std_msgs
  nav2_costmap_2d
  robot_control)
target_link_libraries(mppi_core path_ops)

install(TARGETS mppi_core
  ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_esdf_costmap test/test_esdf_costmap.cpp)
  target_link_libraries(test_esdf_costmap mppi_core)
  ament_target_dependencies(test_esdf_costmap nav2_costmap_2d)

  ament_add_gtest(test_trajectory_utils test/test_trajectory_utils.cpp)
  target_link_libraries(test_trajectory_utils mppi_core)
endif()
