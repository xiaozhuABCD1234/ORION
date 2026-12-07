cmake_minimum_required(VERSION 3.16)

# Included as a subdirectory by ros/src/planner/CMakeLists.txt. The module
# owns the planner algorithm library and its gtests; the package only builds
# the ROS node.
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(robot_model REQUIRED)
find_package(esdf REQUIRED)
find_package(nav2_theta_star_planner REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_core REQUIRED)
find_package(Ceres REQUIRED)

if(NOT TARGET geometry)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../geometry
    ${CMAKE_CURRENT_BINARY_DIR}/orion_geometry)
endif()

add_library(planner_core
  src/search.cpp
  src/footprint_checker.cpp
  src/path_check.cpp
  src/distance_field.cpp
  src/smoother.cpp)
target_include_directories(planner_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${robot_model_INCLUDE_DIRS}
  ${esdf_INCLUDE_DIRS}
  ${nav2_theta_star_planner_INCLUDE_DIRS}
  ${nav2_costmap_2d_INCLUDE_DIRS}
  ${nav2_core_INCLUDE_DIRS})
target_link_libraries(planner_core
  ${robot_model_LIBRARIES}
  ${esdf_LIBRARIES}
  ${nav2_theta_star_planner_LIBRARIES}
  nav2_costmap_2d::nav2_costmap_2d_core
  Ceres::ceres
  geometry)
ament_target_dependencies(planner_core geometry_msgs rclcpp)

install(TARGETS planner_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_search test/test_search.cpp)
  target_link_libraries(test_search planner_core)
  ament_add_gtest(test_footprint_checker test/test_footprint_checker.cpp)
  target_link_libraries(test_footprint_checker planner_core)
  ament_add_gtest(test_distance_field test/test_distance_field.cpp)
  target_link_libraries(test_distance_field planner_core)
  ament_add_gtest(test_smoother test/test_smoother.cpp)
  target_link_libraries(test_smoother planner_core)
  ament_add_gtest(test_path_check test/test_path_check.cpp)
  target_link_libraries(test_path_check planner_core)
endif()
