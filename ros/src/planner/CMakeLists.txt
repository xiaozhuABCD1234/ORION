cmake_minimum_required(VERSION 3.16)
project(planner CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# 本机的 uv python (~/.local/bin/python3.12) 版本高于系统 python 且没有 catkin_pkg,
# CMake FindPython3 会优先选它, 导致 ament_package() 的 package_xml_2_cmake.py 失败。
# 只在调用方未显式指定时回退到带 ROS 依赖的系统解释器。
if(NOT DEFINED Python3_EXECUTABLE AND EXISTS "/usr/bin/python3")
  set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "python interpreter with ROS ament deps")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(robot_model REQUIRED)
find_package(esdf REQUIRED)
find_package(nav2_theta_star_planner REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_core REQUIRED)
find_package(Ceres REQUIRED)

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../modules/planner_core
  ${CMAKE_CURRENT_BINARY_DIR}/orion_planner_core)

add_executable(planner_node src/planner_node.cpp)
target_link_libraries(planner_node planner_core ${robot_model_LIBRARIES} ${esdf_LIBRARIES})
ament_target_dependencies(planner_node rclcpp nav_msgs geometry_msgs sensor_msgs std_msgs tf2 tf2_ros)

install(TARGETS planner_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(planner_core)
ament_package()
