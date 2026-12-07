cmake_minimum_required(VERSION 3.16)
project(robot_control C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LocalTrajectory.msg"
  DEPENDENCIES std_msgs geometry_msgs)

add_library(robot_control_core
  src/path.cpp
  src/pure_pursuit.cpp
  src/chassis.cpp)
target_include_directories(robot_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(control_node src/control_node.cpp)
target_link_libraries(control_node robot_control_core)
ament_target_dependencies(control_node
  rclcpp nav_msgs geometry_msgs std_msgs tf2 tf2_ros visualization_msgs ackermann_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(control_node "${cpp_typesupport_target}")

install(TARGETS control_node
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS robot_control_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(DIRECTORY include/
  DESTINATION include)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_path test/test_path.cpp)
  target_link_libraries(test_path robot_control_core)
  ament_add_gtest(test_pure_pursuit test/test_pure_pursuit.cpp)
  target_link_libraries(test_pure_pursuit robot_control_core)
  ament_add_gtest(test_chassis test/test_chassis.cpp)
  target_link_libraries(test_chassis robot_control_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(robot_control_core)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
