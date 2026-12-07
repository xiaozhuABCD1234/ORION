cmake_minimum_required(VERSION 3.8)
project(m20_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(drdds REQUIRED)

add_executable(m20_bridge src/m20_bridge.cpp)
ament_target_dependencies(m20_bridge rclcpp geometry_msgs std_msgs std_srvs)
install(TARGETS m20_bridge DESTINATION lib/${PROJECT_NAME})

add_executable(m20_native_bridge src/m20_native_bridge.cpp)
ament_target_dependencies(m20_native_bridge rclcpp geometry_msgs std_msgs std_srvs drdds)
install(TARGETS m20_native_bridge DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
