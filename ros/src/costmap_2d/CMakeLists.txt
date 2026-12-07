cmake_minimum_required(VERSION 3.16)
project(costmap_2d CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
# Find PCL with only the components we use before pcl_conversions; a bare
# find_package(PCL) from pcl_conversions pulls the optional VTK dependency and
# breaks configure on hosts where VTK::mpi lacks MPI::MPI_C.
find_package(PCL REQUIRED COMPONENTS common sample_consensus)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(pcl_conversions REQUIRED)

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../modules/costmap_core
  ${CMAKE_CURRENT_BINARY_DIR}/orion_costmap_core)

add_executable(costmap_2d_node src/costmap_node.cpp)
target_link_libraries(costmap_2d_node costmap_core)
ament_target_dependencies(costmap_2d_node
  rclcpp message_filters nav_msgs sensor_msgs std_srvs tf2 tf2_ros tf2_eigen pcl_conversions)

install(TARGETS costmap_2d_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_costmap ../../../modules/costmap_core/test/test_costmap.cpp)
  target_link_libraries(test_costmap costmap_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(costmap_core)
ament_package()
