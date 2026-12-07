cmake_minimum_required(VERSION 3.16)
project(filter)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(message_filters REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common kdtree search segmentation)
find_package(octomap REQUIRED)

add_library(filter_core SHARED
  src/voxel_filter.cpp
  src/pedestrian_filter.cpp
  src/self_filter.cpp
  src/detection_gate.cpp
)
target_include_directories(filter_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(filter_core PRIVATE ${PCL_INCLUDE_DIRS} ${OCTOMAP_INCLUDE_DIRS})
# PCL/octomap 只用于实现(.cpp),公开头文件不暴露其类型,因此 PRIVATE 链接。
target_link_libraries(filter_core PUBLIC Eigen3::Eigen
  PRIVATE ${PCL_LIBRARIES} ${OCTOMAP_LIBRARIES})
target_compile_definitions(filter_core PRIVATE ${PCL_DEFINITIONS})

add_executable(filter_node src/filter_node.cpp)
target_link_libraries(filter_node filter_core)
ament_target_dependencies(filter_node
  rclcpp
  message_filters
  sensor_msgs
  nav_msgs
  std_srvs
  visualization_msgs
)

install(TARGETS filter_core filter_node
  EXPORT filter_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_filter test/test_filter.cpp)
  target_link_libraries(test_filter filter_core)
  ament_add_gtest(test_self_filter test/test_self_filter.cpp)
  target_link_libraries(test_self_filter filter_core)
  ament_add_gtest(test_detection_gate test/test_detection_gate.cpp)
  target_link_libraries(test_detection_gate filter_core)
  ament_add_gtest(test_point_cloud2 test/test_point_cloud2.cpp)
  target_link_libraries(test_point_cloud2 filter_core)
  ament_target_dependencies(test_point_cloud2 sensor_msgs)
  ament_add_gtest(test_message_filters_sync test/test_message_filters_sync.cpp)
  ament_target_dependencies(test_message_filters_sync
    rclcpp
    message_filters
    sensor_msgs
    nav_msgs
  )
endif()

ament_export_targets(filter_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp Eigen3)
ament_package()
