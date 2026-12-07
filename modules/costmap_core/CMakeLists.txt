cmake_minimum_required(VERSION 3.16)

# Included as a subdirectory by ros/src/costmap_2d/CMakeLists.txt.
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common sample_consensus)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(Eigen3 REQUIRED)

# SACSegmentation<pcl::PointXYZ> lives in libpcl_segmentation. Request it
# directly instead of PCL's segmentation component (which pulls VTK via
# features -> 2d on some hosts).
find_library(PCL_SEGMENTATION_LIBRARY NAMES pcl_segmentation HINTS ${PCL_LIBRARY_DIRS})
if(NOT PCL_SEGMENTATION_LIBRARY)
  message(FATAL_ERROR "libpcl_segmentation not found but required for SACSegmentation")
endif()

add_library(costmap_core src/costmap.cpp)
target_include_directories(costmap_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR})
target_link_directories(costmap_core PUBLIC ${PCL_LIBRARY_DIRS})
target_compile_definitions(costmap_core PUBLIC ${PCL_DEFINITIONS})
target_link_libraries(costmap_core PUBLIC
  ${PCL_LIBRARIES} ${PCL_SEGMENTATION_LIBRARY} ${OpenCV_LIBRARIES} Eigen3::Eigen)
ament_target_dependencies(costmap_core PUBLIC rclcpp nav_msgs)

install(TARGETS costmap_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
