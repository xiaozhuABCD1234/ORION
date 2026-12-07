cmake_minimum_required(VERSION 3.16)

# Pure path geometry: no ROS/OpenCV dependencies.
add_library(path_ops STATIC src/path_ops.cpp)
target_include_directories(path_ops PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

install(TARGETS path_ops
  ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_path_ops test/test_path_ops.cpp)
  target_link_libraries(test_path_ops path_ops)
endif()
