cmake_minimum_required(VERSION 3.16)

# Included as a subdirectory by ros/src/planner/CMakeLists.txt. Keep this
# file free of ament_package()/project() so it stays a plain static library.
add_library(geometry src/path2d.cpp)
target_include_directories(geometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

install(TARGETS geometry
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
