cmake_minimum_required(VERSION 3.16)

# OpenCV is an implementation detail; keep it PRIVATE so consumers only see the
# edt.hpp API and the installed shared library's DT_NEEDED entry.
find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

add_library(esdf_core SHARED src/edt.cpp)
target_include_directories(esdf_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(esdf_core PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(esdf_core PRIVATE ${OpenCV_LIBRARIES})

install(TARGETS esdf_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
