cmake_minimum_required(VERSION 3.16)
project(sim CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz-plugin REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)

add_library(gz-sim-mid360-pattern-system SHARED src/mid360_pattern_system.cpp)
target_link_libraries(gz-sim-mid360-pattern-system gz-sim::core gz-plugin::loader
  gz-transport::core gz-msgs::core)
set_target_properties(gz-sim-mid360-pattern-system PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

install(TARGETS gz-sim-mid360-pattern-system
  LIBRARY DESTINATION lib)

install(DIRECTORY config launch world models
  DESTINATION share/${PROJECT_NAME})

ament_package()
