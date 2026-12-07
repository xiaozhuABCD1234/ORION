cmake_minimum_required(VERSION 3.16)
project(nav_web CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(robot_control REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(PNG REQUIRED)
# Ubuntu 的 libzip CMake 配置会校验未随 libzip-dev 安装的 zipcmp/zipmerge/ziptool，
# 直接 find_package(libzip) 会失败；用 pkg-config 只取库与头文件。
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBZIP REQUIRED IMPORTED_TARGET libzip)
find_package(yaml-cpp REQUIRED)
# Boost.URL 在 1.83 里不是纯头文件（parse_query 等符号在 libboost_url 中），
# 因此除了 system 还要求 url 组件。
find_package(Boost REQUIRED COMPONENTS system url)
find_package(Threads REQUIRED)

add_library(nav_web_core
  src/png.cpp
  src/map_store.cpp
  src/storage.cpp
  src/mission.cpp
  src/recorder.cpp
  src/ros2_adapter.cpp
  src/http_server.cpp
  src/routes.cpp)
target_include_directories(nav_web_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(nav_web_core
  rclcpp tf2_msgs tf2_ros geometry_msgs nav_msgs std_msgs std_srvs robot_control)
target_link_libraries(nav_web_core
  robot_control::robot_control__rosidl_typesupport_cpp
  nlohmann_json::nlohmann_json
  OpenSSL::Crypto
  PNG::PNG
  PkgConfig::LIBZIP
  yaml-cpp::yaml-cpp
  Boost::system
  Boost::url
  Threads::Threads)

add_executable(nav_web src/main.cpp)
target_link_libraries(nav_web nav_web_core)

install(TARGETS nav_web DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES package.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_png test/test_png.cpp)
  target_link_libraries(test_png nav_web_core)

  ament_add_gtest(test_map_store test/test_map_store.cpp)
  target_link_libraries(test_map_store nav_web_core)

  ament_add_gtest(test_storage test/test_storage.cpp)
  target_link_libraries(test_storage nav_web_core PkgConfig::LIBZIP)

  ament_add_gtest(test_mission test/test_mission.cpp)
  target_link_libraries(test_mission nav_web_core)

  ament_add_gtest(test_http_response test/test_http_response.cpp)
  target_link_libraries(test_http_response nav_web_core)

  ament_add_gtest(test_routes test/test_routes.cpp)
  target_link_libraries(test_routes nav_web_core)
endif()

ament_package()
