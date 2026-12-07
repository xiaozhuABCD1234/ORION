cmake_minimum_required(VERSION 3.16)
project(astrall_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# ---------------------------------------------------------------------------
# 速度仲裁：导航(TwistStamped) / 遥控(Twist) / 急停 -> 底盘速度桥。
# 与 SDK 无关，任何机器都可构建/单测。
# ---------------------------------------------------------------------------
add_executable(astrall_cmd_vel_mux src/astrall_cmd_vel_mux.cpp)
target_include_directories(astrall_cmd_vel_mux PRIVATE include)
ament_target_dependencies(astrall_cmd_vel_mux rclcpp geometry_msgs std_msgs)

# ---------------------------------------------------------------------------
# SDK 速度桥：璇玑 Astrall 是轮足四足机器狗，SDK 只提供机体系速度 AstrallMove。
# 厂商库 opt-in：不提供 ASTRALL_SDK_ZIP 时不构建 bridge（其余组件/测试照常）。
# ---------------------------------------------------------------------------
set(ASTRALL_SDK_ZIP "" CACHE FILEPATH "ASTRALL_SDK_1.1.1.zip supplied with the chassis")
if(ASTRALL_SDK_ZIP)
  find_package(std_srvs REQUIRED)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
    set(sdk_arch ARM64)
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
    set(sdk_arch x86_64)
  else()
    message(FATAL_ERROR "Unsupported ASTRALL SDK architecture: ${CMAKE_SYSTEM_PROCESSOR}")
  endif()
  set(sdk_base "ASTRALL_SDK_1.1.1/C++")
  set(sdk_dir "${CMAKE_CURRENT_BINARY_DIR}/astrall_sdk")
  set(sdk_lib "${sdk_base}/lib/linux/${sdk_arch}/libASTRALL_SDK.so.1.1.1")
  file(MAKE_DIRECTORY "${sdk_dir}")
  execute_process(
    COMMAND unzip -oq "${ASTRALL_SDK_ZIP}" "${sdk_base}/include/interface.h" "${sdk_lib}"
    WORKING_DIRECTORY "${sdk_dir}" RESULT_VARIABLE sdk_result)
  if(NOT sdk_result EQUAL 0)
    message(FATAL_ERROR "Could not extract ASTRALL 1.1.1 header and library from ${ASTRALL_SDK_ZIP}")
  endif()
  # 厂商压缩包里是带完整版本号的文件名，但 ELF SONAME 是 .so.1。
  configure_file("${sdk_dir}/${sdk_lib}" "${sdk_dir}/libASTRALL_SDK.so.1" COPYONLY)
  add_library(astrall_vendor_sdk SHARED IMPORTED)
  set_target_properties(astrall_vendor_sdk PROPERTIES IMPORTED_LOCATION "${sdk_dir}/libASTRALL_SDK.so.1")

  add_executable(astrall_bridge src/astrall_bridge.cpp)
  target_include_directories(astrall_bridge PRIVATE include "${sdk_dir}/${sdk_base}/include")
  target_link_libraries(astrall_bridge astrall_vendor_sdk)
  ament_target_dependencies(astrall_bridge rclcpp geometry_msgs std_msgs std_srvs)
  set_target_properties(astrall_bridge PROPERTIES INSTALL_RPATH "$ORIGIN")
  install(TARGETS astrall_bridge DESTINATION lib/${PROJECT_NAME})
  install(FILES "${sdk_dir}/libASTRALL_SDK.so.1" DESTINATION lib/${PROJECT_NAME})
endif()

install(TARGETS astrall_cmd_vel_mux DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cmd_vel_arbiter test/test_cmd_vel_arbiter.cpp)
  target_include_directories(test_cmd_vel_arbiter PRIVATE include)

  ament_add_gtest(test_twist_limits test/test_twist_limits.cpp)
  target_include_directories(test_twist_limits PRIVATE include)
endif()

ament_export_include_directories(include)
ament_package()
