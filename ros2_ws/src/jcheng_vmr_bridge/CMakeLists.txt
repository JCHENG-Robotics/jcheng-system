cmake_minimum_required(VERSION 3.16)
project(jcheng_vmr_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)

# The pure C++ guard is always built and tested: it contains the clamping and
# deadman logic, so CI verifies the safety-relevant behaviour without the
# vendor SDK.
add_library(vmr_twist_guard STATIC src/twist_guard.cpp)
target_include_directories(vmr_twist_guard PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_twist_guard test/test_twist_guard.cpp)
  target_link_libraries(test_twist_guard vmr_twist_guard)
endif()

# The vendor SDK nodes are opt-in: CI and x86 hosts build the guard only.
option(JCHENG_ENABLE_VMR "Build the VMR SDK telemetry/executor nodes" OFF)
set(VMR_SDK_ROOT "" CACHE PATH "VMR SDK root containing include/ and lib/arm64/22.04")

if(JCHENG_ENABLE_VMR)
  if(NOT EXISTS "${VMR_SDK_ROOT}/include/VmrSDKApi.h")
    message(FATAL_ERROR "VMR_SDK_ROOT does not contain include/VmrSDKApi.h: ${VMR_SDK_ROOT}")
  endif()
  if(NOT EXISTS "${VMR_SDK_ROOT}/lib/arm64/22.04/libvmr_sdk.so")
    message(FATAL_ERROR "libvmr_sdk.so missing under ${VMR_SDK_ROOT}/lib/arm64/22.04")
  endif()

  find_package(rclcpp REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(diagnostic_msgs REQUIRED)
  find_package(tf2_ros REQUIRED)

  set(VMR_SDK_LIB_DIR "${VMR_SDK_ROOT}/lib/arm64/22.04")

  add_executable(vmr_telemetry src/vmr_telemetry_node.cpp)
  target_include_directories(vmr_telemetry PRIVATE "${VMR_SDK_ROOT}/include")
  target_link_directories(vmr_telemetry PRIVATE "${VMR_SDK_LIB_DIR}")
  target_link_libraries(vmr_telemetry vmr_sdk pthread)
  ament_target_dependencies(vmr_telemetry
    rclcpp geometry_msgs nav_msgs sensor_msgs diagnostic_msgs tf2_ros)
  set_target_properties(vmr_telemetry PROPERTIES
    BUILD_RPATH "${VMR_SDK_LIB_DIR}"
    INSTALL_RPATH "${VMR_SDK_LIB_DIR}")

  add_executable(vmr_base_executor src/vmr_base_executor.cpp)
  target_link_libraries(vmr_base_executor vmr_twist_guard)
  target_include_directories(vmr_base_executor PRIVATE "${VMR_SDK_ROOT}/include")
  target_link_directories(vmr_base_executor PRIVATE "${VMR_SDK_LIB_DIR}")
  target_link_libraries(vmr_base_executor vmr_sdk pthread)
  ament_target_dependencies(vmr_base_executor
    rclcpp geometry_msgs)
  set_target_properties(vmr_base_executor PROPERTIES
    BUILD_RPATH "${VMR_SDK_LIB_DIR}"
    INSTALL_RPATH "${VMR_SDK_LIB_DIR}")

  install(TARGETS vmr_telemetry vmr_base_executor
    DESTINATION lib/${PROJECT_NAME})
endif()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
