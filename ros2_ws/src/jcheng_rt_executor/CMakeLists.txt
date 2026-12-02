cmake_minimum_required(VERSION 3.16)
project(jcheng_rt_executor CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(jcheng_rt_executor_msgs REQUIRED)

# ROS-free core. The 1 kHz node (R3c) is a thin wrapper around this.
add_library(jcheng_rt_executor_core INTERFACE)
target_include_directories(jcheng_rt_executor_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(jcheng_rt_executor_core INTERFACE cxx_std_17)

add_executable(executor_node src/executor_node.cpp)
target_link_libraries(executor_node jcheng_rt_executor_core)
ament_target_dependencies(executor_node
  rclcpp
  rclcpp_lifecycle
  jcheng_rt_executor_msgs)
install(TARGETS executor_node DESTINATION lib/${PROJECT_NAME})

# Optional read-only ROKAE xCore backend. It never powers or starts the 1 kHz
# loop; it exists to validate connect/read/disconnect on the target host.
option(JCHENG_ENABLE_ROKAE "Build the ROKAE xCore read-only backend" OFF)
option(JCHENG_ENABLE_ROKAE_RT
  "Build the ROKAE RT backend (powers/commands the arm; opt-in)" OFF)
if(JCHENG_ENABLE_ROKAE)
  set(ROKAE_SDK_ROOT "" CACHE PATH "Path to librokae-v0.7.1.ar_10")
  find_file(ROKAE_XCORE_LIB NAMES libxCoreSDK.so.0.7.1
    PATHS "${ROKAE_SDK_ROOT}/lib/Linux/aarch64" NO_DEFAULT_PATH)
  find_library(ROKAE_XMATE_LIB NAMES xMateModel
    PATHS "${ROKAE_SDK_ROOT}/lib/Linux/aarch64" NO_DEFAULT_PATH)
  find_library(ROKAE_KDL_LIB NAMES orocos-kdl)
  if(NOT ROKAE_XCORE_LIB OR NOT ROKAE_XMATE_LIB OR NOT ROKAE_KDL_LIB)
    message(FATAL_ERROR
      "JCHENG_ENABLE_ROKAE requires ROKAE_SDK_ROOT with xCoreSDK 0.7.1, xMateModel and orocos-kdl")
  endif()
  set(ROKAE_BACKEND_SOURCES src/rokae_backend.cpp)
  if(JCHENG_ENABLE_ROKAE_RT)
    list(APPEND ROKAE_BACKEND_SOURCES src/rokae_rt_backend.cpp)
  endif()
  add_library(jcheng_rt_executor_rokae STATIC ${ROKAE_BACKEND_SOURCES})
  target_link_libraries(jcheng_rt_executor_rokae PUBLIC jcheng_rt_executor_core)
  target_include_directories(jcheng_rt_executor_rokae PRIVATE
    "${ROKAE_SDK_ROOT}/include" "${ROKAE_SDK_ROOT}/external" /usr/include/eigen3)
  target_compile_definitions(jcheng_rt_executor_rokae PUBLIC JCHENG_HAVE_ROKAE)
  target_link_libraries(jcheng_rt_executor_rokae PUBLIC
    "${ROKAE_XCORE_LIB}" "${ROKAE_XMATE_LIB}" "${ROKAE_KDL_LIB}" pthread)
  add_executable(rokae_readonly_probe tools/rokae_readonly_probe.cpp)
  target_link_libraries(rokae_readonly_probe PRIVATE jcheng_rt_executor_rokae)
  install(TARGETS rokae_readonly_probe DESTINATION lib/${PROJECT_NAME})
  if(JCHENG_ENABLE_ROKAE_RT)
    target_compile_definitions(jcheng_rt_executor_rokae PUBLIC JCHENG_ROKAE_RT)
    add_executable(rokae_rt_hold_probe tools/rokae_rt_hold_probe.cpp)
    target_link_libraries(rokae_rt_hold_probe PRIVATE jcheng_rt_executor_rokae)
    target_include_directories(rokae_rt_hold_probe PRIVATE
      "${ROKAE_SDK_ROOT}/include" "${ROKAE_SDK_ROOT}/external" /usr/include/eigen3)
    install(TARGETS rokae_rt_hold_probe DESTINATION lib/${PROJECT_NAME})
  endif()

  add_executable(rt_impedance_hold_probe tools/rt_impedance_hold_probe.cpp)
  target_link_libraries(rt_impedance_hold_probe PRIVATE jcheng_rt_executor_rokae)
  target_include_directories(rt_impedance_hold_probe PRIVATE
    "${ROKAE_SDK_ROOT}/include" "${ROKAE_SDK_ROOT}/external" /usr/include/eigen3)
  install(TARGETS rt_impedance_hold_probe DESTINATION lib/${PROJECT_NAME})
endif()

include(CTest)
if(BUILD_TESTING)
  add_executable(test_executor_core test/test_executor_core.cpp)
  target_link_libraries(test_executor_core jcheng_rt_executor_core)
  # The tests intentionally step the executor without using every command.
  target_compile_options(test_executor_core PRIVATE -Wno-unused-result)
  add_test(NAME executor_core COMMAND test_executor_core)

  add_executable(test_feedback_watchdog test/test_feedback_watchdog.cpp)
  target_link_libraries(test_feedback_watchdog jcheng_rt_executor_core)
  add_test(NAME feedback_watchdog COMMAND test_feedback_watchdog)

  add_executable(test_limit_envelope test/test_limit_envelope.cpp)
  target_link_libraries(test_limit_envelope jcheng_rt_executor_core)
  add_test(NAME limit_envelope COMMAND test_limit_envelope)

  add_executable(test_backend test/test_backend.cpp)
  target_link_libraries(test_backend jcheng_rt_executor_core)
  add_test(NAME backend COMMAND test_backend)

  add_executable(test_impedance_plan test/test_impedance_plan.cpp)
  target_link_libraries(test_impedance_plan jcheng_rt_executor_core)
  add_test(NAME impedance_plan COMMAND test_impedance_plan)

  add_executable(test_impedance_executor test/test_impedance_executor.cpp)
  target_link_libraries(test_impedance_executor jcheng_rt_executor_core)
  add_test(NAME impedance_executor COMMAND test_impedance_executor)

  add_executable(test_rokae_impedance_sink test/test_rokae_impedance_sink.cpp)
  target_link_libraries(test_rokae_impedance_sink jcheng_rt_executor_core)
  add_test(NAME rokae_impedance_sink COMMAND test_rokae_impedance_sink)

  add_executable(test_state_receive test/test_state_receive.cpp)
  target_link_libraries(test_state_receive jcheng_rt_executor_core)
  add_test(NAME state_receive COMMAND test_state_receive)

  add_executable(test_rt_qualification test/test_rt_qualification.cpp)
  target_link_libraries(test_rt_qualification jcheng_rt_executor_core)
  add_test(NAME rt_qualification COMMAND test_rt_qualification)

  add_executable(test_rt_timing test/test_rt_timing.cpp)
  target_link_libraries(test_rt_timing jcheng_rt_executor_core)
  add_test(NAME rt_timing COMMAND test_rt_timing)

  add_executable(test_measured_state_qualification
    test/test_measured_state_qualification.cpp)
  target_link_libraries(test_measured_state_qualification
    jcheng_rt_executor_core)
  add_test(NAME measured_state_qualification
    COMMAND test_measured_state_qualification)
endif()

install(DIRECTORY include/ DESTINATION include)

ament_package()
