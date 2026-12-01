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
endif()

install(DIRECTORY include/ DESTINATION include)

ament_package()
