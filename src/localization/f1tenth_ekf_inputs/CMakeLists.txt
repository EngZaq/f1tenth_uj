cmake_minimum_required(VERSION 3.8)
project(f1tenth_ekf_inputs)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  # -ffp-contract=off: no fused multiply-add (aarch64 GCC contracts by default), so every sum / product is
  # evaluated exactly like the Python code (same order, same rounding).
  add_compile_options(-Wall -Wextra -Wpedantic -ffp-contract=off)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vesc_msgs REQUIRED)

# ROS-free core (pure logic of ekf_shadow_inputs.py): used by the node, the CSV CLI and the gtest.
add_library(ekf_inputs_core STATIC src/core.cpp src/mini_json.cpp)
target_include_directories(ekf_inputs_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(ekf_inputs_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(ekf_inputs_node src/ekf_inputs_node.cpp)
target_link_libraries(ekf_inputs_node ekf_inputs_core)
ament_target_dependencies(ekf_inputs_node rclcpp nav_msgs sensor_msgs std_msgs vesc_msgs)

# Offline proof (A8): events CSV in, outputs CSV out, no ROS.
add_executable(ekf_inputs_cli src/ekf_inputs_cli.cpp)
target_link_libraries(ekf_inputs_cli ekf_inputs_core)

install(TARGETS ekf_inputs_node ekf_inputs_cli DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ekf_inputs_core test/test_core.cpp)
  target_link_libraries(test_ekf_inputs_core ekf_inputs_core)
endif()

ament_package()
