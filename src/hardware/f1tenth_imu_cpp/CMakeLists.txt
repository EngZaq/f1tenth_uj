cmake_minimum_required(VERSION 3.8)
project(f1tenth_imu_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  # -ffp-contract=off: no FMA, each operation rounded like the Python code (bit-identical numbers)
  add_compile_options(-Wall -Wextra -Wpedantic -ffp-contract=off)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_library(bmi160_core STATIC src/bmi160_core.cpp)
target_include_directories(bmi160_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(bmi160_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(bmi160_node_cpp src/bmi160_node_cpp.cpp)
target_link_libraries(bmi160_node_cpp bmi160_core)
ament_target_dependencies(bmi160_node_cpp rclcpp sensor_msgs ament_index_cpp)

install(TARGETS bmi160_node_cpp DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bmi160_core test/test_bmi160_core.cpp
    ENV IMU_VECTORS=${CMAKE_CURRENT_SOURCE_DIR}/test/vectors.txt)
  target_link_libraries(test_bmi160_core bmi160_core)
endif()

ament_package()
