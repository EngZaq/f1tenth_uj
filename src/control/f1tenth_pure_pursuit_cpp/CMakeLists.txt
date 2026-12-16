cmake_minimum_required(VERSION 3.8)
project(f1tenth_pure_pursuit_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  # -ffp-contract=off / no -ffast-math: every operation rounded like the Python / numpy code (identical commands)
  # -fno-builtin-sin / -cos: GCC would merge sin(x) + cos(x) into one sincos() call, which can differ from the
  # separate libm calls Python makes in the last bit
  add_compile_options(-Wall -Wextra -Wpedantic -ffp-contract=off -fno-fast-math -fno-builtin-sin -fno-builtin-cos)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_library(pp_core STATIC src/pp_core.cpp)
target_include_directories(pp_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(pp_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(pure_pursuit_driver src/pure_pursuit_node.cpp)
target_link_libraries(pure_pursuit_driver pp_core)
ament_target_dependencies(pure_pursuit_driver rclcpp ackermann_msgs geometry_msgs nav_msgs std_msgs tf2 tf2_ros
  ament_index_cpp)

add_executable(pp_core_check src/pp_core_check.cpp)
target_link_libraries(pp_core_check pp_core)

install(TARGETS pure_pursuit_driver pp_core_check DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pp_core test/test_pp_core.cpp
    ENV PP_VECTORS=${CMAKE_CURRENT_SOURCE_DIR}/test/vectors)
  target_link_libraries(test_pp_core pp_core)
endif()

ament_package()
