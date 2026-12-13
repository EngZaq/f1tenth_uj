cmake_minimum_required(VERSION 3.8)
project(f1tenth_ps4_link)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)

add_executable(ps4_link_node src/ps4_link_node.cpp)
ament_target_dependencies(ps4_link_node rclcpp std_msgs)
target_link_libraries(ps4_link_node Threads::Threads)

install(TARGETS ps4_link_node DESTINATION lib/${PROJECT_NAME})

ament_package()
