cmake_minimum_required(VERSION 3.8)
project(f1tenth_guard_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  # -ffp-contract=off: no fused multiply-add (aarch64 GCC contracts by default) and no -ffast-math: every product,
  # sum and division is rounded exactly like numpy's element-wise ufuncs, so the C++ result is bit-identical.
  add_compile_options(-Wall -Wextra -Wpedantic -ffp-contract=off -fno-fast-math)
endif()

find_package(ament_cmake REQUIRED)

# Shared library with a C ABI (ctypes): lib/libf1tenth_guard_cpp.so in the package prefix.
add_library(f1tenth_guard_cpp SHARED src/guard_core.cpp)
target_include_directories(f1tenth_guard_cpp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(TARGETS f1tenth_guard_cpp LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_guard_core test/test_guard_core.cpp
    ENV GUARD_VECTORS=${CMAKE_CURRENT_SOURCE_DIR}/test/vectors.txt)
  target_link_libraries(test_guard_core f1tenth_guard_cpp)
endif()

ament_package()
