cmake_minimum_required(VERSION 3.14)
project(unitree_legged_real)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ros2_unitree_legged_msgs REQUIRED)
find_package(Threads REQUIRED)

# Reuse the SDK 3.8 copy already present in this workspace. Override this cache
# variable when building the package in another workspace.
set(UNITREE_SDK_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/../unitree_guide/library/unitree_legged_sdk-3.8.0"
    CACHE PATH "Path to Unitree Legged SDK 3.8.0")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(UNITREE_SDK_ARCH arm64)
else()
  set(UNITREE_SDK_ARCH amd64)
endif()

set(UNITREE_SDK_INCLUDE_DIR "${UNITREE_SDK_DIR}/include")
set(UNITREE_SDK_LIBRARY
    "${UNITREE_SDK_DIR}/lib/cpp/${UNITREE_SDK_ARCH}/libunitree_legged_sdk.a")
if(NOT EXISTS "${UNITREE_SDK_INCLUDE_DIR}/unitree_legged_sdk/unitree_legged_sdk.h")
  message(FATAL_ERROR "Unitree SDK headers not found under ${UNITREE_SDK_INCLUDE_DIR}; set UNITREE_SDK_DIR to the SDK 3.8.0 directory")
endif()
if(NOT EXISTS "${UNITREE_SDK_LIBRARY}")
  message(FATAL_ERROR "Unitree SDK library not found: ${UNITREE_SDK_LIBRARY}")
endif()

function(add_unitree_example target_name source_file)
  add_executable(${target_name} ${source_file})
  target_compile_features(${target_name} PRIVATE cxx_std_17)
  target_include_directories(${target_name} PRIVATE include "${UNITREE_SDK_INCLUDE_DIR}")
  target_link_libraries(${target_name} "${UNITREE_SDK_LIBRARY}" Threads::Threads)
  ament_target_dependencies(${target_name} rclcpp ros2_unitree_legged_msgs)
endfunction()

add_unitree_example(ros2_udp src/ros2_udp.cpp)
add_unitree_example(ros2_walk_example src/ros2_walk_example.cpp)
add_unitree_example(ros2_position_example src/ros2_position_example.cpp)

install(TARGETS
  ros2_udp
  ros2_walk_example
  ros2_position_example
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
