cmake_minimum_required(VERSION 3.16)
project(unitree_go1_controller LANGUAGES CXX)

if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|aarch64|arm64)$")
  message(FATAL_ERROR "The bundled Unitree SDK supports amd64 and arm64 only")
endif()
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(UNITREE_ARCH arm64)
else()
  set(UNITREE_ARCH amd64)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LCM REQUIRED lcm)

set(UNITREE_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../unitree_guide/library/unitree_legged_sdk-3.8.0")
set(UNITREE_SDK_LIBRARY "${UNITREE_SDK_DIR}/lib/cpp/${UNITREE_ARCH}/libunitree_legged_sdk.a")
if(NOT EXISTS "${UNITREE_SDK_LIBRARY}")
  message(FATAL_ERROR "Bundled Unitree SDK library not found: ${UNITREE_SDK_LIBRARY}")
endif()

file(GLOB_RECURSE CONTROLLER_SOURCES CONFIGURE_DEPENDS
  "src/*/*.cpp"
  "src/*/*.cc")
list(FILTER CONTROLLER_SOURCES EXCLUDE REGEX "/FSM/simulation/")
list(FILTER CONTROLLER_SOURCES EXCLUDE REGEX "/CentroidalModel\\.cpp$")

add_executable(junior_ctrl src/main.cpp ${CONTROLLER_SOURCES})
target_compile_features(junior_ctrl PRIVATE cxx_std_17)
target_compile_definitions(junior_ctrl PRIVATE
  ROBOT_TYPE_Go1
  COMPILE_WITH_REAL_ROBOT)
target_include_directories(junior_ctrl PRIVATE
  include
  "${UNITREE_SDK_DIR}/include"
  ${Boost_INCLUDE_DIRS}
  ${LCM_INCLUDE_DIRS})
target_link_directories(junior_ctrl PRIVATE ${LCM_LIBRARY_DIRS})
target_link_libraries(junior_ctrl
  "${UNITREE_SDK_LIBRARY}"
  Eigen3::Eigen
  ${LCM_LIBRARIES}
  pthread)
ament_target_dependencies(junior_ctrl rclcpp std_msgs)

install(TARGETS junior_ctrl DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
