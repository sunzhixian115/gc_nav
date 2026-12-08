cmake_minimum_required(VERSION 3.8)
project(carry_serial)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(serial REQUIRED)
find_package(carry_interfaces REQUIRED)

add_executable(chassis_serial src/chassis_serial.cpp)
target_compile_features(chassis_serial PUBLIC cxx_std_17)
target_include_directories(chassis_serial PRIVATE include)
ament_target_dependencies(chassis_serial rclcpp geometry_msgs serial carry_interfaces)

install(TARGETS chassis_serial DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_package()
