cmake_minimum_required(VERSION 3.8)
project(carry_nav)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(carry_interfaces REQUIRED)

add_executable(lio_odom_bridge src/lio_odom_bridge.cpp)
target_compile_features(lio_odom_bridge PUBLIC cxx_std_17)
ament_target_dependencies(lio_odom_bridge rclcpp nav_msgs geometry_msgs tf2 tf2_ros)

install(TARGETS lio_odom_bridge DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS
  scripts/fake_lio.py
  scripts/fake_livox.py
  scripts/persistent_terrain_memory.py
  scripts/goal_to_plan.py
  scripts/fake_mcu.py
  scripts/point_runner.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch maps rviz behavior_trees DESTINATION share/${PROJECT_NAME})

ament_package()
