cmake_minimum_required(VERSION 3.8)
project(carry_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/NavCmd.msg"
  "msg/McuStatus.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
