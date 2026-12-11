cmake_minimum_required(VERSION 3.8)
project(g1_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ExecuteTool.action"
  "action/ExecuteMotion.action"
  "srv/ReserveArm.srv"
  "srv/GetSnapshot.srv"
  DEPENDENCIES sensor_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
