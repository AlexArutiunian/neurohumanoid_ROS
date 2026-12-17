cmake_minimum_required(VERSION 3.8)
project(soarm_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FaceTarget.msg"
  "msg/HandTarget.msg"
  "srv/PalmMotion.srv"
  "msg/TrackingState.msg"
  "msg/TrackingCommand.msg"
  "action/ExecuteTool.action"
  "action/ExecuteMotion.action"
  "srv/ReserveArm.srv"
  "srv/WristMotion.srv"
  "srv/OperatorSession.srv"
  "srv/GetSnapshot.srv"
  "srv/PresentationCommand.srv"
  DEPENDENCIES sensor_msgs std_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
