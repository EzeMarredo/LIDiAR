cmake_minimum_required(VERSION 3.8)
project(caid_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CubeDetection.msg"
  "msg/CubeDetectionArray.msg"
  "msg/ArrowDetection.msg"
  "msg/ArrowDetectionArray.msg"
  "msg/DepositDetection.msg"
  "msg/MissionState.msg"
  "srv/DecideJunction.srv"
  "msg/NavCommand.msg"
  "msg/NavStatus.msg"
  "action/PickPlace.action"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
