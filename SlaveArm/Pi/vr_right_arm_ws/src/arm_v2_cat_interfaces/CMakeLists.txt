cmake_minimum_required(VERSION 3.8)
project(arm_v2_cat_interfaces)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/MoveArm.action"
  "msg/DirectTarget.msg"
  "msg/CartesianTarget.msg"
  "srv/SelectDirectSource.srv"
  "srv/PrepareExecution.srv"
  "srv/SetEnergyTarget.srv"
  DEPENDENCIES geometry_msgs sensor_msgs trajectory_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
