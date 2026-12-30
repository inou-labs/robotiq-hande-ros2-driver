cmake_minimum_required(VERSION 3.8)
project(hande_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/FingerState.msg
  msg/FingerOutcome.msg
  srv/GetFingerState.srv
  srv/StopFingers.srv
  srv/ReconcileFingers.srv
  action/InitialiseGripper.action
  action/GripFingers.action
  action/ReleaseFingers.action
  action/MoveFingers.action
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
