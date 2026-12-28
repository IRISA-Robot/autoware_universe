cmake_minimum_required(VERSION 3.14)
project(autoware_follow_manager_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DroneStatus.msg"
  "msg/FollowStatus.msg"
  "srv/DroneCommand.srv"
  DEPENDENCIES builtin_interfaces
)

ament_package()
