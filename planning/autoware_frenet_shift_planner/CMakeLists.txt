cmake_minimum_required(VERSION 3.14)
project(autoware_frenet_shift_planner)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/frenet_shift_planner_node.cpp
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "autoware::frenet_shift_planner::FrenetShiftPlannerNode"
  EXECUTABLE frenet_shift_planner_node
)

ament_auto_package(
  INSTALL_TO_SHARE
  config
)
