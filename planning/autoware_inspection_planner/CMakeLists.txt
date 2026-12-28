cmake_minimum_required(VERSION 3.14)
project(autoware_inspection_planner)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_executable(inspection_planner_node src/inspection_planner_node.cpp)

ament_auto_package(INSTALL_TO_SHARE config launch)
