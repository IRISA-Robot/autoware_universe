cmake_minimum_required(VERSION 3.14)
project(autoware_low_obstacle_filter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(Eigen3 REQUIRED)

# pure algorithm, no ROS: also what the unit tests link against
ament_auto_add_library(${PROJECT_NAME}_core SHARED
  src/low_obstacle_filter.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC include)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/low_obstacle_filter_node.cpp
)
target_link_libraries(${PROJECT_NAME} ${PROJECT_NAME}_core)
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${EIGEN3_INCLUDE_DIR})

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "autoware::low_obstacle_filter::LowObstacleFilterNode"
  EXECUTABLE low_obstacle_filter_node)

if(BUILD_TESTING)
  ament_auto_add_gtest(test_low_obstacle_filter test/test_low_obstacle_filter.cpp)
  target_link_libraries(test_low_obstacle_filter ${PROJECT_NAME}_core)
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  launch
  config
)
