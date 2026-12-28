cmake_minimum_required(VERSION 3.14)
project(autoware_follow_manager)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(${PROJECT_NAME}_core SHARED src/follow_core.cpp)

# Own processes, not components: a node loaded into a container is not loaded again when the
# container respawns, and the watchdog must survive a crash of the manager.
ament_auto_add_executable(follow_manager_node src/follow_manager_node.cpp)
ament_auto_add_executable(follow_watchdog_node src/follow_watchdog_node.cpp)
ament_auto_add_executable(drone_trail_node src/drone_trail_node.cpp)
ament_auto_add_executable(mock_mission_node src/mock_mission_node.cpp)

if(BUILD_TESTING)
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME} test/test_follow_core.cpp)
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME}_core)
endif()

ament_auto_package(INSTALL_TO_SHARE config launch)
