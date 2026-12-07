cmake_minimum_required(VERSION 3.14)
project(autoware_motion_velocity_aeb_v2_stop_module)

find_package(autoware_cmake REQUIRED)
autoware_package()
pluginlib_export_plugin_description_file(autoware_motion_velocity_planner plugins.xml)

# ROS free geometry / decision logic (unit tested)
ament_auto_add_library(${PROJECT_NAME}_core SHARED
  src/aeb_v2_core.cpp
)

# motion_velocity_planner plugin + ROS helpers
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/aeb_v2_ros.cpp
  src/aeb_v2_stop_module.cpp
)
target_link_libraries(${PROJECT_NAME} ${PROJECT_NAME}_core)

# standalone check for bag replay
ament_auto_add_executable(aeb_v2_check_node
  src/aeb_v2_check_node.cpp
)
target_link_libraries(aeb_v2_check_node ${PROJECT_NAME} ${PROJECT_NAME}_core)

if(BUILD_TESTING)
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}
    test/test_aeb_v2_core.cpp
  )
  target_link_libraries(test_${PROJECT_NAME} gtest_main ${PROJECT_NAME}_core)
  target_include_directories(test_${PROJECT_NAME} PRIVATE include)

  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}_ros
    test/test_aeb_v2_ros.cpp
  )
  target_link_libraries(test_${PROJECT_NAME}_ros gtest_main ${PROJECT_NAME} ${PROJECT_NAME}_core)
  target_include_directories(test_${PROJECT_NAME}_ros PRIVATE include)
endif()

autoware_ament_auto_package(INSTALL_TO_SHARE config)
