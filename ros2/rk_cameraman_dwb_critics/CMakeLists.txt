cmake_minimum_required(VERSION 3.8)
project(rk_cameraman_dwb_critics)

find_package(ament_cmake REQUIRED)
find_package(dwb_core REQUIRED)
find_package(dwb_critics REQUIRED)
find_package(nav_2d_utils REQUIRED)
find_package(dwb_plugins REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)

find_package(rk_cameraman_interfaces REQUIRED)

add_library(${PROJECT_NAME} SHARED
  visual_tracking_critic.cpp
  braking_critic.cpp
  follow_speed_critic.cpp
  lateral_aware_trajectory_generator.cpp
  path_curvature_critic.cpp
)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)
ament_target_dependencies(${PROJECT_NAME}
  dwb_core dwb_plugins nav2_costmap_2d nav2_msgs nav2_util pluginlib rk_cameraman_interfaces
)
pluginlib_export_plugin_description_file(dwb_core critics.xml)
find_package(nav2_core REQUIRED)
add_library(rk_cameraman_planner SHARED planner.cpp)
ament_target_dependencies(rk_cameraman_planner dwb_core nav2_core pluginlib)
pluginlib_export_plugin_description_file(nav2_core planner.xml)
add_library(rk_cameraman_grid_critics SHARED grid_critics.cpp)
target_compile_features(rk_cameraman_grid_critics PRIVATE cxx_std_17)
ament_target_dependencies(rk_cameraman_grid_critics dwb_core dwb_critics nav_2d_utils pluginlib)
pluginlib_export_plugin_description_file(dwb_core grid_critics.xml)
install(TARGETS ${PROJECT_NAME} rk_cameraman_planner rk_cameraman_grid_critics LIBRARY DESTINATION lib)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(braking_critic_test test/braking_critic_test.cpp)
  target_compile_features(braking_critic_test PRIVATE cxx_std_17)
  ament_target_dependencies(braking_critic_test dwb_core nav2_costmap_2d pluginlib)
endif()
ament_package()
