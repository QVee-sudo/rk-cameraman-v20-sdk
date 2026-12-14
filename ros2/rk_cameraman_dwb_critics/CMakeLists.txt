cmake_minimum_required(VERSION 3.8)
project(rk_cameraman_dwb_critics)

find_package(ament_cmake REQUIRED)
find_package(dwb_core REQUIRED)
find_package(dwb_plugins REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)

find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "msg/VisualBearing.msg" DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
add_library(v20_plugins SHARED
  visual_tracking_critic.cpp
  braking_critic.cpp
  follow_speed_critic.cpp
  lateral_aware_trajectory_generator.cpp
  path_curvature_critic.cpp
)
set_target_properties(v20_plugins PROPERTIES OUTPUT_NAME "${PROJECT_NAME}")
rosidl_get_typesupport_target(ros_types "${PROJECT_NAME}" "rosidl_typesupport_cpp")
target_link_libraries(v20_plugins "${ros_types}")
target_compile_features(v20_plugins PRIVATE cxx_std_17)
ament_target_dependencies(v20_plugins
  dwb_core dwb_plugins nav2_costmap_2d nav2_msgs nav2_util pluginlib
)
pluginlib_export_plugin_description_file(dwb_core critics.xml)
install(TARGETS v20_plugins LIBRARY DESTINATION lib)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(braking_critic_test test/braking_critic_test.cpp)
  target_compile_features(braking_critic_test PRIVATE cxx_std_17)
  ament_target_dependencies(braking_critic_test dwb_core nav2_costmap_2d pluginlib)
endif()
ament_package()
