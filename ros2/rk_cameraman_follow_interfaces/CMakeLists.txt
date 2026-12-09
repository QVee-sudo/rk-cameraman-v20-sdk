cmake_minimum_required(VERSION 3.8)
project(rk_cameraman_follow_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RunContext.msg" "msg/StateSample.msg" "msg/CaptureSample.msg"
  "msg/MotionReference.msg" "msg/CandidateVelocity.msg" "msg/MotionPermit.msg" "msg/ExecutionFeedback.msg"
  DEPENDENCIES std_msgs builtin_interfaces sensor_msgs nav_msgs geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
