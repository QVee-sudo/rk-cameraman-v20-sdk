cmake_minimum_required(VERSION 3.19)
project(rk_cameraman_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_adapter REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(messages
  msg/MotionCommand.msg
  msg/VisualBearing.msg
)
set(services srv/FollowDistance.srv)
# Humble 读取适配器输出列表时使用 ASCII。直接传入 IDL，兼容中文工作区路径。
set(adapter_dir "${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapter/${PROJECT_NAME}")
set(adapter_args "${CMAKE_CURRENT_BINARY_DIR}/messages.json")
foreach(interface IN LISTS messages services)
  list(APPEND inputs "${CMAKE_CURRENT_SOURCE_DIR}:${interface}")
  string(REGEX REPLACE "[.](msg|srv)$" ".idl" idl "${interface}")
  list(APPEND outputs "${adapter_dir}:${idl}")
endforeach()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${messages} ${services})
rosidl_write_generator_arguments(
  "${adapter_args}" PACKAGE_NAME "${PROJECT_NAME}" NON_IDL_TUPLES ${inputs}
)
execute_process(
  COMMAND "${Python3_EXECUTABLE}" -m rosidl_adapter --package-name "${PROJECT_NAME}"
          --arguments-file "${adapter_args}" --output-dir "${adapter_dir}"
          --output-file "${CMAKE_CURRENT_BINARY_DIR}/messages.idls"
  COMMAND_ERROR_IS_FATAL ANY
)
rosidl_generate_interfaces(${PROJECT_NAME} ${outputs} DEPENDENCIES builtin_interfaces std_msgs)
install(FILES ${messages} DESTINATION "share/${PROJECT_NAME}/msg")
install(FILES ${services} DESTINATION "share/${PROJECT_NAME}/srv")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
