cmake_minimum_required(VERSION 3.19)
project(rk_cameraman_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(rosidl_adapter REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Humble 的适配器通过默认 ASCII 编码读取输出路径列表。
# 直接使用适配器生成的 IDL 路径，在中文目录下也可以编译。
set(message_path "msg/MotionCommand.msg")
set(adapter_args "${CMAKE_CURRENT_BINARY_DIR}/motion_command.json")
set(adapter_dir "${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapter/${PROJECT_NAME}")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${message_path}")
rosidl_write_generator_arguments(
  "${adapter_args}" PACKAGE_NAME "${PROJECT_NAME}"
  NON_IDL_TUPLES "${CMAKE_CURRENT_SOURCE_DIR}:${message_path}"
)
execute_process(
  COMMAND "${Python3_EXECUTABLE}" -m rosidl_adapter --package-name "${PROJECT_NAME}"
          --arguments-file "${adapter_args}" --output-dir "${adapter_dir}"
          --output-file "${CMAKE_CURRENT_BINARY_DIR}/motion_command.idls"
  COMMAND_ERROR_IS_FATAL ANY
)
rosidl_generate_interfaces(${PROJECT_NAME}
  "${adapter_dir}:msg/MotionCommand.idl" DEPENDENCIES builtin_interfaces
)
install(FILES "${message_path}" DESTINATION "share/${PROJECT_NAME}/msg")

ament_export_dependencies(rosidl_default_runtime)
ament_package()
