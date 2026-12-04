cmake_minimum_required(VERSION 3.8)
project(lifter_interfaces)
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Event.msg" "msg/Telemetry.msg" "srv/Command.srv"
  "msg/SupervisorState.msg" "srv/Supervision.srv" "srv/SupervisedCommand.srv"
  DEPENDENCIES builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
