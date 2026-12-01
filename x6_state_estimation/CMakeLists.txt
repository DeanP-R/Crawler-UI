cmake_minimum_required(VERSION 3.8)
project(x6_state_estimation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# --- Generate custom interfaces (services) ---
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/MoveRelative.srv"
  DEPENDENCIES builtin_interfaces
)

# --- Executable ---
add_executable(path_planner src/path_planner.cpp)
ament_target_dependencies(path_planner
  rclcpp nav_msgs geometry_msgs sensor_msgs tf2 tf2_geometry_msgs
)

# Link against the generated service types
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(path_planner ${cpp_typesupport_target})

# --- Install ---
install(TARGETS path_planner
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch srv
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
