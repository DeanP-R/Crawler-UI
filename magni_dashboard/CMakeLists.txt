cmake_minimum_required(VERSION 3.8)
project(magni_dashboard)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(lifter_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_executable(dashboard
  src/dashboard_main.cpp
  src/dashboard_window.cpp
  src/lifter_panel.cpp
  src/controller_input.cpp
  src/map_widget.cpp
  src/tower_widget.cpp
  src/branding.qrc
  include/magni_dashboard/map_widget.hpp
)
target_include_directories(dashboard PRIVATE include)
target_link_libraries(dashboard Qt5::Widgets)
ament_target_dependencies(dashboard
  rclcpp lifter_interfaces std_msgs std_srvs nav_msgs sensor_msgs geometry_msgs tf2 tf2_geometry_msgs
)

install(TARGETS dashboard DESTINATION lib/${PROJECT_NAME})
ament_package()
