cmake_minimum_required(VERSION 3.8)
project(magni_dashboard)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

# Core ROS2
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)

# RViz / rendering
find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(x6_state_estimation REQUIRED)

# Qt
find_package(Qt5 REQUIRED COMPONENTS Core Widgets Gui)

include_directories(include)

set(HEADERS
  include/magni_dashboard/dashboard_window.hpp
  include/magni_dashboard/telemetry_panel.hpp
  include/magni_dashboard/health_panel.hpp
  include/magni_dashboard/ros_interface.hpp
  include/magni_dashboard/map_widget.hpp
  include/magni_dashboard/emergency_panel.hpp
  include/magni_dashboard/move_panel.hpp
)

set(SOURCES
  src/dashboard_main.cpp
  src/dashboard_window.cpp
  src/telemetry_panel.cpp
  src/health_panel.cpp
  src/ros_interface.cpp
  src/map_widget.cpp
  src/emergency_panel.cpp
  src/move_panel.cpp
)

# Run Qt MOC on all headers
qt5_wrap_cpp(MOC_SOURCES ${HEADERS})

add_executable(dashboard
  ${SOURCES}
  ${MOC_SOURCES}
)

target_include_directories(dashboard PRIVATE include)

ament_target_dependencies(dashboard
  rclcpp
  std_srvs
  nav_msgs
  sensor_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
  tf2_msgs
  rviz_common
  rviz_rendering
  rviz_default_plugins
  x6_state_estimation
)

# Explicitly link against tf2 and tf2_geometry_msgs
target_link_libraries(dashboard
  Qt5::Core
  Qt5::Widgets
  Qt5::Gui
  ${tf2_LIBRARIES}
  ${tf2_geometry_msgs_LIBRARIES}
)



install(TARGETS dashboard
  DESTINATION lib/${PROJECT_NAME})

ament_package()
