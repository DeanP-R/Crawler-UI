#include <QApplication>
#include <thread>
#include <rclcpp/rclcpp.hpp>

#include "magni_dashboard/dashboard_window.hpp"
#include "magni_dashboard/ros_interface.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);

  // Create ROS interface
  auto ros = std::make_shared<RosInterface>();

  // Register metatypes for Qt signal/slot system
  qRegisterMetaType<nav_msgs::msg::Odometry::SharedPtr>("nav_msgs::msg::Odometry::SharedPtr");
  qRegisterMetaType<geometry_msgs::msg::Twist::SharedPtr>("geometry_msgs::msg::Twist::SharedPtr");
  qRegisterMetaType<sensor_msgs::msg::Imu::SharedPtr>("sensor_msgs::msg::Imu::SharedPtr");
  qRegisterMetaType<sensor_msgs::msg::JointState::SharedPtr>("sensor_msgs::msg::JointState::SharedPtr");
  qRegisterMetaType<nav_msgs::msg::OccupancyGrid::SharedPtr>("nav_msgs::msg::OccupancyGrid::SharedPtr");
  qRegisterMetaType<sensor_msgs::msg::PointCloud2::SharedPtr>("sensor_msgs::msg::PointCloud2::SharedPtr");
  qRegisterMetaType<tf2_msgs::msg::TFMessage::SharedPtr>("tf2_msgs::msg::TFMessage::SharedPtr");

  // Create dashboard window
  DashboardWindow win(ros);
  win.show();

  // Spin ROS in a background thread
  std::thread ros_spin([&]() {
    rclcpp::spin(ros);
  });

  // Start Qt GUI loop
  int ret = app.exec();

  // Clean up
  rclcpp::shutdown();
  ros_spin.join();
  return ret;
}
