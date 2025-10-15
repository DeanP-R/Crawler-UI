#ifndef MAGNI_DASHBOARD_ROS_INTERFACE_HPP
#define MAGNI_DASHBOARD_ROS_INTERFACE_HPP

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <std_srvs/srv/empty.hpp>

#include <QObject>
#include <memory>

class RosInterface : public QObject, public rclcpp::Node
{
  Q_OBJECT
public:
  RosInterface();

  void callService(const std::string &service_name);

signals:
  void odomReceived(nav_msgs::msg::Odometry::SharedPtr msg);
  void cmdVelReceived(geometry_msgs::msg::Twist::SharedPtr msg);
  void imuFusedReceived(sensor_msgs::msg::Imu::SharedPtr msg);
  void imuFrontReceived(sensor_msgs::msg::Imu::SharedPtr msg);
  void imuRearReceived(sensor_msgs::msg::Imu::SharedPtr msg);
  void jointsReceived(sensor_msgs::msg::JointState::SharedPtr msg);
  void mapReceived(nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void lidarReceived(sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void tfReceived(tf2_msgs::msg::TFMessage::SharedPtr msg);

private:
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_fused_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_front_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_rear_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
};

#endif
