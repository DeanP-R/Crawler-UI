#include "magni_dashboard/ros_interface.hpp"

RosInterface::RosInterface()
: QObject(), Node("dashboard_ros_interface")
{
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", 10,
    [this](nav_msgs::msg::Odometry::SharedPtr msg) {
      RCLCPP_INFO(this->get_logger(), "Odom received: x=%.2f y=%.2f",
                  msg->pose.pose.position.x, msg->pose.pose.position.y);
      emit odomReceived(msg);
    });


  cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "/four_mecanum_controller/reference_unstamped", 10,
    [this](geometry_msgs::msg::Twist::SharedPtr msg) { emit cmdVelReceived(msg); });

  imu_fused_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
    "/imu/fused", 10,
    [this](sensor_msgs::msg::Imu::SharedPtr msg) { emit imuFusedReceived(msg); });

  imu_front_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
    "/front/data_raw", 10,
    [this](sensor_msgs::msg::Imu::SharedPtr msg) { emit imuFrontReceived(msg); });

  imu_rear_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
    "/rear/data_raw", 10,
    [this](sensor_msgs::msg::Imu::SharedPtr msg) { emit imuRearReceived(msg); });

  joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10,
    [this](sensor_msgs::msg::JointState::SharedPtr msg) { emit jointsReceived(msg); });

  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", 1,
    [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) { emit mapReceived(msg); });

  lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/rslidar_points", 1,
    [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) { emit lidarReceived(msg); });

  tf_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", 50,
    [this](tf2_msgs::msg::TFMessage::SharedPtr msg) { emit tfReceived(msg); });
}

void RosInterface::callService(const std::string &service_name)
{
  auto client = this->create_client<std_srvs::srv::Empty>(service_name);
  if (!client->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_WARN(this->get_logger(), "Service %s not available", service_name.c_str());
    return;
  }
  auto req = std::make_shared<std_srvs::srv::Empty::Request>();
  client->async_send_request(req);
}
