#pragma once

#include <QWidget>
#include <QLabel>
#include <QVBoxLayout>
#include <QGroupBox>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/twist.hpp"

class RosInterface;

class TelemetryPanel : public QWidget
{
  Q_OBJECT
public:
  explicit TelemetryPanel(RosInterface *ros, QWidget *parent = nullptr);

public slots:
  void updateOdom(nav_msgs::msg::Odometry::SharedPtr msg);
  void updateCmdVel(geometry_msgs::msg::Twist::SharedPtr msg);
  void updateJoints(sensor_msgs::msg::JointState::SharedPtr msg);
  void updateGoal(double x, double y);

private:
  QLabel *odom_label_;
  QLabel *cmd_label_;
  QLabel *joints_label_;
  QLabel *goal_label_;
};
