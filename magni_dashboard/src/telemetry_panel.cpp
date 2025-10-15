#include "magni_dashboard/telemetry_panel.hpp"
#include "magni_dashboard/ros_interface.hpp"
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <QVBoxLayout>
#include <QString>

TelemetryPanel::TelemetryPanel(RosInterface *ros, QWidget *parent)
: QWidget(parent)
{
  auto *layout = new QVBoxLayout(this);

  odom_label_ = new QLabel("Odom: waiting...");
  cmd_label_ = new QLabel("Cmd Vel: waiting...");
  joints_label_ = new QLabel("Joints: waiting...");
  goal_label_ = new QLabel("Goal: none");

  layout->addWidget(odom_label_);
  layout->addWidget(cmd_label_);
  layout->addWidget(joints_label_);
  layout->addWidget(goal_label_);
  layout->addStretch();

  // Connect ROS interface signals
  connect(ros, &RosInterface::odomReceived, this, &TelemetryPanel::updateOdom);
  connect(ros, &RosInterface::cmdVelReceived, this, &TelemetryPanel::updateCmdVel);
  connect(ros, &RosInterface::jointsReceived, this, &TelemetryPanel::updateJoints);
}

void TelemetryPanel::updateOdom(nav_msgs::msg::Odometry::SharedPtr msg)
{
  double x = msg->pose.pose.position.x;
  double y = msg->pose.pose.position.y;
  double yaw = tf2::getYaw(msg->pose.pose.orientation);

  QString text = QString("Odom:\n  x = %1\n  y = %2\n  yaw = %3°")
                   .arg(x, 0, 'f', 3)
                   .arg(y, 0, 'f', 3)
                   .arg(yaw * 180.0 / M_PI, 0, 'f', 1);
  odom_label_->setText(text);
}

void TelemetryPanel::updateCmdVel(geometry_msgs::msg::Twist::SharedPtr msg)
{
  QString text = QString("Cmd Vel:\n  vx = %1\n  vy = %2\n  wz = %3")
                   .arg(msg->linear.x, 0, 'f', 3)
                   .arg(msg->linear.y, 0, 'f', 3)
                   .arg(msg->angular.z, 0, 'f', 3);
  cmd_label_->setText(text);
}

void TelemetryPanel::updateJoints(sensor_msgs::msg::JointState::SharedPtr msg)
{
  QString text = QString("Joints:\n  count = %1").arg(msg->name.size());
  joints_label_->setText(text);
}

void TelemetryPanel::updateGoal(double x, double y)
{
  QString text = QString("Goal:\n  x = %1\n  y = %2").arg(x, 0, 'f', 2).arg(y, 0, 'f', 2);
  goal_label_->setText(text);
}
