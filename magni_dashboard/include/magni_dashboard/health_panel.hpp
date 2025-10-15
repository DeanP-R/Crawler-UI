#pragma once

#include <QWidget>
#include <QLabel>
#include "magni_dashboard/ros_interface.hpp"
#include <sensor_msgs/msg/imu.hpp>

class HealthPanel : public QWidget
{
  Q_OBJECT
public:
  explicit HealthPanel(RosInterface *ros, QWidget *parent = nullptr);

private slots:
  void updateImuFused(sensor_msgs::msg::Imu::SharedPtr msg);
  void updateImuFront(sensor_msgs::msg::Imu::SharedPtr msg);
  void updateImuRear(sensor_msgs::msg::Imu::SharedPtr msg);

private:
  RosInterface *ros_;
  QLabel *fused_label_;
  QLabel *front_label_;
  QLabel *rear_label_;
};
