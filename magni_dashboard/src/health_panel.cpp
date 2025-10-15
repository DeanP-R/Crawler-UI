#include "magni_dashboard/health_panel.hpp"
#include <QString>
#include <QVBoxLayout>

HealthPanel::HealthPanel(RosInterface *ros, QWidget *parent)
: QWidget(parent)
{
  QVBoxLayout *layout = new QVBoxLayout();

  fused_label_ = new QLabel("IMU fused: ---");
  front_label_ = new QLabel("IMU front: ---");
  rear_label_ = new QLabel("IMU rear: ---");

  layout->addWidget(fused_label_);
  layout->addWidget(front_label_);
  layout->addWidget(rear_label_);
  setLayout(layout);

  QObject::connect(ros, &RosInterface::imuFusedReceived, this, &HealthPanel::updateImuFused);
  QObject::connect(ros, &RosInterface::imuFrontReceived, this, &HealthPanel::updateImuFront);
  QObject::connect(ros, &RosInterface::imuRearReceived, this, &HealthPanel::updateImuRear);

}

void HealthPanel::updateImuFront(sensor_msgs::msg::Imu::SharedPtr msg)
{
  front_label_->setText(
    QString("IMU front:\n  gx=%1\n  gy=%2\n  gz=%3")
      .arg(msg->angular_velocity.x, 0, 'f', 2)
      .arg(msg->angular_velocity.y, 0, 'f', 2)
      .arg(msg->angular_velocity.z, 0, 'f', 2));
}

void HealthPanel::updateImuRear(sensor_msgs::msg::Imu::SharedPtr msg)
{
  rear_label_->setText(
    QString("IMU rear:\n  gx=%1\n  gy=%2\n  gz=%3")
      .arg(msg->angular_velocity.x, 0, 'f', 2)
      .arg(msg->angular_velocity.y, 0, 'f', 2)
      .arg(msg->angular_velocity.z, 0, 'f', 2));
}

void HealthPanel::updateImuFused(sensor_msgs::msg::Imu::SharedPtr msg)
{
  fused_label_->setText(
    QString("IMU fused:\n  ax=%1\n  ay=%2\n  az=%3")
      .arg(msg->linear_acceleration.x, 0, 'f', 2)
      .arg(msg->linear_acceleration.y, 0, 'f', 2)
      .arg(msg->linear_acceleration.z, 0, 'f', 2));
}


