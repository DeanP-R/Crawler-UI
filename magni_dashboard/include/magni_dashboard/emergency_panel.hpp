#pragma once

#include <QWidget>
#include <QPushButton>
#include <QLabel>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QTimer>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

class EmergencyPanel : public QWidget
{
  Q_OBJECT
public:
  explicit EmergencyPanel(std::shared_ptr<rclcpp::Node> node, QWidget *parent = nullptr);

private slots:
  void onStopClicked();
  void onStartClicked();
  void pollService();
  void updateStatusLight(bool stopped);

private:
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr client_;

  QPushButton *stop_button_;
  QPushButton *start_button_;
  QLabel *status_label_;
  QWidget *light_widget_;
  QTimer *poll_timer_;

  bool stopped_state_;
};
