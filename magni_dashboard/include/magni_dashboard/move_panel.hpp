#pragma once

#include <QWidget>
#include <QPushButton>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <rclcpp/rclcpp.hpp>
#include "x6_state_estimation/srv/move_relative.hpp"


class MovePanel : public QWidget
{
  Q_OBJECT
public:
  explicit MovePanel(std::shared_ptr<rclcpp::Node> node, QWidget *parent = nullptr);

signals:
  void goalUpdated(double x, double y);

private slots:
  void onSendClicked();

private:
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Client<x6_state_estimation::srv::MoveRelative>::SharedPtr client_;

  QDoubleSpinBox *x_input_;
  QDoubleSpinBox *y_input_;
  QPushButton *send_button_;
  QLabel *status_label_;
};
