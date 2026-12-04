#ifndef MAGNI_DASHBOARD_LIFTER_PANEL_HPP
#define MAGNI_DASHBOARD_LIFTER_PANEL_HPP

#include <rclcpp/rclcpp.hpp>

class QWidget;

QWidget *createLifterPanel(const rclcpp::Node::SharedPtr &node);

#endif
