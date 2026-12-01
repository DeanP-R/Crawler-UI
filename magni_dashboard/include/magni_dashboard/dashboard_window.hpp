#ifndef MAGNI_DASHBOARD_WINDOW_HPP
#define MAGNI_DASHBOARD_WINDOW_HPP

#include <QMainWindow>
#include <rclcpp/rclcpp.hpp>

class DashboardWindow : public QMainWindow
{
public:
  explicit DashboardWindow(const rclcpp::Node::SharedPtr &node);
  ~DashboardWindow() override;

private:
  class Dashboard;
  std::unique_ptr<Dashboard> dashboard_;
};

#endif
