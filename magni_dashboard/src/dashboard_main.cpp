#include <QApplication>
#include <QTimer>
#include <rclcpp/rclcpp.hpp>

#include "magni_dashboard/dashboard_window.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("dashboard_ros_interface");
  DashboardWindow window(node);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  QTimer ros_timer;
  QObject::connect(&ros_timer, &QTimer::timeout, &app, [&] {
    if (rclcpp::ok()) {
      executor.spin_some(std::chrono::milliseconds(6));
    } else {
      app.quit();
    }
  });
  ros_timer.start(16);
  window.show();
  const int result = app.exec();
  rclcpp::shutdown();
  return result;
}
