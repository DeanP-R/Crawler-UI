#ifndef MAGNI_DASHBOARD_CONTROLLER_INPUT_HPP
#define MAGNI_DASHBOARD_CONTROLLER_INPUT_HPP

#include <QByteArray>
#include <QTimer>
#include <array>
#include <chrono>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>

class ControllerInput
{
public:
  explicit ControllerInput(const rclcpp::Node::SharedPtr &node);
  ~ControllerInput();
  bool connected() const { return connected_; }
  bool enabled() const { return enabled_; }

private:
  struct Sample
  {
    std::array<int, 3> axes{};
    unsigned buttons = 0;
  };

  void poll();
  std::optional<Sample> readLinux();
  std::optional<Sample> readWindows();
  void publish(const Sample &sample);

  const rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr publisher_;
  QTimer timer_;
  int joystick_ = -1;
  bool enabled_ = false;
  bool windows_ = false;
  bool connected_ = false;
  bool armed_ = false;
  bool released_ = false;
  bool stream_closed_ = false;
  Sample linux_sample_;
  std::optional<Sample> windows_sample_;
  qint64 windows_timestamp_ = 0;
  QByteArray pending_;
  std::chrono::steady_clock::time_point next_scan_{};
};

#endif
