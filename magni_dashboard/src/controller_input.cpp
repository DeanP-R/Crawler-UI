#include "controller_input.hpp"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <fcntl.h>
#include <linux/joystick.h>
#include <sstream>
#include <sys/ioctl.h>
#include <unistd.h>

namespace
{
constexpr std::array<unsigned, 3> axis_indices{0, 1, 3};
constexpr unsigned enable_button = 1u << 5;
constexpr unsigned turbo_button = 1u << 7;
constexpr double deadzone = 0.1;

float normalize(int value)
{
  const double axis = std::clamp(value / 32767.0, -1.0, 1.0);
  return std::copysign(std::max(0.0, std::abs(axis) - deadzone) / (1.0 - deadzone), axis);
}
}

ControllerInput::ControllerInput(const rclcpp::Node::SharedPtr &node)
: node_(node)
{
  const auto source = qgetenv("OSIR_JOY_SOURCE");
  windows_ = source == "stdin";
  enabled_ = windows_ || source == "linux";
  if (!enabled_) {
    return;
  }
  if (windows_) {
    const int flags = fcntl(STDIN_FILENO, F_GETFL);
    if (flags < 0 || fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) < 0) {
      stream_closed_ = true;
    }
  }
  publisher_ = node_->create_publisher<sensor_msgs::msg::Joy>("/joy", rclcpp::QoS(1));
  QObject::connect(&timer_, &QTimer::timeout, [&] { poll(); });
  timer_.setTimerType(Qt::PreciseTimer);
  timer_.start(50);
}

ControllerInput::~ControllerInput()
{
  if (joystick_ >= 0) {
    close(joystick_);
  }
}

std::optional<ControllerInput::Sample> ControllerInput::readLinux()
{
  if (joystick_ < 0) {
    const auto now = std::chrono::steady_clock::now();
    if (now < next_scan_) {
      return std::nullopt;
    }
    next_scan_ = now + std::chrono::seconds(1);
    const QDir input("/dev/input");
    for (const auto &entry : input.entryList({"js*"}, QDir::System, QDir::Name)) {
      const int device = open(input.filePath(entry).toLocal8Bit().constData(),
        O_RDONLY | O_NONBLOCK | O_CLOEXEC);
      if (device < 0) {
        continue;
      }
      char name[128]{};
      unsigned char axes = 0, buttons = 0;
      if (ioctl(device, JSIOCGNAME(sizeof(name) - 1), name) >= 0 &&
          QByteArray(name).contains("Logitech Gamepad F310") &&
          ioctl(device, JSIOCGAXES, &axes) >= 0 && axes >= 4 &&
          ioctl(device, JSIOCGBUTTONS, &buttons) >= 0 && buttons >= 8) {
        joystick_ = device;
        linux_sample_ = {};
        break;
      }
      close(device);
    }
    if (joystick_ < 0) {
      return std::nullopt;
    }
  }

  js_event event{};
  ssize_t size;
  while ((size = read(joystick_, &event, sizeof(event))) == sizeof(event)) {
    switch (event.type & ~JS_EVENT_INIT) {
      case JS_EVENT_AXIS:
        for (std::size_t axis = 0; axis < axis_indices.size(); ++axis) {
          if (event.number == axis_indices[axis]) {
            linux_sample_.axes[axis] = std::clamp(-static_cast<int>(event.value), -32768, 32767);
          }
        }
        break;
      case JS_EVENT_BUTTON:
        if (event.number < 8) {
          const unsigned mask = 1u << event.number;
          linux_sample_.buttons = event.value ? linux_sample_.buttons | mask :
            linux_sample_.buttons & ~mask;
        }
        break;
    }
  }
  if (size < 0 && errno == EAGAIN) {
    return linux_sample_;
  }
  close(joystick_);
  joystick_ = -1;
  return std::nullopt;
}

std::optional<ControllerInput::Sample> ControllerInput::readWindows()
{
  if (stream_closed_) {
    return std::nullopt;
  }

  // Drain buffered frames and use only the latest complete frame.
  char chunk[4096];
  for (;;) {
    const auto count = read(STDIN_FILENO, chunk, sizeof(chunk));
    if (count > 0) {
      pending_.append(chunk, count);
      if (pending_.size() > 65536) {
        pending_.clear();
        return std::nullopt;
      }
    } else if (count < 0 && errno == EAGAIN) {
      break;
    } else if (count == 0 || errno != EINTR) {
      stream_closed_ = true;
      return std::nullopt;
    }
  }
  const auto end = pending_.lastIndexOf('\n');
  if (end >= 0) {
    const auto start = end == 0 ? -1 : pending_.lastIndexOf('\n', end - 1);
    std::istringstream input(pending_.mid(start + 1, end - start - 1).toStdString());
    pending_.remove(0, end + 1);
    qint64 timestamp;
    int buttons;
    Sample sample;
    windows_sample_.reset();
    if ((input >> timestamp >> sample.axes[0] >> sample.axes[1] >> sample.axes[2] >> buttons) &&
        (input >> std::ws).peek() == EOF && buttons >= 0 && buttons <= 255 &&
        std::all_of(sample.axes.begin(), sample.axes.end(), [](int axis) {
          return axis >= -32768 && axis <= 32767;
        })) {
      sample.buttons = static_cast<unsigned>(buttons);
      windows_timestamp_ = timestamp;
      windows_sample_ = sample;
    }
  }
  const auto now = QDateTime::currentMSecsSinceEpoch();
  if (windows_timestamp_ < now - 150 || windows_timestamp_ > now + 100) {
    windows_sample_.reset();
  }
  return windows_sample_;
}

void ControllerInput::poll()
{
  auto sample = windows_ ? readWindows() : readLinux();
  if (!sample) {
    if (connected_) {
      publish({});
    }
    connected_ = armed_ = released_ = false;
    if (stream_closed_) {
      QCoreApplication::quit();
    }
    return;
  }
  connected_ = true;
  const bool held = sample->buttons & enable_button;
  const bool neutral = std::all_of(sample->axes.begin(), sample->axes.end(),
    [](int axis) { return std::abs(axis) <= deadzone * 32767; });
  if (!held) {
    armed_ = false;
    released_ = neutral;
  } else if (!armed_) {
    armed_ = released_ && neutral;
    released_ = false;
  }
  if (!armed_) {
    sample->buttons &= ~(enable_button | turbo_button);
  }
  publish(*sample);
}

void ControllerInput::publish(const Sample &sample)
{
  sensor_msgs::msg::Joy message;
  message.header.stamp = node_->now();
  message.axes.resize(4);
  message.buttons.resize(8);
  for (std::size_t axis = 0; axis < axis_indices.size(); ++axis) {
    message.axes[axis_indices[axis]] = normalize(sample.axes[axis]);
  }
  for (std::size_t button = 0; button < message.buttons.size(); ++button) {
    message.buttons[button] = (sample.buttons >> button) & 1u;
  }
  publisher_->publish(message);
}
