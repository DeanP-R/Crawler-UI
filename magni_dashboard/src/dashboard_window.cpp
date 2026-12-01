#include "magni_dashboard/dashboard_window.hpp"
#include "magni_dashboard/map_widget.hpp"
#include "magni_dashboard/tower_widget.hpp"

#include <QApplication>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QGridLayout>
#include <QGroupBox>
#include <QIcon>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QTabWidget>
#include <QTimer>
#include <QVariant>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace
{
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

template<class Message>
struct Feed
{
  typename Message::ConstSharedPtr message;
  Clock::time_point received{};
  bool fresh(Clock::duration timeout = 1s) const
  {
    return message && Clock::now() - received < timeout;
  }

  QString status(Clock::duration timeout = 1s) const
  {
    return fresh(timeout) ? QStringLiteral("Live") :
      message ? QStringLiteral("Signal lost") : QStringLiteral("Waiting for data");
  }
};

QString number(double value)
{
  return std::isfinite(value) ? QString::number(value, 'f', 2) : QStringLiteral("—");
}

QString twistText(const geometry_msgs::msg::Twist &value)
{
  return QStringLiteral("Forward  %1 m/s\nLateral     %2 m/s\nYaw rate  %3 rad/s")
    .arg(number(value.linear.x), number(value.linear.y), number(value.angular.z));
}

QLabel *readout(QVBoxLayout *layout, const QString &text = {})
{
  auto *label = new QLabel(text);
  label->setTextFormat(Qt::PlainText);
  label->setWordWrap(true);
  layout->addWidget(label);
  return label;
}

QVBoxLayout *card(QGridLayout *grid, const QString &title, int row, int col, int width = 1)
{
  auto *box = new QGroupBox(title);
  auto *layout = new QVBoxLayout(box);
  grid->addWidget(box, row, col, 1, width);
  return layout;
}

QString localController()
{
  const QDir devices("/sys/class/input");
  for (const auto &device : devices.entryList({"js*"}, QDir::Dirs | QDir::NoDotAndDotDot)) {
    QFile name(devices.filePath(device + "/device/name"));
    if (name.open(QIODevice::ReadOnly)) {
      const auto model = QString::fromUtf8(name.readAll()).trimmed();
      if (model.contains("Logitech", Qt::CaseInsensitive) &&
          model.contains("F310", Qt::CaseInsensitive)) {
        return model + " · /dev/input/" + device;
      }
    }
  }
  return {};
}

QImage cameraImage(const sensor_msgs::msg::Image &msg)
{
  QImage::Format format;
  unsigned channels;
  if (msg.encoding == "mono8" || msg.encoding == "8UC1") {
    format = QImage::Format_Grayscale8;
    channels = 1;
  } else if (msg.encoding == "rgb8" || msg.encoding == "bgr8") {
    format = msg.encoding == "rgb8" ? QImage::Format_RGB888 : QImage::Format_BGR888;
    channels = 3;
  } else if (msg.encoding == "rgba8" || msg.encoding == "bgra8") {
    format = QImage::Format_RGBA8888;
    channels = 4;
  } else {
    return {};
  }
  const auto max = static_cast<unsigned>(std::numeric_limits<int>::max());
  if (!msg.width || !msg.height || msg.width > max / channels || msg.height > max ||
      msg.step > max || msg.step < msg.width * channels || msg.data.size() / msg.step < msg.height) {
    return {};
  }
  QImage image(msg.data.data(), static_cast<int>(msg.width), static_cast<int>(msg.height),
    static_cast<int>(msg.step), format);
  return msg.encoding == "bgra8" ? image.rgbSwapped() : image.copy();
}
}  // namespace

class DashboardWindow::Dashboard
{
public:
  Dashboard(DashboardWindow &window, const rclcpp::Node::SharedPtr &node)
  : window_(window), node_(node)
  {
    createUi();

    subscriptions_.push_back(node_->create_subscription<nav_msgs::msg::Odometry>(
      "/diff_drive_controller/odom", rclcpp::SensorDataQoS().keep_last(1),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        const auto &pose = msg->pose.pose;
        const auto &q = pose.orientation;
        const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
        if (std::isfinite(norm) && norm > 1e-12) {
          const auto &stamp = msg->header.stamp;
          tower_->updateOdometry({pose.position.x, pose.position.y, tf2::getYaw(q),
              static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec,
              msg->header.frame_id});
        }
        odom_.message = std::move(msg);
        odom_.received = Clock::now();
      }));
    watch("/diff_drive_controller/cmd_vel_unstamped", command_);
    watch("/joint_states", joints_);
    watch("/joy", joy_);
    for (std::size_t i = 0; i < cameras_.size(); ++i) {
      watch("/camera/fisheye" + std::to_string(i + 1) + "/image_raw", cameras_[i]);
    }
    watch("/camera/gyro/sample", gyro_);
    watch("/camera/accel/sample", accel_);
    const auto estop = node_->create_subscription<std_msgs::msg::Bool>(
      "/estop_state", rclcpp::QoS(1).transient_local(),
      [this](std_msgs::msg::Bool::ConstSharedPtr msg, const rclcpp::MessageInfo &info) {
        estop_ = msg->data;
        const auto &gid = info.get_rmw_message_info().publisher_gid;
        std::copy_n(gid.data, estop_publisher_.size(), estop_publisher_.begin());
      });
    estop_topic_ = estop->get_topic_name();
    subscriptions_.push_back(estop);
    watch("/map", map_feed_, rclcpp::QoS(1).transient_local());
    watch("/map", volatile_map_feed_);
    stop_client_ = node_->create_client<std_srvs::srv::SetBool>("/emergency_stop");

    QObject::connect(stop_button_, &QPushButton::clicked, &window_, [this] { requestStop(true); });
    QObject::connect(release_button_, &QPushButton::clicked, &window_, [this] {
      if (QMessageBox::question(&window_, "Release software stop",
          "Release the crawler’s software stop?", QMessageBox::Yes | QMessageBox::Cancel,
          QMessageBox::Cancel) == QMessageBox::Yes) {
        requestStop(false);
      }
    });
    QObject::connect(&refresh_timer_, &QTimer::timeout, &window_, [this] { refresh(); });
    QObject::connect(&hardware_timer_, &QTimer::timeout, &window_, [this] { refreshHardware(); });
    refreshHardware();
    refresh();
    refresh_timer_.start(100);
    hardware_timer_.start(1000);
  }

private:
  template<class Message>
  void watch(const std::string &topic, Feed<Message> &feed,
    const rclcpp::QoS &qos = rclcpp::SensorDataQoS().keep_last(1))
  {
    subscriptions_.push_back(node_->create_subscription<Message>(topic, qos,
      [&feed](typename Message::ConstSharedPtr msg) {
        feed.message = std::move(msg);
        feed.received = Clock::now();
      }));
  }

  void createUi()
  {
    const QString title = QStringLiteral("Offshore Structure Inspection Robot");
    const QIcon branding(QStringLiteral(":/branding/innovair.ico"));
    QApplication::setApplicationName(title);
    QApplication::setApplicationDisplayName(title);
    QApplication::setWindowIcon(branding);
    window_.setWindowTitle(title);
    window_.setWindowIcon(branding);
    window_.resize(1200, 900);
    window_.setStyleSheet(R"(
      QMainWindow, QWidget#dashboard { background: #111922; color: #e4edf3; }
      QLabel { color: #e4edf3; font-size: 14px; }
      QLabel#title { font-size: 29px; font-weight: bold; }
      QLabel#summary { color: #8fdbd2; }
      QGroupBox { background: #17242f; border: 1px solid #354857; border-radius: 8px;
                  margin-top: 12px; padding: 12px; color: #e4edf3; font-weight: bold; }
      QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 5px; }
      QTabWidget::pane { border: 1px solid #354857; }
      QTabBar::tab { color: #e4edf3; background: #17242f; padding: 9px 20px; }
      QTabBar::tab:selected { background: #30545e; }
      QPushButton { background: #30545e; color: #ffffff; border-radius: 5px; padding: 8px; }
      QPushButton#stop { background: #a33743; font-weight: bold; }
      QPushButton:disabled, QPushButton#stop:disabled { background: #26343e; color: #8b9ba6; }
      QLabel[camera="true"] { background: #0b121a; border-radius: 5px; }
    )");

    auto *scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto *body = new QWidget;
    body->setObjectName("dashboard");
    scroll->setWidget(body);
    window_.setCentralWidget(scroll);

    auto *page = new QVBoxLayout(body);
    page->setContentsMargins(24, 18, 24, 24);
    page->setSpacing(12);
    auto *branding_row = new QHBoxLayout;
    auto *icon = new QLabel;
    icon->setPixmap(branding.pixmap(32, 32));
    branding_row->addWidget(icon);
    auto *heading = new QLabel(title);
    heading->setObjectName("title");
    heading->setWordWrap(true);
    branding_row->addWidget(heading, 1);
    page->addLayout(branding_row);
    summary_label_ = readout(page);
    summary_label_->setObjectName("summary");
    auto *grid = new QGridLayout;
    grid->setSpacing(12);
    page->addLayout(grid);
    for (int i = 0; i < 3; ++i) {
      grid->setColumnStretch(i, 1);
    }

    body_label_ = readout(card(grid, "Measured body motion", 0, 0));
    command_label_ = readout(card(grid, "Commanded motion", 0, 1));
    pose_label_ = readout(card(grid, "Wheel odometry pose", 0, 2));

    auto *wheels = card(grid, "Wheel velocity feedback", 1, 0);
    wheel_status_ = readout(wheels);
    auto *wheel_grid = new QGridLayout;
    wheels->addLayout(wheel_grid);
    for (std::size_t i = 0; i < wheel_values_.size(); ++i) {
      wheel_grid->addWidget(new QLabel(wheel_names_[i]), i, 0);
      wheel_values_[i] = new QLabel;
      wheel_grid->addWidget(wheel_values_[i], i, 1);
    }

    auto *control = card(grid, "Logitech F310 controller", 1, 1);
    hardware_label_ = readout(control);
    joy_label_ = readout(control);
    auto *stop = card(grid, "Software stop", 1, 2);
    stop_label_ = readout(stop);
    stop_button_ = new QPushButton("Stop");
    stop_button_->setObjectName("stop");
    release_button_ = new QPushButton("Release stop");
    auto *buttons = new QHBoxLayout;
    buttons->addWidget(stop_button_);
    buttons->addWidget(release_button_);
    stop->addLayout(buttons);
    request_label_ = readout(stop);

    tabs_ = new QTabWidget;
    page->addWidget(tabs_, 1);
    createTowerTab();
    auto *camera_tab = camera_tab_ = new QWidget;
    camera_tab->setObjectName("dashboard");
    auto *camera_grid = new QGridLayout(camera_tab);
    for (std::size_t i = 0; i < cameras_.size(); ++i) {
      auto *camera = card(camera_grid, QString("Fisheye %1").arg(i + 1), 0, i);
      camera_views_[i] = readout(camera, "Waiting for frames");
      camera_views_[i]->setProperty("camera", true);
      camera_views_[i]->setAlignment(Qt::AlignCenter);
      camera_views_[i]->setMinimumSize(230, 210);
      camera_views_[i]->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
      camera_status_[i] = readout(camera);
      camera_grid->setColumnStretch(i, 1);
    }
    tabs_->addTab(camera_tab, "Cameras");

    auto *sensor_tab = new QWidget;
    sensor_tab->setObjectName("dashboard");
    auto *sensors = new QGridLayout(sensor_tab);
    gyro_label_ = readout(card(sensors, "Camera gyroscope", 0, 0));
    accel_label_ = readout(card(sensors, "Camera accelerometer", 0, 1));
    sensors->setColumnStretch(0, 1);
    sensors->setColumnStretch(1, 1);
    sensors->setRowStretch(1, 1);
    tabs_->addTab(sensor_tab, "Inertial sensors");

    auto *map_tab = new QWidget;
    map_tab->setObjectName("dashboard");
    auto *map_layout = new QVBoxLayout(map_tab);
    map_label_ = readout(map_layout, "Waiting for occupancy grid");
    map_ = new MapWidget;
    map_->setMinimumHeight(210);
    map_layout->addWidget(map_, 1);
    tabs_->addTab(map_tab, "Map");
  }

  void createTowerTab()
  {
    auto *tab = new QWidget;
    tab->setObjectName("dashboard");
    auto *layout = new QVBoxLayout(tab);
    auto *settings = new QGridLayout;
    layout->addLayout(settings);
    const auto numberField = [settings](const QString &name, int column, double minimum,
        double maximum, double initial, double step, const QString &suffix) {
        auto *field = new QDoubleSpinBox;
        field->setRange(minimum, maximum);
        field->setValue(initial);
        field->setSingleStep(step);
        field->setSuffix(suffix);
        field->setAccessibleName(name);
        settings->addWidget(new QLabel(name), 0, column);
        settings->addWidget(field, 1, column);
        return field;
      };
    auto *diameter = numberField("Outer diameter", 0, 0.1, 100, 2.4, 0.1, " m");
    auto *tower_height = numberField("Tower height", 1, 1, 500,
      TowerWidget::default_tower_height, 1, " m");
    auto *height = numberField("Height", 2, 0, TowerWidget::default_tower_height,
      TowerWidget::default_start_height, 0.1, " m");
    auto *azimuth = numberField("Azimuth", 3, 0, 360, 0, 5, "°");
    auto *heading = numberField("Heading", 4, -180, 180, 0, 5, "°");
    auto *edit = new QPushButton("Set / correct pose");
    auto *apply = new QPushButton("Apply pose");
    auto *cancel = new QPushButton("Cancel");
    auto *overview = new QPushButton("Full turbine");
    overview->setCheckable(true);
    settings->addWidget(edit, 1, 5);
    settings->addWidget(apply, 1, 5);
    settings->addWidget(cancel, 1, 6);
    settings->addWidget(overview, 1, 7);
    auto *help = readout(layout,
      "Wheel-odometry estimate. Heading 0° points up the tower and +90° points right as seen from outside.");
    help->setStyleSheet("color: #aebfc9;");
    tower_label_ = readout(layout);
    auto *preview_label = readout(layout,
      "Teal shows the proposed pose. Applying it starts a new trail from that point.");
    preview_label->setStyleSheet("color: #7cd7c5;");
    tower_ = new TowerWidget;
    layout->addWidget(tower_, 1);
    tabs_->addTab(tab, "Tower");

    QObject::connect(diameter, qOverload<double>(&QDoubleSpinBox::valueChanged),
      tower_, &TowerWidget::setDiameter);
    QObject::connect(tower_height, qOverload<double>(&QDoubleSpinBox::valueChanged),
      tower_, [this, height](double value) {
        tower_->setTowerHeight(value);
        height->setMaximum(value);
      });
    QObject::connect(overview, &QPushButton::toggled, tower_, [this, overview](bool enabled) {
      tower_->setOverview(enabled);
      overview->setText(enabled ? "Chase view" : "Full turbine");
    });
    const auto entered_pose = [height, azimuth, heading] {
        return TowerPose{height->value(), azimuth->value(), heading->value()};
      };
    const auto show_editor = [settings, height, azimuth, heading, edit, apply, cancel, preview_label](
        bool editing) {
        for (auto *field : {height, azimuth, heading}) {
          field->setVisible(editing);
        }
        for (int column = 2; column <= 4; ++column) {
          settings->itemAtPosition(0, column)->widget()->setVisible(editing);
        }
        edit->setVisible(!editing);
        apply->setVisible(editing);
        cancel->setVisible(editing);
        preview_label->setVisible(editing);
      };
    show_editor(false);
    for (auto *field : {height, azimuth, heading}) {
      QObject::connect(field, qOverload<double>(&QDoubleSpinBox::valueChanged), tower_,
        [this, entered_pose] { tower_->previewPose(entered_pose()); });
    }
    QObject::connect(edit, &QPushButton::clicked, tower_,
      [this, height, azimuth, heading, entered_pose, show_editor] {
        const auto pose = tower_->currentPose();
        const QSignalBlocker height_blocker(height), azimuth_blocker(azimuth),
          heading_blocker(heading);
        height->setValue(pose.height);
        azimuth->setValue(pose.azimuth_deg);
        heading->setValue(pose.heading_deg);
        show_editor(true);
        tower_->previewPose(entered_pose());
      });
    QObject::connect(apply, &QPushButton::clicked, tower_, [this, entered_pose, show_editor] {
      tower_->applyPose(entered_pose());
      tower_label_->setText(tower_->readout());
      show_editor(false);
    });
    QObject::connect(cancel, &QPushButton::clicked, tower_, [this, show_editor] {
      tower_->cancelPreview();
      show_editor(false);
    });
  }

  void refreshHardware()
  {
    const auto hardware = localController();
    hardware_label_->setText(hardware.isEmpty() ? "F310 not detected on this computer" : hardware);
  }

  void refresh()
  {
    tower_label_->setText(tower_->readout());
    summary_label_->setText(QString("Wheel odometry · %1    |    Joint feedback · %2    |    Joystick · %3")
      .arg(odom_.status(), joints_.status(), joy_.status(350ms)));
    body_label_->setText(odom_.fresh() ? twistText(odom_.message->twist.twist) : odom_.status());
    command_label_->setText(command_.fresh() ? twistText(*command_.message) : command_.status());
    pose_label_->setText(odom_.status());
    if (odom_.fresh()) {
      const auto &pose = odom_.message->pose.pose;
      pose_label_->setText(QString("X  %1 m\nY  %2 m\nHeading  %3°")
        .arg(number(pose.position.x), number(pose.position.y),
          number(tf2::getYaw(pose.orientation) * 180.0 / std::acos(-1.0))));
    }

    refreshWheels();
    refreshJoy();
    refreshStop();
    refreshCameras();
    showImu(gyro_label_, gyro_, true, false);
    showImu(accel_label_, accel_, false, true);
    const auto &map_feed = map_feed_.received > volatile_map_feed_.received ?
      map_feed_ : volatile_map_feed_;
    if (map_feed.message && map_feed.message != displayed_map_) {
      displayed_map_ = map_feed.message;
      map_label_->setText(QString("Frame  %1 · %2 m/cell")
        .arg(QString::fromStdString(displayed_map_->header.frame_id),
          number(displayed_map_->info.resolution)));
      map_->updateMap(displayed_map_);
    }
  }

  void refreshWheels()
  {
    wheel_status_->setText(joints_.status());
    for (std::size_t i = 0; i < wheel_values_.size(); ++i) {
      QString value = "—";
      if (joints_.fresh()) {
        const auto &msg = *joints_.message;
        const auto found = std::find(msg.name.begin(), msg.name.end(), wheel_joints_[i]);
        const auto index = static_cast<std::size_t>(std::distance(msg.name.begin(), found));
        if (found != msg.name.end() && index < msg.velocity.size() &&
            std::isfinite(msg.velocity[index])) {
          value = number(msg.velocity[index]) + " rad/s";
        }
      }
      wheel_values_[i]->setText(value);
    }
  }

  void refreshJoy()
  {
    if (!joy_.fresh(350ms)) {
      joy_label_->setText("/joy · " + joy_.status(350ms));
      return;
    }
    const auto &msg = *joy_.message;
    if (msg.axes.size() < 4 || msg.buttons.size() < 6 ||
        !std::isfinite(msg.axes[0]) || !std::isfinite(msg.axes[1]) ||
        !std::isfinite(msg.axes[3]) || (msg.buttons[5] != 0 && msg.buttons[5] != 1)) {
      joy_label_->setText("/joy · Live\nInput does not match the configured F310 mapping");
      return;
    }
    joy_label_->setText(QString("/joy · Live · RB %1\nLeft stick  %2 / %3   Right stick X  %4")
      .arg(msg.buttons[5] ? "held" : "released", number(msg.axes[0]), number(msg.axes[1]),
        number(msg.axes[3])));
  }

  void requestStop(bool stop)
  {
    if (!stop_client_->service_is_ready() || stop_request_) {
      return;
    }
    if (!stop && !release_button_->isEnabled()) {
      return;
    }
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = stop;
    stop_request_.emplace(stop_client_->async_send_request(request));
    request_time_ = Clock::now();
    request_label_->setText("Waiting for arbiter response");
    refreshStop();
  }

  void refreshStop()
  {
    if (stop_request_) {
      if (stop_request_->wait_for(0s) == std::future_status::ready) {
        const auto response = stop_request_->get();
        request_label_->setText(QString::fromStdString(response->message));
        stop_request_.reset();
      } else if (Clock::now() - request_time_ > 2s) {
        stop_client_->remove_pending_request(*stop_request_);
        stop_request_.reset();
        request_label_->setText("Arbiter response timed out");
      }
    }

    const auto publishers = node_->get_publishers_info_by_topic(estop_topic_);
    if (publishers.empty()) {
      estop_.reset();
    }
    const bool known = publishers.size() == 1 && estop_ &&
      publishers.front().endpoint_gid() == estop_publisher_;
    stop_label_->setText(publishers.size() > 1 ? "Multiple stop state publishers" :
      !known ? "State unknown" : *estop_ ? "Stop engaged" : "Stop released");
    const bool ready = stop_client_->service_is_ready() && !stop_request_;
    stop_button_->setEnabled(ready);
    release_button_->setEnabled(ready && known && *estop_);
  }

  void refreshCameras()
  {
    if (tabs_->currentWidget() != camera_tab_) {
      return;
    }
    for (std::size_t i = 0; i < cameras_.size(); ++i) {
      const auto &feed = cameras_[i];
      auto *view = camera_views_[i];
      if (!feed.fresh()) {
        view->setText(!feed.message ? "Waiting for frames" : "Camera signal lost");
        camera_status_[i]->clear();
        continue;
      }
      const auto &msg = *feed.message;
      if (displayed_frames_[i] != feed.message || displayed_sizes_[i] != view->size() ||
          !view->text().isEmpty()) {
        const auto image = cameraImage(msg);
        if (image.isNull()) {
          view->setText("Unsupported or invalid frame");
        } else {
          view->setPixmap(QPixmap::fromImage(image).scaled(view->size(), Qt::KeepAspectRatio,
            Qt::SmoothTransformation));
        }
        displayed_frames_[i] = feed.message;
        displayed_sizes_[i] = view->size();
      }
      camera_status_[i]->setText(QString("%1 × %2 · %3").arg(msg.width).arg(msg.height)
        .arg(QString::fromStdString(msg.encoding)));
    }
  }

  static void showImu(QLabel *label, const Feed<sensor_msgs::msg::Imu> &feed,
    bool show_gyro, bool show_accel)
  {
    if (!feed.fresh()) {
      label->setText(feed.status());
      return;
    }
    QStringList lines;
    const auto &msg = *feed.message;
    if (show_gyro) {
      const auto &v = msg.angular_velocity;
      lines << QString("Gyro XYZ  %1 / %2 / %3 rad/s").arg(number(v.x), number(v.y), number(v.z));
    }
    if (show_accel) {
      const auto &v = msg.linear_acceleration;
      lines << QString("Accel XYZ  %1 / %2 / %3 m/s²").arg(number(v.x), number(v.y), number(v.z));
    }
    label->setText(lines.join('\n'));
  }

  DashboardWindow &window_;
  rclcpp::Node::SharedPtr node_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  Feed<nav_msgs::msg::Odometry> odom_;
  Feed<geometry_msgs::msg::Twist> command_;
  Feed<sensor_msgs::msg::JointState> joints_;
  Feed<sensor_msgs::msg::Joy> joy_;
  std::array<Feed<sensor_msgs::msg::Image>, 2> cameras_;
  std::array<sensor_msgs::msg::Image::ConstSharedPtr, 2> displayed_frames_;
  std::array<QSize, 2> displayed_sizes_;
  Feed<sensor_msgs::msg::Imu> gyro_, accel_;
  std::optional<bool> estop_;
  std::array<uint8_t, RMW_GID_STORAGE_SIZE> estop_publisher_{};
  std::string estop_topic_;
  Feed<nav_msgs::msg::OccupancyGrid> map_feed_, volatile_map_feed_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr displayed_map_;
  using StopClient = rclcpp::Client<std_srvs::srv::SetBool>;
  StopClient::SharedPtr stop_client_;
  std::optional<StopClient::FutureAndRequestId> stop_request_;
  Clock::time_point request_time_{};

  QTimer refresh_timer_, hardware_timer_;
  QTabWidget *tabs_;
  QWidget *camera_tab_;
  TowerWidget *tower_;
  QLabel *tower_label_;
  QLabel *summary_label_, *body_label_, *command_label_, *pose_label_;
  QLabel *wheel_status_, *hardware_label_, *joy_label_, *stop_label_, *request_label_;
  QLabel *gyro_label_, *accel_label_, *map_label_;
  QPushButton *stop_button_, *release_button_;
  MapWidget *map_;
  std::array<QLabel *, 2> camera_views_, camera_status_;
  std::array<QLabel *, 4> wheel_values_;
  const std::array<const char *, 4> wheel_joints_{
    "wheel_fl_joint", "wheel_fr_joint", "wheel_rl_joint", "wheel_rr_joint"};
  const std::array<const char *, 4> wheel_names_{
    "Front left", "Front right", "Rear left", "Rear right"};
};

DashboardWindow::DashboardWindow(const rclcpp::Node::SharedPtr &node)
: dashboard_(std::make_unique<Dashboard>(*this, node))
{
}

DashboardWindow::~DashboardWindow() = default;
