#include "magni_dashboard/emergency_panel.hpp"
#include <QPainter>
#include <QMessageBox>

using namespace std::chrono_literals;

EmergencyPanel::EmergencyPanel(std::shared_ptr<rclcpp::Node> node, QWidget *parent)
: QWidget(parent), node_(node), stopped_state_(false)
{
  client_ = node_->create_client<std_srvs::srv::SetBool>("/emergency_stop");

  stop_button_ = new QPushButton("STOP");
  start_button_ = new QPushButton("START");

  stop_button_->setStyleSheet("background-color: red; color: white; font-weight: bold;");
  start_button_->setStyleSheet("background-color: green; color: white; font-weight: bold;");

  status_label_ = new QLabel("Status:");
  light_widget_ = new QWidget();
  light_widget_->setFixedSize(30, 30);
  light_widget_->setStyleSheet("background-color: red; border-radius: 15px;");

  connect(stop_button_, &QPushButton::clicked, this, &EmergencyPanel::onStopClicked);
  connect(start_button_, &QPushButton::clicked, this, &EmergencyPanel::onStartClicked);

  auto *button_layout = new QHBoxLayout();
  button_layout->addWidget(stop_button_);
  button_layout->addWidget(start_button_);

  auto *status_layout = new QHBoxLayout();
  status_layout->addWidget(status_label_);
  status_layout->addWidget(light_widget_);

  auto *main_layout = new QVBoxLayout(this);
  main_layout->addLayout(button_layout);
  main_layout->addLayout(status_layout);

  // Polling setup
  poll_timer_ = new QTimer(this);
  connect(poll_timer_, &QTimer::timeout, this, &EmergencyPanel::pollService);
  poll_timer_->start(1000);
}

void EmergencyPanel::onStopClicked()
{
  if (!client_->wait_for_service(1s)) {
    QMessageBox::warning(this, "Error", "Emergency service not available");
    return;
  }

  auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
  req->data = true;
  client_->async_send_request(req);
  stopped_state_ = true;
  updateStatusLight(true);
}

void EmergencyPanel::onStartClicked()
{
  if (!client_->wait_for_service(1s)) {
    QMessageBox::warning(this, "Error", "Emergency service not available");
    return;
  }

  auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
  req->data = false;
  client_->async_send_request(req);
  stopped_state_ = false;
  updateStatusLight(false);
}

void EmergencyPanel::updateStatusLight(bool stopped)
{
  if (stopped)
    light_widget_->setStyleSheet("background-color: green; border-radius: 15px;");
  else
    light_widget_->setStyleSheet("background-color: red; border-radius: 15px;");
}

void EmergencyPanel::pollService()
{
  if (!client_->service_is_ready()) return;

  auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
  req->data = stopped_state_; // send last known state

  auto future = client_->async_send_request(req);
  // just reflect the last state visually
  updateStatusLight(stopped_state_);
}
