#include "magni_dashboard/move_panel.hpp"
#include <QMessageBox>
#include <QTimer>

using namespace std::chrono_literals;

MovePanel::MovePanel(std::shared_ptr<rclcpp::Node> node, QWidget *parent)
: QWidget(parent), node_(node)
{
  client_ = node_->create_client<x6_state_estimation::srv::MoveRelative>("/move_relative");

  x_input_ = new QDoubleSpinBox();
  y_input_ = new QDoubleSpinBox();
  send_button_ = new QPushButton("Send Move");
  status_label_ = new QLabel("Goal: ---");

  x_input_->setRange(-10.0, 10.0);
  y_input_->setRange(-10.0, 10.0);
  x_input_->setDecimals(3);
  y_input_->setDecimals(3);
  x_input_->setSingleStep(0.1);
  y_input_->setSingleStep(0.1);

  connect(send_button_, &QPushButton::clicked, this, &MovePanel::onSendClicked);

  auto *input_layout = new QHBoxLayout();
  input_layout->addWidget(new QLabel("x:"));
  input_layout->addWidget(x_input_);
  input_layout->addWidget(new QLabel("y:"));
  input_layout->addWidget(y_input_);
  input_layout->addWidget(send_button_);

  auto *main_layout = new QVBoxLayout(this);
  main_layout->addLayout(input_layout);
  main_layout->addWidget(status_label_);
}

void MovePanel::onSendClicked()
{
  if (!client_->wait_for_service(1s)) {
    QMessageBox::warning(this, "Error", "Move service not available");
    return;
  }

  double x = x_input_->value();
  double y = y_input_->value();

  auto req = std::make_shared<x6_state_estimation::srv::MoveRelative::Request>();
  req->x = x;
  req->y = y;

  client_->async_send_request(req);
  emit goalUpdated(x, y);
  status_label_->setText(QString("Goal sent: x=%1  y=%2").arg(x, 0, 'f', 2).arg(y, 0, 'f', 2));
}
