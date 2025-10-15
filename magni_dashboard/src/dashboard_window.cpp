#include "magni_dashboard/dashboard_window.hpp"
#include "magni_dashboard/telemetry_panel.hpp"
#include "magni_dashboard/health_panel.hpp"
#include "magni_dashboard/map_widget.hpp"
#include "magni_dashboard/emergency_panel.hpp"
#include "magni_dashboard/move_panel.hpp"

#include <QSplitter>
#include <QVBoxLayout>
#include <QScrollBar>
#include <QPlainTextEdit>

DashboardWindow::DashboardWindow(std::shared_ptr<RosInterface> ros, QWidget *parent)
: QMainWindow(parent), ros_(ros)
{
  QWidget *central = new QWidget();
  QVBoxLayout *main_layout = new QVBoxLayout();

  // Main data panels
  QSplitter *splitter = new QSplitter();
  telemetry_ = new TelemetryPanel(ros.get());
  map_ = new MapWidget();
  health_ = new HealthPanel(ros.get());
  splitter->addWidget(telemetry_);
  splitter->addWidget(map_);
  splitter->addWidget(health_);

  // Emergency & Move Panels
  auto *emergency_panel = new EmergencyPanel(ros, this);
  auto *move_panel = new MovePanel(ros, this);

  // Connect move goal updates to telemetry
  QObject::connect(move_panel, &MovePanel::goalUpdated, telemetry_, &TelemetryPanel::updateGoal);

  // Log console
  log_console_ = new QPlainTextEdit();
  log_console_->setReadOnly(true);
  log_console_->setMaximumHeight(180);
  log_console_->setStyleSheet("background-color: black; color: white; font-family: monospace;");

  // Layout
  main_layout->addWidget(splitter, 3);
  main_layout->addWidget(move_panel, 0, Qt::AlignCenter);
  main_layout->addWidget(emergency_panel, 0, Qt::AlignCenter);
  main_layout->addWidget(log_console_, 1);

  central->setLayout(main_layout);
  setCentralWidget(central);

  setWindowTitle("Magni Dashboard");
  resize(1600, 900);

  QObject::connect(ros.get(), &RosInterface::mapReceived, map_, &MapWidget::updateMap);

  appendLog("Dashboard initialised.");
}

DashboardWindow::~DashboardWindow() {}

void DashboardWindow::appendLog(const QString &msg)
{
  log_console_->appendPlainText(msg);
  log_console_->verticalScrollBar()->setValue(
      log_console_->verticalScrollBar()->maximum());
}
