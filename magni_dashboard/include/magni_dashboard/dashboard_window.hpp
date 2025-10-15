#ifndef MAGNI_DASHBOARD_WINDOW_HPP
#define MAGNI_DASHBOARD_WINDOW_HPP

#include <QMainWindow>
#include <QPlainTextEdit>
#include "magni_dashboard/ros_interface.hpp"
#include "magni_dashboard/telemetry_panel.hpp"
#include "magni_dashboard/health_panel.hpp"
#include "magni_dashboard/map_widget.hpp"

class DashboardWindow : public QMainWindow
{
  Q_OBJECT
public:
  explicit DashboardWindow(std::shared_ptr<RosInterface> ros, QWidget *parent = nullptr);
  ~DashboardWindow();
  void appendLog(const QString &msg);

private:
  std::shared_ptr<RosInterface> ros_;
  TelemetryPanel *telemetry_;
  HealthPanel *health_;
  MapWidget *map_;
  QPlainTextEdit *log_console_;
};

#endif
