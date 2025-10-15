#ifndef MAGNI_DASHBOARD_MAP_WIDGET_HPP
#define MAGNI_DASHBOARD_MAP_WIDGET_HPP

#include <QWidget>
#include <QImage>
#include <QMutex>
#include "magni_dashboard/ros_interface.hpp"

class MapWidget : public QWidget
{
  Q_OBJECT
public:
  explicit MapWidget(QWidget *parent = nullptr);

public slots:
  void updateMap(nav_msgs::msg::OccupancyGrid::SharedPtr msg);

protected:
  void paintEvent(QPaintEvent *event) override;

private:
  QImage map_image_;
  QMutex mutex_;
};

#endif
