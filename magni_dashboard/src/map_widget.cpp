#include "magni_dashboard/map_widget.hpp"
#include <QPainter>

MapWidget::MapWidget(QWidget *parent)
: QWidget(parent)
{}

void MapWidget::updateMap(nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  QMutexLocker lock(&mutex_);

  int w = msg->info.width;
  int h = msg->info.height;
  map_image_ = QImage(w, h, QImage::Format_RGB888);

  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      int8_t val = msg->data[y * w + x];
      QColor c;
      if (val == -1) c = Qt::gray;
      else if (val == 0) c = Qt::white;
      else c = Qt::black;
      map_image_.setPixelColor(x, h - y - 1, c);
    }
  }
  update();
}

void MapWidget::paintEvent(QPaintEvent *)
{
  QPainter p(this);
  QMutexLocker lock(&mutex_);
  if (!map_image_.isNull())
    p.drawImage(rect(), map_image_);
}
