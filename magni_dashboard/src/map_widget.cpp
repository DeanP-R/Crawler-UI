#include "magni_dashboard/map_widget.hpp"
#include <QPainter>
#include <limits>

MapWidget::MapWidget(QWidget *parent)
: QWidget(parent)
{}

void MapWidget::updateMap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  QMutexLocker lock(&mutex_);

  const auto w = msg->info.width;
  const auto h = msg->info.height;
  if (w == 0 || h == 0 || w > std::numeric_limits<int>::max() ||
      h > std::numeric_limits<int>::max() || msg->data.size() / w < h) {
    map_image_ = {};
    update();
    return;
  }
  map_image_ = QImage(w, h, QImage::Format_RGB888);

  for (uint32_t y = 0; y < h && !map_image_.isNull(); ++y) {
    for (uint32_t x = 0; x < w; ++x) {
      int8_t val = msg->data[static_cast<std::size_t>(y) * w + x];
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
  if (!map_image_.isNull()) {
    const auto size = map_image_.size().scaled(this->size(), Qt::KeepAspectRatio);
    QRect target(QPoint(), size);
    target.moveCenter(rect().center());
    p.drawImage(target, map_image_);
  }
}
