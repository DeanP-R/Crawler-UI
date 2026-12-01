#include "magni_dashboard/tower_widget.hpp"

#include <QFile>
#include <QImage>
#include <QPainter>
#include <QTextStream>
#include <QPolygonF>
#include <QVector3D>
#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

namespace
{
constexpr double pi = 3.14159265358979323846;
constexpr double full_turn = 2 * pi;
constexpr auto odometry_timeout = std::chrono::seconds(1);

double degrees(double radians)
{
  return radians * 180.0 / pi;
}

double radians(double degrees)
{
  return degrees * pi / 180.0;
}

double azimuthDegrees(double angle)
{
  const double wrapped = std::fmod(degrees(angle), 360.0);
  return std::fmod(wrapped + 360.0, 360.0);
}

QVector3D outward(double angle)
{
  return {static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle)), 0};
}

QVector3D tangent(double angle)
{
  return outward(angle + pi / 2);
}

QVector3D surface(double angle, double height, double radius)
{
  return outward(angle) * radius + QVector3D(0, 0, height);
}

class Camera
{
public:
  Camera(const QVector3D &position, const QVector3D &target, const QSize &size)
  : position_(position), forward_((target - position).normalized()),
    right_(QVector3D::crossProduct(forward_, QVector3D(0, 0, 1)).normalized()),
    up_(QVector3D::crossProduct(right_, forward_)), center_(size.width() / 2.0, size.height() * 0.46),
    focal_(std::min(size.width(), size.height()) * 0.96)
  {}

  double depth(const QVector3D &point) const
  {
    return QVector3D::dotProduct(point - position_, forward_);
  }

  bool facesCamera(double angle, double radius) const
  {
    return QVector3D::dotProduct(position_, outward(angle)) > radius;
  }

  std::optional<QPointF> project(const QVector3D &point) const
  {
    const double distance = depth(point);
    if (distance < near_plane) {
      return std::nullopt;
    }
    return projectAtDepth(point, distance);
  }

  template<class Points>
  QPolygonF polygon(const Points &points) const
  {
    QPolygonF projected;
    auto previous = points.back();
    double previous_depth = depth(previous);
    for (const auto &point : points) {
      const double current_depth = depth(point);
      if ((previous_depth >= near_plane) != (current_depth >= near_plane)) {
        const double fraction = (near_plane - previous_depth) / (current_depth - previous_depth);
        projected << projectAtDepth(previous + (point - previous) * fraction, near_plane);
      }
      if (current_depth >= near_plane) {
        projected << projectAtDepth(point, current_depth);
      }
      previous = point;
      previous_depth = current_depth;
    }
    return projected;
  }

private:
  static constexpr double near_plane = 0.25;

  QPointF projectAtDepth(const QVector3D &point, double distance) const
  {
    const auto relative = point - position_;
    return center_ + QPointF(QVector3D::dotProduct(relative, right_),
      -QVector3D::dotProduct(relative, up_)) * (focal_ / distance);
  }

  QVector3D position_, forward_, right_, up_;
  QPointF center_;
  double focal_;
};

struct CrawlerMesh
{
  std::vector<QVector3D> vertices;
  std::vector<std::array<int, 3>> faces;
};

CrawlerMesh loadCrawlerMesh()
{
  QFile file(QStringLiteral(":/models/Assembly R3.obj"));
  if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
    return {};
  }

  CrawlerMesh mesh;
  QTextStream input(&file);
  while (!input.atEnd()) {
    const auto line = input.readLine();
    const auto fields = line.split(' ', Qt::SkipEmptyParts);
    if (fields.size() != 4) {
      continue;
    }
    if (fields[0] == "v") {
      mesh.vertices.emplace_back(fields[1].toFloat(), fields[2].toFloat(), fields[3].toFloat());
    } else if (fields[0] == "f") {
      // Assembly R3 exports triangles with positive, vertex-only indices.
      const std::array<int, 3> face{
        fields[1].toInt() - 1, fields[2].toInt() - 1, fields[3].toInt() - 1};
      if (std::all_of(face.begin(), face.end(), [&](int index) {
        return index >= 0 && static_cast<std::size_t>(index) < mesh.vertices.size();
      })) {
        mesh.faces.push_back(face);
      }
    }
  }
  if (mesh.faces.empty()) {
    return {};
  }

  auto low = mesh.vertices.front();
  auto high = low;
  for (const auto &vertex : mesh.vertices) {
    low = {std::min(low.x(), vertex.x()), std::min(low.y(), vertex.y()),
      std::min(low.z(), vertex.z())};
    high = {std::max(high.x(), vertex.x()), std::max(high.y(), vertex.y()),
      std::max(high.z(), vertex.z())};
  }

  // The export lies in the XY plane with +Y forward and the wheels on the -Z side.
  const auto center = (low + high) / 2;
  constexpr float metres_per_unit = 0.01f;
  for (auto &vertex : mesh.vertices) {
    vertex = QVector3D(vertex.x() - center.x(), vertex.y() - center.y(),
      vertex.z() - low.z()) * metres_per_unit;
  }
  return mesh;
}

double edge(const QPointF &a, const QPointF &b, const QPointF &p)
{
  return (b.x() - a.x()) * (p.y() - a.y()) - (b.y() - a.y()) * (p.x() - a.x());
}

void drawCrawler(QPainter &painter, const Camera &camera, const QVector3D &crawler,
  const QVector3D &normal, const QVector3D &forward, const QVector3D &left,
  const QRect &viewport, bool previewing)
{
  static const auto mesh = loadCrawlerMesh();
  struct ProjectedVertex
  {
    QPointF point;
    double inverse_depth;
  };
  std::vector<ProjectedVertex> projected;
  projected.reserve(mesh.vertices.size());
  QRectF bounds;
  for (const auto &vertex : mesh.vertices) {
    const auto world = crawler - left * vertex.x() + forward * vertex.y() + normal * vertex.z();
    const auto point = camera.project(world);
    if (!point) {
      return;
    }
    bounds |= QRectF(*point, QSizeF(1, 1));
    projected.push_back({*point, 1.0 / camera.depth(world)});
  }

  const auto region = bounds.toAlignedRect().intersected(viewport);
  if (region.isEmpty()) {
    return;
  }
  QImage image(region.size(), QImage::Format_ARGB32_Premultiplied);
  image.fill(Qt::transparent);
  std::vector<float> depth(static_cast<std::size_t>(region.width()) * region.height());

  const auto light = QVector3D(-0.35f, -0.45f, 1.0f).normalized();
  const QColor base(previewing ? "#7cd7c5" : "#d6b189");
  for (const auto &face : mesh.faces) {
    const auto &a = projected[face[0]];
    const auto &b = projected[face[1]];
    const auto &c = projected[face[2]];
    const double area = edge(a.point, b.point, c.point);
    if (std::abs(area) < 1e-6) {
      continue;
    }
    const auto &origin = mesh.vertices[face[0]];
    const auto face_normal = QVector3D::normal(mesh.vertices[face[1]] - origin,
      mesh.vertices[face[2]] - origin);
    const double shade = 0.40 + 0.60 * std::abs(QVector3D::dotProduct(face_normal, light));
    const auto colour = qRgb(base.red() * shade, base.green() * shade, base.blue() * shade);
    const int min_x = std::max(region.left(),
      static_cast<int>(std::floor(std::min({a.point.x(), b.point.x(), c.point.x()}))));
    const int max_x = std::min(region.right(),
      static_cast<int>(std::floor(std::max({a.point.x(), b.point.x(), c.point.x()}))));
    const int min_y = std::max(region.top(),
      static_cast<int>(std::floor(std::min({a.point.y(), b.point.y(), c.point.y()}))));
    const int max_y = std::min(region.bottom(),
      static_cast<int>(std::floor(std::max({a.point.y(), b.point.y(), c.point.y()}))));
    for (int y = min_y; y <= max_y; ++y) {
      auto *pixels = reinterpret_cast<QRgb *>(image.scanLine(y - region.top()));
      auto *depth_row = depth.data() + (y - region.top()) * region.width();
      for (int x = min_x; x <= max_x; ++x) {
        const QPointF point(x + 0.5, y + 0.5);
        const double u = edge(b.point, c.point, point) / area;
        const double v = edge(c.point, a.point, point) / area;
        const double w = edge(a.point, b.point, point) / area;
        if (u >= 0 && v >= 0 && w >= 0) {
          const float inverse_depth =
            u * a.inverse_depth + v * b.inverse_depth + w * c.inverse_depth;
          const int column = x - region.left();
          if (inverse_depth > depth_row[column]) {
            depth_row[column] = inverse_depth;
            pixels[column] = colour;
          }
        }
      }
    }
  }
  painter.drawImage(region.topLeft(), image);
}

struct Panel
{
  QPolygonF shape;
  double depth;
  QColor colour;
};
}  // namespace

TowerWidget::TowerWidget(QWidget *parent)
: QWidget(parent)
{
  setMinimumHeight(370);
  preview_animation_.setStartValue(0.0);
  preview_animation_.setEndValue(1.0);
  preview_animation_.setDuration(300);
  preview_animation_.setEasingCurve(QEasingCurve::OutCubic);
  connect(&preview_animation_, &QVariantAnimation::valueChanged, this, [this](const QVariant &value) {
    if (preview_) {
      const double progress = value.toDouble();
      preview_display_ = {
        preview_from_.height + progress * (preview_->height - preview_from_.height),
        preview_from_.azimuth_deg +
          progress * std::remainder(preview_->azimuth_deg - preview_from_.azimuth_deg, 360.0),
        preview_from_.heading_deg +
          progress * std::remainder(preview_->heading_deg - preview_from_.heading_deg, 360.0)};
      update();
    }
  });
}

void TowerWidget::updateOdometry(TowerOdometry sample)
{
  if (!std::isfinite(sample.x) || !std::isfinite(sample.y) || !std::isfinite(sample.yaw)) {
    return;
  }
  const auto now = Clock::now();
  if (!previous_) {
    start_yaw_ = sample.yaw;
    reference_heading_ = heading_;
    if (trail_.empty()) {
      trail_.push_back(position_);
    }
  } else {
    const auto &last = *previous_;
    const auto elapsed = now - received_;
    const bool has_stamps = sample.stamp_ns > 0 && last.stamp_ns > 0;
    const auto stamp_delta = has_stamps ? sample.stamp_ns - last.stamp_ns : 0;
    const double dx = sample.x - last.x;
    const double dy = sample.y - last.y;
    const double dt = has_stamps && stamp_delta > 0 ? stamp_delta / 1e9 :
      std::chrono::duration<double>(elapsed).count();
    if (elapsed >= odometry_timeout || last.frame != sample.frame ||
        (has_stamps && stamp_delta < 0) || dt > 1.0 ||
        std::hypot(dx, dy) > 0.30 + 3.0 * dt) {
      interrupted_ = true;
      start_yaw_ = sample.yaw;
      reference_heading_ = heading_;
    } else {
      const double forward = std::cos(start_yaw_) * dx + std::sin(start_yaw_) * dy;
      const double left = -std::sin(start_yaw_) * dx + std::cos(start_yaw_) * dy;
      position_.arc += std::sin(reference_heading_) * forward - std::cos(reference_heading_) * left;
      position_.height += std::cos(reference_heading_) * forward + std::sin(reference_heading_) * left;
      heading_ = std::remainder(reference_heading_ - (sample.yaw - start_yaw_), full_turn);
    }
    const auto &last_mark = trail_.back();
    if (std::hypot(position_.arc - last_mark.arc, position_.height - last_mark.height) >= 0.05) {
      trail_.push_back(position_);
      if (trail_.size() > 1600) {
        trail_.pop_front();
      }
    }
  }
  previous_ = std::move(sample);
  received_ = now;
  if (isVisible()) {
    update();
  }
}

void TowerWidget::setDiameter(double diameter)
{
  diameter_ = diameter;
  update();
}

void TowerWidget::setTowerHeight(double height)
{
  tower_height_ = height;
  update();
}

void TowerWidget::setOverview(bool enabled)
{
  overview_ = enabled;
  update();
}

TowerPose TowerWidget::currentPose() const
{
  return {position_.height, azimuthDegrees(angle(position_.arc)),
    degrees(std::remainder(heading_, full_turn))};
}

void TowerWidget::previewPose(TowerPose pose)
{
  preview_animation_.stop();
  preview_from_ = preview_ ? preview_display_ : currentPose();
  preview_display_ = preview_from_;
  preview_ = pose;
  preview_animation_.start();
  update();
}

void TowerWidget::cancelPreview()
{
  preview_animation_.stop();
  preview_.reset();
  update();
}

void TowerWidget::applyPose(TowerPose pose)
{
  cancelPreview();
  position_ = {0.0, pose.height};
  active_start_angle_ = radians(pose.azimuth_deg);
  heading_ = radians(pose.heading_deg);
  reference_heading_ = heading_;
  if (Clock::now() - received_ >= odometry_timeout) {
    previous_.reset();
  }
  if (previous_) {
    start_yaw_ = previous_->yaw;
  }
  pose_applied_ = true;
  interrupted_ = false;
  trail_.clear();
  if (previous_) {
    trail_.push_back(position_);
  }
  update();
}

double TowerWidget::angle(double arc) const
{
  return std::remainder(active_start_angle_ + arc / (diameter_ / 2), full_turn);
}

QString TowerWidget::readout() const
{
  if (!previous_ && !pose_applied_) {
    return "Waiting for wheel odometry";
  }
  const auto pose = currentPose();
  const auto azimuth = std::fmod(std::round(pose.azimuth_deg * 10.0) / 10.0, 360.0);
  auto text = QString("Height %1 m    •    Azimuth %2°    •    Circumferential travel %3 m"
    "    •    Heading %4°")
    .arg(pose.height, 0, 'f', 2).arg(azimuth, 0, 'f', 1)
    .arg(position_.arc, 0, 'f', 2).arg(pose.heading_deg, 0, 'f', 1);
  if (!previous_) {
    text += "    |    Waiting for wheel odometry";
  } else if (Clock::now() - received_ >= odometry_timeout) {
    text += "    |    Odometry signal lost";
  }
  if (interrupted_) {
    text += "    |    Travel across an odometry gap was skipped";
  }
  if (pose.height < 0.0 || pose.height > tower_height_) {
    text += "    |    Estimated height outside tower";
  }
  return text;
}

void TowerWidget::paintEvent(QPaintEvent *)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  QLinearGradient backdrop(0, 0, 0, height());
  backdrop.setColorAt(0, QColor("#13232f"));
  backdrop.setColorAt(1, QColor("#080f16"));
  painter.fillRect(rect(), backdrop);

  const bool previewing = preview_.has_value();
  const auto displayed = previewing ? preview_display_ : currentPose();
  const bool has_pose = previous_.has_value() || pose_applied_;
  if (overview_) {
    drawOverview(painter, displayed, previewing, has_pose);
    drawAzimuthDial(painter, radians(displayed.azimuth_deg), previewing, has_pose);
    return;
  }

  const double radius = diameter_ / 2;
  const double reference_height = std::clamp(displayed.height, 0.0, tower_height_);
  const double ground = -reference_height;
  const double top = tower_height_ - reference_height;
  const double azimuth = radians(displayed.azimuth_deg);
  const double heading = radians(displayed.heading_deg);
  const QVector3D up(0, 0, 1);
  const auto normal = outward(azimuth);
  const auto side = tangent(azimuth);
  const auto forward = up * std::cos(heading) + side * std::sin(heading);
  // Center rendering vertically on the crawler to keep float precision at large heights.
  const auto crawler = normal * radius;
  const double camera_offset = 3.1 + std::min(2.0, radius * 0.22);
  auto eye = crawler + normal * camera_offset - forward * 1.9 + side * 0.55 + up * 0.25;
  eye.setZ(std::max<double>(eye.z(), ground + 0.55));
  const Camera camera(eye, crawler + forward * 0.65, size());

  constexpr int facets = 48;
  const float ground_extent = std::max(150.0, radius * 8.0);
  const float ground_z = ground;
  const std::array<QVector3D, 4> ground_plane{{
    {-ground_extent, -ground_extent, ground_z}, {ground_extent, -ground_extent, ground_z},
    {ground_extent, ground_extent, ground_z}, {-ground_extent, ground_extent, ground_z}}};
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor("#26392f"));
  painter.drawPolygon(camera.polygon(ground_plane));

  const auto disc = [&](double z, double disc_radius) {
    std::array<QVector3D, facets> perimeter;
    for (int i = 0; i < facets; ++i) {
      perimeter[i] = surface((i - 0.5) * full_turn / facets, z, disc_radius);
    }
    return camera.polygon(perimeter);
  };
  painter.setBrush(QColor("#52615c"));
  painter.setPen(QPen(QColor("#84918b"), 1));
  painter.drawPolygon(disc(ground, radius + 0.85));

  std::vector<Panel> panels;
  const double ring_origin = std::floor(reference_height) - reference_height;
  for (int i = 0; i < facets; ++i) {
    const double a = (i - 0.5) * full_turn / facets;
    const double b = (i + 0.5) * full_turn / facets;
    const double mid = (a + b) / 2;
    if (!camera.facesCamera(mid, radius)) {
      continue;
    }
    const bool meridian = i == 0;
    const double lighting = (1.0 + std::cos(mid - azimuth + 0.55)) / 2;
    const QColor colour = meridian ? QColor("#48544f") :
      QColor(27 + 22 * lighting, 44 + 30 * lighting, 56 + 31 * lighting);
    for (int ring = -10; ring < 10; ++ring) {
      const double low = std::max(ground, ring_origin + ring);
      const double high = std::min(top, ring_origin + ring + 1.0);
      if (low >= high) {
        continue;
      }
      const std::array<QVector3D, 4> corners{
        surface(a, low, radius), surface(b, low, radius),
        surface(b, high, radius), surface(a, high, radius)};
      auto polygon = camera.polygon(corners);
      if (polygon.size() >= 3) {
        panels.push_back({std::move(polygon),
          camera.depth(surface(mid, (low + high) / 2, radius)), colour});
      }
    }
  }
  std::sort(panels.begin(), panels.end(), [](const Panel &a, const Panel &b) {
    return a.depth > b.depth;
  });
  painter.setPen(QPen(QColor("#516672"), 0.65));
  for (const auto &panel : panels) {
    painter.setBrush(panel.colour);
    painter.drawPolygon(panel.shape);
  }
  if (eye.z() > top) {
    painter.setBrush(QColor("#566c79"));
    painter.drawPolygon(disc(top, radius));
  }

  painter.setPen(QPen(QColor("#7cd7c5"), 3, Qt::SolidLine, Qt::RoundCap));
  std::optional<QPointF> last;
  double last_angle = 0;
  for (const auto &mark : trail_) {
    const auto mark_angle = angle(mark.arc);
    const auto point = mark.height >= 0.0 && mark.height <= tower_height_ &&
      camera.facesCamera(mark_angle, radius) ?
      camera.project(surface(mark_angle, mark.height - reference_height, radius + 0.025)) :
      std::nullopt;
    if (point && last && std::abs(std::remainder(mark_angle - last_angle, full_turn)) < 0.35) {
      painter.drawLine(*last, *point);
    }
    last = point;
    last_angle = mark_angle;
  }

  if (!has_pose && !previewing) {
    painter.setPen(QColor("#d7e6ef"));
    painter.drawText(rect().adjusted(12, 12, -12, -12), Qt::AlignBottom | Qt::AlignHCenter,
      "Crawler appears when wheel odometry is available");
    return;
  }

  if (displayed.height >= 0.0 && displayed.height <= tower_height_) {
    const auto left = up * std::sin(heading) - side * std::cos(heading);
    drawCrawler(painter, camera, crawler, normal, forward, left, rect(), previewing);
  }

  drawAzimuthDial(painter, azimuth, previewing, has_pose);
}

void TowerWidget::drawAzimuthDial(QPainter &painter, double azimuth, bool previewing,
  bool has_pose) const
{
  // Keep the azimuth reference fixed while the chase camera follows the marker.
  const QPointF dial(width() - 75, 76);
  constexpr double dial_radius = 38;
  const auto dialPoint = [&](double angle) {
    return dial + QPointF(std::sin(angle), -std::cos(angle)) * dial_radius;
  };
  painter.setPen(QPen(QColor("#708692"), 1.5));
  painter.setBrush(QColor("#13232f"));
  painter.drawEllipse(dial, dial_radius, dial_radius);
  painter.drawLine(dial + QPointF(-dial_radius, 0), dial + QPointF(dial_radius, 0));
  painter.drawLine(dial + QPointF(0, -dial_radius), dial + QPointF(0, dial_radius));
  painter.setPen(QColor("#d7e6ef"));
  painter.drawText(QRectF(dial.x() - 26, dial.y() - 64, 52, 22), Qt::AlignCenter, "0°");
  painter.drawText(QRectF(dial.x() - 65, dial.y() + 44, 130, 22), Qt::AlignCenter,
    previewing ? "Estimate / Preview" : "Top view");
  painter.setPen(Qt::NoPen);
  if (has_pose) {
    painter.setBrush(QColor("#eaa85b"));
    painter.drawEllipse(dialPoint(angle(position_.arc)), 5, 5);
  }
  if (previewing) {
    painter.setPen(QPen(QColor("#13232f"), 1.5));
    painter.setBrush(QColor("#7cd7c5"));
    painter.drawEllipse(dialPoint(azimuth), 6, 6);
  }
}

void TowerWidget::drawOverview(QPainter &painter, TowerPose pose, bool previewing, bool has_pose) const
{
  const double ground_y = height() - 36.0;
  const double tower_px = (ground_y - 24.0) / 1.42;
  const double scale = tower_px / tower_height_;
  const double base_x = width() * 0.46;
  const double top_y = ground_y - tower_px;
  const double half_width = std::clamp(diameter_ * scale / 2.0, 2.0, width() * 0.18);
  const QRectF tower(base_x - half_width, top_y, half_width * 2, tower_px);

  painter.fillRect(QRectF(0, ground_y, width(), height() - ground_y), QColor("#26392f"));
  painter.setPen(QPen(QColor("#72877b"), 1));
  painter.drawLine(QPointF(0, ground_y), QPointF(width(), ground_y));
  painter.fillRect(QRectF(base_x - half_width - 9, ground_y - 4, half_width * 2 + 18, 8),
    QColor("#687a70"));
  QLinearGradient metal(tower.topLeft(), tower.topRight());
  metal.setColorAt(0, QColor("#526672"));
  metal.setColorAt(0.5, QColor("#cbd8db"));
  metal.setColorAt(1, QColor("#728b99"));
  painter.fillRect(tower, metal);

  const QPointF hub(base_x, top_y - 9);
  const double blade_length = std::min(tower_px * 0.36, width() * 0.25);
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor("#8198a3"));
  painter.drawRoundedRect(QRectF(hub.x() - 3, hub.y() - 4, 19, 13), 3, 3);
  painter.setBrush(QColor("#cbd8db"));
  for (int blade = 0; blade < 3; ++blade) {
    const double a = -pi / 2 + blade * full_turn / 3;
    const QPointF direction(std::cos(a), std::sin(a));
    const QPointF across(-direction.y(), direction.x());
    QPolygonF profile;
    profile << hub - across * 2
            << hub + direction * (blade_length * 0.24) - across * 4
            << hub + direction * blade_length
            << hub + direction * (blade_length * 0.32) + across * 2;
    painter.drawPolygon(profile);
  }
  painter.setBrush(QColor("#e4edf3"));
  painter.drawEllipse(hub, 5, 5);

  const double tick_x = std::max(57.0, tower.left() - 36.0);
  painter.setPen(QPen(QColor("#78909a"), 1));
  painter.drawLine(QPointF(tick_x, top_y), QPointF(tick_x, ground_y));
  for (int i = 0; i <= 4; ++i) {
    const double fraction = i / 4.0;
    const double tick_y = ground_y - tower_px * fraction;
    painter.drawLine(QPointF(tick_x - 5, tick_y), QPointF(tick_x, tick_y));
    painter.setPen(QColor("#d7e6ef"));
    const auto label = QString("%1 m").arg(tower_height_ * fraction, 0, 'g', 5);
    painter.drawText(QRectF(tick_x - 66, tick_y - 11, 57, 22),
      Qt::AlignRight | Qt::AlignVCenter, label);
    painter.setPen(QColor("#78909a"));
  }

  const auto marker = [&](double marker_height, const QColor &color, const QString &caption) {
    if (marker_height < 0.0 || marker_height > tower_height_) {
      return;
    }
    const double y = ground_y - marker_height * scale;
    painter.setPen(QPen(color, 1.5));
    painter.drawLine(QPointF(base_x, y), QPointF(tower.right() + 23, y));
    painter.setBrush(color);
    painter.drawEllipse(QPointF(base_x, y), 4, 4);
    painter.drawText(QRectF(tower.right() + 29, y - 11, 150, 22),
      Qt::AlignLeft | Qt::AlignVCenter, caption);
  };
  if (previewing) {
    marker(pose.height, QColor("#7cd7c5"), "Preview");
  } else if (has_pose) {
    marker(pose.height, QColor("#eaa85b"), "Crawler");
  }
}
