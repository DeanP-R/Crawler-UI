#ifndef MAGNI_DASHBOARD_TOWER_WIDGET_HPP
#define MAGNI_DASHBOARD_TOWER_WIDGET_HPP

#include <QWidget>
#include <QVariantAnimation>
#include <chrono>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

struct TowerOdometry
{
  double x, y, yaw;
  std::int64_t stamp_ns;
  std::string frame;
};

struct TowerPose
{
  double height, azimuth_deg, heading_deg;
};

class TowerWidget : public QWidget
{
public:
  static constexpr double default_tower_height = 80.0;
  static constexpr double default_start_height = 1.5;
  explicit TowerWidget(QWidget *parent = nullptr);
  void updateOdometry(TowerOdometry sample);
  void setDiameter(double diameter);
  void setTowerHeight(double height);
  void setOverview(bool enabled);
  TowerPose currentPose() const;
  void previewPose(TowerPose pose);
  void cancelPreview();
  void applyPose(TowerPose pose);
  QString readout() const;

protected:
  void paintEvent(QPaintEvent *event) override;

private:
  using Clock = std::chrono::steady_clock;

  struct SurfacePoint
  {
    double arc, height;
  };

  double angle(double arc) const;
  void drawOverview(QPainter &painter, TowerPose pose, bool previewing, bool has_pose) const;
  void drawAzimuthDial(QPainter &painter, double azimuth, bool previewing, bool has_pose) const;

  double diameter_ = 2.4;
  double tower_height_ = default_tower_height;
  bool overview_ = false;
  double active_start_angle_ = 0.0;
  double heading_ = 0.0;
  double start_yaw_ = 0.0;
  double reference_heading_ = 0.0;
  SurfacePoint position_{0.0, default_start_height};
  std::optional<TowerOdometry> previous_;
  Clock::time_point received_{};
  bool interrupted_ = false;
  bool pose_applied_ = false;
  std::deque<SurfacePoint> trail_;
  std::optional<TowerPose> preview_;
  TowerPose preview_from_{};
  TowerPose preview_display_{};
  QVariantAnimation preview_animation_;
};

#endif
