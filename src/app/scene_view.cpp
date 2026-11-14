#include "scene_view.hpp"

#include <QMouseEvent>
#include <QPainter>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>

namespace LibreCam {

SceneView::SceneView(QWidget* parent) : QWidget(parent) {
  setMinimumSize(240, 200);
}

void SceneView::setScene(librecam::SceneData scene) {
  m_scene = std::move(scene);
  fit();
  update();
}

void SceneView::setCurrentFrame(int frame) {
  m_frame = frame;
  update();
}

void SceneView::fit() {
  librecam::Vec3 lo = librecam::Vec3::Constant(1e300);
  librecam::Vec3 hi = librecam::Vec3::Constant(-1e300);
  const auto grow = [&](const librecam::Vec3& p) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  };
  for (const auto& c : m_scene.cameras) {
    grow(c.centre);
  }
  for (const librecam::Vec3& p : m_scene.points) {
    grow(p);
  }
  if (lo.x() > hi.x()) {
    m_centre = librecam::Vec3::Zero();
    m_radius = 1.0;
    return;
  }
  m_centre = 0.5 * (lo + hi);
  m_radius = std::max(0.5 * (hi - lo).norm(), 1e-9);
}

QPointF SceneView::project(const librecam::Vec3& world) const {
  const librecam::Vec3 p = world - m_centre;
  const double cy = std::cos(m_yaw);
  const double sy = std::sin(m_yaw);
  const double cp = std::cos(m_pitch);
  const double sp = std::sin(m_pitch);
  // Yaw about the world's vertical axis (-y is up in the camera convention), then pitch.
  const double x1 = cy * p.x() + sy * p.z();
  const double z1 = -sy * p.x() + cy * p.z();
  const double y2 = cp * p.y() - sp * z1;
  const double scale = 0.45 * std::min(width(), height()) / m_radius * m_zoom;
  return {width() / 2.0 + scale * x1, height() / 2.0 + scale * y2};
}

void SceneView::paintEvent(QPaintEvent* /*event*/) {
  QPainter painter(this);
  painter.fillRect(rect(), QColor(20, 20, 24));
  if (!hasScene()) {
    painter.setPen(QColor(150, 150, 160));
    painter.drawText(rect(), Qt::AlignCenter, tr("Solve to see the scene"));
    return;
  }
  painter.setRenderHint(QPainter::Antialiasing);
  for (std::size_t i = 0; i < m_scene.points.size(); ++i) {
    painter.setPen(QPen(m_scene.point_bad[i] ? QColor(230, 80, 80) : QColor(90, 200, 130), 3.0));
    painter.drawPoint(project(m_scene.points[i]));
  }
  painter.setPen(QPen(QColor(110, 150, 230), 1.5));
  for (std::size_t i = 1; i < m_scene.cameras.size(); ++i) {
    painter.drawLine(project(m_scene.cameras[i - 1].centre), project(m_scene.cameras[i].centre));
  }
  const double arm = 0.08 * m_radius;
  for (const auto& cam : m_scene.cameras) {
    if (cam.frame != m_frame) {
      continue;
    }
    // A small frustum: the apex at the camera and a rectangle in front of it.
    const librecam::Vec3 right = cam.forward.cross(cam.up).normalized();
    const librecam::Vec3 mid = cam.centre + arm * 2.0 * cam.forward;
    const librecam::Vec3 corners[4] = {mid + arm * (right + 0.6 * cam.up), mid + arm * (-right + 0.6 * cam.up),
                                       mid + arm * (-right - 0.6 * cam.up), mid + arm * (right - 0.6 * cam.up)};
    painter.setPen(QPen(QColor(250, 210, 80), 2.0));
    for (int k = 0; k < 4; ++k) {
      painter.drawLine(project(cam.centre), project(corners[k]));
      painter.drawLine(project(corners[k]), project(corners[(k + 1) % 4]));
    }
  }
}

void SceneView::mousePressEvent(QMouseEvent* event) {
  m_last = event->pos();
}

void SceneView::mouseMoveEvent(QMouseEvent* event) {
  if ((event->buttons() & Qt::LeftButton) == 0) {
    return;
  }
  m_yaw += 0.01 * (event->pos().x() - m_last.x());
  m_pitch = std::clamp(m_pitch + 0.01 * (event->pos().y() - m_last.y()), -1.5, 1.5);
  m_last = event->pos();
  update();
}

void SceneView::wheelEvent(QWheelEvent* event) {
  m_zoom = std::clamp(m_zoom * std::pow(1.001, event->angleDelta().y()), 0.1, 50.0);
  update();
}

}  // namespace LibreCam
