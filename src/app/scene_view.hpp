#pragma once

#include <QWidget>
#include <vector>

#include "session/session.hpp"

namespace LibreCam {

// The solved scene in 3D: the camera path, the camera at the current frame, and the solved points.
// Drag to orbit, wheel to zoom. Points judged bad are red. A plain painter view: it needs no GPU.
class SceneView : public QWidget {
  Q_OBJECT

 public:
  explicit SceneView(QWidget* parent = nullptr);
  void setScene(librecam::SceneData scene);
  void setCurrentFrame(int frame);

  /// Screen position of a world point for the current orbit, for tests.
  [[nodiscard]] QPointF project(const librecam::Vec3& world) const;
  [[nodiscard]] bool hasScene() const {
    return !m_scene.cameras.empty();
  }

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;

 private:
  void fit();
  librecam::SceneData m_scene;
  int m_frame = 0;
  librecam::Vec3 m_centre = librecam::Vec3::Zero();
  double m_radius = 1.0;  ///< Half the size of the scene.
  double m_yaw = 0.6;
  double m_pitch = 0.4;
  double m_zoom = 1.0;
  QPoint m_last;
};

}  // namespace LibreCam
