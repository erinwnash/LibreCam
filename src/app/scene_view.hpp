#pragma once

#include <QList>
#include <QPoint>
#include <QRect>
#include <QColor>
#include <QImage>
#include <QWidget>
#include <Eigen/Dense>
#include <functional>
#include <set>
#include <vector>

#include "session/session.hpp"

class QPainter;
class QToolButton;

namespace LibreCam {

// The solved scene in 3D, navigated like a 3D editor's viewport. A plain painter view: it needs no GPU.
//
//   Middle drag / Alt+left drag  orbit          Shift+middle drag  pan          Ctrl+middle drag, wheel  zoom
//   Numpad 1 / 3 / 7             front / right / top (Ctrl: back / left / bottom), also the digit row
//   Numpad 0                     look through the camera at the current frame
//   Numpad 5                     perspective / orthographic          Home  frame everything     .  frame the selection
//   Left click / drag a box      select points (Shift adds, Ctrl removes)        A  all   Alt+A  none
//   Delete / X                   ask to delete the selected points' tracks
//
// The buttons along the top do the same. Points are solved 3D points; each belongs to a track, and the
// selection is reported as track ids so the 2D views follow it.
class SceneView : public QWidget {
  Q_OBJECT

 public:
  explicit SceneView(QWidget* parent = nullptr);
  void setScene(librecam::SceneData scene);
  void setCurrentFrame(int frame);

  /// How proxy geometry is drawn: lines only, see-through solids, or opaque solids.
  enum class ProxyStyle { kWire, kTransparent, kSolid };
  void setProxyStyle(ProxyStyle style);
  [[nodiscard]] ProxyStyle proxyStyle() const noexcept {
    return m_proxyStyle;
  }
  /// The colour of proxy lines, of proxy surfaces, and of the ground grid's lines.
  void setProxyColours(const QColor& wire, const QColor& surface);
  void setGroundColour(const QColor& lines);
  /// Lines per side of the ground grid (0: chosen from the size of the scene) and its size as a multiple of
  /// that automatic size.
  void setGroundGrid(int linesPerSide, double extentScale);
  [[nodiscard]] QColor proxyWireColour() const {
    return m_wireColour;
  }
  [[nodiscard]] QColor proxySurfaceColour() const {
    return m_surfaceColour;
  }
  [[nodiscard]] QColor groundColour() const {
    return m_groundColour;
  }
  /// The plate behind the scene, for the Camera view: drawn through the solved camera's own focal length
  /// and lens centre (in plate pixels of `plate`), so the points and proxy geometry sit on it. A null
  /// image clears it. Shown only while the "Plate" button is on.
  void setBackground(const QImage& plate, double focalPx, double centreX, double centreY);
  /// Extra 3D line segments drawn in the scene (uncertainty ellipsoids); empty draws none.
  void setExtraLines(std::vector<std::pair<librecam::Vec3, librecam::Vec3>> lines) {
    m_extraLines = std::move(lines);
    update();
  }
  /// Tracks selected elsewhere (the track list, the plate): their points are highlighted here.
  void setSelectedTracks(const std::set<int>& ids);

  /// Screen position of a world point for the current view, for tests. Empty (-1e9) behind the eye.
  [[nodiscard]] QPointF project(const librecam::Vec3& world) const;
  [[nodiscard]] bool hasScene() const {
    return !m_scene.cameras.empty() || !m_scene.points.empty();
  }
  [[nodiscard]] QList<int> selectedTracks() const;

  enum class View { kFront, kBack, kLeft, kRight, kTop, kBottom, kCamera, kUser };
  void setView(View view);
  [[nodiscard]] View view() const noexcept {
    return m_viewName;
  }
  [[nodiscard]] bool orthographic() const noexcept {
    return m_ortho;
  }
  void setOrthographic(bool ortho);
  void frameAll();
  void framePath();
  void frameSelection();

 signals:
  /// The user changed the selection here (track ids of the selected points).
  void tracksSelected(QList<int> ids);
  /// The user asked to delete these tracks (Delete or X, or the menu). Nothing is deleted here.
  void deleteRequested(QList<int> ids);
  /// The user asked to switch these tracks off (weight 0): kept, but out of the next solve.
  void switchOffRequested(QList<int> ids);
  /// From the right-click menu: add proxy geometry ("box", "cone" or "locator") on the selected point.
  void addProxyRequested(QString kind);
  /// From the right-click menu: bring in proxy geometry from a file.
  void importProxyRequested();
  void flipUpRequested();
  void upFromCamerasRequested();

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;
  void contextMenuEvent(QContextMenuEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;
  bool event(QEvent* event) override;

 private:
  using Mat3 = Eigen::Matrix3d;
  void focusSceneSize();
  void fitTo(const std::vector<librecam::Vec3>& points);
  void orbit(double yaw, double pitch);
  void pan(double dx, double dy);
  void zoom(double factor);
  [[nodiscard]] double focalPx() const;
  [[nodiscard]] bool toScreen(const librecam::Vec3& world, QPointF& out) const;
  [[nodiscard]] QString viewLabel() const;
  void selectInBox(const QRect& box, Qt::KeyboardModifiers modifiers);
  void selectAt(const QPoint& at, Qt::KeyboardModifiers modifiers);
  void emitSelection();
  void layoutButtons();
  void addButton(const QString& text, const QString& tip, std::function<void()> action);

  librecam::SceneData m_scene;
  std::vector<std::pair<librecam::Vec3, librecam::Vec3>> m_extraLines;
  int m_frame = 0;
  std::set<int> m_selected;  ///< Indices of selected points.
  Mat3 m_rot = Mat3::Identity();  ///< Rows: screen right, screen down, away from the viewer.
  librecam::Vec3 m_target = librecam::Vec3::Zero();
  double m_dist = 3.0;     ///< From the eye to the target.
  double m_radius = 1.0;   ///< Half the size of the scene.
  bool m_ortho = false;
  bool m_autoOrtho = false;  ///< Orthographic only because a straight-on view was chosen.
  View m_viewName = View::kUser;
  QPoint m_last;
  QPoint m_press;
  bool m_dragging = false;
  bool m_boxing = false;
  QRect m_box;
  Qt::MouseButton m_dragButton = Qt::NoButton;
  std::vector<QToolButton*> m_buttons;
  QToolButton* m_orthoButton = nullptr;
  QImage m_background;
  double m_bgFocal = 0.0;
  double m_bgCx = 0.0;
  double m_bgCy = 0.0;
  bool m_showBackground = true;
  bool m_showGround = true;
  bool m_showProxies = true;
  ProxyStyle m_proxyStyle = ProxyStyle::kWire;
  QColor m_wireColour = QColor(240, 190, 70);
  QColor m_surfaceColour = QColor(90, 160, 230);
  QColor m_groundColour = QColor(140, 150, 175, 90);
  int m_groundLines = 0;
  double m_groundExtent = 1.0;
  librecam::Vec3 m_up = -librecam::Vec3::UnitY();  ///< Which way is up in the picture (from the scene)
  void drawProxies(QPainter& painter);
  [[nodiscard]] double viewDepth(const librecam::Vec3& world) const;
  /// True while the plate is the backdrop and the view matches the plate's camera.
  [[nodiscard]] bool throughPlate() const;
  [[nodiscard]] double plateScale() const;  ///< Widget pixels per plate pixel when the plate is fitted.
  int m_buttonsBottom = 24;  ///< Where the button rows end, so the label sits below them.
};

}  // namespace LibreCam
