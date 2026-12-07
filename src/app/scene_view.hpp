#pragma once

#include <QList>
#include <QPoint>
#include <QRect>
#include <QColor>
#include <QImage>
#include <QPolygonF>
#include <QAction>
#include <QWidget>
#include <Eigen/Dense>
#include <functional>
#include <optional>
#include <set>
#include <vector>

#include "group_outline.hpp"
#include "session/session.hpp"
#include "view3d/manipulator.hpp"

class QPainter;
class QToolButton;

class QSpinBox;

namespace LibreCam {

// The solved scene in 3D, navigated like a 3D package's viewport. A plain painter view: it needs no GPU.
// The mouse follows one of three common schemes (right-click > Mouse controls; Maya-style by default):
//
//   Maya     Alt+left orbit   Alt+middle (or middle) pan   Alt+right dolly   wheel dolly   F frame   A frame all
//   Nuke     Alt+right or Ctrl+left orbit   middle or Alt+left pan   Alt+middle dolly   wheel zoom   F frame
//   Blender  middle (or Alt+left) orbit   Shift+middle pan   Ctrl+middle dolly   wheel zoom   A select all
//
//   Every scheme: 1 / 3 / 7 front / right / top (Ctrl: back / left / bottom), 0 camera, 5 perspective / ortho,
//   Home frame everything, . or F frame the selection, left click / drag a box selects (Shift adds, Ctrl removes),
//   Delete / X asks to delete the selected points' tracks.
//
// In the Camera view the eye stays on the solved camera: pan and zoom move the picture (the plate and everything
// drawn on it together), like a viewer's 2D pan and zoom; orbiting leaves the camera. F or Home fits it again.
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
  /// `focalPxY` is the vertical focal length when the pixels are not square (0: the same as `focalPx`).
  void setBackground(const QImage& plate, double focalPx, double centreX, double centreY, double focalPxY = 0.0);
  /// For a plate shown as shot (with its lens distortion): where a pinhole position of the shown plate lands on it
  /// (shown-plate pixel-index units in and out). Set, the Camera view draws points, lines and proxies through it,
  /// bending straight lines as the lens does, so the overlay sits on the untouched plate. Empty: a pinhole overlay
  /// (no lens, or the plate behind is undistorted).
  using PixelDistortion = std::function<bool(double x, double y, double& distorted_x, double& distorted_y)>;
  void setPlateDistortion(PixelDistortion distortion);
  /// Where the camera's own frame (the plate) lies in the background, in its pixels (edges, not centres): set when
  /// the background is an undistorted plate with overscan, so the frame is drawn and what lies outside it (picture
  /// that is not in the plate's frame) is dimmed. Empty: the background is the frame.
  void setCameraFrame(const QRectF& frame) {
    m_cameraFrame = frame;
    update();
  }
  /// The plate's own edge taken through the lens, in the background's pixels: where the plate's real pixels end in
  /// the undistorted picture (curved). Drawn dashed beside the camera frame. Empty: not drawn.
  void setPlateOutline(const QPolygonF& outline) {
    m_plateOutline = outline;
    update();
  }
  /// The camera path (its line and the small cameras along it): shown or not.
  void setShowPath(bool show) {
    m_showPath = show;
    update();
  }
  /// Extra 3D line segments drawn in the scene (uncertainty ellipsoids); empty draws none.
  void setExtraLines(std::vector<std::pair<librecam::Vec3, librecam::Vec3>> lines) {
    m_extraLines = std::move(lines);
    update();
  }
  /// Tracks selected elsewhere (the track list, the plate): their points are highlighted here.
  void setSelectedTracks(const std::set<int>& ids);
  /// The "Point size" box in the bottom right corner (1 to 5, 1 as the points always were), shown on QC/Refine.
  void setPointSizeControlVisible(bool visible);
  [[nodiscard]] int pointSize() const noexcept {
    return m_pointSize;
  }
  /// What the size step draws points at: 1 is as they always were (100 %), 5 is 250 %, in even steps between.
  [[nodiscard]] double pointScale() const noexcept {
    return 1.0 + 0.375 * (m_pointSize - 1);
  }
  /// Groups of points (coplanar groups, as track ids) outlined with a dotted line in each group's colour, when shown.
  void setGroups(std::vector<std::vector<int>> groups, bool show, const GroupStyle& style = {}) {
    m_groups = std::move(groups);
    m_showGroups = show;
    m_groupStyle = style;
    update();
  }
  /// Tracks the point filter or a closed group leaves out: their points are not drawn.
  void setHiddenTracks(std::set<int> ids) {
    m_hiddenTracks = std::move(ids);
    update();
  }
  /// The proxy being edited (in the QC bar): drawn green and dashed. Empty: none.
  /// The transform manipulator on the selected proxy (Q off, W move, E rotate, R scale in the view). Nothing: off.
  void setManipMode(std::optional<librecam::ManipMode> mode);
  [[nodiscard]] std::optional<librecam::ManipMode> manipMode() const {
    return m_manipMode;
  }
  void setManipSpace(librecam::ManipSpace space);
  /// Snapping steps, and whether they apply (Ctrl held during a drag does the opposite).
  void setManipSnap(const librecam::ManipSnap& snap, bool on);
  /// What the handles sit on: the selected proxy's base, turn and size. Nothing hides them.
  void setManipTarget(std::optional<librecam::ManipState> state);
  void setSelectedProxy(const QString& name) {
    m_selectedProxy = name;
    update();
  }
  /// A track's 2D motion path in the background's pixels (edges, not centres), (frame, position) in frame order.
  struct PlatePath {
    int id = 0;
    bool chosen = false;
    std::vector<std::pair<int, QPointF>> points;
  };
  /// Motion paths drawn over the plate through the camera: up to the current frame blue, after it pink.
  void setPlatePaths(std::vector<PlatePath> paths) {
    m_platePaths = std::move(paths);
    update();
  }
  /// A toggle of the window's put in the view's own button row (after Plate, Ground, Proxies).
  void addViewToggle(QAction* action);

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

  /// Which 3D package's mouse controls the view copies. Kept in the settings.
  enum class Navigation { kMaya, kNuke, kBlender };
  void setNavigation(Navigation navigation);
  [[nodiscard]] Navigation navigation() const noexcept {
    return m_navigation;
  }
  /// In the Camera view, keep the selected points at the centre as the frame changes (any zoom).
  void setFollowSelected(bool follow);
  /// The Camera view's picture zoom (1: the plate fits) and its pan in widget pixels.
  [[nodiscard]] double cameraZoom() const noexcept {
    return m_camZoom;
  }
  void resetCameraZoom();
  /// Zooms the Camera view's picture by `factor` about a widget position (the plate and the scene together).
  void zoomCameraAbout(double factor, const QPointF& about);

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
  /// The view went into or out of the Camera view: what is drawn behind it may need to change.
  void cameraViewChanged(bool camera);
  /// A manipulator drag moved the target (`finished` on the release); the receiver applies it to the proxy.
  void manipulated(const librecam::ManipState& state, librecam::ManipMode mode, bool finished);
  /// The manipulator mode was changed from the view's keys: -1 off, else a ManipMode.
  void manipModeChanged(int mode);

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
  /// As toScreen, before the Camera view's picture zoom and pan.
  [[nodiscard]] bool toScreenUnzoomed(const librecam::Vec3& world, QPointF& out) const;
  /// A world position in the view's own frame (x right, y down, z away from the eye).
  [[nodiscard]] librecam::Vec3 toView(const librecam::Vec3& world) const;
  /// A view-frame position on the widget, before the picture zoom; false behind the near plane.
  [[nodiscard]] bool viewToScreen(const librecam::Vec3& p, QPointF& out) const;
  /// Nearest depth drawn: in the Camera view, just in front of the lens.
  [[nodiscard]] double nearDepth() const;
  /// A world segment on the widget, cut exactly at the near plane and at a margin around the widget, so a line
  /// that runs past the eye or far off the edge is drawn steadily instead of dropped or wrapped.
  [[nodiscard]] bool lineToScreen(const librecam::Vec3& a, const librecam::Vec3& b, QPointF& sa, QPointF& sb) const;
  /// A world segment drawn on the widget: straight, or through the lens (bent) when the overlay is redistorted.
  void drawLine3D(QPainter& painter, const librecam::Vec3& a, const librecam::Vec3& b) const;
  /// Both ends cut to the near plane (view frame); false when the whole segment is behind it.
  [[nodiscard]] bool clipToNear(librecam::Vec3& p, librecam::Vec3& q) const;
  [[nodiscard]] bool distorting() const;
  void setViewImpl(View view);
  PixelDistortion m_distort;
  QRectF m_cameraFrame;  ///< The plate's frame in the background's pixels; empty when they are the same
  std::set<int> m_hiddenTracks;
  int m_pointSize = 1;
  QSpinBox* m_pointSizeBox = nullptr;
  void placePointSizeBox();
  std::vector<std::vector<int>> m_groups;
  bool m_showGroups = false;
  GroupStyle m_groupStyle;  ///< How the group outlines are drawn.
  QString m_selectedProxy;
  std::vector<PlatePath> m_platePaths;
  QPolygonF m_plateOutline;  ///< The plate's edge through the lens, in the background's pixels
  bool m_showPath = true;
  /// Widget position of a picture position under the Camera view's zoom and pan (unchanged in other views).
  [[nodiscard]] QPointF zoomed(const QPointF& unzoomed) const;
  void updateFollow();
  enum class Drag { kNone, kSelect, kMaybeOrbit, kOrbit, kPan, kDolly, kManip };
  [[nodiscard]] Drag dragFor(Qt::MouseButton button, Qt::KeyboardModifiers modifiers) const;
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
  Drag m_drag = Drag::kNone;
  bool m_noMenu = false;  ///< A right-button drag navigated: no menu on its release
  Navigation m_navigation = Navigation::kMaya;
  double m_camZoom = 1.0;
  QPointF m_camPan;
  bool m_follow = false;
  std::vector<QToolButton*> m_buttons;
  QToolButton* m_orthoButton = nullptr;
  QImage m_background;
  double m_bgFocal = 0.0;
  double m_bgFocalY = 0.0;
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
  librecam::Vec3 m_up = librecam::Vec3::UnitZ();  ///< Which way is up in the picture (from the scene)
  void drawProxies(QPainter& painter);
  void drawManipulator(QPainter& painter);
  [[nodiscard]] librecam::ManipView manipView() const;
  [[nodiscard]] double manipLength() const;
  std::optional<librecam::ManipMode> m_manipMode;
  librecam::ManipSpace m_manipSpace = librecam::ManipSpace::kWorld;
  librecam::ManipSnap m_manipSnap{.move = 0.1, .degrees = 15.0, .scale = 0.1};
  bool m_manipSnapOn = false;
  std::optional<librecam::ManipState> m_manipTarget;
  librecam::ManipState m_manipStart;
  librecam::ManipHandle m_manipHandle = librecam::ManipHandle::kNone;
  librecam::ManipHandle m_manipHover = librecam::ManipHandle::kNone;
  /// A faint grid across the whole view in the straight-on views (front, side, top...), so the world reads
  /// when the ground is seen edge-on. Drawn on whole pixels, so it holds still.
  void drawViewGrid(QPainter& painter);
  bool m_showViewGrid = true;
  [[nodiscard]] double viewDepth(const librecam::Vec3& world) const;
  /// True while the plate is the backdrop and the view matches the plate's camera.
  [[nodiscard]] bool throughPlate() const;
  [[nodiscard]] double plateScale() const;  ///< Widget pixels per plate pixel when the plate is fitted.
  int m_buttonsBottom = 24;  ///< Where the button rows end, so the label sits below them.
};

}  // namespace LibreCam
