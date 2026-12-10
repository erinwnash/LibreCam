#include "scene_view.hpp"

#include "group_outline.hpp"

#include <map>

#include "librecam/proxy_shapes.hpp"

#include <QAction>
#include <QActionGroup>
#include <QContextMenuEvent>
#include <QKeyEvent>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QResizeEvent>
#include <QSettings>
#include <QSpinBox>
#include <QToolButton>
#include <QWheelEvent>
#include <algorithm>
#include <array>
#include <cmath>

namespace LibreCam {

namespace {

constexpr double kHalfFov = 0.4363323129985824;  // 25 degrees

librecam::Vec3 world_up() {
  return {0.0, -1.0, 0.0};  // the camera convention: image y points down
}

}  // namespace

SceneView::SceneView(QWidget* parent) : QWidget(parent) {
  setMinimumSize(240, 200);
  setFocusPolicy(Qt::StrongFocus);
  // How big the 3D points are drawn: 1 as they always were, up to 5 times that. Kept in the settings.
  m_pointSize = std::clamp(QSettings().value("view3d/pointSize", 1).toInt(), 1, 5);
  m_pointSizeBox = new QSpinBox(this);
  m_pointSizeBox->setRange(1, 5);
  m_pointSizeBox->setValue(m_pointSize);
  m_pointSizeBox->setPrefix(tr("Point size "));
  m_pointSizeBox->setToolTip(tr("How big the 3D points are drawn: 1 as they always were, each step a little bigger, "
                                "5 two and a half times the size"));
  m_pointSizeBox->setFocusPolicy(Qt::ClickFocus);
  m_pointSizeBox->setVisible(false);
  connect(m_pointSizeBox, &QSpinBox::valueChanged, this, [this](int v) {
    m_pointSize = v;
    QSettings().setValue("view3d/pointSize", v);
    update();
  });
  addButton(tr("Front"), tr("Front view (numpad 1)"), [this] { setView(View::kFront); });
  addButton(tr("Back"), tr("Back view (Ctrl numpad 1)"), [this] { setView(View::kBack); });
  addButton(tr("Left"), tr("Left view (Ctrl numpad 3)"), [this] { setView(View::kLeft); });
  addButton(tr("Right"), tr("Right view (numpad 3)"), [this] { setView(View::kRight); });
  addButton(tr("Top"), tr("Top view (numpad 7)"), [this] { setView(View::kTop); });
  addButton(tr("Bottom"), tr("Bottom view (Ctrl numpad 7)"), [this] { setView(View::kBottom); });
  addButton(tr("Camera"), tr("Look through the camera at the current frame, the plate fitted (0)"), [this] {
    resetCameraZoom();
    setView(View::kCamera);
  });
  addButton(tr("Path"), tr("Frame the whole camera path"), [this] { framePath(); });
  addButton(tr("All"), tr("Frame everything (Home; in the Camera view, fit the plate)"), [this] {
    if (m_viewName == View::kCamera) {
      resetCameraZoom();
    } else {
      frameAll();
    }
  });
  addButton(tr("Ortho"), tr("Switch between perspective and orthographic (numpad 5)"),
            [this] { setOrthographic(!m_ortho); });
  m_orthoButton = m_buttons.back();
  m_orthoButton->setCheckable(true);
  const auto toggle = [this](const QString& text, const QString& tip, bool* flag) {
    addButton(text, tip, [this, flag] {
      *flag = !*flag;
      update();
    });
    m_buttons.back()->setCheckable(true);
    m_buttons.back()->setChecked(*flag);
  };
  toggle(tr("Plate"), tr("Show the plate behind the points, through the solved camera (Camera view)"), &m_showBackground);
  toggle(tr("Ground"), tr("Show the ground plane (the plane up stands on)"), &m_showGround);
  toggle(tr("Proxies"), tr("Show the proxy geometry"), &m_showProxies);
  // A pleasant start: three-quarter view from above and the side.
  orbit(0.6, 0.4);
  m_viewName = View::kUser;
  const int nav = QSettings().value("view3d/navigation", 0).toInt();
  m_navigation = nav == 1 ? Navigation::kNuke : nav == 2 ? Navigation::kBlender : Navigation::kMaya;
}

void SceneView::setNavigation(Navigation navigation) {
  m_navigation = navigation;
  QSettings().setValue("view3d/navigation", static_cast<int>(navigation));
}

void SceneView::setFollowSelected(bool follow) {
  m_follow = follow;
  update();
}

void SceneView::resetCameraZoom() {
  m_camZoom = 1.0;
  m_camPan = QPointF();
  update();
}

void SceneView::zoomCameraAbout(double factor, const QPointF& about) {
  const double next = std::clamp(m_camZoom * factor, 0.1, 64.0);
  const double f = next / m_camZoom;
  const QPointF centre(width() / 2.0, height() / 2.0);
  // The picture position under `about` stays there.
  m_camPan = about - centre - f * (about - centre - m_camPan);
  m_camZoom = next;
  update();
}

QPointF SceneView::zoomed(const QPointF& unzoomed) const {
  if (m_viewName != View::kCamera) {
    return unzoomed;
  }
  const QPointF centre(width() / 2.0, height() / 2.0);
  return centre + m_camZoom * (unzoomed - centre) + m_camPan;
}

void SceneView::updateFollow() {
  if (!m_follow || m_viewName != View::kCamera || m_selected.empty()) {
    return;
  }
  QPointF sum;
  int n = 0;
  QPointF s;
  for (const int i : m_selected) {
    if (static_cast<std::size_t>(i) < m_scene.points.size() &&
        toScreenUnzoomed(m_scene.points[static_cast<std::size_t>(i)], s)) {
      sum += s;
      ++n;
    }
  }
  if (n == 0) {
    return;
  }
  const QPointF centre(width() / 2.0, height() / 2.0);
  m_camPan = -m_camZoom * (sum / n - centre);  // the selection's middle at the centre of the view
}

SceneView::Drag SceneView::dragFor(Qt::MouseButton button, Qt::KeyboardModifiers modifiers) const {
  const bool alt = (modifiers & Qt::AltModifier) != 0;
  const bool shift = (modifiers & Qt::ShiftModifier) != 0;
  const bool ctrl = (modifiers & Qt::ControlModifier) != 0;
  switch (m_navigation) {
    case Navigation::kMaya:
      if (alt) {
        return button == Qt::LeftButton     ? Drag::kOrbit
               : button == Qt::MiddleButton ? Drag::kPan
               : button == Qt::RightButton  ? Drag::kDolly
                                            : Drag::kNone;
      }
      return button == Qt::LeftButton ? Drag::kSelect : button == Qt::MiddleButton ? Drag::kPan : Drag::kNone;
    case Navigation::kNuke:
      if (alt) {
        return button == Qt::LeftButton     ? Drag::kPan
               : button == Qt::MiddleButton ? Drag::kDolly
               : button == Qt::RightButton  ? Drag::kOrbit
                                            : Drag::kNone;
      }
      if (button == Qt::LeftButton) {
        return ctrl && !shift ? Drag::kMaybeOrbit : Drag::kSelect;  // a Ctrl click still takes points out
      }
      return button == Qt::MiddleButton ? Drag::kPan : Drag::kNone;
    case Navigation::kBlender:
      if (button == Qt::MiddleButton) {
        return shift ? Drag::kPan : ctrl ? Drag::kDolly : Drag::kOrbit;
      }
      if (button == Qt::LeftButton) {
        return alt ? Drag::kOrbit : Drag::kSelect;  // Alt+left: the three-button emulation
      }
      return Drag::kNone;
  }
  return Drag::kNone;
}

void SceneView::addButton(const QString& text, const QString& tip, std::function<void()> action) {
  auto* button = new QToolButton(this);
  button->setText(text);
  button->setToolTip(tip);
  button->setAutoRaise(true);
  button->setFocusPolicy(Qt::NoFocus);
  QFont font = button->font();
  font.setPointSizeF(std::max(7.0, font.pointSizeF() - 1.0));
  button->setFont(font);
  connect(button, &QToolButton::clicked, this, [action = std::move(action)] { action(); });
  m_buttons.push_back(button);
}

void SceneView::addViewToggle(QAction* action) {
  auto* button = new QToolButton(this);
  button->setDefaultAction(action);
  button->setAutoRaise(true);
  button->setFocusPolicy(Qt::NoFocus);
  QFont font = button->font();
  font.setPointSizeF(std::max(7.0, font.pointSizeF() - 1.0));
  button->setFont(font);
  m_buttons.push_back(button);
  layoutButtons();
  button->show();
}

void SceneView::layoutButtons() {
  int x = 4;
  int y = 4;
  for (QToolButton* b : m_buttons) {
    const QSize size = b->sizeHint();
    if (x + size.width() > width() - 4 && x > 4) {
      x = 4;
      y += size.height() + 2;
    }
    b->setGeometry(x, y, size.width(), size.height());
    x += size.width() + 2;
    m_buttonsBottom = y + size.height();
  }
}

void SceneView::resizeEvent(QResizeEvent* event) {
  QWidget::resizeEvent(event);
  layoutButtons();
  placePointSizeBox();
}

void SceneView::placePointSizeBox() {
  if (m_pointSizeBox == nullptr) {
    return;
  }
  m_pointSizeBox->adjustSize();
  const QSize s = m_pointSizeBox->sizeHint();
  m_pointSizeBox->setGeometry(width() - s.width() - 8, height() - s.height() - 8, s.width(), s.height());
  m_pointSizeBox->raise();
}

void SceneView::setPointSizeControlVisible(bool visible) {
  if (m_pointSizeBox != nullptr) {
    m_pointSizeBox->setVisible(visible);
    placePointSizeBox();
  }
}

void SceneView::setScene(librecam::SceneData scene) {
  const bool first = !hasScene();  // a view the user has set up is kept while the scene is refreshed
  m_scene = std::move(scene);
  if (m_scene.up.norm() > 0.5) {
    m_up = m_scene.up.normalized();
  }
  m_selected.clear();
  focusSceneSize();
  if (m_viewName == View::kCamera) {
    setView(View::kCamera);
  } else if (first) {
    frameAll();
  }
  update();
}

void SceneView::setCurrentFrame(int frame) {
  m_frame = frame;
  if (m_viewName == View::kCamera) {
    setView(View::kCamera);  // follow the camera along its path
  }
  update();
}

void SceneView::setSelectedTracks(const std::set<int>& ids) {
  m_selected.clear();
  for (std::size_t i = 0; i < m_scene.point_track.size(); ++i) {
    if (ids.count(m_scene.point_track[i]) != 0) {
      m_selected.insert(static_cast<int>(i));
    }
  }
  update();
}

QList<int> SceneView::selectedTracks() const {
  std::set<int> ids;
  for (const int i : m_selected) {
    if (static_cast<std::size_t>(i) < m_scene.point_track.size()) {
      ids.insert(m_scene.point_track[static_cast<std::size_t>(i)]);
    }
  }
  return QList<int>(ids.begin(), ids.end());
}

void SceneView::focusSceneSize() {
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
  m_radius = lo.x() > hi.x() ? 1.0 : std::max(0.5 * (hi - lo).norm(), 1e-9);
}

void SceneView::fitTo(const std::vector<librecam::Vec3>& points) {
  if (points.empty()) {
    m_target = librecam::Vec3::Zero();
    m_dist = 2.4 * m_radius;
    return;
  }
  librecam::Vec3 lo = librecam::Vec3::Constant(1e300);
  librecam::Vec3 hi = librecam::Vec3::Constant(-1e300);
  for (const librecam::Vec3& p : points) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  }
  m_target = 0.5 * (lo + hi);
  m_dist = 2.4 * std::max(0.5 * (hi - lo).norm(), 1e-6 * m_radius);
}

void SceneView::frameAll() {
  std::vector<librecam::Vec3> all;
  for (const auto& c : m_scene.cameras) {
    all.push_back(c.centre);
  }
  all.insert(all.end(), m_scene.points.begin(), m_scene.points.end());
  fitTo(all);
  update();
}

void SceneView::framePath() {
  std::vector<librecam::Vec3> path;
  for (const auto& c : m_scene.cameras) {
    path.push_back(c.centre);
  }
  fitTo(path);
  update();
}

void SceneView::frameSelection() {
  std::vector<librecam::Vec3> chosen;
  for (const int i : m_selected) {
    chosen.push_back(m_scene.points[static_cast<std::size_t>(i)]);
  }
  if (chosen.empty()) {
    frameAll();
    return;
  }
  fitTo(chosen);
  update();
}

void SceneView::setOrthographic(bool ortho) {
  m_ortho = ortho;
  m_autoOrtho = false;
  if (m_orthoButton != nullptr) {
    m_orthoButton->setChecked(ortho);
  }
  update();
}

void SceneView::setView(View view) {
  const bool was_camera = m_viewName == View::kCamera;
  setViewImpl(view);
  if (was_camera != (m_viewName == View::kCamera)) {
    emit cameraViewChanged(m_viewName == View::kCamera);
  }
}

void SceneView::setPlateDistortion(PixelDistortion distortion) {
  m_distort = std::move(distortion);
  update();
}

bool SceneView::distorting() const {
  return static_cast<bool>(m_distort) && m_viewName == View::kCamera && throughPlate() && !m_ortho;
}

void SceneView::setViewImpl(View view) {
  m_viewName = view;
  Mat3 r = Mat3::Identity();
  // Rows: screen right, screen down, away from the viewer. The world's up is -y, forward is +z.
  switch (view) {
    case View::kFront:
      break;
    case View::kBack:
      r << -1, 0, 0, 0, 1, 0, 0, 0, -1;
      break;
    case View::kRight:
      r << 0, 0, 1, 0, 1, 0, -1, 0, 0;
      break;
    case View::kLeft:
      r << 0, 0, -1, 0, 1, 0, 1, 0, 0;
      break;
    case View::kTop:
      r << 1, 0, 0, 0, 0, -1, 0, 1, 0;
      break;
    case View::kBottom:
      r << 1, 0, 0, 0, 0, 1, 0, -1, 0;
      break;
    case View::kCamera: {
      const librecam::SceneData::Camera* chosen = nullptr;
      for (const auto& cam : m_scene.cameras) {
        if (chosen == nullptr || std::abs(cam.frame - m_frame) < std::abs(chosen->frame - m_frame)) {
          chosen = &cam;
        }
      }
      if (chosen == nullptr) {
        m_viewName = View::kUser;
        return;
      }
      const librecam::Vec3 z = chosen->forward.normalized();
      const librecam::Vec3 y = -chosen->up.normalized();
      const librecam::Vec3 x = y.cross(z).normalized();
      r.row(0) = x.transpose();
      r.row(1) = z.cross(x).transpose();
      r.row(2) = z.transpose();
      m_rot = r;
      m_ortho = false;
      m_autoOrtho = false;
      m_target = chosen->centre + z * m_dist;  // the eye sits on the camera
      if (m_orthoButton != nullptr) {
        m_orthoButton->setChecked(false);
      }
      update();
      return;
    }
    case View::kUser:
      return;
  }
  m_rot = r;
  m_ortho = true;  // a straight-on view is drawn without perspective, until it is orbited
  m_autoOrtho = true;
  if (m_orthoButton != nullptr) {
    m_orthoButton->setChecked(true);
  }
  update();
}

void SceneView::orbit(double yaw, double pitch) {
  if (m_autoOrtho) {
    m_ortho = false;
    m_autoOrtho = false;
    if (m_orthoButton != nullptr) {
      m_orthoButton->setChecked(false);
    }
  }
  // Turntable: yaw about the world's up axis, pitch about the screen's horizontal axis.
  const Eigen::AngleAxisd turn(-yaw, m_up);
  const Eigen::AngleAxisd tilt(pitch, librecam::Vec3::UnitX());
  m_rot = tilt.toRotationMatrix() * m_rot * turn.toRotationMatrix();
  const bool was_camera = m_viewName == View::kCamera;
  m_viewName = View::kUser;
  if (was_camera) {
    emit cameraViewChanged(false);
  }
}

double SceneView::plateScale() const {
  if (m_background.isNull()) {
    return 1.0;
  }
  return std::min(static_cast<double>(width()) / m_background.width(),
                  static_cast<double>(height()) / m_background.height());
}

bool SceneView::throughPlate() const {
  return m_viewName == View::kCamera && !m_background.isNull() && m_bgFocal > 0.0;
}

void SceneView::setProxyStyle(ProxyStyle style) {
  m_proxyStyle = style;
  update();
}

void SceneView::setProxyColours(const QColor& wire, const QColor& surface) {
  m_wireColour = wire;
  m_surfaceColour = surface;
  update();
}

void SceneView::setGroundColour(const QColor& lines) {
  m_groundColour = lines;
  update();
}

void SceneView::setGroundGrid(int linesPerSide, double extentScale) {
  m_groundLines = std::max(0, linesPerSide);
  m_groundExtent = std::clamp(extentScale, 0.05, 100.0);
  update();
}

double SceneView::viewDepth(const librecam::Vec3& world) const {
  const librecam::Vec3 eye = m_target - m_rot.transpose() * librecam::Vec3(0.0, 0.0, m_dist);
  return (m_rot * (world - eye)).z();
}

void SceneView::setBackground(const QImage& plate, double focalPx, double centreX, double centreY, double focalPxY) {
  m_background = plate;
  m_bgFocal = focalPx;
  m_bgFocalY = focalPxY > 0.0 ? focalPxY : focalPx;
  m_bgCx = centreX;
  m_bgCy = centreY;
  update();
}

double SceneView::focalPx() const {
  if (throughPlate()) {
    return m_bgFocal * plateScale();  // the plate's own field of view, so what is drawn lies on it
  }
  return 0.5 * std::min(width(), height()) / std::tan(kHalfFov);
}

void SceneView::pan(double dx, double dy) {
  if (m_viewName == View::kCamera) {
    m_camPan += QPointF(dx, dy);  // the eye stays on the camera: the picture moves
    return;
  }
  const double per_pixel = m_dist / focalPx();
  m_target -= m_rot.transpose() * librecam::Vec3(dx * per_pixel, dy * per_pixel, 0.0);
}

void SceneView::zoom(double factor) {
  m_dist = std::clamp(m_dist * factor, 1e-6 * m_radius, 1e3 * m_radius);
}

bool SceneView::toScreen(const librecam::Vec3& world, QPointF& out) const {
  if (!toScreenUnzoomed(world, out)) {
    return false;
  }
  out = zoomed(out);
  return true;
}

bool SceneView::toScreenUnzoomed(const librecam::Vec3& world, QPointF& out) const {
  return viewToScreen(toView(world), out);
}

librecam::Vec3 SceneView::toView(const librecam::Vec3& world) const {
  const librecam::Vec3 eye = m_target - m_rot.transpose() * librecam::Vec3(0.0, 0.0, m_dist);
  return m_rot * (world - eye);
}

double SceneView::nearDepth() const {
  // Through the camera everything in front of the lens is drawn (a fixed share of the orbit distance cut the
  // ground near the camera, and the cut moved as the camera did).
  return m_viewName == View::kCamera ? 1e-4 * m_radius : 0.02 * m_dist;
}

bool SceneView::viewToScreen(const librecam::Vec3& p, QPointF& out) const {
  const double f = focalPx();
  // Squeezed pixels: the plate's own vertical focal length, so what is drawn lies on it top to bottom too.
  const double fy = throughPlate() && m_bgFocalY > 0.0 ? m_bgFocalY * plateScale() : f;
  double sx = 0.0;
  double sy = 0.0;
  if (m_ortho) {
    sx = f / m_dist;
    sy = fy / m_dist;
  } else {
    if (p.z() < nearDepth() * (1.0 - 1e-9)) {
      return false;  // behind the eye
    }
    sx = f / p.z();
    sy = fy / p.z();
  }
  if (distorting()) {
    // Through the lens: the pinhole position on the shown plate, moved where the lens puts it, then onto the widget.
    const double u = m_bgCx + m_bgFocal * p.x() / p.z();
    const double v = m_bgCy + (m_bgFocalY > 0.0 ? m_bgFocalY : m_bgFocal) * p.y() / p.z();
    double du = 0.0;
    double dv = 0.0;
    if (!m_distort(u, v, du, dv) || !std::isfinite(du) || !std::isfinite(dv)) {
      return false;
    }
    const double k = plateScale();
    const double left = (width() - m_background.width() * k) / 2.0;
    const double top = (height() - m_background.height() * k) / 2.0;
    out = QPointF(left + (du + 0.5) * k, top + (dv + 0.5) * k);
    return true;
  }
  QPointF origin(width() / 2.0, height() / 2.0);
  if (throughPlate()) {
    // The lens centre is in pixel-index units (pixel i covers i - 0.5 .. i + 0.5); the drawn plate's edge is at -0.5.
    const double k = plateScale();
    origin += QPointF((m_bgCx + 0.5 - 0.5 * m_background.width()) * k, (m_bgCy + 0.5 - 0.5 * m_background.height()) * k);
  }
  out = QPointF(origin.x() + sx * p.x(), origin.y() + sy * p.y());
  return true;
}

bool SceneView::clipToNear(librecam::Vec3& p, librecam::Vec3& q) const {
  if (m_ortho) {
    return true;
  }
  const double n = nearDepth();
  if (p.z() < n && q.z() < n) {
    return false;
  }
  if (p.z() < n) {
    p = p + (q - p) * ((n - p.z()) / (q.z() - p.z()));
  } else if (q.z() < n) {
    q = q + (p - q) * ((n - q.z()) / (p.z() - q.z()));
  }
  return true;
}

void SceneView::drawLine3D(QPainter& painter, const librecam::Vec3& a, const librecam::Vec3& b) const {
  if (!distorting()) {
    QPointF s0;
    QPointF s1;
    if (lineToScreen(a, b, s0, s1)) {
      painter.drawLine(s0, s1);
    }
    return;
  }
  // Through the lens a straight line bends: drawn as a polyline of points along it, each through the lens.
  librecam::Vec3 p = toView(a);
  librecam::Vec3 q = toView(b);
  if (!clipToNear(p, q)) {
    return;
  }
  constexpr int kPieces = 32;
  QPointF last;
  bool have = false;
  const double margin = 4.0 * std::max(width(), height());
  for (int i = 0; i <= kPieces; ++i) {
    QPointF here;
    const bool ok = viewToScreen(p + (q - p) * (static_cast<double>(i) / kPieces), here) &&
                    std::abs(here.x()) < margin && std::abs(here.y()) < margin;
    if (ok) {
      here = zoomed(here);
      if (have) {
        painter.drawLine(last, here);
      }
    }
    last = here;
    have = ok;
  }
}

bool SceneView::lineToScreen(const librecam::Vec3& a, const librecam::Vec3& b, QPointF& sa, QPointF& sb) const {
  librecam::Vec3 p = toView(a);
  librecam::Vec3 q = toView(b);
  if (!clipToNear(p, q)) {
    return false;
  }
  if (!viewToScreen(p, sa) || !viewToScreen(q, sb)) {
    return false;
  }
  sa = zoomed(sa);
  sb = zoomed(sb);
  // Liang-Barsky against the widget and a wide margin: very long screen lines (near the lens) lose precision
  // in the painter, so they are cut to what can be seen first.
  const double margin = 2.0 * std::max(width(), height());
  const double lo_x = -margin;
  const double hi_x = width() + margin;
  const double lo_y = -margin;
  const double hi_y = height() + margin;
  const double dx = sb.x() - sa.x();
  const double dy = sb.y() - sa.y();
  double t0 = 0.0;
  double t1 = 1.0;
  const auto clip = [&](double denom, double num) {
    if (denom == 0.0) {
      return num >= 0.0;
    }
    const double t = num / denom;
    if (denom > 0.0) {
      t1 = std::min(t1, t);
    } else {
      t0 = std::max(t0, t);
    }
    return t0 <= t1;
  };
  if (!clip(-dx, sa.x() - lo_x) || !clip(dx, hi_x - sa.x()) || !clip(-dy, sa.y() - lo_y) || !clip(dy, hi_y - sa.y())) {
    return false;
  }
  const QPointF start = sa;
  sa = start + QPointF(dx * t0, dy * t0);
  sb = start + QPointF(dx * t1, dy * t1);
  return true;
}

QPointF SceneView::project(const librecam::Vec3& world) const {
  QPointF out;
  if (!toScreen(world, out)) {
    return {-1e9, -1e9};
  }
  return out;
}

QString SceneView::viewLabel() const {
  QString name;
  switch (m_viewName) {
    case View::kFront: name = tr("Front"); break;
    case View::kBack: name = tr("Back"); break;
    case View::kLeft: name = tr("Left"); break;
    case View::kRight: name = tr("Right"); break;
    case View::kTop: name = tr("Top"); break;
    case View::kBottom: name = tr("Bottom"); break;
    case View::kCamera:
      name = tr("Camera, frame %1").arg(m_frame);
      if (std::abs(m_camZoom - 1.0) > 1e-6) {
        name += tr("  %1%").arg(m_camZoom * 100.0, 0, 'f', 0);
      }
      if (m_follow && !m_selected.empty()) {
        name += tr("  following");
      }
      break;
    case View::kUser: name = tr("User"); break;
  }
  return name + (m_ortho ? tr("  Orthographic") : tr("  Perspective"));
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
  updateFollow();
  QPointF a;
  QPointF b;

  // The plate, behind everything, when looking through the camera and asked to.
  if (m_showBackground && throughPlate()) {
    const double k = plateScale();
    // Zoomed and panned with everything else drawn through the camera; filtered, so a fractional position or scale
    // does not make it crawl under lines drawn at sub-pixel positions.
    painter.setRenderHint(QPainter::SmoothPixmapTransform);
    const QPointF topLeft =
        zoomed(QPointF((width() - m_background.width() * k) / 2.0, (height() - m_background.height() * k) / 2.0));
    const QRectF where(topLeft, QSizeF(m_background.width() * k * m_camZoom, m_background.height() * k * m_camZoom));
    painter.setOpacity(0.75);
    painter.drawImage(where, m_background);
    painter.setOpacity(1.0);
    if (!m_cameraFrame.isEmpty()) {
      // The camera's frame (what a render at the plate's format covers) and, dashed, where the plate's own pixels
      // end once the lens is taken out. Between them is the overscan the redistort reads.
      const double s = k * m_camZoom;
      const QRectF frame(topLeft + m_cameraFrame.topLeft() * s, m_cameraFrame.size() * s);
      if (m_plateOutline.size() > 2) {
        QPolygonF edge;
        edge.reserve(m_plateOutline.size());
        for (const QPointF& p : m_plateOutline) {
          edge << topLeft + p * s;
        }
        painter.save();
        QPen dashed(QColor(90, 200, 255), 1.25, Qt::DashLine);
        dashed.setCosmetic(true);
        painter.setPen(dashed);
        painter.setBrush(Qt::NoBrush);
        painter.drawPolygon(edge);
        painter.setPen(QColor(90, 200, 255));
        painter.drawText(edge.boundingRect().bottomLeft() + QPointF(4.0, 14.0), tr("plate edge (through the lens)"));
        painter.restore();
      }
      painter.save();
      painter.setRenderHint(QPainter::Antialiasing, false);
      QPen pen(QColor(255, 196, 64), 1.5);
      pen.setCosmetic(true);
      painter.setPen(pen);
      painter.setBrush(Qt::NoBrush);
      painter.drawRect(frame);
      painter.setPen(QColor(255, 196, 64));
      painter.drawText(frame.topLeft() + QPointF(4.0, -4.0), tr("camera frame"));
      painter.restore();
    }
  }
  if (m_showViewGrid && m_ortho && m_viewName != View::kUser && m_viewName != View::kCamera) {
    drawViewGrid(painter);
  }
  // The ground plane: a grid on y = 0, over a few units of the scene.
  if (m_showGround) {
    const double extent = 1.6 * m_radius * m_groundExtent;
    const double automatic = std::pow(10.0, std::floor(std::log10(std::max(m_radius, 1e-6) / 2.0)));
    const int half = m_groundLines > 0 ? std::clamp(m_groundLines, 1, 200)
                                       : std::clamp(static_cast<int>(std::ceil(extent / automatic)), 2, 20);
    const double step = m_groundLines > 0 ? extent / half : extent / half;
    painter.setPen(QPen(m_groundColour, 1.0));
    // Each line cut exactly where it passes the eye (a straight line stays straight through a pinhole), so the grid
    // holds still under the camera instead of losing pieces as it moves.
    const auto grid_line = [&](const librecam::Vec3& from, const librecam::Vec3& to) { drawLine3D(painter, from, to); };
    // The ground is the plane through the origin that up stands on (y = 0 when up is +Y).
    librecam::Vec3 e1 = librecam::Vec3::UnitX();
    librecam::Vec3 e2 = librecam::Vec3::UnitZ();
    if (std::abs(m_up.y()) < 0.999999) {
      const librecam::Vec3 side = librecam::Vec3::UnitY().cross(m_up).normalized();
      e1 = side;
      e2 = m_up.cross(side).normalized();
    } else if (m_up.y() < 0.0) {
      e2 = -e2;
    }
    for (int i = -half; i <= half; ++i) {
      grid_line(e1 * (i * step) - e2 * (half * step), e1 * (i * step) + e2 * (half * step));
      grid_line(-e1 * (half * step) + e2 * (i * step), e1 * (half * step) + e2 * (i * step));
    }
  }

  // Coplanar groups: a subtle dotted outline round each group's solved points, behind them.
  if (m_showGroups && !m_groups.empty()) {
    std::map<int, QPointF> where;
    for (std::size_t i = 0; i < m_scene.points.size() && i < m_scene.point_track.size(); ++i) {
      QPointF s;
      if (m_hiddenTracks.count(m_scene.point_track[i]) == 0 && toScreen(m_scene.points[i], s)) {
        where[m_scene.point_track[i]] = s;
      }
    }
    std::vector<std::vector<QPointF>> outlines(m_groups.size());
    for (std::size_t g = 0; g < m_groups.size(); ++g) {
      for (const int id : m_groups[g]) {
        if (const auto it = where.find(id); it != where.end()) {
          outlines[g].push_back(it->second);
        }
      }
    }
    drawGroupOutlines(painter, outlines, 10.0, m_groupStyle);
  }
  for (std::size_t i = 0; i < m_scene.points.size(); ++i) {
    if (i < m_scene.point_track.size() && m_hiddenTracks.count(m_scene.point_track[i]) != 0) {
      continue;  // left out by the point filter or a closed group
    }
    if (!toScreen(m_scene.points[i], a)) {
      continue;
    }
    const bool chosen = m_selected.count(static_cast<int>(i)) != 0;
    const bool bad = i < m_scene.point_bad.size() && m_scene.point_bad[i];
    painter.setPen(QPen(chosen ? QColor(255, 160, 40) : bad ? QColor(230, 80, 80) : QColor(90, 200, 130),
                        (chosen ? 5.0 : 3.0) * pointScale(), Qt::SolidLine, Qt::RoundCap));
    painter.drawPoint(a);
  }

  // Motion paths through the camera: where each track has been (blue) and is going (pink), a dot per frame.
  if (throughPlate() && !m_platePaths.empty()) {
    const double k = plateScale();
    const QPointF topLeft =
        zoomed(QPointF((width() - m_background.width() * k) / 2.0, (height() - m_background.height() * k) / 2.0));
    const double s = k * m_camZoom;
    painter.save();
    for (const PlatePath& path : m_platePaths) {
      if (path.points.size() < 2 || m_hiddenTracks.count(path.id) != 0) {
        continue;
      }
      const int alpha = path.chosen ? 230 : 130;
      for (std::size_t i = 1; i < path.points.size(); ++i) {
        const bool past = path.points[i].first <= m_frame;
        painter.setPen(QPen(past ? QColor(90, 200, 255, alpha) : QColor(255, 110, 220, alpha), path.chosen ? 2.0 : 1.2));
        painter.drawLine(topLeft + path.points[i - 1].second * s, topLeft + path.points[i].second * s);
      }
      painter.setPen(Qt::NoPen);
      for (const auto& [f, p] : path.points) {
        painter.setBrush(f <= m_frame ? QColor(90, 200, 255, alpha) : QColor(255, 110, 220, alpha));
        painter.drawEllipse(topLeft + p * s, path.chosen ? 2.4 : 1.6, path.chosen ? 2.4 : 1.6);
      }
      painter.setBrush(Qt::NoBrush);
    }
    painter.restore();
  }

  // The set scan (or depth set) as a faint cloud, then the fitted skeletons on this frame.
  if (!m_scene.cloud.empty()) {
    painter.setPen(QPen(QColor(150, 150, 150, 130), 1.5 * pointScale()));
    for (const librecam::Vec3& p : m_scene.cloud) {
      if (toScreen(p, a)) {
        painter.drawPoint(a);
      }
    }
  }
  for (std::size_t n = 0; n < m_scene.skeletons.size(); ++n) {
    const librecam::SceneData::Skeleton& skeleton = m_scene.skeletons[n];
    const auto at = skeleton.frames.find(m_frame);
    if (at == skeleton.frames.end()) {
      continue;
    }
    const std::vector<librecam::Vec3>& joints = at->second;
    const QColor colour = n == 0 ? QColor(90, 200, 255) : n == 1 ? QColor(255, 170, 60) : QColor(200, 120, 255);
    painter.setPen(QPen(colour, 2.0));
    QPointF b;
    for (const auto& [from, to] : skeleton.bones) {
      if (from < static_cast<int>(joints.size()) && to < static_cast<int>(joints.size()) &&
          joints[static_cast<std::size_t>(from)].allFinite() && joints[static_cast<std::size_t>(to)].allFinite() &&
          toScreen(joints[static_cast<std::size_t>(from)], a) && toScreen(joints[static_cast<std::size_t>(to)], b)) {
        painter.drawLine(a, b);
      }
    }
    painter.setPen(QPen(colour, 5.0 * pointScale(), Qt::SolidLine, Qt::RoundCap));
    for (const librecam::Vec3& joint : joints) {
      if (joint.allFinite() && toScreen(joint, a)) {
        painter.drawPoint(a);
      }
    }
  }

  // Object groups: each rigid body's points where it is on this frame (the nearest frame it was placed on),
  // in a colour of its own, with its name at its first point.
  {
    static const QColor kObjectColours[] = {QColor(240, 120, 200), QColor(120, 190, 255), QColor(255, 210, 90), QColor(170, 140, 255)};
    int index = 0;
    for (const librecam::SceneData::Object& object : m_scene.objects) {
      const QColor colour = kObjectColours[index++ % 4];
      const std::pair<int, Sophus::SE3d>* at = nullptr;
      for (const auto& placed : object.motion) {
        if (at == nullptr || std::abs(placed.first - m_frame) < std::abs(at->first - m_frame)) {
          at = &placed;
        }
      }
      if (at == nullptr) {
        continue;
      }
      painter.setPen(QPen(colour, 4.0 * pointScale(), Qt::SolidLine, Qt::RoundCap));
      bool named = false;
      for (const librecam::Vec3& local : object.points) {
        if (toScreen(at->second * local, a)) {
          painter.drawPoint(a);
          if (!named) {
            painter.drawText(a + QPointF(6.0, -6.0), QString::fromStdString(object.name));
            named = true;
          }
        }
      }
    }
  }

  // Uncertainty ellipsoids of the solved points, when asked for.
  if (!m_extraLines.empty()) {
    painter.setPen(QPen(QColor(90, 160, 255, 140), 1.0));
    for (const auto& [p0, p1] : m_extraLines) {
      drawLine3D(painter, p0, p1);
    }
  }
  drawProxies(painter);
  drawManipulator(painter);

  painter.setPen(QPen(QColor(110, 150, 230), 1.5));
  for (std::size_t i = 1; m_showPath && i < m_scene.cameras.size(); ++i) {
    drawLine3D(painter, m_scene.cameras[i - 1].centre, m_scene.cameras[i].centre);
  }
  const double arm = 0.08 * m_radius;
  const auto frustum = [&](const librecam::SceneData::Camera& cam, double size, const QPen& pen) {
    const librecam::Vec3 right = cam.forward.cross(cam.up).normalized();
    const librecam::Vec3 mid = cam.centre + size * 2.0 * cam.forward;
    const librecam::Vec3 corners[4] = {mid + size * (right + 0.6 * cam.up), mid + size * (-right + 0.6 * cam.up),
                                       mid + size * (-right - 0.6 * cam.up), mid + size * (right - 0.6 * cam.up)};
    painter.setPen(pen);
    QPointF apex;
    QPointF c0;
    QPointF c1;
    if (!toScreen(cam.centre, apex)) {
      return;
    }
    for (int k = 0; k < 4; ++k) {
      if (toScreen(corners[k], c0) && toScreen(corners[(k + 1) % 4], c1)) {
        painter.drawLine(apex, c0);
        painter.drawLine(c0, c1);
      }
    }
  };
  // A few cameras along the path, small, so its direction and orientation read; the current one bright.
  const std::size_t stride = std::max<std::size_t>(1, m_scene.cameras.size() / 12);
  for (std::size_t i = 0; m_showPath && i < m_scene.cameras.size(); i += stride) {
    if (m_scene.cameras[i].frame != m_frame) {
      frustum(m_scene.cameras[i], 0.35 * arm, QPen(QColor(110, 150, 230, 160), 1.0));
    }
  }
  for (const auto& cam : m_scene.cameras) {
    if (cam.frame == m_frame && m_viewName != View::kCamera) {
      frustum(cam, arm, QPen(QColor(250, 210, 80), 2.0));
    }
  }

  // Axes, so the orientation is never in doubt (the world's y points down: up is -y).
  {
    const QPointF origin(34.0, height() - 34.0);
    struct Axis {
      librecam::Vec3 dir;
      QColor colour;
      const char* name;
    };
    const Axis axes[3] = {{{1, 0, 0}, QColor(230, 90, 90), "x"},
                          {{0, -1, 0}, QColor(110, 210, 110), "up"},
                          {{0, 0, 1}, QColor(100, 150, 240), "z"}};
    for (const Axis& axis : axes) {
      const librecam::Vec3 d = m_rot * axis.dir;
      const QPointF tip = origin + QPointF(d.x(), d.y()) * 24.0;
      painter.setPen(QPen(axis.colour, 2.0));
      painter.drawLine(origin, tip);
      painter.drawText(tip + QPointF(3.0, 4.0), QString::fromLatin1(axis.name));
    }
  }

  painter.setPen(QColor(190, 190, 200));
  painter.drawText(QRect(0, m_buttonsBottom + 4, width() - 8, 18), Qt::AlignRight | Qt::AlignTop, viewLabel());
  if (!m_selected.empty()) {
    painter.drawText(QRect(0, height() - 22, width() - 8, 18), Qt::AlignRight | Qt::AlignBottom,
                     tr("%1 points selected  (Delete removes their tracks)").arg(m_selected.size()));
  }
  if (m_boxing) {
    painter.setPen(QPen(QColor(255, 255, 255, 200), 1.0, Qt::DashLine));
    painter.setBrush(QColor(255, 255, 255, 25));
    painter.drawRect(m_box.normalized());
  }
}

void SceneView::emitSelection() {
  update();
  emit tracksSelected(selectedTracks());
}

void SceneView::selectAt(const QPoint& at, Qt::KeyboardModifiers modifiers) {
  int best = -1;
  double best_distance = 10.0;  // pixels
  QPointF s;
  for (std::size_t i = 0; i < m_scene.points.size(); ++i) {
    if (!toScreen(m_scene.points[i], s)) {
      continue;
    }
    const double d = std::hypot(s.x() - at.x(), s.y() - at.y());
    if (d < best_distance) {
      best_distance = d;
      best = static_cast<int>(i);
    }
  }
  if ((modifiers & (Qt::ShiftModifier | Qt::ControlModifier)) == 0) {
    m_selected.clear();
  }
  if (best >= 0) {
    if ((modifiers & Qt::ControlModifier) != 0) {
      m_selected.erase(best);
    } else {
      m_selected.insert(best);
    }
  }
  emitSelection();
}

void SceneView::selectInBox(const QRect& box, Qt::KeyboardModifiers modifiers) {
  if ((modifiers & (Qt::ShiftModifier | Qt::ControlModifier)) == 0) {
    m_selected.clear();
  }
  QPointF s;
  for (std::size_t i = 0; i < m_scene.points.size(); ++i) {
    if (toScreen(m_scene.points[i], s) && box.contains(s.toPoint())) {
      if ((modifiers & Qt::ControlModifier) != 0) {
        m_selected.erase(static_cast<int>(i));
      } else {
        m_selected.insert(static_cast<int>(i));
      }
    }
  }
  emitSelection();
}

void SceneView::mousePressEvent(QMouseEvent* event) {
  setFocus();
  m_last = m_press = event->pos();
  m_dragging = false;
  m_boxing = false;
  if (event->button() == Qt::LeftButton && m_manipMode && m_manipTarget &&
      (event->modifiers() & (Qt::AltModifier | Qt::ShiftModifier)) == 0) {
    const librecam::ManipHandle h =
        librecam::pick_manip_handle(*m_manipMode, m_manipSpace, *m_manipTarget, manipView(), manipLength(),
                                    librecam::Vec2(event->position().x(), event->position().y()));
    if (h != librecam::ManipHandle::kNone) {
      m_manipHandle = h;
      m_manipStart = *m_manipTarget;
      m_drag = Drag::kManip;
      m_noMenu = false;
      return;
    }
  }
  m_drag = dragFor(event->button(), event->modifiers());
  // A right button that navigates gives no menu when it is let go.
  m_noMenu = event->button() == Qt::RightButton && m_drag != Drag::kNone;
}

void SceneView::mouseMoveEvent(QMouseEvent* event) {
  const librecam::Vec2 mouse(event->position().x(), event->position().y());
  if (m_drag == Drag::kManip && m_manipMode) {
    librecam::ManipSnap snap = m_manipSnap;
    const bool snapping = m_manipSnapOn != ((event->modifiers() & Qt::ControlModifier) != 0);
    if (!snapping) {
      snap = librecam::ManipSnap{};
    }
    m_manipTarget = librecam::manip_drag(*m_manipMode, m_manipSpace, m_manipHandle, m_manipStart, manipView(),
                                         manipLength(), librecam::Vec2(m_press.x(), m_press.y()), mouse, snap);
    emit manipulated(*m_manipTarget, *m_manipMode, false);
    update();
    return;
  }
  if (m_drag == Drag::kNone) {
    if (m_manipMode && m_manipTarget) {
      const librecam::ManipHandle hover =
          librecam::pick_manip_handle(*m_manipMode, m_manipSpace, *m_manipTarget, manipView(), manipLength(), mouse);
      if (hover != m_manipHover) {
        m_manipHover = hover;
        update();
      }
    }
    return;
  }
  const QPoint delta = event->pos() - m_last;
  if (m_drag == Drag::kMaybeOrbit && (event->pos() - m_press).manhattanLength() > 5) {
    m_drag = Drag::kOrbit;
  }
  if (m_drag == Drag::kOrbit || m_drag == Drag::kPan || m_drag == Drag::kDolly) {
    if (m_drag == Drag::kOrbit) {
      orbit(0.01 * delta.x(), 0.01 * delta.y());  // leaves the Camera view
    } else if (m_drag == Drag::kPan) {
      pan(delta.x(), delta.y());
    } else {
      // Right or up brings it closer, as in the 3D packages.
      const double in = std::pow(1.01, delta.x() - delta.y());
      if (m_viewName == View::kCamera) {
        zoomCameraAbout(in, m_follow ? QPointF(width() / 2.0, height() / 2.0) : QPointF(m_press));
      } else {
        zoom(1.0 / in);
      }
    }
    m_last = event->pos();
    update();
    return;
  }
  if (m_drag != Drag::kSelect && m_drag != Drag::kMaybeOrbit) {
    return;
  }
  if (!m_boxing && (event->pos() - m_press).manhattanLength() > 5) {
    m_boxing = true;
  }
  if (m_boxing) {
    m_box = QRect(m_press, event->pos());
    update();
  }
}

void SceneView::mouseReleaseEvent(QMouseEvent* event) {
  if (m_drag == Drag::kManip) {
    if (m_manipMode && m_manipTarget) {
      emit manipulated(*m_manipTarget, *m_manipMode, true);
    }
    m_drag = Drag::kNone;
    m_manipHandle = librecam::ManipHandle::kNone;
    update();
    return;
  }
  if ((m_drag == Drag::kSelect || m_drag == Drag::kMaybeOrbit) && event->button() == Qt::LeftButton) {
    if (m_boxing) {
      m_boxing = false;
      selectInBox(m_box.normalized(), event->modifiers());
    } else {
      selectAt(event->pos(), event->modifiers());
    }
  }
  m_drag = Drag::kNone;
  m_boxing = false;
  update();
}

void SceneView::wheelEvent(QWheelEvent* event) {
  const double in = std::pow(1.0015, event->angleDelta().y());
  if (m_viewName == View::kCamera) {
    // Through the camera the picture zooms, the plate with it, about the cursor (the centre when following).
    zoomCameraAbout(in, m_follow ? QPointF(width() / 2.0, height() / 2.0) : event->position());
  } else {
    zoom(1.0 / in);
  }
  update();
}

bool SceneView::event(QEvent* e) {
  // Keys this view uses are its own, even where the window has a shortcut for them (Ctrl+1 is zoom
  // to 100 % on the plate; here it is the back view).
  if (e->type() == QEvent::ShortcutOverride) {
    const auto* key = static_cast<QKeyEvent*>(e);
    switch (key->key()) {
      case Qt::Key_0:
      case Qt::Key_1:
      case Qt::Key_3:
      case Qt::Key_5:
      case Qt::Key_7:
      case Qt::Key_A:
      case Qt::Key_X:
      case Qt::Key_Period:
      case Qt::Key_Home:
      case Qt::Key_Delete:
        e->accept();
        return true;
      case Qt::Key_F:  // Shift+F (follow) is the window's
        if (key->modifiers() == Qt::NoModifier) {
          e->accept();
          return true;
        }
        break;
      default:
        break;
    }
  }
  return QWidget::event(e);
}

void SceneView::keyPressEvent(QKeyEvent* event) {
  const bool ctrl = (event->modifiers() & Qt::ControlModifier) != 0;
  // The manipulator, as in the 3D packages: Q off, W move, E rotate, R scale.
  if (!ctrl && (event->modifiers() & Qt::AltModifier) == 0) {
    std::optional<std::optional<librecam::ManipMode>> chosen;
    switch (event->key()) {
      case Qt::Key_Q:
        chosen = std::optional<librecam::ManipMode>();
        break;
      case Qt::Key_W:
        chosen = librecam::ManipMode::kMove;
        break;
      case Qt::Key_E:
        chosen = librecam::ManipMode::kRotate;
        break;
      case Qt::Key_R:
        chosen = librecam::ManipMode::kScale;
        break;
      default:
        break;
    }
    if (chosen) {
      setManipMode(*chosen);
      emit manipModeChanged(*chosen ? static_cast<int>(**chosen) : -1);
      return;
    }
  }
  switch (event->key()) {
    case Qt::Key_1:
      setView(ctrl ? View::kBack : View::kFront);
      break;
    case Qt::Key_3:
      setView(ctrl ? View::kLeft : View::kRight);
      break;
    case Qt::Key_7:
      setView(ctrl ? View::kBottom : View::kTop);
      break;
    case Qt::Key_0:
      resetCameraZoom();
      setView(View::kCamera);
      break;
    case Qt::Key_5:
      setOrthographic(!m_ortho);
      break;
    case Qt::Key_Home:
      if (m_viewName == View::kCamera) {
        resetCameraZoom();
      } else {
        frameAll();
      }
      break;
    case Qt::Key_F:
    case Qt::Key_Period:
      if (m_viewName == View::kCamera) {
        resetCameraZoom();  // the eye stays on the camera: fit the picture
      } else {
        frameSelection();
      }
      break;
    case Qt::Key_A:
      if (m_navigation == Navigation::kMaya && (event->modifiers() & Qt::AltModifier) == 0) {
        if (m_viewName == View::kCamera) {
          resetCameraZoom();
        } else {
          frameAll();  // Maya's A frames everything
        }
        break;
      }
      m_selected.clear();
      if ((event->modifiers() & Qt::AltModifier) == 0) {
        for (std::size_t i = 0; i < m_scene.points.size(); ++i) {
          m_selected.insert(static_cast<int>(i));
        }
      }
      emitSelection();
      break;
    case Qt::Key_Escape:
      m_selected.clear();
      emitSelection();
      break;
    case Qt::Key_Delete:
    case Qt::Key_X:
      if (!m_selected.empty()) {
        emit deleteRequested(selectedTracks());
      }
      break;
    default:
      QWidget::keyPressEvent(event);
      return;
  }
  update();
}

void SceneView::drawViewGrid(QPainter& painter) {
  const double per_unit = focalPx() / m_dist;  // widget pixels per scene unit (orthographic)
  if (!(per_unit > 0.0) || !std::isfinite(per_unit)) {
    return;
  }
  // Minor lines at least 12 px apart, a power of ten in scene units; every tenth one stronger.
  const double step = std::pow(10.0, std::ceil(std::log10(12.0 / per_unit)));
  QPointF origin;
  if (!toScreen(librecam::Vec3::Zero(), origin)) {
    return;
  }
  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, false);  // crisp single-pixel lines that do not shimmer
  const auto lines = [&](double world_step, const QColor& colour) {
    const double px = world_step * per_unit;
    if (px < 6.0) {
      return;
    }
    painter.setPen(QPen(colour, 0.0));  // cosmetic: one pixel whatever the transform
    for (double x = origin.x() - std::ceil(origin.x() / px) * px; x <= width(); x += px) {
      const double at = std::floor(x) + 0.5;
      painter.drawLine(QPointF(at, 0.0), QPointF(at, height()));
    }
    for (double y = origin.y() - std::ceil(origin.y() / px) * px; y <= height(); y += px) {
      const double at = std::floor(y) + 0.5;
      painter.drawLine(QPointF(0.0, at), QPointF(width(), at));
    }
  };
  lines(step, QColor(255, 255, 255, 12));
  lines(step * 10.0, QColor(255, 255, 255, 26));
  // The two world axes that lie in this view, a little stronger.
  painter.setPen(QPen(QColor(255, 255, 255, 48), 0.0));
  const double ox = std::floor(origin.x()) + 0.5;
  const double oy = std::floor(origin.y()) + 0.5;
  painter.drawLine(QPointF(ox, 0.0), QPointF(ox, height()));
  painter.drawLine(QPointF(0.0, oy), QPointF(width(), oy));
  painter.setPen(QColor(150, 150, 160, 160));
  painter.drawText(QPointF(8.0, height() - 66.0), tr("grid %1").arg(step, 0, 'g', 3));
  painter.restore();
}

void SceneView::drawProxies(QPainter& painter) {
  if (!m_showProxies) {
    return;
  }
  struct Tri {
    QPointF p[3];
    double depth = 0.0;
    double shade = 1.0;
  };
  std::vector<Tri> tris;
  const librecam::Vec3 towards_eye = m_rot.row(2).transpose();  // the direction the view looks along
  const bool solid = m_proxyStyle != ProxyStyle::kWire;
  constexpr std::size_t kMaxTriangles = 60000;  // a heavier mesh is drawn as lines only
  std::size_t budget = kMaxTriangles;
  for (const librecam::Dummy& d : m_scene.dummies) {
    const auto at = [&](const librecam::Vec3& local) {
      return d.world_from_dummy * librecam::Vec3(local.x() * d.size.x(), local.y() * d.size.y(), local.z() * d.size.z());
    };
    QPointF label;
    // The proxy being edited: green and dashed, so it is plain which one the QC bar works on.
    const bool editing = !m_selectedProxy.isEmpty() && QString::fromStdString(d.name) == m_selectedProxy;
    const QColor wire = editing ? QColor(80, 230, 110) : m_wireColour;
    const Qt::PenStyle dash = editing ? Qt::DashLine : Qt::SolidLine;
    painter.setPen(QPen(wire, editing ? 2.0 : 1.6, dash));
    if (d.kind == "locator") {
      const auto line = [&](const librecam::Vec3& a, const librecam::Vec3& b) { drawLine3D(painter, at(a), at(b)); };
      line({-0.5, 0, 0}, {0.5, 0, 0});
      line({0, -0.5, 0}, {0, 0.5, 0});
      line({0, 0, -0.5}, {0, 0, 0.5});
      if (toScreen(d.world_from_dummy.translation(), label)) {
        painter.drawText(label + QPointF(6.0, -6.0), QString::fromStdString(d.name));
      }
      continue;
    }
    const librecam::ProxyShape* mesh = librecam::proxy_shape(d.kind);
    librecam::ProxyShape imported;
    if (mesh == nullptr && d.kind == "mesh") {
      const auto found = m_scene.meshes.find(d.asset);
      if (found != m_scene.meshes.end() && found->second) {
        imported.v = found->second->vertices;
        imported.t = found->second->triangles;
        mesh = &imported;
      }
    }
    if (mesh == nullptr) {
      continue;  // an unknown kind, or a file that could not be read: nothing to draw
    }
    std::vector<librecam::Vec3> world(mesh->v.size());
    std::vector<QPointF> screen(mesh->v.size());
    std::vector<char> visible(mesh->v.size(), 0);
    for (std::size_t i = 0; i < mesh->v.size(); ++i) {
      world[i] = at(mesh->v[i]);
      visible[i] = toScreen(world[i], screen[i]) ? 1 : 0;
    }
    // Lines: the whole thing in the wire view, the outline of the surfaces otherwise.
    QColor line_colour = wire;
    if (solid && !editing) {
      line_colour.setAlpha(m_proxyStyle == ProxyStyle::kSolid ? 160 : 220);
    }
    painter.setPen(QPen(line_colour, editing ? 2.0 : solid ? 1.0 : 1.6, dash));
    const auto draw_edge = [&](int a, int b) {
      const std::size_t ia = static_cast<std::size_t>(a);
      const std::size_t ib = static_cast<std::size_t>(b);
      if (visible[ia] && visible[ib] && !distorting()) {
        painter.drawLine(screen[ia], screen[ib]);
      } else {
        drawLine3D(painter, world[ia], world[ib]);  // passes the eye, or bent by the lens
      }
    };
    if (!mesh->e.empty()) {
      for (const auto& edge : mesh->e) {
        draw_edge(edge[0], edge[1]);
      }
    } else if (!solid || editing || mesh->t.size() > budget) {
      for (const auto& tri : mesh->t) {
        draw_edge(tri[0], tri[1]);
        draw_edge(tri[1], tri[2]);
        draw_edge(tri[2], tri[0]);
      }
    }
    if (solid && mesh->t.size() <= budget) {
      budget -= mesh->t.size();
      for (const auto& tri : mesh->t) {
        const std::size_t a = static_cast<std::size_t>(tri[0]);
        const std::size_t b = static_cast<std::size_t>(tri[1]);
        const std::size_t c = static_cast<std::size_t>(tri[2]);
        if (!visible[a] || !visible[b] || !visible[c]) {
          continue;
        }
        Tri out;
        out.p[0] = screen[a];
        out.p[1] = screen[b];
        out.p[2] = screen[c];
        out.depth = (viewDepth(world[a]) + viewDepth(world[b]) + viewDepth(world[c])) / 3.0;
        const librecam::Vec3 n = (world[b] - world[a]).cross(world[c] - world[a]);
        const double length = n.norm();
        out.shade = length > 1e-12 ? 0.45 + 0.55 * std::abs(n.dot(towards_eye)) / length : 1.0;
        tris.push_back(out);
      }
    }
    if (toScreen(d.world_from_dummy.translation(), label)) {
      painter.setPen(QPen(wire, 1.0));
      painter.drawText(label + QPointF(6.0, -6.0), QString::fromStdString(d.name));
    }
  }
  if (!tris.empty()) {
    // Back to front, so nearer surfaces cover farther ones (and show them through when transparent).
    std::sort(tris.begin(), tris.end(), [](const Tri& a, const Tri& b) { return a.depth > b.depth; });
    const int alpha = m_proxyStyle == ProxyStyle::kSolid ? 255 : 90;
    painter.setPen(Qt::NoPen);
    for (const Tri& t : tris) {
      QColor c = m_surfaceColour;
      c.setRed(std::clamp(static_cast<int>(c.red() * t.shade), 0, 255));
      c.setGreen(std::clamp(static_cast<int>(c.green() * t.shade), 0, 255));
      c.setBlue(std::clamp(static_cast<int>(c.blue() * t.shade), 0, 255));
      c.setAlpha(alpha);
      painter.setBrush(c);
      painter.drawPolygon(t.p, 3);
    }
    painter.setBrush(Qt::NoBrush);
  }
}

void SceneView::contextMenuEvent(QContextMenuEvent* event) {
  if (m_noMenu || (event->reason() == QContextMenuEvent::Mouse && (event->modifiers() & Qt::AltModifier) != 0)) {
    m_noMenu = false;  // the right button navigated
    return;
  }
  QMenu menu(this);
  const bool any = !m_selected.empty();
  const QList<int> ids = selectedTracks();
  QAction* off = menu.addAction(tr("Switch off the selected tracks (kept, out of the solve)"));
  off->setEnabled(any);
  QAction* del = menu.addAction(tr("Delete the selected tracks...  (Delete)"));
  del->setEnabled(any);
  menu.addSeparator();
  menu.addAction(tr("Select all  (A)"), this, [this] {
    for (std::size_t i = 0; i < m_scene.points.size(); ++i) {
      m_selected.insert(static_cast<int>(i));
    }
    emitSelection();
  });
  menu.addAction(tr("Select none  (Alt+A)"), this, [this] {
    m_selected.clear();
    emitSelection();
  });
  menu.addAction(tr("Frame the selection  (F)"), this, [this] { frameSelection(); });
  menu.addSeparator();
  // Proxy geometry, standing on the selected point (or on the origin when none is selected).
  QMenu* add = menu.addMenu(tr("Add proxy on the selected point"));
  for (const auto& [text, kind] : {std::pair<QString, QString>{tr("Box"), QStringLiteral("box")},
                                   std::pair<QString, QString>{tr("Cone (point down)"), QStringLiteral("cone")},
                                   std::pair<QString, QString>{tr("Cylinder"), QStringLiteral("cylinder")},
                                   std::pair<QString, QString>{tr("Sphere"), QStringLiteral("sphere")},
                                   std::pair<QString, QString>{tr("Locator (axes)"), QStringLiteral("locator")}}) {
    add->addAction(text, this, [this, kind] { emit addProxyRequested(kind); });
  }
  menu.addAction(tr("Import proxy geometry (OBJ, FBX, Alembic)..."), this, [this] { emit importProxyRequested(); });
  QMenu* styleMenu = menu.addMenu(tr("Proxy display"));
  QActionGroup* styles = new QActionGroup(styleMenu);
  for (const auto& [text, style] :
       {std::pair<QString, ProxyStyle>{tr("Wireframe"), ProxyStyle::kWire},
        std::pair<QString, ProxyStyle>{tr("Transparent solid"), ProxyStyle::kTransparent},
        std::pair<QString, ProxyStyle>{tr("Solid"), ProxyStyle::kSolid}}) {
    QAction* a = styleMenu->addAction(text, this, [this, style = style] { setProxyStyle(style); });
    a->setCheckable(true);
    a->setChecked(m_proxyStyle == style);
    styles->addAction(a);
  }
  QAction* viewGrid = menu.addAction(tr("Background grid in front / side / top views"), this, [this](bool on) {
    m_showViewGrid = on;
    update();
  });
  viewGrid->setCheckable(true);
  viewGrid->setChecked(m_showViewGrid);
  menu.addSeparator();
  QMenu* controls = menu.addMenu(tr("Mouse controls"));
  QActionGroup* schemes = new QActionGroup(controls);
  for (const auto& [text, scheme] :
       {std::pair<QString, Navigation>{tr("Maya  (Alt+left orbit, Alt+middle pan, Alt+right dolly)"), Navigation::kMaya},
        std::pair<QString, Navigation>{tr("Nuke  (Alt+right or Ctrl+left orbit, middle pan, Alt+middle zoom)"),
                                       Navigation::kNuke},
        std::pair<QString, Navigation>{tr("Blender  (middle orbit, Shift+middle pan, Ctrl+middle zoom)"),
                                       Navigation::kBlender}}) {
    QAction* a = controls->addAction(text, this, [this, scheme = scheme] { setNavigation(scheme); });
    a->setCheckable(true);
    a->setChecked(m_navigation == scheme);
    schemes->addAction(a);
  }
  menu.addAction(tr("Flip up (turn the world upside down)"), this, [this] { emit flipUpRequested(); });
  menu.addAction(tr("Up from the cameras"), this, [this] { emit upFromCamerasRequested(); });
  connect(off, &QAction::triggered, this, [this, ids] { emit switchOffRequested(ids); });
  connect(del, &QAction::triggered, this, [this, ids] { emit deleteRequested(ids); });
  menu.exec(event->globalPos());
}

void SceneView::setManipMode(std::optional<librecam::ManipMode> mode) {
  m_manipMode = mode;
  m_manipHover = librecam::ManipHandle::kNone;
  setMouseTracking(mode.has_value());  // the handle under the mouse lights up
  update();
}

void SceneView::setManipSpace(librecam::ManipSpace space) {
  m_manipSpace = space;
  update();
}

void SceneView::setManipSnap(const librecam::ManipSnap& snap, bool on) {
  m_manipSnap = snap;
  m_manipSnapOn = on;
}

void SceneView::setManipTarget(std::optional<librecam::ManipState> state) {
  if (m_drag == Drag::kManip) {
    return;  // the drag owns it until the release
  }
  m_manipTarget = std::move(state);
  update();
}

librecam::ManipView SceneView::manipView() const {
  librecam::ManipView v;
  v.project = [this](const librecam::Vec3& p) -> std::optional<librecam::Vec2> {
    QPointF at;
    if (!toScreen(p, at)) {
      return std::nullopt;
    }
    return librecam::Vec2(at.x(), at.y());
  };
  v.right = m_rot.row(0).transpose();
  v.down = m_rot.row(1).transpose();
  v.forward = m_rot.row(2).transpose();
  return v;
}

double SceneView::manipLength() const {
  return m_manipTarget ? librecam::manip_length(*m_manipTarget, manipView(), 90.0) : 1.0;
}

void SceneView::drawManipulator(QPainter& painter) {
  if (!m_manipMode || !m_manipTarget) {
    return;
  }
  const librecam::ManipView view = manipView();
  const auto o = view.project(m_manipTarget->origin);
  if (!o) {
    return;
  }
  const double length = manipLength();
  const librecam::ManipState& s = (m_drag == Drag::kManip) ? m_manipStart : *m_manipTarget;
  const Eigen::Matrix3d axes = librecam::manip_axes(*m_manipMode, m_manipSpace, s, view);
  const std::array<QColor, 3> colours = {QColor(230, 80, 80), QColor(110, 200, 90), QColor(80, 140, 240)};
  const QColor freeColour(235, 215, 90);
  const librecam::ManipHandle lit = m_drag == Drag::kManip ? m_manipHandle : m_manipHover;
  const auto pen_for = [&](librecam::ManipHandle h, const QColor& c) {
    return QPen(h == lit ? c.lighter(150) : c, h == lit ? 3.0 : 2.0);
  };
  const QPointF centre(o->x(), o->y());
  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);
  if (*m_manipMode == librecam::ManipMode::kRotate) {
    const auto ring = [&](const std::vector<librecam::Vec2>& pts, const QPen& pen) {
      QPolygonF poly;
      for (const librecam::Vec2& p : pts) {
        poly << QPointF(p.x(), p.y());
      }
      painter.setPen(pen);
      painter.setBrush(Qt::NoBrush);
      painter.drawPolygon(poly);
    };
    for (int k = 0; k < 3; ++k) {
      const auto h = static_cast<librecam::ManipHandle>(k + 1);
      ring(librecam::manip_ring(m_manipTarget->origin, axes.col(k), length, view), pen_for(h, colours[k]));
    }
    ring(librecam::manip_ring(m_manipTarget->origin, view.forward, 1.25 * length, view),
         pen_for(librecam::ManipHandle::kFree, freeColour));
  } else {
    for (int k = 0; k < 3; ++k) {
      const auto tip = view.project(m_manipTarget->origin + length * axes.col(k));
      if (!tip) {
        continue;
      }
      const auto h = static_cast<librecam::ManipHandle>(k + 1);
      painter.setPen(pen_for(h, colours[k]));
      const QPointF end(tip->x(), tip->y());
      painter.drawLine(centre, end);
      painter.setBrush(h == lit ? colours[k].lighter(150) : colours[k]);
      if (*m_manipMode == librecam::ManipMode::kScale) {
        painter.drawRect(QRectF(end - QPointF(4, 4), QSizeF(8, 8)));  // a block: scale
      } else {
        // An arrowhead: move.
        const QPointF d = end - centre;
        const double n = std::hypot(d.x(), d.y());
        if (n > 1e-6) {
          const QPointF u = d / n;
          const QPointF side(-u.y(), u.x());
          painter.drawPolygon(QPolygonF{end + 8.0 * u, end - 4.0 * u + 5.0 * side, end - 4.0 * u - 5.0 * side});
        }
      }
    }
    painter.setPen(pen_for(librecam::ManipHandle::kFree, freeColour));
    painter.setBrush(Qt::NoBrush);
    painter.drawRect(QRectF(centre - QPointF(7, 7), QSizeF(14, 14)));
  }
  // Which space, in the corner of the handles.
  painter.setPen(QColor(220, 220, 220));
  painter.drawText(centre + QPointF(12, -12), QString::fromLatin1(librecam::to_string(m_manipSpace)));
  painter.restore();
}

}  // namespace LibreCam
