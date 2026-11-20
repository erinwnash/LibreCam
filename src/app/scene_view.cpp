#include "scene_view.hpp"

#include <QAction>
#include <QActionGroup>
#include <QContextMenuEvent>
#include <QKeyEvent>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QResizeEvent>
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
  addButton(tr("Front"), tr("Front view (numpad 1)"), [this] { setView(View::kFront); });
  addButton(tr("Back"), tr("Back view (Ctrl numpad 1)"), [this] { setView(View::kBack); });
  addButton(tr("Left"), tr("Left view (Ctrl numpad 3)"), [this] { setView(View::kLeft); });
  addButton(tr("Right"), tr("Right view (numpad 3)"), [this] { setView(View::kRight); });
  addButton(tr("Top"), tr("Top view (numpad 7)"), [this] { setView(View::kTop); });
  addButton(tr("Bottom"), tr("Bottom view (Ctrl numpad 7)"), [this] { setView(View::kBottom); });
  addButton(tr("Camera"), tr("Look through the camera at the current frame (numpad 0)"),
            [this] { setView(View::kCamera); });
  addButton(tr("Path"), tr("Frame the whole camera path"), [this] { framePath(); });
  addButton(tr("All"), tr("Frame everything (Home)"), [this] { frameAll(); });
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
  m_viewName = View::kUser;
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

void SceneView::setBackground(const QImage& plate, double focalPx, double centreX, double centreY) {
  m_background = plate;
  m_bgFocal = focalPx;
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
  const double per_pixel = m_dist / focalPx();
  m_target -= m_rot.transpose() * librecam::Vec3(dx * per_pixel, dy * per_pixel, 0.0);
  if (m_viewName == View::kCamera) {
    m_viewName = View::kUser;
  }
}

void SceneView::zoom(double factor) {
  m_dist = std::clamp(m_dist * factor, 1e-6 * m_radius, 1e3 * m_radius);
}

bool SceneView::toScreen(const librecam::Vec3& world, QPointF& out) const {
  const librecam::Vec3 eye = m_target - m_rot.transpose() * librecam::Vec3(0.0, 0.0, m_dist);
  const librecam::Vec3 p = m_rot * (world - eye);
  const double f = focalPx();
  double s = 0.0;
  if (m_ortho) {
    s = f / m_dist;
  } else {
    if (p.z() < 0.02 * m_dist) {
      return false;  // behind the eye
    }
    s = f / p.z();
  }
  QPointF origin(width() / 2.0, height() / 2.0);
  if (throughPlate()) {
    const double k = plateScale();
    origin += QPointF((m_bgCx - 0.5 * m_background.width()) * k, (m_bgCy - 0.5 * m_background.height()) * k);
  }
  out = QPointF(origin.x() + s * p.x(), origin.y() + s * p.y());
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
    case View::kCamera: name = tr("Camera, frame %1").arg(m_frame); break;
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
  QPointF a;
  QPointF b;

  // The plate, behind everything, when looking through the camera and asked to.
  if (m_showBackground && throughPlate()) {
    const double k = plateScale();
    const QRectF where((width() - m_background.width() * k) / 2.0, (height() - m_background.height() * k) / 2.0,
                       m_background.width() * k, m_background.height() * k);
    painter.setOpacity(0.75);
    painter.drawImage(where, m_background);
    painter.setOpacity(1.0);
  }
  // The ground plane: a grid on y = 0, over a few units of the scene.
  if (m_showGround) {
    const double extent = 1.6 * m_radius * m_groundExtent;
    const double automatic = std::pow(10.0, std::floor(std::log10(std::max(m_radius, 1e-6) / 2.0)));
    const int half = m_groundLines > 0 ? std::clamp(m_groundLines, 1, 200)
                                       : std::clamp(static_cast<int>(std::ceil(extent / automatic)), 2, 20);
    const double step = m_groundLines > 0 ? extent / half : extent / half;
    painter.setPen(QPen(m_groundColour, 1.0));
    constexpr int kPieces = 16;  // in pieces, so a line that runs behind the eye loses only that part
    const auto grid_line = [&](const librecam::Vec3& from, const librecam::Vec3& to) {
      QPointF last;
      bool have = false;
      for (int i = 0; i <= kPieces; ++i) {
        QPointF here;
        const bool ok = toScreen(from + (to - from) * (static_cast<double>(i) / kPieces), here);
        if (ok && have) {
          painter.drawLine(last, here);
        }
        last = here;
        have = ok;
      }
    };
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

  for (std::size_t i = 0; i < m_scene.points.size(); ++i) {
    if (!toScreen(m_scene.points[i], a)) {
      continue;
    }
    const bool chosen = m_selected.count(static_cast<int>(i)) != 0;
    const bool bad = i < m_scene.point_bad.size() && m_scene.point_bad[i];
    painter.setPen(QPen(chosen ? QColor(255, 160, 40) : bad ? QColor(230, 80, 80) : QColor(90, 200, 130),
                        chosen ? 5.0 : 3.0, Qt::SolidLine, Qt::RoundCap));
    painter.drawPoint(a);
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
      painter.setPen(QPen(colour, 4.0, Qt::SolidLine, Qt::RoundCap));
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
      QPointF s0;
      QPointF s1;
      if (toScreen(p0, s0) && toScreen(p1, s1)) {
        painter.drawLine(s0, s1);
      }
    }
  }
  drawProxies(painter);

  painter.setPen(QPen(QColor(110, 150, 230), 1.5));
  for (std::size_t i = 1; i < m_scene.cameras.size(); ++i) {
    if (toScreen(m_scene.cameras[i - 1].centre, a) && toScreen(m_scene.cameras[i].centre, b)) {
      painter.drawLine(a, b);
    }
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
  for (std::size_t i = 0; i < m_scene.cameras.size(); i += stride) {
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
  m_dragButton = Qt::NoButton;
  if (event->button() == Qt::MiddleButton ||
      (event->button() == Qt::LeftButton && (event->modifiers() & Qt::AltModifier) != 0)) {
    m_dragButton = Qt::MiddleButton;  // navigation
  } else if (event->button() == Qt::LeftButton) {
    m_dragButton = Qt::LeftButton;  // a click or a box
  }
}

void SceneView::mouseMoveEvent(QMouseEvent* event) {
  if (m_dragButton == Qt::NoButton) {
    return;
  }
  const QPoint delta = event->pos() - m_last;
  if (m_dragButton == Qt::MiddleButton) {
    if ((event->modifiers() & Qt::ShiftModifier) != 0) {
      pan(delta.x(), delta.y());
    } else if ((event->modifiers() & Qt::ControlModifier) != 0) {
      zoom(std::pow(1.01, delta.y()));
    } else {
      orbit(0.01 * delta.x(), 0.01 * delta.y());
    }
    m_last = event->pos();
    update();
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
  if (m_dragButton == Qt::LeftButton && event->button() == Qt::LeftButton) {
    if (m_boxing) {
      m_boxing = false;
      selectInBox(m_box.normalized(), event->modifiers());
    } else {
      selectAt(event->pos(), event->modifiers());
    }
  }
  m_dragButton = Qt::NoButton;
  m_boxing = false;
  update();
}

void SceneView::wheelEvent(QWheelEvent* event) {
  zoom(std::pow(1.0015, -event->angleDelta().y()));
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
      default:
        break;
    }
  }
  return QWidget::event(e);
}

void SceneView::keyPressEvent(QKeyEvent* event) {
  const bool ctrl = (event->modifiers() & Qt::ControlModifier) != 0;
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
      setView(View::kCamera);
      break;
    case Qt::Key_5:
      setOrthographic(!m_ortho);
      break;
    case Qt::Key_Home:
      frameAll();
      break;
    case Qt::Key_Period:
      frameSelection();
      break;
    case Qt::Key_A:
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

namespace {

struct LocalMesh {
  std::vector<librecam::Vec3> v;
  std::vector<std::array<int, 3>> t;
  std::vector<std::array<int, 2>> e;  ///< Lines for the wire view; empty: take the triangle edges
};

const LocalMesh& unit_box() {
  static const LocalMesh m = [] {
    LocalMesh out;
    for (int i = 0; i < 8; ++i) {
      out.v.emplace_back((i & 1) ? 0.5 : -0.5, (i & 2) ? 0.5 : -0.5, (i & 4) ? 0.5 : -0.5);
    }
    const int quads[6][4] = {{0, 1, 3, 2}, {4, 6, 7, 5}, {0, 2, 6, 4}, {1, 5, 7, 3}, {0, 4, 5, 1}, {2, 3, 7, 6}};
    for (const auto& q : quads) {
      out.t.push_back({q[0], q[1], q[2]});
      out.t.push_back({q[0], q[2], q[3]});
    }
    for (int i = 0; i < 8; ++i) {
      for (int axis = 0; axis < 3; ++axis) {
        if (((i >> axis) & 1) == 0) {
          out.e.push_back({i, i | (1 << axis)});
        }
      }
    }
    return out;
  }();
  return m;
}

// A cone standing on its point: the apex at the bottom (y = -0.5), the circle at the top (y = +0.5).
const LocalMesh& unit_cone() {
  static const LocalMesh m = [] {
    LocalMesh out;
    constexpr int kSides = 28;
    out.v.emplace_back(0.0, -0.5, 0.0);  // 0: the apex
    out.v.emplace_back(0.0, 0.5, 0.0);   // 1: the middle of the circle
    for (int i = 0; i < kSides; ++i) {
      const double a = 2.0 * 3.14159265358979323846 * i / kSides;
      out.v.emplace_back(0.5 * std::cos(a), 0.5, 0.5 * std::sin(a));
    }
    for (int i = 0; i < kSides; ++i) {
      const int a = 2 + i;
      const int b = 2 + (i + 1) % kSides;
      out.t.push_back({0, b, a});
      out.t.push_back({1, a, b});
      out.e.push_back({a, b});
      if (i % 4 == 0) {
        out.e.push_back({0, a});
      }
    }
    return out;
  }();
  return m;
}

// A cylinder standing on its base: y from -0.5 to +0.5, radius 0.5.
const LocalMesh& unit_cylinder() {
  static const LocalMesh m = [] {
    LocalMesh out;
    constexpr int kSides = 28;
    out.v.emplace_back(0.0, -0.5, 0.0);  // 0: middle of the bottom
    out.v.emplace_back(0.0, 0.5, 0.0);   // 1: middle of the top
    for (int i = 0; i < kSides; ++i) {
      const double a = 2.0 * 3.14159265358979323846 * i / kSides;
      out.v.emplace_back(0.5 * std::cos(a), -0.5, 0.5 * std::sin(a));  // 2 + i: bottom ring
      out.v.emplace_back(0.5 * std::cos(a), 0.5, 0.5 * std::sin(a));   // 2 + kSides + i: top ring
    }
    for (int i = 0; i < kSides; ++i) {
      const int b0 = 2 + i;
      const int t0 = 2 + kSides + i;
      const int b1 = 2 + (i + 1) % kSides;
      const int t1 = 2 + kSides + (i + 1) % kSides;
      out.t.push_back({0, b1, b0});
      out.t.push_back({1, t0, t1});
      out.t.push_back({b0, b1, t1});
      out.t.push_back({b0, t1, t0});
      out.e.push_back({b0, b1});
      out.e.push_back({t0, t1});
      if (i % 4 == 0) {
        out.e.push_back({b0, t0});
      }
    }
    return out;
  }();
  return m;
}

// A sphere of diameter 1 around the origin, from rings of latitude.
const LocalMesh& unit_sphere() {
  static const LocalMesh m = [] {
    LocalMesh out;
    constexpr int kRings = 10;  // latitudes between the poles
    constexpr int kSides = 20;
    out.v.emplace_back(0.0, -0.5, 0.0);  // 0: south pole
    out.v.emplace_back(0.0, 0.5, 0.0);   // 1: north pole
    const auto ring_vertex = [&](int ring, int i) { return 2 + (ring - 1) * kSides + (i % kSides); };
    for (int ring = 1; ring <= kRings; ++ring) {
      const double lat = -3.14159265358979323846 / 2.0 + 3.14159265358979323846 * ring / (kRings + 1);
      for (int i = 0; i < kSides; ++i) {
        const double a = 2.0 * 3.14159265358979323846 * i / kSides;
        out.v.emplace_back(0.5 * std::cos(lat) * std::cos(a), 0.5 * std::sin(lat), 0.5 * std::cos(lat) * std::sin(a));
      }
    }
    for (int i = 0; i < kSides; ++i) {
      out.t.push_back({0, ring_vertex(1, i + 1), ring_vertex(1, i)});
      out.t.push_back({1, ring_vertex(kRings, i), ring_vertex(kRings, i + 1)});
      for (int ring = 1; ring < kRings; ++ring) {
        out.t.push_back({ring_vertex(ring, i), ring_vertex(ring, i + 1), ring_vertex(ring + 1, i + 1)});
        out.t.push_back({ring_vertex(ring, i), ring_vertex(ring + 1, i + 1), ring_vertex(ring + 1, i)});
      }
    }
    for (int ring = 1; ring <= kRings; ring += 3) {
      for (int i = 0; i < kSides; ++i) {
        out.e.push_back({ring_vertex(ring, i), ring_vertex(ring, i + 1)});
      }
    }
    for (int i = 0; i < kSides; i += 5) {
      out.e.push_back({0, ring_vertex(1, i)});
      for (int ring = 1; ring < kRings; ++ring) {
        out.e.push_back({ring_vertex(ring, i), ring_vertex(ring + 1, i)});
      }
      out.e.push_back({ring_vertex(kRings, i), 1});
    }
    return out;
  }();
  return m;
}

const LocalMesh& unit_plane() {
  static const LocalMesh m = [] {
    LocalMesh out;
    out.v = {{-0.5, 0.0, -0.5}, {0.5, 0.0, -0.5}, {0.5, 0.0, 0.5}, {-0.5, 0.0, 0.5}};
    out.t = {{0, 1, 2}, {0, 2, 3}};
    out.e = {{0, 1}, {1, 2}, {2, 3}, {3, 0}};
    return out;
  }();
  return m;
}

}  // namespace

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
    painter.setPen(QPen(m_wireColour, 1.6));
    if (d.kind == "locator") {
      const auto line = [&](const librecam::Vec3& a, const librecam::Vec3& b) {
        QPointF s0;
        QPointF s1;
        if (toScreen(at(a), s0) && toScreen(at(b), s1)) {
          painter.drawLine(s0, s1);
        }
      };
      line({-0.5, 0, 0}, {0.5, 0, 0});
      line({0, -0.5, 0}, {0, 0.5, 0});
      line({0, 0, -0.5}, {0, 0, 0.5});
      if (toScreen(d.world_from_dummy.translation(), label)) {
        painter.drawText(label + QPointF(6.0, -6.0), QString::fromStdString(d.name));
      }
      continue;
    }
    const LocalMesh* mesh = nullptr;
    LocalMesh imported;
    if (d.kind == "box") {
      mesh = &unit_box();
    } else if (d.kind == "cone") {
      mesh = &unit_cone();
    } else if (d.kind == "cylinder") {
      mesh = &unit_cylinder();
    } else if (d.kind == "sphere") {
      mesh = &unit_sphere();
    } else if (d.kind == "plane") {
      mesh = &unit_plane();
    } else if (d.kind == "mesh") {
      const auto found = m_scene.meshes.find(d.asset);
      if (found == m_scene.meshes.end() || !found->second) {
        continue;  // the file could not be read: nothing to draw
      }
      imported.v = found->second->vertices;
      imported.t = found->second->triangles;
      mesh = &imported;
    } else {
      continue;
    }
    std::vector<librecam::Vec3> world(mesh->v.size());
    std::vector<QPointF> screen(mesh->v.size());
    std::vector<char> visible(mesh->v.size(), 0);
    for (std::size_t i = 0; i < mesh->v.size(); ++i) {
      world[i] = at(mesh->v[i]);
      visible[i] = toScreen(world[i], screen[i]) ? 1 : 0;
    }
    // Lines: the whole thing in the wire view, the outline of the surfaces otherwise.
    QColor line_colour = m_wireColour;
    if (solid) {
      line_colour.setAlpha(m_proxyStyle == ProxyStyle::kSolid ? 160 : 220);
    }
    painter.setPen(QPen(line_colour, solid ? 1.0 : 1.6));
    const auto draw_edge = [&](int a, int b) {
      if (visible[static_cast<std::size_t>(a)] && visible[static_cast<std::size_t>(b)]) {
        painter.drawLine(screen[static_cast<std::size_t>(a)], screen[static_cast<std::size_t>(b)]);
      }
    };
    if (!mesh->e.empty()) {
      for (const auto& edge : mesh->e) {
        draw_edge(edge[0], edge[1]);
      }
    } else if (!solid || mesh->t.size() > budget) {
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
      painter.setPen(QPen(m_wireColour, 1.0));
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
  menu.addAction(tr("Frame the selection  (.)"), this, [this] { frameSelection(); });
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
  menu.addAction(tr("Flip up (turn the world upside down)"), this, [this] { emit flipUpRequested(); });
  menu.addAction(tr("Up from the cameras"), this, [this] { emit upFromCamerasRequested(); });
  connect(off, &QAction::triggered, this, [this, ids] { emit switchOffRequested(ids); });
  connect(del, &QAction::triggered, this, [this, ids] { emit deleteRequested(ids); });
  menu.exec(event->globalPos());
}

}  // namespace LibreCam
