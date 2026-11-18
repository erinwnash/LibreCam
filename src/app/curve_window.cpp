#include "curve_window.hpp"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSpinBox>
#include <QSplitter>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>

#include "librecam/path_edit.hpp"
#include "librecam/path_filter.hpp"

namespace LibreCam {

namespace {

bool is_path(librecam::CurveKind kind) {
  return kind == librecam::CurveKind::kCameraPosX || kind == librecam::CurveKind::kCameraPosY ||
         kind == librecam::CurveKind::kCameraPosZ || kind == librecam::CurveKind::kCameraRotX ||
         kind == librecam::CurveKind::kCameraRotY || kind == librecam::CurveKind::kCameraRotZ;
}

QString label_of(librecam::CurveKind kind) {
  switch (kind) {
    case librecam::CurveKind::kCameraPosX:
      return QObject::tr("Position X");
    case librecam::CurveKind::kCameraPosY:
      return QObject::tr("Position Y");
    case librecam::CurveKind::kCameraPosZ:
      return QObject::tr("Position Z");
    case librecam::CurveKind::kCameraRotX:
      return QObject::tr("Rotation X (axis-angle, deg)");
    case librecam::CurveKind::kCameraRotY:
      return QObject::tr("Rotation Y (axis-angle, deg)");
    case librecam::CurveKind::kCameraRotZ:
      return QObject::tr("Rotation Z (axis-angle, deg)");
    default:
      return QObject::tr("Curve");
  }
}

/// A typical step between successive values: spikes are many times it.
double typical_step(const librecam::CurveChannel& ch) {
  std::vector<double> steps;
  for (std::size_t i = 1; i < ch.points.size(); ++i) {
    steps.push_back(std::abs(ch.points[i].value - ch.points[i - 1].value));
  }
  if (steps.empty()) {
    return 0.0;
  }
  std::nth_element(steps.begin(), steps.begin() + static_cast<long>(steps.size() / 2), steps.end());
  return steps[steps.size() / 2];
}

}  // namespace

// ---------------------------------------------------------------------------------------------------
// CurveWindow

CurveWindow::CurveWindow(librecam::Session& session, QWidget* parent)
    : QWidget(parent), m_session(session), m_editor(&m_project, &m_stack, nullptr) {
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(4, 4, 4, 4);
  auto* tools = new QHBoxLayout();
  const auto button = [this, tools](const QString& text, const QString& tip) {
    auto* b = new QPushButton(text, this);
    b->setToolTip(tip);
    tools->addWidget(b);
    return b;
  };
  QPushButton* fit = button(tr("Fit"), tr("Show the whole shot and every curve."));
  tools->addSpacing(8);
  tools->addWidget(new QLabel(tr("Window"), this));
  m_window = new QSpinBox(this);
  m_window->setRange(3, 51);
  m_window->setSingleStep(2);
  m_window->setValue(5);
  m_window->setSuffix(tr(" frames"));
  m_window->setToolTip(tr("How many frames Smooth averages over."));
  tools->addWidget(m_window);
  tools->addWidget(new QLabel(tr("Strength"), this));
  m_strength = new QDoubleSpinBox(this);
  m_strength->setRange(0.05, 1.0);
  m_strength->setSingleStep(0.05);
  m_strength->setValue(0.3);
  m_strength->setToolTip(tr("How hard Smooth and Filter act: 1 is the most."));
  tools->addWidget(m_strength);
  QPushButton* smooth = button(tr("Smooth"), tr("Average each point with its neighbours: the selected points, or every shown curve."));
  QPushButton* filter = button(tr("Filter"), tr("A low-pass filter (the postfilter): the selected points, or every shown curve. "
                                               "Takes out jitter; too much takes out real motion."));
  QPushButton* spikes = button(tr("Remove spikes"), tr("Replace single-frame jumps (several times the curve's usual step) "
                                                      "with the value of their neighbours, on every shown curve."));
  tools->addSpacing(8);
  m_undo = button(tr("Undo"), tr("Undo the last curve edit in this window."));
  m_redo = button(tr("Redo"), tr("Redo the last curve edit undone in this window."));
  tools->addStretch(1);
  QPushButton* reloadButton = button(tr("Reload from the solve"), tr("Drop the edits not applied and show the solved path again."));
  m_apply = button(tr("Apply to the camera"), tr("Put the edited path on the camera. Calc > World > Undo, or solving again, takes it back."));
  layout->addLayout(tools);

  // Consistency and the postfilter work on whole frames of the path, not on single curves.
  auto* pathTools = new QHBoxLayout();
  const auto pathButton = [this, pathTools](const QString& text, const QString& tip) {
    auto* b = new QPushButton(text, this);
    b->setToolTip(tip);
    pathTools->addWidget(b);
    return b;
  };
  QPushButton* rotAgree = pathButton(tr("Make rotation agree"),
                                     tr("After moving positions: solve each frame's rotation again (position held) so the "
                                        "points land where they were tracked. The picked frames, or every frame."));
  QPushButton* posAgree = pathButton(tr("Make position agree"),
                                     tr("After turning rotations: solve each frame's position again (rotation held)."));
  pathTools->addSpacing(12);
  pathTools->addWidget(new QLabel(tr("Postfilter: position"), this));
  m_posFilter = new QDoubleSpinBox(this);
  m_posFilter->setRange(0.0, 1.0);
  m_posFilter->setSingleStep(0.05);
  m_posFilter->setValue(0.2);
  m_posFilter->setToolTip(tr("0 leaves position alone; 1 keeps only the slowest drift."));
  pathTools->addWidget(m_posFilter);
  pathTools->addWidget(new QLabel(tr("rotation"), this));
  m_rotFilter = new QDoubleSpinBox(this);
  m_rotFilter->setRange(0.0, 1.0);
  m_rotFilter->setSingleStep(0.05);
  m_rotFilter->setValue(0.0);
  m_rotFilter->setToolTip(tr("0 leaves rotation alone. Filter position first, then rotation if needed."));
  pathTools->addWidget(m_rotFilter);
  QPushButton* postfilter = pathButton(tr("Postfilter the path"),
                                       tr("A low-pass of the whole path, position and rotation separately; it says how far "
                                          "the path moved and warns when that is over-smoothing."));
  pathTools->addStretch(1);
  layout->addLayout(pathTools);

  auto* split = new QSplitter(Qt::Horizontal, this);
  m_list = new QListWidget(split);
  m_list->setToolTip(tr("Tick the curves to show; the highlighted one is the one picked and dragged."));
  m_plot = new CurvePlot(m_editor, split);
  split->addWidget(m_list);
  split->addWidget(m_plot);
  split->setStretchFactor(1, 1);
  split->setSizes({180, 800});
  layout->addWidget(split, 1);
  m_info = new QLabel(this);
  m_info->setWordWrap(true);
  layout->addWidget(m_info);

  connect(fit, &QPushButton::clicked, m_plot, [this] { m_plot->fitView(); });
  connect(m_plot, &CurvePlot::frameRequested, this, &CurveWindow::frameRequested);
  connect(m_plot, &CurvePlot::edited, this, [this] {
    m_dirty = true;
    updateButtons();
  });
  connect(m_list, &QListWidget::itemChanged, this, [this](QListWidgetItem* item) {
    m_editor.set_channel_visible(item->data(Qt::UserRole).toInt(), item->checkState() == Qt::Checked);
    m_plot->update();
  });
  connect(m_list, &QListWidget::currentItemChanged, this, [this](QListWidgetItem* item) {
    if (item != nullptr) {
      m_editor.clear_selection();
      m_editor.set_active_channel(item->data(Qt::UserRole).toInt());
      m_plot->update();
    }
  });
  const auto edit = [this](bool changed) {
    if (changed) {
      m_dirty = true;
    }
    updateButtons();
    m_plot->update();
  };
  connect(smooth, &QPushButton::clicked, this, [this, edit] {
    const int w = m_window->value() | 1;
    bool changed = false;
    if (m_editor.has_selection()) {
      changed = m_editor.smooth_selected(w, m_strength->value());
    } else {
      for (const int id : targets(false)) {
        changed |= m_editor.smooth_curve(id, w, m_strength->value());
      }
    }
    edit(changed);
  });
  connect(filter, &QPushButton::clicked, this, [this, edit] {
    bool changed = false;
    if (m_editor.has_selection()) {
      changed = m_editor.filter_selected(m_strength->value());
    } else {
      for (const int id : targets(false)) {
        changed |= m_editor.filter_curve(id, m_strength->value());
      }
    }
    edit(changed);
  });
  connect(spikes, &QPushButton::clicked, this, [this, edit] {
    bool changed = false;
    for (const int id : targets(false)) {
      if (const librecam::CurveChannel* ch = m_editor.find_channel(id)) {
        const double step = typical_step(*ch);
        if (step > 0.0) {
          changed |= m_editor.filter_outliers(id, 6.0 * step, librecam::OutlierMode::kInterpolate);
        }
      }
    }
    edit(changed);
  });
  connect(m_undo, &QPushButton::clicked, this, [this, edit] { edit(m_stack.undo(m_project)); });
  connect(m_redo, &QPushButton::clicked, this, [this, edit] { edit(m_stack.redo(m_project)); });
  const auto agree = [this](bool rotation) {
    librecam::PathEditor editor(editedProject());
    int done = 0;
    for (const int f : workFrames()) {
      done += (rotation ? editor.restore_rotation(f) : editor.restore_position(f)) ? 1 : 0;
    }
    replacePath(editor.project(), rotation ? tr("rotation solved again on %1 frame(s)").arg(done)
                                           : tr("position solved again on %1 frame(s)").arg(done));
  };
  connect(rotAgree, &QPushButton::clicked, this, [agree] { agree(true); });
  connect(posAgree, &QPushButton::clicked, this, [agree] { agree(false); });
  connect(postfilter, &QPushButton::clicked, this, [this] {
    librecam::Project p = editedProject();
    std::sort(p.poses.begin(), p.poses.end(), [](const auto& a, const auto& b) { return a.frame < b.frame; });
    std::vector<int> frames;
    std::vector<Sophus::SE3d> cameras;
    for (const librecam::FramePose& pose : p.poses) {
      frames.push_back(pose.frame);
      cameras.push_back(pose.camera_from_world);
    }
    const librecam::FilteredPath filtered =
        librecam::filter_path(frames, cameras, {}, {m_posFilter->value(), m_rotFilter->value(), 0.0});
    for (std::size_t i = 0; i < p.poses.size() && i < filtered.cameras.size(); ++i) {
      p.poses[i].camera_from_world = filtered.cameras[i];
    }
    replacePath(p, tr("postfiltered: the path moved %1 units at most and turned %2 degrees at most%3")
                       .arg(filtered.deviation.position_max, 0, 'g', 3)
                       .arg(filtered.deviation.rotation_max_degrees, 0, 'f', 3)
                       .arg(filtered.oversmoothed ? tr("; that is more than real jitter: OVER-SMOOTHED, lower the strength")
                                                  : QString()));
  });
  connect(reloadButton, &QPushButton::clicked, this, [this] { reload(); });
  connect(m_apply, &QPushButton::clicked, this, [this] { applyToCamera(); });
  reload();
}

void CurveWindow::reload() {
  m_note.clear();
  m_project = m_session.project();
  m_stack.clear();
  m_editor.set_project(&m_project);
  m_editor.load_from_project(m_project);
  // Only the camera path is edited here; other channels the model makes are left out.
  std::vector<int> drop;
  for (const librecam::CurveChannel& ch : m_editor.channels()) {
    if (!is_path(ch.kind)) {
      drop.push_back(ch.id);
    }
  }
  for (const int id : drop) {
    m_editor.remove_channel(id);
  }
  // The solve's error per frame, through the camera and the lens, under the curves.
  std::map<int, std::pair<double, int>> sums;
  for (const auto& track : m_session.track_errors()) {
    for (const auto& [frame, error] : track.by_frame) {
      sums[frame].first += error;
      sums[frame].second += 1;
    }
  }
  librecam::DeviationOverlay overlay;
  overlay.name = "error per frame";
  double total = 0.0;
  for (const auto& [frame, sum] : sums) {
    const double mean = sum.first / std::max(1, sum.second);
    overlay.points.push_back(librecam::DeviationPoint{.frame = frame, .deviation_px = mean});
    total += mean;
  }
  overlay.threshold_px = sums.empty() ? 3.0 : std::max(0.5, 2.0 * total / static_cast<double>(sums.size()));
  for (librecam::DeviationPoint& p : overlay.points) {
    p.flagged = p.deviation_px > overlay.threshold_px;
  }
  m_editor.set_deviation_overlay(std::move(overlay));
  if (const auto first = m_editor.channels_of_kind(librecam::CurveKind::kCameraPosX); !first.empty()) {
    m_editor.set_active_channel(first.front());
  }
  m_dirty = false;
  rebuildList();
  m_plot->fitView();
  updateButtons();
}

librecam::Project CurveWindow::editedProject() const {
  librecam::Project edited = m_project;
  m_editor.sync_to_project(edited);
  return edited;
}

std::vector<int> CurveWindow::workFrames() const {
  std::set<int> picked;
  for (const librecam::SelectedPointRef& r : m_editor.selected_points()) {
    picked.insert(r.frame);
  }
  if (picked.empty()) {
    for (const librecam::FramePose& p : m_project.poses) {
      picked.insert(p.frame);
    }
  }
  return {picked.begin(), picked.end()};
}

void CurveWindow::replacePath(const librecam::Project& edited, const QString& note) {
  std::map<librecam::CurveKind, bool> visible;
  std::optional<librecam::CurveKind> active;
  for (const librecam::CurveChannel& ch : m_editor.channels()) {
    visible[ch.kind] = ch.visible;
    if (m_editor.active_channel_id() == ch.id) {
      active = ch.kind;
    }
  }
  const librecam::DeviationOverlay overlay = m_editor.deviation_overlay();
  m_project.poses = edited.poses;
  m_stack.clear();
  m_editor.load_from_project(m_project);
  std::vector<int> drop;
  for (const librecam::CurveChannel& ch : m_editor.channels()) {
    if (!is_path(ch.kind)) {
      drop.push_back(ch.id);
    }
  }
  for (const int id : drop) {
    m_editor.remove_channel(id);
  }
  for (const librecam::CurveChannel& ch : m_editor.channels()) {
    if (const auto it = visible.find(ch.kind); it != visible.end()) {
      m_editor.set_channel_visible(ch.id, it->second);
    }
    if (active == ch.kind) {
      m_editor.set_active_channel(ch.id);
    }
  }
  m_editor.set_deviation_overlay(overlay);
  m_dirty = true;
  m_note = note;
  rebuildList();
  updateButtons();
  m_plot->update();
}

void CurveWindow::rebuildList() {
  const QSignalBlocker block(m_list);
  m_list->clear();
  for (const librecam::CurveChannel& ch : m_editor.channels()) {
    auto* item = new QListWidgetItem(label_of(ch.kind), m_list);
    item->setData(Qt::UserRole, ch.id);
    item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
    item->setCheckState(ch.visible ? Qt::Checked : Qt::Unchecked);
    item->setForeground(QColor(QString::fromStdString(ch.color)));
    if (m_editor.active_channel_id() == ch.id) {
      m_list->setCurrentItem(item);
    }
  }
}

std::vector<int> CurveWindow::targets(bool onlyActive) const {
  std::vector<int> ids;
  for (const librecam::CurveChannel& ch : m_editor.channels()) {
    if (ch.visible && (!onlyActive || m_editor.active_channel_id() == ch.id)) {
      ids.push_back(ch.id);
    }
  }
  return ids;
}

void CurveWindow::updateButtons() {
  m_undo->setEnabled(m_stack.can_undo());
  m_redo->setEnabled(m_stack.can_redo());
  m_apply->setEnabled(m_dirty);
  const librecam::DeviationOverlay& d = m_editor.deviation_overlay();
  QString text;
  if (m_editor.channels().empty()) {
    text = tr("Solve the shot to see its camera path here.");
  } else if (!d.empty()) {
    text = tr("Error per frame (bars under the curves): mean %1 px, worst %2 px on frame %3; red bars are over %4 px. ")
               .arg(d.avg_deviation_px, 0, 'f', 2)
               .arg(d.max_deviation_px, 0, 'f', 2)
               .arg(d.worst_frame)
               .arg(d.threshold_px, 0, 'f', 2);
  }
  text += tr("Click a point to pick it (Shift adds), drag across empty space to pick many, drag picked points up "
             "or down. Ctrl+click moves the current frame; the wheel zooms, the middle button pans.");
  if (!m_note.isEmpty()) {
    text = m_note + QStringLiteral(". ") + text;
  }
  if (m_dirty) {
    text += tr("  Edited: Apply to the camera to use it.");
  }
  m_info->setText(text);
}

void CurveWindow::applyToCamera() {
  librecam::Project edited = m_project;
  m_editor.sync_to_project(edited);
  const auto done = m_session.set_camera_poses(edited.poses);
  if (done.ok()) {
    m_dirty = false;
    updateButtons();
  }
  emit applied(done.ok() ? tr("the edited camera path is on the camera (Calc > World: Undo last world change takes it back)")
                         : QString::fromStdString(done.error().message));
}

void CurveWindow::setCurrentFrame(int frame) {
  m_plot->setCurrentFrame(frame);
}

// ---------------------------------------------------------------------------------------------------
// CurvePlot

CurvePlot::CurvePlot(librecam::CurveEditor& editor, QWidget* parent) : QWidget(parent), m_editor(editor) {
  setMinimumHeight(160);
  setMouseTracking(false);
  setFocusPolicy(Qt::ClickFocus);
}

void CurvePlot::setCurrentFrame(int frame) {
  m_frame = frame;
  update();
}

void CurvePlot::fitView() {
  bool any = false;
  double first = 0.0;
  double last = 0.0;
  for (const librecam::CurveChannel& ch : m_editor.channels()) {
    if (ch.points.empty()) {
      continue;
    }
    first = any ? std::min(first, static_cast<double>(ch.min_frame())) : ch.min_frame();
    last = any ? std::max(last, static_cast<double>(ch.max_frame())) : ch.max_frame();
    any = true;
  }
  m_first = any ? first : 0.0;
  m_last = any ? std::max(first + 1.0, last) : 100.0;
  update();
}

QRectF CurvePlot::plotRect() const {
  return QRectF(70.0, 8.0, std::max(10.0, width() - 78.0), std::max(10.0, height() - 30.0));
}

CurvePlot::Range CurvePlot::rangeOf(const librecam::CurveChannel& ch) const {
  Range r{ch.min_value(), ch.max_value()};
  if (!(r.hi - r.lo > 1e-9)) {
    r.lo -= 1.0;
    r.hi += 1.0;
  }
  const double pad = 0.08 * (r.hi - r.lo);
  return {r.lo - pad, r.hi + pad};
}

double CurvePlot::xOf(double frame) const {
  const QRectF p = plotRect();
  return p.left() + (frame - m_first) / (m_last - m_first) * p.width();
}

double CurvePlot::frameAt(double x) const {
  const QRectF p = plotRect();
  return m_first + (x - p.left()) / p.width() * (m_last - m_first);
}

double CurvePlot::yOf(double value, const Range& r) const {
  const QRectF p = plotRect();
  return p.bottom() - (value - r.lo) / (r.hi - r.lo) * p.height();
}

double CurvePlot::valueAt(double y, const Range& r) const {
  const QRectF p = plotRect();
  return r.lo + (p.bottom() - y) / p.height() * (r.hi - r.lo);
}

void CurvePlot::paintEvent(QPaintEvent*) {
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  painter.fillRect(rect(), palette().base());
  const QRectF p = plotRect();
  painter.setPen(palette().mid().color());
  painter.drawRect(p);

  // Frame ticks.
  const double span = m_last - m_first;
  double step = 1.0;
  for (const double s : {1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1000.0}) {
    step = s;
    if (span / s <= 12.0) {
      break;
    }
  }
  painter.setPen(palette().text().color());
  for (double f = std::ceil(m_first / step) * step; f <= m_last; f += step) {
    const double x = xOf(f);
    painter.setPen(palette().mid().color());
    painter.drawLine(QPointF(x, p.top()), QPointF(x, p.bottom()));
    painter.setPen(palette().text().color());
    painter.drawText(QRectF(x - 30.0, p.bottom() + 2.0, 60.0, 18.0), Qt::AlignCenter, QString::number(static_cast<int>(f)));
  }

  // The error per frame, as bars along the bottom quarter.
  const librecam::DeviationOverlay& dev = m_editor.deviation_overlay();
  if (!dev.empty() && dev.max_deviation_px > 0.0) {
    const double band = 0.25 * p.height();
    const double w = std::max(1.0, p.width() / std::max(1.0, span) * 0.8);
    for (const librecam::DeviationPoint& d : dev.points) {
      if (d.frame < m_first - 1 || d.frame > m_last + 1) {
        continue;
      }
      const double h = d.deviation_px / dev.max_deviation_px * band;
      painter.fillRect(QRectF(xOf(d.frame) - w / 2.0, p.bottom() - h, w, h),
                       d.flagged ? QColor(230, 80, 60, 170) : QColor(120, 140, 170, 110));
    }
  }

  // The curves, each scaled to its own range; the active one on top, thicker, with its values marked.
  const std::optional<int> active = m_editor.active_channel_id();
  const librecam::CurveChannel* activeChannel = nullptr;
  for (const bool drawActive : {false, true}) {
    for (const librecam::CurveChannel& ch : m_editor.channels()) {
      if (!ch.visible || ch.points.empty() || (active == ch.id) != drawActive) {
        continue;
      }
      if (drawActive) {
        activeChannel = &ch;
      }
      const Range r = (m_drag == Drag::kPoints && drawActive) ? m_dragRange : rangeOf(ch);
      QColor colour(QString::fromStdString(ch.color));
      if (!drawActive) {
        colour.setAlpha(150);
      }
      QPainterPath path;
      bool started = false;
      for (const librecam::CurvePoint& pt : ch.points) {
        if (pt.frame < m_first - 1 || pt.frame > m_last + 1) {
          continue;
        }
        const QPointF at(xOf(pt.frame), yOf(pt.value, r));
        if (!started) {
          path.moveTo(at);
          started = true;
        } else {
          path.lineTo(at);
        }
      }
      painter.setPen(QPen(colour, drawActive ? 2.0 : 1.0));
      painter.setBrush(Qt::NoBrush);
      painter.drawPath(path);
      if (drawActive) {
        const bool roomy = p.width() / std::max(1.0, span) >= 4.0;
        for (const librecam::CurvePoint& pt : ch.points) {
          if (pt.frame < m_first || pt.frame > m_last || !(roomy || pt.selected)) {
            continue;
          }
          const QPointF at(xOf(pt.frame), yOf(pt.value, r));
          painter.setPen(Qt::NoPen);
          painter.setBrush(pt.selected ? QColor(255, 220, 60) : colour);
          painter.drawRect(QRectF(at.x() - 2.5, at.y() - 2.5, 5.0, 5.0));
        }
        painter.setPen(palette().text().color());
        painter.drawText(QRectF(2.0, p.top(), 66.0, 16.0), Qt::AlignRight, QString::number(r.hi, 'g', 5));
        painter.drawText(QRectF(2.0, p.bottom() - 16.0, 66.0, 16.0), Qt::AlignRight, QString::number(r.lo, 'g', 5));
      }
    }
  }
  if (activeChannel == nullptr && m_editor.channels().empty()) {
    painter.setPen(palette().text().color());
    painter.drawText(p, Qt::AlignCenter, tr("Solve the shot to see its camera path"));
  }

  // The current frame.
  painter.setPen(QPen(QColor(255, 150, 40), 1.5));
  painter.drawLine(QPointF(xOf(m_frame), p.top()), QPointF(xOf(m_frame), p.bottom()));

  if (m_drag == Drag::kBox) {
    painter.setPen(QPen(palette().highlight().color(), 1.0, Qt::DashLine));
    painter.setBrush(Qt::NoBrush);
    painter.drawRect(QRectF(m_pressAt, m_lastAt).normalized());
  }
}

void CurvePlot::mousePressEvent(QMouseEvent* event) {
  m_pressAt = m_lastAt = event->position();
  if (event->button() == Qt::MiddleButton) {
    m_drag = Drag::kPan;
    return;
  }
  if (event->button() != Qt::LeftButton) {
    return;
  }
  if ((event->modifiers() & Qt::ControlModifier) != 0) {
    m_drag = Drag::kScrub;
    emit frameRequested(static_cast<int>(std::lround(frameAt(event->position().x()))));
    return;
  }
  const bool extend = (event->modifiers() & Qt::ShiftModifier) != 0;
  const auto active = m_editor.active_channel_id();
  const librecam::CurveChannel* ch = active ? m_editor.find_channel(*active) : nullptr;
  if (ch != nullptr && ch->visible && !ch->points.empty()) {
    const Range r = rangeOf(*ch);
    const librecam::CurvePoint* nearest = nullptr;
    double best = 7.0;
    for (const librecam::CurvePoint& pt : ch->points) {
      const double d = std::hypot(xOf(pt.frame) - event->position().x(), yOf(pt.value, r) - event->position().y());
      if (d < best) {
        best = d;
        nearest = &pt;
      }
    }
    if (nearest != nullptr) {
      if (!nearest->selected) {
        m_editor.select_point(*active, nearest->frame, extend);
        emit selectionChanged();
      }
      m_dragRange = r;
      m_editor.begin_drag();
      m_drag = Drag::kPoints;
      update();
      return;
    }
  }
  if (!extend) {
    m_editor.clear_selection();
    emit selectionChanged();
  }
  m_drag = Drag::kBox;
  update();
}

void CurvePlot::mouseMoveEvent(QMouseEvent* event) {
  const QPointF at = event->position();
  switch (m_drag) {
    case Drag::kPoints: {
      const QRectF p = plotRect();
      const double dv = -(at.y() - m_lastAt.y()) / p.height() * (m_dragRange.hi - m_dragRange.lo);
      if (std::abs(dv) > 0.0 && m_editor.drag_to(0, dv)) {
        emit edited();
      }
      break;
    }
    case Drag::kPan: {
      const double df = frameAt(m_lastAt.x()) - frameAt(at.x());
      m_first += df;
      m_last += df;
      break;
    }
    case Drag::kScrub:
      emit frameRequested(static_cast<int>(std::lround(frameAt(at.x()))));
      break;
    default:
      break;
  }
  m_lastAt = at;
  update();
}

void CurvePlot::mouseReleaseEvent(QMouseEvent* event) {
  if (m_drag == Drag::kPoints) {
    m_editor.end_drag();
    emit edited();
  } else if (m_drag == Drag::kBox) {
    const auto active = m_editor.active_channel_id();
    const librecam::CurveChannel* ch = active ? m_editor.find_channel(*active) : nullptr;
    if (ch != nullptr && (m_lastAt - m_pressAt).manhattanLength() > 3.0) {
      const Range r = rangeOf(*ch);
      const QRectF box = QRectF(m_pressAt, m_lastAt).normalized();
      m_editor.box_select(frameAt(box.left()), valueAt(box.bottom(), r), frameAt(box.right()), valueAt(box.top(), r),
                          *active, (event->modifiers() & Qt::ShiftModifier) != 0);
      emit selectionChanged();
    }
  }
  m_drag = Drag::kNone;
  update();
}

void CurvePlot::wheelEvent(QWheelEvent* event) {
  const double factor = event->angleDelta().y() > 0 ? 0.8 : 1.25;
  const double about = frameAt(event->position().x());
  m_first = about - (about - m_first) * factor;
  m_last = about + (m_last - about) * factor;
  if (m_last - m_first < 4.0) {
    m_last = m_first + 4.0;
  }
  update();
}

void CurvePlot::resizeEvent(QResizeEvent* event) {
  QWidget::resizeEvent(event);
  update();
}

}  // namespace LibreCam
