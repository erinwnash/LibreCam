#include "error_panel.hpp"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QButtonGroup>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QToolButton>
#include <QPainter>
#include <QPushButton>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <limits>

namespace librecam::app {

namespace {

double distance_to_segment(const QPointF& p, const QPointF& a, const QPointF& b) {
  const QPointF ab = b - a;
  const double len2 = ab.x() * ab.x() + ab.y() * ab.y();
  const double t = len2 > 0.0 ? std::clamp(((p.x() - a.x()) * ab.x() + (p.y() - a.y()) * ab.y()) / len2, 0.0, 1.0) : 0.0;
  const QPointF q = a + t * ab;
  return std::hypot(p.x() - q.x(), p.y() - q.y());
}

}  // namespace

ErrorGraph::ErrorGraph(QWidget* parent) : QWidget(parent) {
  setMouseTracking(false);
  setMinimumSize(420, 220);
  setFocusPolicy(Qt::ClickFocus);  // Delete and Esc act on the selected handles
  setToolTip(tr("Each line is one point's error over the shot; the red line is the limit. Select tool: click or box "
                "handles (Shift adds), drag to move them, Delete removes them. Add tool: click to put a handle there. "
                "Right-click a handle to remove it. Click a line to select that point (Shift adds)."));
}

void ErrorGraph::setTool(Tool tool) {
  m_tool = tool;
  setCursor(tool == Tool::kAdd ? Qt::CrossCursor : Qt::ArrowCursor);
}

int ErrorGraph::addHandle(const QPointF& data) {
  const double frame = std::clamp(data.x(), static_cast<double>(m_first), static_cast<double>(m_last));
  m_limit.emplace_back(frame, std::max(0.0, data.y()));
  const int added = static_cast<int>(m_limit.size()) - 1;
  std::set<int> keep = m_selectedHandles;
  m_selectedHandles = {added};
  sortLimit();
  const int index = *m_selectedHandles.begin();
  m_selectedHandles = keep;
  // Indices after the new handle moved up by one.
  std::set<int> shifted;
  for (const int i : m_selectedHandles) {
    shifted.insert(i >= index ? i + 1 : i);
  }
  m_selectedHandles = shifted;
  return index;
}

bool ErrorGraph::deleteSelectedHandles() {
  if (m_selectedHandles.empty() || m_limit.size() <= 2) {
    return false;
  }
  librecam::Session::ErrorCurve kept;
  for (std::size_t i = 0; i < m_limit.size(); ++i) {
    if (!m_selectedHandles.contains(static_cast<int>(i))) {
      kept.push_back(m_limit[i]);
    }
  }
  // Two handles always stay: when everything else was selected, the ends are kept.
  if (kept.size() < 2) {
    kept = {m_limit.front(), m_limit.back()};
  }
  m_limit = std::move(kept);
  m_selectedHandles.clear();
  update();
  emit limitChanged();
  emit handleSelectionChanged();
  return true;
}

void ErrorGraph::keyPressEvent(QKeyEvent* event) {
  if (event->key() == Qt::Key_Delete || event->key() == Qt::Key_Backspace) {
    deleteSelectedHandles();
    return;
  }
  if (event->key() == Qt::Key_F && event->modifiers() == Qt::NoModifier) {
    fitToView();
    return;
  }
  if (event->key() == Qt::Key_Escape && !m_selectedHandles.empty()) {
    m_selectedHandles.clear();
    update();
    emit handleSelectionChanged();
    return;
  }
  QWidget::keyPressEvent(event);
}

void ErrorGraph::setData(std::vector<librecam::Session::TrackError> errors, int firstFrame, int lastFrame) {
  m_errors = std::move(errors);
  m_first = firstFrame;
  m_last = std::max(lastFrame, firstFrame + 1);
  m_top = topFor(!m_fitted);
  update();
}

double ErrorGraph::topFor(bool withLimit) const {
  double top = 0.0;
  for (const auto& t : m_errors) {
    for (const auto& [f, px] : t.by_frame) {
      top = std::max(top, px);
    }
  }
  if (withLimit || top <= 0.0) {
    for (const auto& [f, px] : m_limit) {
      top = std::max(top, px);
    }
  }
  // No floor at a whole pixel: a solve at a tenth of a pixel fills the graph instead of hugging the bottom.
  return std::max(top * 1.1, 0.01);
}

void ErrorGraph::fitToView() {
  m_fitted = true;
  m_top = topFor(false);
  update();
}

void ErrorGraph::setSelected(std::set<int> ids) {
  m_selected = std::move(ids);
  update();
}

void ErrorGraph::setLimit(librecam::Session::ErrorCurve limit) {
  m_limit = std::move(limit);
  m_selectedHandles.clear();
  emit handleSelectionChanged();
  sortLimit();
  m_fitted = false;  // a new limit is shown with the errors again
  m_top = topFor(true);
  update();
  emit limitChanged();
}

void ErrorGraph::sortLimit() {
  std::vector<std::pair<std::pair<double, double>, bool>> tagged;
  for (std::size_t i = 0; i < m_limit.size(); ++i) {
    tagged.emplace_back(m_limit[i], m_selectedHandles.contains(static_cast<int>(i)));
  }
  std::stable_sort(tagged.begin(), tagged.end(), [](const auto& a, const auto& b) { return a.first.first < b.first.first; });
  m_selectedHandles.clear();
  for (std::size_t i = 0; i < tagged.size(); ++i) {
    m_limit[i] = tagged[i].first;
    if (tagged[i].second) {
      m_selectedHandles.insert(static_cast<int>(i));
    }
  }
}

QRectF ErrorGraph::plot() const {
  return QRectF(46.0, 10.0, std::max(10.0, width() - 56.0), std::max(10.0, height() - 38.0));
}

QPointF ErrorGraph::toScreen(double frame, double px) const {
  const QRectF r = plot();
  return {r.left() + (frame - m_first) / (m_last - m_first) * r.width(), r.bottom() - px / m_top * r.height()};
}

QPointF ErrorGraph::handleOnScreen(std::size_t index) const {
  const QPointF at = toScreen(m_limit[index].first, m_limit[index].second);
  return {at.x(), std::max(at.y(), plot().top())};
}

QPointF ErrorGraph::toData(const QPointF& screen) const {
  const QRectF r = plot();
  return {m_first + (screen.x() - r.left()) / r.width() * (m_last - m_first), (r.bottom() - screen.y()) / r.height() * m_top};
}

int ErrorGraph::handleAt(const QPointF& screen) const {
  for (std::size_t i = 0; i < m_limit.size(); ++i) {
    const QPointF h = handleOnScreen(i);
    if (std::hypot(h.x() - screen.x(), h.y() - screen.y()) <= 8.0) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int ErrorGraph::segmentAt(const QPointF& screen) const {
  for (std::size_t i = 0; i + 1 < m_limit.size(); ++i) {
    if (distance_to_segment(screen, toScreen(m_limit[i].first, m_limit[i].second),
                            toScreen(m_limit[i + 1].first, m_limit[i + 1].second)) <= 6.0) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int ErrorGraph::trackAt(const QPointF& screen) const {
  int best = -1;
  double best_distance = 5.0;
  for (const auto& t : m_errors) {
    for (std::size_t i = 0; i + 1 < t.by_frame.size(); ++i) {
      const double d = distance_to_segment(screen, toScreen(t.by_frame[i].first, t.by_frame[i].second),
                                           toScreen(t.by_frame[i + 1].first, t.by_frame[i + 1].second));
      if (d < best_distance) {
        best_distance = d;
        best = t.id;
      }
    }
  }
  return best;
}

void ErrorGraph::paintEvent(QPaintEvent* /*event*/) {
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  painter.fillRect(rect(), QColor(24, 24, 28));
  const QRectF r = plot();
  painter.setPen(QPen(QColor(60, 60, 68), 1.0));
  const int rows = 5;
  for (int i = 0; i <= rows; ++i) {
    const double px = m_top * i / rows;
    const QPointF left = toScreen(m_first, px);
    painter.drawLine(QPointF(r.left(), left.y()), QPointF(r.right(), left.y()));
    painter.setPen(QColor(170, 170, 180));
    painter.drawText(QRectF(0, left.y() - 8, r.left() - 4, 16), Qt::AlignRight | Qt::AlignVCenter, QString::number(px, 'f', m_top < 0.2 ? 3 : 2));
    painter.setPen(QPen(QColor(60, 60, 68), 1.0));
  }
  painter.setPen(QColor(170, 170, 180));
  painter.drawText(QRectF(r.left(), r.bottom() + 4, 80, 18), Qt::AlignLeft, QString::number(m_first));
  painter.drawText(QRectF(r.right() - 80, r.bottom() + 4, 80, 18), Qt::AlignRight, QString::number(m_last));
  painter.drawText(QRectF(r.left() + 80, r.bottom() + 4, r.width() - 160, 18), Qt::AlignCenter, tr("frame      error (px)"));

  painter.save();
  painter.setClipRect(r.adjusted(-1, -1, 1, 1));
  const auto draw_track = [&](const librecam::Session::TrackError& t, const QColor& calm, const QColor& hot, double width) {
    for (std::size_t i = 0; i + 1 < t.by_frame.size(); ++i) {
      const auto& a = t.by_frame[i];
      const auto& b = t.by_frame[i + 1];
      const bool over = a.second > librecam::Session::error_limit(m_limit, a.first) ||
                        b.second > librecam::Session::error_limit(m_limit, b.first);
      painter.setPen(QPen(over ? hot : calm, width));
      painter.drawLine(toScreen(a.first, a.second), toScreen(b.first, b.second));
    }
  };
  for (const auto& t : m_errors) {
    if (!m_selected.contains(t.id)) {
      draw_track(t, QColor(130, 150, 190, 70), QColor(255, 150, 60, 140), 1.0);
    }
  }
  for (const auto& t : m_errors) {
    if (m_selected.contains(t.id)) {
      draw_track(t, QColor(90, 200, 255), QColor(255, 220, 90), 2.0);
    }
  }
  painter.restore();

  painter.save();
  painter.setClipRect(r.adjusted(-1, -1, 1, 1));
  painter.setPen(QPen(QColor(235, 70, 70), 2.5));
  for (std::size_t i = 0; i + 1 < m_limit.size(); ++i) {
    painter.drawLine(toScreen(m_limit[i].first, m_limit[i].second), toScreen(m_limit[i + 1].first, m_limit[i + 1].second));
  }
  painter.restore();
  for (std::size_t i = 0; i < m_limit.size(); ++i) {
    const bool chosen = m_selectedHandles.contains(static_cast<int>(i));
    painter.setBrush(chosen ? QColor(255, 220, 90) : QColor(235, 70, 70));
    painter.setPen(QPen(chosen ? QColor(20, 20, 20) : QColor(255, 255, 255), chosen ? 1.5 : 1.0));
    const double radius = chosen ? 6.5 : 5.0;
    painter.drawEllipse(handleOnScreen(i), radius, radius);
  }
  if (m_drag == Drag::kBox) {
    painter.setBrush(QColor(255, 220, 90, 40));
    painter.setPen(QPen(QColor(255, 220, 90), 1.0, Qt::DashLine));
    painter.drawRect(QRectF(m_boxFrom, m_dragLast).normalized());
  }
  if (m_errors.empty()) {
    painter.setPen(QColor(150, 150, 160));
    painter.drawText(rect(), Qt::AlignCenter, tr("Solve to see each point's error"));
  }
}

void ErrorGraph::mousePressEvent(QMouseEvent* event) {
  const QPointF at = event->position();
  if (event->button() == Qt::RightButton) {
    const int h = handleAt(at);
    if (h >= 0 && m_limit.size() > 2) {
      m_limit.erase(m_limit.begin() + h);
      m_selectedHandles.clear();
      update();
      emit limitChanged();
      emit handleSelectionChanged();
    }
    return;
  }
  if (event->button() != Qt::LeftButton) {
    return;
  }
  setFocus();
  m_dragLast = at;
  const bool shift = (event->modifiers() & Qt::ShiftModifier) != 0;
  if (m_tool == Tool::kAdd && plot().contains(at) && handleAt(at) < 0) {
    // Add: a handle where the click is, selected and held, so it can be dragged into place at once.
    const int index = addHandle(toData(at));
    m_selectedHandles = {index};
    m_drag = Drag::kHandle;
    m_dragIndex = index;
    update();
    emit limitChanged();
    emit handleSelectionChanged();
    return;
  }
  if (const int h = handleAt(at); h >= 0) {
    if (shift) {
      if (!m_selectedHandles.erase(h)) {
        m_selectedHandles.insert(h);
      }
    } else if (!m_selectedHandles.contains(h)) {
      m_selectedHandles = {h};
    }
    if (m_selectedHandles.contains(h)) {
      m_drag = Drag::kHandle;
      m_dragIndex = h;
    }
    update();
    emit handleSelectionChanged();
    return;
  }
  if (const int s = segmentAt(at); s >= 0) {
    m_drag = Drag::kSegment;
    m_dragIndex = s;
    return;
  }
  if (const int id = trackAt(at); id >= 0) {
    emit trackClicked(id, shift);
    return;
  }
  // Empty plot: a box picks the handles inside it (Shift keeps those already picked).
  m_drag = Drag::kBox;
  m_boxFrom = at;
  m_boxBase = shift ? m_selectedHandles : std::set<int>{};
  m_selectedHandles = m_boxBase;
  update();
  emit handleSelectionChanged();
}

void ErrorGraph::mouseMoveEvent(QMouseEvent* event) {
  if (m_drag == Drag::kBox) {
    m_dragLast = event->position();
    const QRectF box = QRectF(m_boxFrom, m_dragLast).normalized();
    m_selectedHandles = m_boxBase;
    for (std::size_t i = 0; i < m_limit.size(); ++i) {
      if (box.contains(handleOnScreen(i))) {
        m_selectedHandles.insert(static_cast<int>(i));
      }
    }
    update();
    emit handleSelectionChanged();
    return;
  }
  if (m_drag == Drag::kNone || m_dragIndex < 0) {
    return;
  }
  const QPointF now = toData(event->position());
  const QPointF before = toData(m_dragLast);
  double dx = now.x() - before.x();
  double dy = now.y() - before.y();
  const std::size_t i = static_cast<std::size_t>(m_dragIndex);
  if (m_drag == Drag::kHandle) {
    // Every selected handle moves together; sideways only as far as the nearest handle not moving with them.
    std::set<int> moving = m_selectedHandles;
    moving.insert(static_cast<int>(i));
    double lo = -std::numeric_limits<double>::infinity();
    double hi = std::numeric_limits<double>::infinity();
    double lowest = std::numeric_limits<double>::infinity();
    for (const int k : moving) {
      const auto u = static_cast<std::size_t>(k);
      const double left = u == 0 ? m_first : (moving.contains(k - 1) ? -std::numeric_limits<double>::infinity() : m_limit[u - 1].first);
      const double right = u + 1 == m_limit.size() ? m_last
                                                   : (moving.contains(k + 1) ? std::numeric_limits<double>::infinity() : m_limit[u + 1].first);
      lo = std::max(lo, left - m_limit[u].first);
      hi = std::min(hi, right - m_limit[u].first);
      lowest = std::min(lowest, m_limit[u].second);
    }
    dx = std::clamp(dx, std::min(0.0, lo), std::max(0.0, hi));
    dy = std::max(dy, -lowest);
    for (const int k : moving) {
      m_limit[static_cast<std::size_t>(k)].first += dx;
      m_limit[static_cast<std::size_t>(k)].second += dy;
    }
  } else {
    const std::size_t j = i + 1;
    const double lo = (i > 0 ? m_limit[i - 1].first : m_first) - m_limit[i].first;
    const double hi = (j + 1 < m_limit.size() ? m_limit[j + 1].first : m_last) - m_limit[j].first;
    dx = std::clamp(dx, lo, std::max(lo, hi));
    dy = std::max(dy, -std::min(m_limit[i].second, m_limit[j].second));
    m_limit[i].first += dx;
    m_limit[j].first += dx;
    m_limit[i].second += dy;
    m_limit[j].second += dy;
  }
  m_dragLast = event->position();
  update();
  emit limitChanged();
}

void ErrorGraph::mouseReleaseEvent(QMouseEvent* /*event*/) {
  const bool box = m_drag == Drag::kBox;
  m_drag = Drag::kNone;
  m_dragIndex = -1;
  if (box) {
    update();
  }
}

void ErrorGraph::mouseDoubleClickEvent(QMouseEvent* event) {
  // The Add tool puts a handle on the first click already; double-click adds one with the Select tool.
  if (event->button() != Qt::LeftButton || m_tool == Tool::kAdd || !plot().contains(event->position())) {
    return;
  }
  m_selectedHandles = {addHandle(toData(event->position()))};
  m_drag = Drag::kNone;
  update();
  emit limitChanged();
  emit handleSelectionChanged();
}

ErrorPanel::ErrorPanel(librecam::Session& session, Hooks hooks, QWidget* parent)
    : QDialog(parent, Qt::Tool), m_session(session), m_hooks(std::move(hooks)) {
  setWindowTitle(tr("Error graph: every point, every frame"));
  resize(820, 460);
  auto* root = new QVBoxLayout(this);
  m_graph = new ErrorGraph(this);  // first: the tool buttons switch its tool as they are set up
  // The limit's tools, above the graph where they are seen: pick handles, or add them.
  {
    auto* tools = new QHBoxLayout();
    tools->addWidget(new QLabel(tr("Limit:"), this));
    auto* group = new QButtonGroup(this);
    const auto toolButton = [this, tools, group](const QString& text, const QString& tip, ErrorGraph::Tool tool) {
      auto* b = new QToolButton(this);
      b->setText(text);
      b->setToolTip(tip);
      b->setCheckable(true);
      b->setToolButtonStyle(Qt::ToolButtonTextOnly);
      // The tool in use reads at a glance: the theme's highlight, not a near-identical pressed look.
      b->setStyleSheet(QStringLiteral("QToolButton { padding: 3px 10px; } "
                                      "QToolButton:checked { background: palette(highlight); color: palette(highlighted-text); }"));
      group->addButton(b);
      tools->addWidget(b);
      connect(b, &QToolButton::toggled, this, [this, tool](bool on) {
        if (on) {
          m_graph->setTool(tool);
        }
      });
      return b;
    };
    QToolButton* select = toolButton(tr("Select points"),
                                     tr("Click a handle on the red limit, Shift-click to add more, or drag a box round "
                                        "several; drag to move them together."),
                                     ErrorGraph::Tool::kSelect);
    toolButton(tr("Add points"),
               tr("Click on the graph to put a handle on the limit there, and drag it into place: tighter where the "
                  "shot struggles, looser where it is fine."),
               ErrorGraph::Tool::kAdd);
    select->setChecked(true);
    m_deleteHandles = new QPushButton(tr("Delete points"), this);
    m_deleteHandles->setToolTip(tr("Remove the selected handles from the limit (Delete). The two ends always stay."));
    m_deleteHandles->setEnabled(false);
    connect(m_deleteHandles, &QPushButton::clicked, this, [this] { m_graph->deleteSelectedHandles(); });
    tools->addWidget(m_deleteHandles);
    tools->addStretch(1);
    auto* fit = new QPushButton(tr("Fit to view"), this);
    fit->setToolTip(tr("Scale the graph to the errors (F), so small errors fill it. A limit above them sits on the top "
                       "edge; setting the flat limit shows it in full again."));
    connect(fit, &QPushButton::clicked, this, [this] { m_graph->fitToView(); });
    tools->addWidget(fit);
    root->addLayout(tools);
  }
  root->addWidget(m_graph, 1);
  connect(m_graph, &ErrorGraph::handleSelectionChanged, this,
          [this] { m_deleteHandles->setEnabled(m_graph->selectedHandleCount() > 0); });

  auto* row = new QHBoxLayout();
  row->addWidget(new QLabel(tr("Flat limit"), this));
  m_flat = new QDoubleSpinBox(this);
  m_flat->setRange(0.01, 10000.0);
  m_flat->setDecimals(2);
  m_flat->setSingleStep(0.25);
  m_flat->setSuffix(tr(" px"));
  m_flat->setValue(2.0);
  m_flat->setKeyboardTracking(false);
  m_flat->setToolTip(tr("Puts the limit back to a straight line at this error."));
  connect(m_flat, &QDoubleSpinBox::valueChanged, this, [this](double v) {
    m_graph->setLimit({{m_session.first_frame(), v}, {m_session.last_frame(), v}});
  });
  row->addWidget(m_flat);
  m_onlySelected = new QCheckBox(tr("trim only the selected points"), this);
  row->addWidget(m_onlySelected);
  row->addStretch(1);
  auto* select = new QPushButton(tr("Select points over the limit"), this);
  connect(select, &QPushButton::clicked, this, [this] {
    if (m_hooks.select) {
      m_hooks.select(m_session.tracks_over_error(m_graph->limit()));
    }
  });
  row->addWidget(select);
  auto* trim = new QPushButton(tr("Trim: switch off frames over the limit"), this);
  trim->setToolTip(tr("Takes those frames of those points out of the solve (undo it from the Point menu). Then Refine "
                      "to solve again from this solve."));
  connect(trim, &QPushButton::clicked, this, [this] {
    std::vector<int> only;
    if (m_onlySelected->isChecked() && m_hooks.selection) {
      only = m_hooks.selection();
      if (only.empty()) {
        m_counts->setText(tr("Nothing is selected to trim."));
        return;
      }
    }
    const auto report = m_session.trim_by_error(m_graph->limit(), only);
    if (m_hooks.trimmed) {
      m_hooks.trimmed(report.frames, report.tracks);
    }
    reload();
    m_counts->setText(tr("%1 frames of %2 points switched off. Refine (Shift+S) to solve again from this solve, "
                         "or Solve (S) to start over.")
                          .arg(report.frames)
                          .arg(report.tracks));
  });
  row->addWidget(trim);
  auto* refine = new QPushButton(tr("Refine from this solve"), this);
  refine->setToolTip(tr("Solve again starting from the current solve, with the trimmed frames left out (Shift+S). "
                        "The camera, points and world stay where they are and only settle; a fresh Solve (S) starts over."));
  connect(refine, &QPushButton::clicked, this, [this] {
    if (m_hooks.refine) {
      m_hooks.refine();
    }
  });
  row->addWidget(refine);
  root->addLayout(row);
  m_counts = new QLabel(this);
  root->addWidget(m_counts);

  connect(m_graph, &ErrorGraph::limitChanged, this, [this] { updateCounts(); });
  connect(m_graph, &ErrorGraph::trackClicked, this, [this](int id, bool add) {
    if (!m_hooks.select) {
      return;
    }
    std::vector<int> ids = add && m_hooks.selection ? m_hooks.selection() : std::vector<int>{};
    if (std::find(ids.begin(), ids.end(), id) == ids.end()) {
      ids.push_back(id);
    }
    m_hooks.select(ids);
  });
}

void ErrorPanel::reload() {
  m_cache = m_session.track_errors();
  const auto& errors = m_cache;
  if (m_graph->limit().empty() && !errors.empty()) {
    std::vector<double> all;
    for (const auto& t : errors) {
      for (const auto& [f, px] : t.by_frame) {
        all.push_back(px);
      }
    }
    std::nth_element(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(all.size() / 2), all.end());
    const double start = std::max(0.5, 3.0 * all[all.size() / 2]);
    m_flat->blockSignals(true);
    m_flat->setValue(start);
    m_flat->blockSignals(false);
    m_graph->setLimit({{m_session.first_frame(), start}, {m_session.last_frame(), start}});
  }
  m_graph->setData(m_cache, m_session.has_sequence() ? m_session.first_frame() : 0,
                   m_session.has_sequence() ? m_session.last_frame() : 1);
  if (m_hooks.selection) {
    const auto ids = m_hooks.selection();
    m_graph->setSelected(std::set<int>(ids.begin(), ids.end()));
  }
  updateCounts();
}

void ErrorPanel::updateCounts() {
  int tracks = 0;
  int frames = 0;
  for (const auto& t : m_cache) {
    int over = 0;
    for (const auto& [f, px] : t.by_frame) {
      over += px > librecam::Session::error_limit(m_graph->limit(), f) ? 1 : 0;
    }
    tracks += over > 0 ? 1 : 0;
    frames += over;
  }
  m_counts->setText(tr("%1 points go over the limit, on %2 frames in all.").arg(tracks).arg(frames));
}

}  // namespace librecam::app
