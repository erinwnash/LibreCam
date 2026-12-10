#include "plate_view.hpp"

#include "group_outline.hpp"

#include <QKeyEvent>
#include <QLineF>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>

namespace LibreCam {

Loupe::Loupe(QWidget* parent) : QFrame(parent) {
  setFrameStyle(QFrame::Box | QFrame::Plain);
  setFixedSize(kAcross * kZoom + 2, kAcross * kZoom + kTitle + 2);
  setAttribute(Qt::WA_NoMousePropagation);
  setCursor(Qt::ArrowCursor);
}

void Loupe::look(const QImage& image, const QPointF& position, const QString& label) {
  m_image = image;
  m_position = position;
  m_label = label;
  update();
}

void Loupe::paintEvent(QPaintEvent* /*event*/) {
  QPainter p(this);
  p.fillRect(rect(), Qt::black);
  QFont small = font();
  small.setPointSizeF(std::max(6.0, small.pointSizeF() - 1.5));
  p.setFont(small);
  p.setPen(QColor(220, 220, 230));
  p.drawText(QRect(4, 0, width() - 8, kTitle), Qt::AlignVCenter | Qt::AlignLeft, m_label);
  if (m_image.isNull()) {
    return;
  }
  const int cx = static_cast<int>(std::lround(m_position.x()));
  const int cy = static_cast<int>(std::lround(m_position.y()));
  const int half = kAcross / 2;
  p.translate(1, kTitle + 1);
  for (int j = 0; j < kAcross; ++j) {
    for (int i = 0; i < kAcross; ++i) {
      const int x = cx - half + i;
      const int y = cy - half + j;
      const QColor c = (x >= 0 && y >= 0 && x < m_image.width() && y < m_image.height())
                           ? QColor(m_image.pixel(x, y))
                           : QColor(40, 40, 48);
      p.fillRect(i * kZoom, j * kZoom, kZoom, kZoom, c);
    }
  }
  p.setPen(QPen(QColor(255, 255, 255, 40), 1));
  for (int k = 0; k <= kAcross; ++k) {
    p.drawLine(k * kZoom, 0, k * kZoom, kAcross * kZoom);
    p.drawLine(0, k * kZoom, kAcross * kZoom, k * kZoom);
  }
  // The cross sits at the exact position: pixel centres are at whole coordinates.
  const double px = (m_position.x() - cx + half + 0.5) * kZoom;
  const double py = (m_position.y() - cy + half + 0.5) * kZoom;
  p.setRenderHint(QPainter::Antialiasing);
  p.setPen(QPen(QColor(255, 60, 60), 1.5));
  p.drawLine(QPointF(px - 7, py), QPointF(px + 7, py));
  p.drawLine(QPointF(px, py - 7), QPointF(px, py + 7));
  p.setPen(QPen(QColor(255, 255, 255, 160), 1.0));
  p.drawEllipse(QPointF(px, py), 3.0, 3.0);
}

void Loupe::mousePressEvent(QMouseEvent* event) {
  m_grab = event->position().toPoint();
}

void Loupe::mouseMoveEvent(QMouseEvent* event) {
  if (!(event->buttons() & Qt::LeftButton) || m_grab.y() > kTitle || parentWidget() == nullptr) {
    return;
  }
  QPoint to = mapToParent(event->position().toPoint() - m_grab);
  to.setX(std::clamp(to.x(), 0, std::max(0, parentWidget()->width() - width())));
  to.setY(std::clamp(to.y(), 0, std::max(0, parentWidget()->height() - height())));
  move(to);
  m_moved = true;
}

PlateView::PlateView(QWidget* parent) : QWidget(parent) {
  setMinimumSize(320, 240);
  setAutoFillBackground(false);
  setFocusPolicy(Qt::StrongFocus);
  setMouseTracking(true);  // the cursor shows a resize arrow over a tracker box's handles
  m_loupe = new Loupe(this);
  m_loupe->hide();
}

void PlateView::setImage(const QImage& image) {
  m_image = image;
  syncTransform();
  update();
  refreshLoupe();
}

void PlateView::setMarkers(std::vector<librecam::Marker> markers) {
  m_markers = std::move(markers);
  followIfNeeded();
  update();
  refreshLoupe();
}

void PlateView::setSelected(int trackId) {
  m_selected = trackId;
  followIfNeeded();
  update();
  refreshLoupe();
}

void PlateView::setEditable(bool editable) {
  m_editable = editable;
  if (!editable) {
    m_dragging = false;
  }
  update();
}

void PlateView::setLoupeVisible(bool visible) {
  m_loupeOn = visible;
  refreshLoupe();
}

void PlateView::setFrameLabel(int frame) {
  m_frame = frame;
  refreshLoupe();
}

void PlateView::resizeEvent(QResizeEvent* /*event*/) {
  syncTransform();
  // Keep it in the bottom right (the top corners carry the badges) until the user has moved it, and
  // inside the view always.
  if (m_loupe == nullptr) {
    return;
  }
  if (m_loupe->userMoved()) {
    m_loupe->move(std::clamp(m_loupe->x(), 0, std::max(0, width() - m_loupe->width())),
                  std::clamp(m_loupe->y(), 0, std::max(0, height() - m_loupe->height())));
  } else {
    m_loupe->move(std::max(0, width() - m_loupe->width() - 8), std::max(0, height() - m_loupe->height() - 8));
  }
}

void PlateView::syncTransform() {
  if (!m_image.isNull()) {
    m_xf.set_sizes(width(), height(), m_image.width(), m_image.height());
  }
}

QRectF PlateView::imageRect() const {
  const Rect2 r = m_xf.image_rect();
  return {r.left, r.top, r.width, r.height};
}

void PlateView::followIfNeeded() {
  if (!m_follow || !m_xf.zoomed_in() || m_dragging || m_boxDragging || m_image.isNull()) {
    return;
  }
  for (const librecam::Marker& m : m_markers) {
    if (m.track_id == m_selected) {
      if (m_followSolved && m.projected) {
        m_xf.centre_on({m.px + 0.5, m.py + 0.5});
      } else {
        m_xf.centre_on({m.x + 0.5, m.y + 0.5});
      }
      return;
    }
  }
}

void PlateView::zoomFit() {
  m_xf.fit();
  update();
  emit zoomChanged(m_xf.zoom());
}

void PlateView::zoomActual() {
  m_xf.actual_size();
  followIfNeeded();
  update();
  emit zoomChanged(m_xf.zoom());
}

void PlateView::zoomBy(double factor) {
  m_xf.zoom_about({width() / 2.0, height() / 2.0}, factor);
  followIfNeeded();
  update();
  emit zoomChanged(m_xf.zoom());
}

void PlateView::setFollowSolved(bool solved) {
  m_followSolved = solved;
  followIfNeeded();
  update();
}

void PlateView::setFollowSelected(bool follow) {
  m_follow = follow;
  followIfNeeded();
  update();
}

void PlateView::setSelectedRegions(int trackId, double patternHalfW, double patternHalfH,
                                   double searchHalfW, double searchHalfH, double patternOffsetX,
                                   double patternOffsetY, double searchOffsetX, double searchOffsetY) {
  m_regions.valid = true;
  m_regions.track = trackId;
  m_regions.pattern = {patternHalfW, patternHalfH};
  m_regions.search = {searchHalfW, searchHalfH};
  m_regions.patternOffset = QPointF(patternOffsetX, patternOffsetY);
  m_regions.searchOffset = QPointF(searchOffsetX, searchOffsetY);
  update();
}

void PlateView::setTool(PlateTool tool) {
  if (tool != PlateTool::kRoto) {
    m_roto.reset();  // a mask being drawn is dropped when the tool changes
  }
  m_tool = tool;
  m_shaping = false;
  m_shape.clear();
  if (tool == PlateTool::kAdd) {
    setCursor(Qt::CrossCursor);
  } else if (tool == PlateTool::kSelect) {
    unsetCursor();
  } else {
    setCursor(Qt::CrossCursor);
  }
  update();
}

void PlateView::setSelectedSet(std::set<int> ids) {
  m_selectedSet = std::move(ids);
  update();
}

void PlateView::setIsolate(bool isolate) {
  m_isolate = isolate;
  update();
}

void PlateView::setMarkerColours(const QColor& tracked, const QColor& solved) {
  m_trackedColour = tracked;
  m_solvedColour = solved;
  update();
}

void PlateView::setRegionOutline(std::vector<QPointF> outline) {
  m_regionOutline = std::move(outline);
  update();
}

void PlateView::setMoreRegionOutlines(std::vector<std::vector<QPointF>> outlines) {
  m_moreRegionOutlines = std::move(outlines);
  update();
}

void PlateView::setPreviewPoints(std::vector<QPointF> points) {
  m_preview = std::move(points);
  update();
}

void PlateView::setPreviewSelected(std::set<int> picked) {
  m_previewPicked = std::move(picked);
  update();
}

int PlateView::nearestPreview(const QPointF& p) const {
  const QRectF target = imageRect();
  const double scale = target.width() / m_image.width();
  int best = -1;
  double best_distance = 10.0;  // widget pixels
  for (std::size_t i = 0; i < m_preview.size(); ++i) {
    const QPointF c(target.left() + (m_preview[i].x() + 0.5) * scale, target.top() + (m_preview[i].y() + 0.5) * scale);
    const double d = std::hypot(c.x() - p.x(), c.y() - p.y());
    if (d < best_distance) {
      best_distance = d;
      best = static_cast<int>(i);
    }
  }
  return best;
}

void PlateView::setLiveMarks(std::vector<LiveDot> points) {
  m_live = std::move(points);
  update();
}

void PlateView::followPoint(const QPointF& imagePosition) {
  if (!m_xf.zoomed_in() || m_dragging || m_boxDragging || m_panning || m_image.isNull()) {
    return;
  }
  m_xf.centre_on({imagePosition.x() + 0.5, imagePosition.y() + 0.5});
  update();
}

void PlateView::clearRegions() {
  m_regions.valid = false;
  m_boxDragging = false;
  update();
}

void PlateView::setOtherBoxes(std::vector<OtherBox> boxes) {
  m_otherBoxes = std::move(boxes);
  update();
}

void PlateView::setBoxesVisible(bool visible) {
  m_boxesVisible = visible;
  m_boxDragging = false;
  update();
}

std::optional<Rect2> PlateView::boxRect(bool search) const {
  const auto at = selectedPosition();
  if (!m_boxesVisible || !m_regions.valid || !at.has_value() || m_image.isNull()) {
    return std::nullopt;
  }
  const QRectF target = imageRect();
  const double scale = target.width() / m_image.width();
  const HalfSize half = search ? m_regions.search : m_regions.pattern;
  const QPointF off = search ? m_regions.searchOffset : m_regions.patternOffset;
  const double cx = target.left() + (at->x() + off.x() + 0.5) * scale;
  const double cy = target.top() + (at->y() + off.y() + 0.5) * scale;
  return Rect2{cx - half.width * scale, cy - half.height * scale, 2.0 * half.width * scale,
               2.0 * half.height * scale};
}

BoxHandle PlateView::handleAt(const QPointF& widgetPoint, bool* onSearch) const {
  const Point2 p{widgetPoint.x(), widgetPoint.y()};
  for (const bool search : {false, true}) {  // the inner box wins where the two are close
    if (const auto box = boxRect(search)) {
      const BoxHandle handle = hit_box_handle(*box, p, 6.0);
      if (handle != BoxHandle::kNone) {
        if (onSearch != nullptr) {
          *onSearch = search;
        }
        return handle;
      }
    }
  }
  return BoxHandle::kNone;
}

void PlateView::wheelEvent(QWheelEvent* event) {
  if (m_image.isNull()) {
    return;
  }
  const double factor = std::pow(1.2, event->angleDelta().y() / 120.0);
  // Following a track, the zoom is about the track (kept at the centre); otherwise about the cursor.
  const bool following = m_follow && m_xf.zoomed_in() && selectedPosition().has_value();
  const QPointF at = following ? QPointF(width() / 2.0, height() / 2.0) : event->position();
  m_xf.zoom_about({at.x(), at.y()}, factor);
  followIfNeeded();
  update();
  refreshLoupe();
  emit zoomChanged(m_xf.zoom());
  event->accept();
}

void PlateView::keyReleaseEvent(QKeyEvent* event) {
  if (event->key() == Qt::Key_Space && !event->isAutoRepeat()) {
    m_spaceDown = false;
    if (!m_panning) {
      unsetCursor();
    }
    event->accept();
    return;
  }
  QWidget::keyReleaseEvent(event);
}

std::optional<QPointF> PlateView::widgetPositionOf(int trackId) const {
  if (m_image.isNull()) {
    return std::nullopt;
  }
  const QRectF target = imageRect();
  const double scale = target.width() / m_image.width();
  for (const librecam::Marker& m : m_markers) {
    if (m.track_id == trackId) {
      return QPointF(target.left() + (m.x + 0.5) * scale, target.top() + (m.y + 0.5) * scale);
    }
  }
  return std::nullopt;
}

QPointF PlateView::toImage(const QPointF& p) const {
  const QRectF target = imageRect();
  const double scale = target.width() / m_image.width();
  return {(p.x() - target.left()) / scale - 0.5, (p.y() - target.top()) / scale - 0.5};
}

std::optional<QPointF> PlateView::selectedPosition() const {
  if (m_dragging) {
    return m_dragNow;
  }
  for (const librecam::Marker& m : m_markers) {
    if (m.track_id == m_selected) {
      return QPointF(m.x, m.y);
    }
  }
  return std::nullopt;
}

int PlateView::nearestMarker(const QPointF& p) const {
  const QRectF target = imageRect();
  const double scale = target.width() / m_image.width();
  int best = -1;
  double best_distance = 12.0;  // widget pixels
  for (const librecam::Marker& m : m_markers) {
    if (m_isolate && m.track_id != m_selected && m_selectedSet.count(m.track_id) == 0) {
      continue;  // hidden by Isolate: it cannot be picked either
    }
    if (m_hidden.count(m.track_id) != 0) {
      continue;  // its group is switched off
    }
    const QPointF c(target.left() + (m.x + 0.5) * scale, target.top() + (m.y + 0.5) * scale);
    const double d = std::hypot(c.x() - p.x(), c.y() - p.y());
    if (d < best_distance) {
      best_distance = d;
      best = m.track_id;
    }
  }
  return best;
}

void PlateView::refreshLoupe() {
  if (m_loupe == nullptr) {
    return;
  }
  const auto at = selectedPosition();
  if (!m_loupeOn || !at.has_value() || m_image.isNull()) {
    m_loupe->hide();
    return;
  }
  m_loupe->look(m_image, *at,
                tr("#%1 f%2  %3, %4")
                    .arg(m_selected)
                    .arg(m_frame)
                    .arg(at->x(), 0, 'f', 3)
                    .arg(at->y(), 0, 'f', 3));
  m_loupe->QWidget::show();
  m_loupe->raise();
}

void PlateView::mousePressEvent(QMouseEvent* event) {
  setFocus();
  if (m_image.isNull()) {
    return;
  }
  // The middle button, or Space and the left button, drags the plate around.
  if (event->button() == Qt::MiddleButton || (event->button() == Qt::LeftButton && m_spaceDown)) {
    m_panning = true;
    m_panLast = event->position();
    setCursor(Qt::ClosedHandCursor);
    return;
  }
  if (event->button() == Qt::RightButton) {
    if (m_regions.valid && m_editable && m_selected >= 0 && nearestMarker(event->position()) == m_selected &&
        (m_regions.patternOffset.x() != 0.0 || m_regions.patternOffset.y() != 0.0)) {
      emit patternOffsetCleared(m_selected);  // right-click on an offset point: back onto the point
      return;
    }
    emit contextRequested(nearestMarker(event->position()), toImage(event->position()),
                          event->globalPosition().toPoint());
    return;
  }
  if (event->button() != Qt::LeftButton) {
    return;
  }
  // Ctrl and drag a rig joint: pose the rig (the joint above turns to follow).
  if ((event->modifiers() & Qt::ControlModifier) != 0 && !m_rigJoints.empty()) {
    const QRectF rect = imageRect();
    const double zoomed = rect.width() / std::max(1, m_image.width());
    for (std::size_t j = 0; j < m_rigJoints.size(); ++j) {
      const librecam::Vec2& v = m_rigJoints[j];
      const QPointF at(rect.left() + (v.x() + 0.5) * zoomed, rect.top() + (v.y() + 0.5) * zoomed);
      if (v.allFinite() && QLineF(at, event->position()).length() <= 9.0) {
        m_rigDrag = static_cast<int>(j);
        setCursor(Qt::ClosedHandCursor);
        return;
      }
    }
  }
  const QRectF target = imageRect();
  const QPointF p = event->position();
  if (m_tool == PlateTool::kRoto) {
    if (!m_editable) {
      emit hint(tr("Masks cannot be edited now (a step is running, or the undistorted picture is shown)"));
    } else if (m_roto.press(toImage(p), event->modifiers(), target.width() / m_image.width())) {
      update();
    }
    return;
  }
  if (m_regions.valid && m_editable && (event->modifiers() & Qt::AltModifier) == 0) {
    bool onSearch = false;
    const BoxHandle handle = handleAt(p, &onSearch);
    if (handle != BoxHandle::kNone) {
      m_boxDragging = true;
      m_boxIsSearch = onSearch;
      m_boxHandle = handle;
      m_dragStartPattern = m_regions.pattern;
      m_dragStartSearch = m_regions.search;
      m_dragStartPatternOffset = m_regions.patternOffset;
      m_dragStartSearchOffset = m_regions.searchOffset;
      return;
    }
  }
  if (m_capture) {
    // A tool outside the view (straight lines for the lens) takes the clicks on the plate.
    if (target.contains(p)) {
      const QPointF image = toImage(p);
      emit pointCaptured(image.x(), image.y());
    }
    return;
  }
  if (!target.contains(p)) {
    if (m_tool == PlateTool::kMarqueeRegion || m_tool == PlateTool::kLassoRegion) {
      const QPointF image = toImage(p);
      emit regionToolClicked(image.x(), image.y());  // outside the plate is outside every region
    } else if (m_tool != PlateTool::kAdd) {
      emit selectionCleared();  // a click on the black around the plate deselects too
    }
    return;
  }
  m_pressAt = p;
  const bool alt = (event->modifiers() & Qt::AltModifier) != 0;
  const bool shapeTool = m_tool == PlateTool::kMarqueeSelect || m_tool == PlateTool::kLassoSelect ||
                         m_tool == PlateTool::kMarqueeRegion || m_tool == PlateTool::kLassoRegion;
  if (shapeTool && !alt) {
    m_shaping = true;
    m_shape = {p};
    update();
    return;
  }
  if (alt) {
    // Alt starts an edit of the selected marker; it never creates or selects anything.
    const auto at = selectedPosition();
    if (!at.has_value()) {
      emit hint(tr("Select a track (click its marker or its row) before Alt-dragging it"));
      return;
    }
    if (!m_editable) {
      emit hint(tr("Not while a step is running or the plate is shown undistorted"));
      return;
    }
    m_dragging = true;
    m_dragFine = (event->modifiers() & Qt::ControlModifier) != 0;
    m_dragPress = p;
    m_dragStart = *at;
    m_dragNow = *at;
    refreshLoupe();
    return;
  }
  const int hit = nearestMarker(p);
  if ((event->modifiers() & Qt::ControlModifier) != 0 && hit >= 0 && hit == m_selected && m_regions.valid &&
      m_editable && selectedPosition().has_value()) {
    // Ctrl-drag the selected point: the point stays, its pattern box moves away from it.
    m_offsetDragging = true;
    m_offsetStart = m_regions.patternOffset;
    return;
  }
  if (hit < 0 && m_tool == PlateTool::kSelect) {
    if (const int candidate = nearestPreview(p); candidate >= 0) {
      emit previewPicked(candidate, (event->modifiers() & Qt::ShiftModifier) != 0);
      return;
    }
  }
  if (hit >= 0) {
    if ((event->modifiers() & Qt::ShiftModifier) != 0) {
      emit markerToggled(hit);
    } else {
      emit markerPicked(hit);
    }
    return;
  }
  if (m_tool == PlateTool::kAdd) {
    const QPointF at = toImage(p);
    emit clicked(at.x(), at.y());  // only the Add tool places a tracker
  } else {
    emit selectionCleared();  // a click on empty plate with Select just deselects
  }
}

void PlateView::mouseMoveEvent(QMouseEvent* event) {
  if (m_tool == PlateTool::kRoto && !m_panning && m_editable && !m_image.isNull()) {
    if (m_roto.move(toImage(event->position()), event->modifiers())) {
      update();
    }
  }
  if (m_shaping) {
    const QPointF q = event->position();
    if (m_tool == PlateTool::kMarqueeSelect || m_tool == PlateTool::kMarqueeRegion) {
      m_shape = {m_shape.front(), q};
    } else if (m_shape.empty() || std::hypot(q.x() - m_shape.back().x(), q.y() - m_shape.back().y()) >= 3.0) {
      m_shape.push_back(q);
    }
    update();
    return;
  }
  if (m_panning) {
    const QPointF d = event->position() - m_panLast;
    m_panLast = event->position();
    m_xf.pan_by(d.x(), d.y());
    update();
    refreshLoupe();
    return;
  }
  if (m_offsetDragging) {
    const auto point = selectedPosition();
    if (!point.has_value()) {
      m_offsetDragging = false;
      return;
    }
    const QPointF q = toImage(event->position());
    m_regions.patternOffset = QPointF(std::round(q.x() - point->x()), std::round(q.y() - point->y()));
    update();
    return;
  }
  if (m_boxDragging) {
    const auto centre = selectedPosition();
    if (!centre.has_value()) {
      m_boxDragging = false;
      return;
    }
    const QPointF q = toImage(event->position());
    HalfSize& half = m_boxIsSearch ? m_regions.search : m_regions.pattern;
    QPointF& offset = m_boxIsSearch ? m_regions.searchOffset : m_regions.patternOffset;
    if ((event->modifiers() & Qt::ControlModifier) != 0) {
      // Ctrl: only the dragged side moves; the box changes size and its centre shifts.
      const BoxShape shape = resized_one_sided(
          m_boxHandle, {centre->x() + offset.x(), centre->y() + offset.y()}, half, {q.x(), q.y()}, 2.0);
      half = shape.half;
      offset = QPointF(shape.centre.x - centre->x(), shape.centre.y - centre->y());
    } else {
      half = resized_half(m_boxHandle, {centre->x() + offset.x(), centre->y() + offset.y()}, {q.x(), q.y()}, half, 2.0);
    }
    if (m_boxIsSearch) {
      // The search box is set on its own, last; it still holds the pattern.
      half.width = std::max(half.width, m_regions.pattern.width + 1.0);
      half.height = std::max(half.height, m_regions.pattern.height + 1.0);
    } else {
      // Resizing the pattern carries the search box with it in proportion: with the search 1.5 times the pattern,
      // an edge of the pattern moved 10 px moves the search box's edge 15 px. Measured from where the drag began,
      // so a search box set by hand keeps its own proportion.
      const double rx = m_dragStartPattern.width > 0.0 ? m_dragStartSearch.width / m_dragStartPattern.width : 1.0;
      const double ry = m_dragStartPattern.height > 0.0 ? m_dragStartSearch.height / m_dragStartPattern.height : 1.0;
      m_regions.search.width = std::max(half.width + 1.0, m_dragStartSearch.width + (half.width - m_dragStartPattern.width) * rx);
      m_regions.search.height =
          std::max(half.height + 1.0, m_dragStartSearch.height + (half.height - m_dragStartPattern.height) * ry);
      const QPointF shift = m_regions.patternOffset - m_dragStartPatternOffset;  // a one-sided (Ctrl) drag
      m_regions.searchOffset = m_dragStartSearchOffset + QPointF(shift.x() * rx, shift.y() * ry);
    }
    update();
    return;
  }
  if (!m_dragging) {
    // Hovering: a resize arrow over a handle of the selected tracker's boxes.
    BoxHandle handle = BoxHandle::kNone;
    if (m_regions.valid && m_editable && !m_spaceDown) {
      handle = handleAt(event->position(), nullptr);
    }
    switch (handle) {
      case BoxHandle::kLeft:
      case BoxHandle::kRight:
        setCursor(Qt::SizeHorCursor);
        break;
      case BoxHandle::kTop:
      case BoxHandle::kBottom:
        setCursor(Qt::SizeVerCursor);
        break;
      case BoxHandle::kTopLeft:
      case BoxHandle::kBottomRight:
        setCursor(Qt::SizeFDiagCursor);
        break;
      case BoxHandle::kTopRight:
      case BoxHandle::kBottomLeft:
        setCursor(Qt::SizeBDiagCursor);
        break;
      case BoxHandle::kNone:
        if (m_spaceDown) {
          setCursor(Qt::OpenHandCursor);
        } else {
          unsetCursor();
        }
        break;
    }
    return;
  }
  const QRectF target = imageRect();
  const double scale = target.width() / m_image.width();
  const QPointF motion = event->position() - m_dragPress;
  // Ctrl turns on the fine mode while dragging, and off again; the move so far is kept.
  const bool fine = (event->modifiers() & Qt::ControlModifier) != 0;
  if (fine != m_dragFine) {
    m_dragStart = m_dragNow;
    m_dragPress = event->position();
    m_dragFine = fine;
    return;
  }
  if (m_dragFine) {
    // A twentieth of a pixel of the plate per pixel of mouse motion, whatever the zoom, in hundredths.
    m_dragNow = m_dragStart + QPointF(std::round(motion.x() * kFineDrag * 100.0) / 100.0,
                                      std::round(motion.y() * kFineDrag * 100.0) / 100.0);
  } else {
    // Whole pixels of the plate: the position steps as the mouse crosses each plate pixel.
    m_dragNow = m_dragStart + QPointF(std::round(motion.x() / scale), std::round(motion.y() / scale));
  }
  m_dragNow.setX(std::clamp(m_dragNow.x(), 0.0, m_image.width() - 1.0));
  m_dragNow.setY(std::clamp(m_dragNow.y(), 0.0, m_image.height() - 1.0));
  update();
  refreshLoupe();
}

void PlateView::mouseReleaseEvent(QMouseEvent* event) {
  if (m_rigDrag >= 0 && event->button() == Qt::LeftButton) {
    const int joint = m_rigDrag;
    m_rigDrag = -1;
    unsetCursor();
    emit rigJointDragged(joint, toImage(event->position()));
    return;
  }
  if (m_tool == PlateTool::kRoto && event->button() == Qt::LeftButton && !m_panning && !m_image.isNull()) {
    if (m_roto.release(toImage(event->position()))) {
      update();
    }
    return;
  }
  if (m_shaping && event->button() == Qt::LeftButton) {
    m_shaping = false;
    const bool marquee = m_tool == PlateTool::kMarqueeSelect || m_tool == PlateTool::kMarqueeRegion;
    std::vector<QPointF> outline;
    // A press that hardly moved is a click, not a shape: hand jitter must not draw a tiny lasso.
    double extent = 0.0;
    for (const QPointF& q : m_shape) {
      extent = std::max({extent, std::abs(q.x() - m_shape.front().x()), std::abs(q.y() - m_shape.front().y())});
    }
    if (extent < 3.0) {
      // Leave the outline empty: handled as a click below.
    } else if (marquee && m_shape.size() == 2) {
      const Rect2 box = rect_from_corners({m_shape[0].x(), m_shape[0].y()}, {m_shape[1].x(), m_shape[1].y()});
      if (box.width >= 3.0 && box.height >= 3.0) {
        for (const QPointF& corner : {QPointF(box.left, box.top), QPointF(box.right(), box.top),
                                      QPointF(box.right(), box.bottom()), QPointF(box.left, box.bottom())}) {
          outline.push_back(toImage(corner));
        }
      }
    } else if (!marquee) {
      for (const QPointF& p : m_shape) {
        outline.push_back(toImage(p));
      }
    }
    const bool additive = (event->modifiers() & Qt::ShiftModifier) != 0;
    const PlateTool tool = m_tool;
    m_shape.clear();
    update();
    if (outline.size() >= 3) {
      emit shapeDrawn(tool, outline, additive);
    } else if (tool == PlateTool::kMarqueeRegion || tool == PlateTool::kLassoRegion) {
      // A click, not a drag, with a region tool: outside the regions it clears them (the window decides).
      const QPointF image = toImage(m_pressAt);
      emit regionToolClicked(image.x(), image.y());
    } else {
      // A click, not a drag, with the select marquee or lasso: it picks the marker under it, or clears the
      // selection over nothing.
      const int hit = nearestMarker(m_pressAt);
      if (hit < 0) {
        emit selectionCleared();
      } else if (additive) {
        emit markerToggled(hit);
      } else {
        emit markerPicked(hit);
      }
    }
    return;
  }
  if (m_panning && (event->button() == Qt::MiddleButton || event->button() == Qt::LeftButton)) {
    m_panning = false;
    if (m_spaceDown) {
      setCursor(Qt::OpenHandCursor);
    } else {
      unsetCursor();
    }
    return;
  }
  if (m_offsetDragging && event->button() == Qt::LeftButton) {
    m_offsetDragging = false;
    if (m_regions.patternOffset != m_offsetStart) {
      emit patternOffsetChanged(m_regions.track, m_regions.patternOffset.x(), m_regions.patternOffset.y());
    }
    update();
    return;
  }
  if (m_boxDragging && event->button() == Qt::LeftButton) {
    m_boxDragging = false;
    emit regionsChanged(m_regions.track, m_regions.pattern.width, m_regions.pattern.height,
                        m_regions.search.width, m_regions.search.height, m_regions.patternOffset.x(),
                        m_regions.patternOffset.y(), m_regions.searchOffset.x(), m_regions.searchOffset.y());
    update();
    return;
  }
  if (!m_dragging || event->button() != Qt::LeftButton) {
    return;
  }
  m_dragging = false;
  const QPointF end = m_dragNow;
  update();
  refreshLoupe();
  emit markerMoved(m_selected, end.x(), end.y());
}

void PlateView::setPaths(std::vector<MotionPath> paths) {
  m_paths = std::move(paths);
  update();
}

bool PlateView::event(QEvent* event) {
  // While a mask is drawn or one of its points is picked, Enter, Escape, Delete and Backspace belong to it.
  if (event->type() == QEvent::ShortcutOverride && m_tool == PlateTool::kRoto && m_editable &&
      m_roto.wantsKey(static_cast<QKeyEvent*>(event)->key())) {
    event->accept();
    return true;
  }
  return QWidget::event(event);
}

void PlateView::mouseDoubleClickEvent(QMouseEvent* event) {
  if (m_tool == PlateTool::kRoto && event->button() == Qt::LeftButton) {
    if (m_roto.doubleClick()) {
      update();
    }
    return;
  }
  QWidget::mouseDoubleClickEvent(event);
}

void PlateView::keyPressEvent(QKeyEvent* event) {
  if (m_tool == PlateTool::kRoto && m_editable && m_roto.key(event->key())) {
    update();
    event->accept();
    return;
  }
  if (event->key() == Qt::Key_Escape) {
    emit selectionCleared();
    event->accept();
    return;
  }
  if (event->key() == Qt::Key_Space && !event->isAutoRepeat()) {
    m_spaceDown = true;  // Space and the left button pan
    setCursor(Qt::OpenHandCursor);
    event->accept();
    return;
  }
  if ((event->modifiers() & Qt::ControlModifier) != 0 && (event->modifiers() & Qt::KeypadModifier) == 0) {
    bool handled = true;
    switch (event->key()) {
      case Qt::Key_0:
        zoomFit();
        break;
      case Qt::Key_1:
        zoomActual();
        break;
      case Qt::Key_Plus:
      case Qt::Key_Equal:
        zoomBy(1.25);
        break;
      case Qt::Key_Minus:
        zoomBy(0.8);
        break;
      default:
        handled = false;
        break;
    }
    if (handled) {
      event->accept();
      return;
    }
  }
  // The numpad, with NumLock on (digits) or off (cursor keys); both carry the keypad modifier.
  double dx = 0.0;
  double dy = 0.0;
  const bool keypad = (event->modifiers() & Qt::KeypadModifier) != 0;
  switch (event->key()) {
    case Qt::Key_4:
    case Qt::Key_Left:
      dx = -1.0;
      break;
    case Qt::Key_6:
    case Qt::Key_Right:
      dx = 1.0;
      break;
    case Qt::Key_8:
    case Qt::Key_Up:
      dy = -1.0;
      break;
    case Qt::Key_2:
    case Qt::Key_Down:
      dy = 1.0;
      break;
    case Qt::Key_7:
    case Qt::Key_Home:
      dx = -1.0;
      dy = -1.0;
      break;
    case Qt::Key_9:
    case Qt::Key_PageUp:
      dx = 1.0;
      dy = -1.0;
      break;
    case Qt::Key_1:
    case Qt::Key_End:
      dx = -1.0;
      dy = 1.0;
      break;
    case Qt::Key_3:
    case Qt::Key_PageDown:
      dx = 1.0;
      dy = 1.0;
      break;
    default:
      QWidget::keyPressEvent(event);
      return;
  }
  if (!keypad) {
    // The main keyboard steps through the frames; the numpad is for nudging.
    switch (event->key()) {
      case Qt::Key_Left:
        emit frameStep(-1);
        break;
      case Qt::Key_Right:
        emit frameStep(1);
        break;
      case Qt::Key_Home:
        emit frameStep(-1000000);
        break;
      case Qt::Key_End:
        emit frameStep(1000000);
        break;
      default:
        QWidget::keyPressEvent(event);
        return;
    }
    event->accept();
    return;
  }
  if (!m_editable || !selectedPosition().has_value()) {
    emit hint(!m_editable ? tr("Not while a step is running or the plate is shown undistorted")
                          : tr("Select a track before nudging it"));
    return;
  }
  const double step = (event->modifiers() & Qt::ControlModifier) != 0 ? kFineStep : 1.0;
  emit nudged(dx * step, dy * step);
  event->accept();
}

void PlateView::paintEvent(QPaintEvent* /*event*/) {
  QPainter painter(this);
  painter.fillRect(rect(), Qt::black);  // nothing but the picture around the image
  if (m_image.isNull()) {
    painter.setPen(QColor(170, 170, 170));
    painter.drawText(rect(), Qt::AlignCenter, tr("File > Open Sequence..."));
    return;
  }
  const QRectF target = imageRect();
  const double scale = target.width() / m_image.width();
  // Only the visible part is drawn: zoomed in, the whole plate's rectangle can be enormous.
  const QRectF visible = target.intersected(QRectF(rect()));
  if (!visible.isEmpty()) {
    const QRectF source((visible.left() - target.left()) / scale, (visible.top() - target.top()) / scale,
                        visible.width() / scale, visible.height() / scale);
    painter.drawImage(visible, m_image, source);
  }
  painter.setRenderHint(QPainter::Antialiasing);
  // Where auto-track would start features: drawn under the real markers, in a colour they never use.
  painter.setPen(QPen(QColor(255, 150, 40), 1.5));
  painter.setBrush(Qt::NoBrush);
  for (std::size_t i = 0; i < m_preview.size(); ++i) {
    const QPointF& p = m_preview[i];
    const QPointF c(target.left() + (p.x() + 0.5) * scale, target.top() + (p.y() + 0.5) * scale);
    if (!rect().adjusted(-8, -8, 8, 8).contains(c.toPoint())) {
      continue;
    }
    const bool picked = m_previewPicked.count(static_cast<int>(i)) != 0;
    painter.setPen(QPen(picked ? QColor(255, 60, 60) : QColor(255, 150, 40), picked ? 2.2 : 1.5));
    painter.setBrush(picked ? QBrush(QColor(255, 60, 60, 120)) : Qt::NoBrush);
    painter.drawEllipse(c, picked ? 5.5 : 4.0, picked ? 5.5 : 4.0);
    painter.setBrush(Qt::NoBrush);
    painter.drawLine(QPointF(c.x() - 2.5, c.y()), QPointF(c.x() + 2.5, c.y()));
    painter.drawLine(QPointF(c.x(), c.y() - 2.5), QPointF(c.x(), c.y() + 2.5));
  }
  // A tracking run in progress: each position as it is found, bright, so the run can be watched.
  for (const LiveDot& dot : m_live) {
    const QPointF& p = dot.position;
    const QPointF c(target.left() + (p.x() + 0.5) * scale, target.top() + (p.y() + 0.5) * scale);
    if (!rect().adjusted(-8, -8, 8, 8).contains(c.toPoint())) {
      continue;
    }
    painter.setPen(QPen(QColor(0, 0, 0, 200), 3.5));
    painter.drawEllipse(c, 6.0, 6.0);
    // Green for a match as good as can be, through yellow to red as it nears the point it is lost.
    const QColor ring = dot.quality < 0.0 ? QColor(60, 235, 255)
                                          : QColor::fromHsvF(std::clamp(dot.quality, 0.0, 1.0) / 3.0, 0.85, 1.0);
    painter.setPen(QPen(ring, 1.8));
    painter.drawEllipse(c, 6.0, 6.0);
    painter.drawLine(QPointF(c.x() - 9.0, c.y()), QPointF(c.x() - 3.0, c.y()));
    painter.drawLine(QPointF(c.x() + 3.0, c.y()), QPointF(c.x() + 9.0, c.y()));
    painter.drawLine(QPointF(c.x(), c.y() - 9.0), QPointF(c.x(), c.y() - 3.0));
    painter.drawLine(QPointF(c.x(), c.y() + 3.0), QPointF(c.x(), c.y() + 9.0));
  }
  // Motion paths: where each shown track has been (blue) and is going (pink), a dot per frame.
  for (const MotionPath& path : m_paths) {
    if (path.points.size() < 2 ||
        (m_isolate && path.id != m_selected && m_selectedSet.count(path.id) == 0)) {
      continue;
    }
    const bool chosen = path.id == m_selected || m_selectedSet.count(path.id) != 0;
    const int alpha = chosen ? 230 : 130;
    const auto widget_of = [&](const QPointF& p) {
      return QPointF(target.left() + (p.x() + 0.5) * scale, target.top() + (p.y() + 0.5) * scale);
    };
    for (std::size_t i = 1; i < path.points.size(); ++i) {
      const bool past = path.points[i].first <= m_frame;
      painter.setPen(QPen(past ? QColor(90, 200, 255, alpha) : QColor(255, 110, 220, alpha),
                          chosen ? 2.0 : 1.2));
      painter.drawLine(widget_of(path.points[i - 1].second), widget_of(path.points[i].second));
    }
    for (const auto& [frame, p] : path.points) {
      painter.setPen(Qt::NoPen);
      painter.setBrush(frame <= m_frame ? QColor(90, 200, 255, alpha) : QColor(255, 110, 220, alpha));
      painter.drawEllipse(widget_of(p), chosen ? 2.4 : 1.6, chosen ? 2.4 : 1.6);
    }
    painter.setBrush(Qt::NoBrush);
  }
  // Overlays of other tools (the lens grid, straight lines, uncertainty ellipses), each in its colour.
  for (const OverlayLayer& layer : m_layers) {
    painter.setPen(QPen(layer.colour, layer.width));
    for (const auto& [a, b] : layer.lines) {
      painter.drawLine(QPointF(target.left() + (a.x() + 0.5) * scale, target.top() + (a.y() + 0.5) * scale),
                       QPointF(target.left() + (b.x() + 0.5) * scale, target.top() + (b.y() + 0.5) * scale));
    }
  }
  // Proxy geometry through the solved camera: it should sit on the plate if the solve is right.
  if (!m_proxyLines.empty()) {
    painter.setPen(QPen(QColor(240, 190, 70, 220), 1.4));
    for (const auto& [a, b] : m_proxyLines) {
      painter.drawLine(QPointF(target.left() + (a.x() + 0.5) * scale, target.top() + (a.y() + 0.5) * scale),
                       QPointF(target.left() + (b.x() + 0.5) * scale, target.top() + (b.y() + 0.5) * scale));
    }
  }
  // Coplanar groups: a subtle dotted outline round each group's points on this frame, behind the markers.
  if (m_showGroups && !m_groups.empty()) {
    std::map<int, QPointF> where;
    for (const librecam::Marker& m : m_markers) {
      if (m_hidden.count(m.track_id) == 0) {
        where[m.track_id] = QPointF(target.left() + (m.x + 0.5) * scale, target.top() + (m.y + 0.5) * scale);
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
    drawGroupOutlines(painter, outlines, 14.0, m_groupStyle);
  }
  for (const librecam::Marker& m : m_markers) {
    if (m_isolate && m.track_id != m_selected && m_selectedSet.count(m.track_id) == 0) {
      continue;  // Isolate shows only the selected markers
    }
    QPointF at(m.x, m.y);
    if (m_dragging && m.track_id == m_selected) {
      at = m_dragNow;
    }
    const QPointF c(target.left() + (at.x() + 0.5) * scale, target.top() + (at.y() + 0.5) * scale);
    if (m_hidden.count(m.track_id) != 0) {
      continue;  // its group's eye is closed
    }
    if (m_selectedSet.count(m.track_id) != 0 && m.track_id != m_selected) {
      painter.setPen(QPen(QColor(150, 175, 215), 2.0));  // part of the selection
      painter.drawRect(QRectF(c.x() - 7.0, c.y() - 7.0, 14.0, 14.0));
    }
    if (m.track_id == m_selected) {
      // The point being worked on: a box with crosshair arms, bright over any footage.
      painter.setPen(QPen(QColor(255, 255, 255), 1.5));
      painter.drawRect(QRectF(c.x() - 8.0, c.y() - 8.0, 16.0, 16.0));
      painter.drawLine(QPointF(c.x() - 19.0, c.y()), QPointF(c.x() - 8.0, c.y()));
      painter.drawLine(QPointF(c.x() + 8.0, c.y()), QPointF(c.x() + 19.0, c.y()));
      painter.drawLine(QPointF(c.x(), c.y() - 19.0), QPointF(c.x(), c.y() - 8.0));
      painter.drawLine(QPointF(c.x(), c.y() + 8.0), QPointF(c.x(), c.y() + 19.0));
    }
    if (m.lost) {
      painter.setPen(QPen(QColor(213, 94, 0), 1.5, Qt::DashLine));
      painter.drawRect(QRectF(c.x() - 5.0, c.y() - 5.0, 10.0, 10.0));
      painter.drawLine(QPointF(c.x() - 4, c.y() - 4), QPointF(c.x() + 4, c.y() + 4));
      painter.drawLine(QPointF(c.x() - 4, c.y() + 4), QPointF(c.x() + 4, c.y() - 4));
      continue;
    }
    if (m.off) {
      // Switched off (rejected, a moving object, or off from a deactivation key): dim, struck through,
      // still there to pick and switch back on.
      painter.setPen(QPen(QColor(150, 155, 165, 200), 1.2, Qt::DashLine));
      painter.drawRect(QRectF(c.x() - 3.5, c.y() - 3.5, 7.0, 7.0));
      painter.setPen(QPen(QColor(150, 155, 165, 200), 1.2));
      painter.drawLine(QPointF(c.x() - 5.0, c.y() + 5.0), QPointF(c.x() + 5.0, c.y() - 5.0));
      continue;
    }
    // Where the solve puts the point: a small cross, joined to the marker by its error line.
    if (m_showProjected && m.projected && !(m_dragging && m.track_id == m_selected)) {
      const QPointF p(target.left() + (m.px + 0.5) * scale, target.top() + (m.py + 0.5) * scale);
      painter.setPen(QPen(QColor(255, 170, 40, 230), 1.0));
      painter.drawLine(c, p);
      painter.drawLine(QPointF(p.x() - 3.0, p.y() - 3.0), QPointF(p.x() + 3.0, p.y() + 3.0));
      painter.drawLine(QPointF(p.x() - 3.0, p.y() + 3.0), QPointF(p.x() + 3.0, p.y() - 3.0));
    }
    // A small square in the marker colour (tracked, or solved), with a dark halo under it so it reads
    // over any footage.
    painter.setPen(QPen(QColor(0, 0, 0, 190), 3.4));
    painter.drawRect(QRectF(c.x() - 3.5, c.y() - 3.5, 7.0, 7.0));
    QColor markerColour = m.solved ? m_solvedColour : m_trackedColour;
    if (const auto own = m_pointColours.find(m.track_id); own != m_pointColours.end()) {
      markerColour = own->second;
    }
    painter.setPen(QPen(markerColour, 1.4));
    painter.drawRect(QRectF(c.x() - 3.5, c.y() - 3.5, 7.0, 7.0));
    if (m_showNames) {
      if (const auto name = m_names.find(m.track_id); name != m_names.end()) {
        const QPointF at_text(c.x() + 7.0, c.y() - 6.0);
        painter.setPen(QColor(0, 0, 0, 200));
        painter.drawText(at_text + QPointF(1.0, 1.0), name->second);
        painter.setPen(markerColour);
        painter.drawText(at_text, name->second);
      }
    }
  }

  // An offset pattern is tied to its point by a line.
  if (const auto point = selectedPosition();
      point.has_value() && m_regions.valid && (m_regions.patternOffset.x() != 0.0 || m_regions.patternOffset.y() != 0.0)) {
    painter.setPen(QPen(QColor(80, 235, 235), 1.0, Qt::DotLine));
    painter.drawLine(QPointF(target.left() + (point->x() + 0.5) * scale, target.top() + (point->y() + 0.5) * scale),
                     QPointF(target.left() + (point->x() + m_regions.patternOffset.x() + 0.5) * scale,
                             target.top() + (point->y() + m_regions.patternOffset.y() + 0.5) * scale));
  }

  // The other trackers' boxes, faint, when they are asked for.
  if (!m_otherBoxes.empty() && !m_image.isNull()) {
    painter.setBrush(Qt::NoBrush);
    for (const OtherBox& b : m_otherBoxes) {
      for (const bool search : {true, false}) {
        const double hw = search ? b.searchW : b.patternW;
        const double hh = search ? b.searchH : b.patternH;
        const QPointF off = search ? b.searchOffset : b.patternOffset;
        const double cx = target.left() + (b.at.x() + off.x() + 0.5) * scale;
        const double cy = target.top() + (b.at.y() + off.y() + 0.5) * scale;
        painter.setPen(QPen(search ? QColor(90, 170, 255, 110) : QColor(80, 235, 235, 130), 1.0,
                            search ? Qt::DashLine : Qt::SolidLine));
        painter.drawRect(QRectF(cx - hw * scale, cy - hh * scale, 2.0 * hw * scale, 2.0 * hh * scale));
      }
    }
  }

  // The selected tracker's windows: the pattern it matches and the search area it looks in, each
  // with a square handle on every corner and edge to drag.
  for (const bool search : {true, false}) {
    const auto box = boxRect(search);
    if (!box.has_value()) {
      continue;
    }
    const QRectF r(box->left, box->top, box->width, box->height);
    const QColor colour = search ? QColor(90, 170, 255) : QColor(80, 235, 235);
    painter.setPen(QPen(colour, 1.5, search ? Qt::DashLine : Qt::SolidLine));
    painter.setBrush(Qt::NoBrush);
    painter.drawRect(r);
    painter.setPen(QPen(colour, 1.0));
    painter.setBrush(QColor(0, 0, 0, 160));
    const QPointF handles[] = {r.topLeft(),
                               r.topRight(),
                               r.bottomLeft(),
                               r.bottomRight(),
                               QPointF(r.center().x(), r.top()),
                               QPointF(r.center().x(), r.bottom()),
                               QPointF(r.left(), r.center().y()),
                               QPointF(r.right(), r.center().y())};
    for (const QPointF& h : handles) {
      painter.drawRect(QRectF(h.x() - 3.0, h.y() - 3.0, 6.0, 6.0));
    }
  }

  // The region auto-track is limited to: a dashed outline in plate coordinates.
  const auto draw_region = [&](const std::vector<QPointF>& points, int order) {
    if (points.size() < 3) {
      return;
    }
    QPolygonF outline;
    for (const QPointF& p : points) {
      outline << QPointF(target.left() + (p.x() + 0.5) * scale, target.top() + (p.y() + 0.5) * scale);
    }
    painter.setPen(QPen(QColor(255, 150, 40), 1.5, Qt::DashLine));
    painter.setBrush(QColor(255, 150, 40, 30));
    painter.drawPolygon(outline);
    if (!m_moreRegionOutlines.empty()) {  // several regions: number them in priority order
      painter.setPen(QColor(255, 190, 90));
      painter.drawText(outline.boundingRect().topLeft() + QPointF(4.0, 14.0), QString::number(order));
    }
  };
  draw_region(m_regionOutline, 1);
  // Roto masks: always drawn; their points only while the Mask tool is on (or for the selected mask).
  m_roto.paint(
      painter,
      [&](const librecam::Vec2& v) {
        return QPointF(target.left() + (v.x() + 0.5) * scale, target.top() + (v.y() + 0.5) * scale);
      },
      m_tool == PlateTool::kRoto);
  if (!m_scanPoints.empty()) {
    painter.setPen(QPen(QColor(80, 255, 120, 150), 1.5));
    for (const librecam::Vec2& v : m_scanPoints) {
      painter.drawPoint(QPointF(target.left() + (v.x() + 0.5) * scale, target.top() + (v.y() + 0.5) * scale));
    }
  }
  // The fitted rig, then the deforming objects' points.
  if (!m_rigJoints.empty() || !m_rigPoints.empty()) {
    const auto at = [&](const librecam::Vec2& v) {
      return QPointF(target.left() + (v.x() + 0.5) * scale, target.top() + (v.y() + 0.5) * scale);
    };
    painter.setPen(QPen(QColor(255, 170, 60, 220), 2.0));
    for (const auto& [a, b] : m_rigBones) {
      if (a >= 0 && b >= 0 && a < static_cast<int>(m_rigJoints.size()) && b < static_cast<int>(m_rigJoints.size()) &&
          m_rigJoints[static_cast<std::size_t>(a)].allFinite() && m_rigJoints[static_cast<std::size_t>(b)].allFinite()) {
        painter.drawLine(at(m_rigJoints[static_cast<std::size_t>(a)]), at(m_rigJoints[static_cast<std::size_t>(b)]));
      }
    }
    painter.setBrush(QColor(255, 170, 60, 220));
    for (const librecam::Vec2& j : m_rigJoints) {
      if (j.allFinite()) {
        painter.drawEllipse(at(j), 3.0, 3.0);
      }
    }
    painter.setBrush(Qt::NoBrush);
    painter.setPen(QPen(QColor(200, 120, 255, 220), 1.5));
    for (const librecam::Vec2& p : m_rigPoints) {
      if (p.allFinite()) {
        painter.drawEllipse(at(p), 4.0, 4.0);
      }
    }
  }
  // The aligned mocap skeleton: bones, then joints.
  if (!m_skeletonJoints.empty()) {
    const auto at = [&](const librecam::Vec2& v) {
      return QPointF(target.left() + (v.x() + 0.5) * scale, target.top() + (v.y() + 0.5) * scale);
    };
    painter.setPen(QPen(QColor(90, 200, 255, 220), 2.0));
    for (const auto& [a, b] : m_skeletonBones) {
      if (a >= 0 && b >= 0 && a < static_cast<int>(m_skeletonJoints.size()) &&
          b < static_cast<int>(m_skeletonJoints.size()) && m_skeletonJoints[static_cast<std::size_t>(a)].allFinite() &&
          m_skeletonJoints[static_cast<std::size_t>(b)].allFinite()) {
        painter.drawLine(at(m_skeletonJoints[static_cast<std::size_t>(a)]), at(m_skeletonJoints[static_cast<std::size_t>(b)]));
      }
    }
    painter.setBrush(QColor(90, 200, 255, 220));
    for (const librecam::Vec2& j : m_skeletonJoints) {
      if (j.allFinite()) {
        painter.drawEllipse(at(j), 3.0, 3.0);
      }
    }
    painter.setBrush(Qt::NoBrush);
  }
  for (std::size_t i = 0; i < m_moreRegionOutlines.size(); ++i) {
    draw_region(m_moreRegionOutlines[i], static_cast<int>(i) + 2);
  }
  // A marquee or lasso being drawn.
  if (m_shaping && m_shape.size() >= 2) {
    painter.setPen(QPen(QColor(255, 255, 255, 230), 1.0, Qt::DashLine));
    painter.setBrush(QColor(255, 255, 255, 25));
    if (m_tool == PlateTool::kMarqueeSelect || m_tool == PlateTool::kMarqueeRegion) {
      painter.drawRect(QRectF(m_shape[0], m_shape[1]).normalized());
    } else {
      QPolygonF shape;
      for (const QPointF& p : m_shape) {
        shape << p;
      }
      painter.drawPolygon(shape);
    }
  }

  // Small badges in the corners, over the picture: what is shown, the size, the zoom.
  painter.setRenderHint(QPainter::Antialiasing);
  const auto badge = [&](const QString& text, const QPointF& anchor, bool right, bool bottom) {
    if (text.isEmpty()) {
      return;
    }
    const QFontMetrics fm(painter.font());
    const double w = fm.horizontalAdvance(text) + 20.0;
    const double h = fm.height() + 10.0;
    const QRectF box(right ? anchor.x() - w : anchor.x(), bottom ? anchor.y() - h : anchor.y(), w, h);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(22, 24, 28, 200));
    painter.drawRoundedRect(box, 5.0, 5.0);
    painter.setPen(QColor(234, 236, 239));
    painter.drawText(box, Qt::AlignCenter, text);
  };
  badge(m_badgeLeft, QPointF(10.0, 10.0), false, false);
  badge(m_badgeRight, QPointF(width() - 10.0, 10.0), true, false);
  badge(tr("%1%").arg(scale * 100.0, 0, 'f', 0), QPointF(10.0, height() - 10.0), false, true);
}

void PlateView::setBadges(const QString& left, const QString& right) {
  m_badgeLeft = left;
  m_badgeRight = right;
  update();
}

void PlateView::setPointColours(std::map<int, QColor> colours) {
  m_pointColours = std::move(colours);
  update();
}

void PlateView::setHiddenTracks(std::set<int> ids) {
  m_hidden = std::move(ids);
  update();
}

}  // namespace LibreCam
