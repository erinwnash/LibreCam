#include "plate_view.hpp"

#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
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
  p.fillRect(rect(), QColor(16, 16, 20));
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
  setMouseTracking(false);
  m_loupe = new Loupe(this);
  m_loupe->hide();
}

void PlateView::setImage(const QImage& image) {
  m_image = image;
  update();
  refreshLoupe();
}

void PlateView::setMarkers(std::vector<librecam::Marker> markers) {
  m_markers = std::move(markers);
  update();
  refreshLoupe();
}

void PlateView::setSelected(int trackId) {
  m_selected = trackId;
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
  // Keep it in the top right until the user has moved it, and inside the view always.
  if (m_loupe == nullptr) {
    return;
  }
  if (m_loupe->userMoved()) {
    m_loupe->move(std::clamp(m_loupe->x(), 0, std::max(0, width() - m_loupe->width())),
                  std::clamp(m_loupe->y(), 0, std::max(0, height() - m_loupe->height())));
  } else {
    m_loupe->move(std::max(0, width() - m_loupe->width() - 8), 8);
  }
}

QRectF PlateView::imageRect() const {
  const double scale = std::min(static_cast<double>(width()) / m_image.width(),
                                static_cast<double>(height()) / m_image.height());
  const double w = m_image.width() * scale;
  const double h = m_image.height() * scale;
  return {(width() - w) / 2.0, (height() - h) / 2.0, w, h};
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
  if (m_image.isNull() || event->button() != Qt::LeftButton) {
    return;
  }
  const QRectF target = imageRect();
  const QPointF p = event->position();
  if (!target.contains(p)) {
    return;
  }
  const bool alt = (event->modifiers() & Qt::AltModifier) != 0;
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
  if (hit >= 0) {
    emit markerPicked(hit);
    return;
  }
  const QPointF at = toImage(p);
  emit clicked(at.x(), at.y());
}

void PlateView::mouseMoveEvent(QMouseEvent* event) {
  if (!m_dragging) {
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
  if (!m_dragging || event->button() != Qt::LeftButton) {
    return;
  }
  m_dragging = false;
  const QPointF end = m_dragNow;
  update();
  refreshLoupe();
  emit markerMoved(m_selected, end.x(), end.y());
}

void PlateView::keyPressEvent(QKeyEvent* event) {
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
  painter.fillRect(rect(), QColor(24, 24, 28));
  if (m_image.isNull()) {
    painter.setPen(QColor(150, 150, 160));
    painter.drawText(rect(), Qt::AlignCenter, tr("File > Open Sequence..."));
    return;
  }
  const QRectF target = imageRect();
  const double scale = target.width() / m_image.width();
  painter.drawImage(target, m_image);
  painter.setRenderHint(QPainter::Antialiasing);
  for (const librecam::Marker& m : m_markers) {
    QPointF at(m.x, m.y);
    if (m_dragging && m.track_id == m_selected) {
      at = m_dragNow;
    }
    const QPointF c(target.left() + (at.x() + 0.5) * scale, target.top() + (at.y() + 0.5) * scale);
    if (m.track_id == m_selected) {
      painter.setPen(QPen(QColor(255, 80, 80), 2.0));
      painter.drawEllipse(c, 9.0, 9.0);
    }
    if (m.lost) {
      painter.setPen(QPen(QColor(230, 70, 70), 1.5, Qt::DashLine));
      painter.drawEllipse(c, 6.0, 6.0);
      painter.drawLine(QPointF(c.x() - 4, c.y() - 4), QPointF(c.x() + 4, c.y() + 4));
      painter.drawLine(QPointF(c.x() - 4, c.y() + 4), QPointF(c.x() + 4, c.y() - 4));
      continue;
    }
    painter.setPen(QPen(m.solved ? QColor(80, 220, 120) : QColor(240, 200, 60), 1.5));
    painter.drawLine(QPointF(c.x() - 5, c.y()), QPointF(c.x() + 5, c.y()));
    painter.drawLine(QPointF(c.x(), c.y() - 5), QPointF(c.x(), c.y() + 5));
  }
}

}  // namespace LibreCam
