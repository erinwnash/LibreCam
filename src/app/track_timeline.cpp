#include "track_timeline.hpp"

#include <QMouseEvent>
#include <QPainter>
#include <algorithm>
#include <cmath>

namespace LibreCam {

namespace {
constexpr int kMargin = 8;
constexpr int kAxis = 14;
}  // namespace

TrackTimeline::TrackTimeline(QWidget* parent) : QWidget(parent) {
  setMinimumHeight(52);
  setFocusPolicy(Qt::NoFocus);
}

QSize TrackTimeline::sizeHint() const {
  return {400, 56};
}

void TrackTimeline::setRange(int first, int last) {
  m_first = first;
  m_last = std::max(first, last);
  update();
}

void TrackTimeline::setCurrent(int frame) {
  m_current = frame;
  update();
}

void TrackTimeline::setData(std::optional<TimelineData> data) {
  m_data = std::move(data);
  update();
}

double TrackTimeline::cellWidth() const {
  return static_cast<double>(std::max(1, width() - 2 * kMargin)) / static_cast<double>(m_last - m_first + 1);
}

int TrackTimeline::frameAt(double x) const {
  const int f = m_first + static_cast<int>(std::floor((x - kMargin) / cellWidth()));
  return std::clamp(f, m_first, m_last);
}

void TrackTimeline::mousePressEvent(QMouseEvent* event) {
  if (event->button() == Qt::LeftButton) {
    emit frameRequested(frameAt(event->position().x()));
  }
}

void TrackTimeline::mouseMoveEvent(QMouseEvent* event) {
  if (event->buttons() & Qt::LeftButton) {
    emit frameRequested(frameAt(event->position().x()));
  }
}

void TrackTimeline::setWorkRange(std::optional<std::pair<int, int>> range) {
  m_work = range;
  update();
}

void TrackTimeline::setCachedFrames(std::vector<int> frames) {
  m_cached = std::move(frames);
  update();
}

void TrackTimeline::paintEvent(QPaintEvent* /*event*/) {
  QPainter p(this);
  p.fillRect(rect(), palette().window());
  const double cw = cellWidth();
  const int top = kAxis + 2;
  const int bar = std::max(10, height() - top - 18);  // room for the legend below

  p.setPen(palette().color(QPalette::WindowText));
  // Axis ticks: about one label per 60 pixels.
  const int every = std::max(1, static_cast<int>(std::ceil(60.0 / cw)));
  for (int f = m_first; f <= m_last; f += every) {
    const double x = kMargin + (f - m_first + 0.5) * cw;
    p.drawLine(QPointF(x, kAxis - 3), QPointF(x, kAxis));
    p.drawText(QRectF(x - 25, 0, 50, kAxis - 3), Qt::AlignCenter, QString::number(f));
  }

  if (!m_data.has_value()) {
    p.setPen(palette().color(QPalette::Disabled, QPalette::WindowText));
    p.drawText(QRect(kMargin, top, width() - 2 * kMargin, bar), Qt::AlignCenter,
               tr("Select a track to see its frames"));
  } else {
    using librecam::TrackerState;
    for (const auto& [frame, state] : m_data->states) {
      QColor c;
      switch (state) {
        case TrackerState::kStart:
        case TrackerState::kEnd:
        case TrackerState::kUserKey:
          c = QColor(240, 200, 60);
          break;
        case TrackerState::kTracked:
          c = QColor(70, 190, 110);
          break;
        case TrackerState::kInterpolated:
          c = QColor(90, 150, 230);
          break;
        case TrackerState::kInvalid:
          c = m_data->outdated.count(frame) != 0 ? QColor(160, 120, 210) : QColor(220, 70, 70);
          break;
      }
      const QRectF cell(kMargin + (frame - m_first) * cw, top, std::max(1.0, cw - (cw > 4 ? 1.0 : 0.0)), bar);
      p.fillRect(cell, c);
      if (state == TrackerState::kStart || state == TrackerState::kEnd || state == TrackerState::kUserKey) {
        p.setPen(QPen(QColor(30, 30, 30), 1));
        p.drawRect(cell.adjusted(0, 0, -0.5, -0.5));
      }
    }
    // Switched-off frames: grey hatching over whatever is there.
    for (const librecam::FrameRange& r : m_data->disabled) {
      const QRectF span(kMargin + (std::max(r.first, m_first) - m_first) * cw, top,
                        (std::min(r.last, m_last) - std::max(r.first, m_first) + 1) * cw, bar);
      p.fillRect(span, QBrush(QColor(20, 20, 20, 170), Qt::BDiagPattern));
    }
    // Legend: swatch and word for each state, then the track's name at the right.
    struct Entry {
      QColor colour;
      QString word;
    };
    const Entry legend[] = {{QColor(240, 200, 60), tr("key")},
                            {QColor(70, 190, 110), tr("matched")},
                            {QColor(90, 150, 230), tr("filled in")},
                            {QColor(220, 70, 70), tr("lost")},
                            {QColor(160, 120, 210), tr("stale")}};
    double x = kMargin;
    const int y = height() - 13;
    p.setPen(palette().color(QPalette::WindowText));
    for (const Entry& e : legend) {
      p.fillRect(QRectF(x, y + 2, 9, 9), e.colour);
      const int w = p.fontMetrics().horizontalAdvance(e.word);
      p.drawText(QRectF(x + 12, y, w + 4, 13), Qt::AlignVCenter | Qt::AlignLeft, e.word);
      x += 12 + w + 14;
    }
    p.fillRect(QRectF(x, y + 2, 9, 9), QBrush(QColor(20, 20, 20), Qt::BDiagPattern));
    p.drawText(QRectF(x + 12, y, 60, 13), Qt::AlignVCenter | Qt::AlignLeft, tr("off"));
    p.drawText(QRect(kMargin, y, width() - 2 * kMargin, 13), Qt::AlignRight | Qt::AlignVCenter, m_data->name);
  }

  // Frames held in the cache: a thin band just above the strip.
  p.setPen(Qt::NoPen);
  for (const int f : m_cached) {
    if (f >= m_first && f <= m_last) {
      p.fillRect(QRectF(kMargin + (f - m_first) * cw, top - 3, std::max(1.0, cw), 3), QColor(80, 200, 255));
    }
  }
  // The work range: what is outside it is dimmed, and its ends are bracketed.
  if (m_work.has_value()) {
    const int lo = std::clamp(m_work->first, m_first, m_last);
    const int hi = std::clamp(m_work->second, m_first, m_last);
    const double left = kMargin + (lo - m_first) * cw;
    const double right = kMargin + (hi - m_first + 1) * cw;
    const double strip = kMargin + (m_last - m_first + 1) * cw;
    p.fillRect(QRectF(kMargin, top, left - kMargin, bar), QColor(0, 0, 0, 120));
    p.fillRect(QRectF(right, top, strip - right, bar), QColor(0, 0, 0, 120));
    p.setPen(QPen(QColor(255, 255, 255, 220), 2));
    p.drawLine(QPointF(left, top - 2), QPointF(left, top + bar));
    p.drawLine(QPointF(left, top - 2), QPointF(left + 6, top - 2));
    p.drawLine(QPointF(right, top - 2), QPointF(right, top + bar));
    p.drawLine(QPointF(right, top - 2), QPointF(right - 6, top - 2));
  }

  // Current frame.
  const double x = kMargin + (m_current - m_first + 0.5) * cw;
  p.setPen(QPen(QColor(255, 255, 255), 2));
  p.drawLine(QPointF(x, kAxis), QPointF(x, height() - 2));
}

}  // namespace LibreCam
