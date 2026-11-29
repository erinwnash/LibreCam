#include "group_timeline.hpp"

#include <QAction>
#include <QKeyEvent>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QResizeEvent>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>

namespace LibreCam {

namespace {

// An eye: an almond outline with a pupil, open or struck through.
void draw_eye(QPainter& p, const QPointF& centre, bool open, const QColor& colour) {
  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setPen(QPen(colour, 1.3));
  p.setBrush(Qt::NoBrush);
  QPainterPath almond;
  almond.moveTo(centre.x() - 7, centre.y());
  almond.quadTo(centre.x(), centre.y() - 7, centre.x() + 7, centre.y());
  almond.quadTo(centre.x(), centre.y() + 7, centre.x() - 7, centre.y());
  p.drawPath(almond);
  if (open) {
    p.setBrush(colour);
    p.drawEllipse(centre, 2.2, 2.2);
  } else {
    p.drawLine(QPointF(centre.x() - 6, centre.y() + 5), QPointF(centre.x() + 6, centre.y() - 5));
  }
  p.restore();
}

}  // namespace

GroupTimeline::GroupTimeline(QWidget* parent) : QWidget(parent) {
  // As short as the frame axis alone (playhead, cache band): the panel can be pulled right down.
  setMinimumHeight(kAxisHeight);
  setFocusPolicy(Qt::ClickFocus);
}

QSize GroupTimeline::minimumSizeHint() const {
  return {kListWidth + 120, kAxisHeight};
}

void GroupTimeline::rebuildRows() {
  m_rows.clear();
  for (std::size_t g = 0; g < m_groups.size(); ++g) {
    m_rows.push_back({g, -1});
    if (m_folded.count(m_groups[g].id) == 0) {
      for (std::size_t m = 0; m < m_groups[g].members.size(); ++m) {
        m_rows.push_back({g, static_cast<int>(m)});
      }
    }
  }
}

void GroupTimeline::clampScroll() {
  const int content = rowCount() * kRowHeight;
  const int visible = std::max(0, height() - kAxisHeight - kRowHeight);
  m_scroll = std::clamp(m_scroll, 0, std::max(0, content - visible));
}

void GroupTimeline::resizeEvent(QResizeEvent* event) {
  QWidget::resizeEvent(event);
  clampScroll();
}

void GroupTimeline::setSelectedTracks(std::set<int> ids) {
  m_selectedTracks = std::move(ids);
  if (m_selectedTracks.size() == 1) {
    // Bring the one selected track's row into view.
    const int id = *m_selectedTracks.begin();
    for (std::size_t r = 0; r < m_rows.size(); ++r) {
      const RowRef& ref = m_rows[r];
      if (ref.member >= 0 && m_groups[ref.group].members[static_cast<std::size_t>(ref.member)].id == id) {
        const int top = rowTop(static_cast<int>(r) + 1);
        const int view_top = kAxisHeight + kRowHeight;
        if (top < view_top) {
          m_scroll -= view_top - top;
        } else if (top + kRowHeight > height() && height() > view_top + kRowHeight) {
          m_scroll += top + kRowHeight - height();
        }
        clampScroll();
        break;
      }
    }
  }
  update();
}

void GroupTimeline::setPickedFrames(std::set<int> frames) {
  m_picked = std::move(frames);
  update();
}

bool GroupTimeline::event(QEvent* event) {
  // Delete is also the key that deletes points: with frames picked here it belongs to the timeline.
  if (event->type() == QEvent::ShortcutOverride && !m_picked.empty()) {
    const int key = static_cast<QKeyEvent*>(event)->key();
    if (key == Qt::Key_Delete || key == Qt::Key_Backspace || key == Qt::Key_Escape) {
      event->accept();
      return true;
    }
  }
  return QWidget::event(event);
}

void GroupTimeline::keyPressEvent(QKeyEvent* event) {
  if (!m_picked.empty() && (event->key() == Qt::Key_Delete || event->key() == Qt::Key_Backspace)) {
    emit keysDeleteRequested(pickedFrames());
    return;
  }
  if (event->key() == Qt::Key_Escape && !m_picked.empty()) {
    m_picked.clear();
    update();
    return;
  }
  QWidget::keyPressEvent(event);
}

void GroupTimeline::showPickMenu(const QPoint& global) {
  QMenu menu(this);
  const bool any = !m_picked.empty();
  QAction* all = menu.addAction(tr("Pick every key of the selected point"));
  all->setEnabled(m_data.has_value());
  menu.addSeparator();
  QAction* del = menu.addAction(tr("Delete the keys on the picked frames  (Delete)"));
  QAction* off = menu.addAction(tr("Switch the picked frames off"));
  QAction* on = menu.addAction(tr("Switch the picked frames back on"));
  menu.addSeparator();
  QAction* fill = menu.addAction(tr("Fill the picked frames from the keys (smooth curve)"));
  QAction* split = menu.addAction(tr("Split the picked stretch into a new point"));
  QAction* dead = menu.addAction(tr("Fill dead frames of the selected points (match from both sides)"));
  dead->setEnabled(m_data.has_value());
  menu.addSeparator();
  QAction* clear = menu.addAction(tr("Clear the picked frames  (Esc)"));
  menu.addSeparator();
  QAction* untrackStart = menu.addAction(tr("Untrackable section starts here (playhead)"));
  QAction* untrackEnd = menu.addAction(tr("Untrackable section ends here (playhead)"));
  untrackEnd->setEnabled(m_untrackableStart.has_value());
  QAction* untrackRemove = menu.addAction(tr("Remove the untrackable section here"));
  untrackRemove->setEnabled(std::any_of(m_untrackable.begin(), m_untrackable.end(), [this](const auto& s) {
    return m_current >= s.first && m_current <= s.second;
  }));
  for (QAction* a : {del, off, on, fill, split, clear}) {
    a->setEnabled(any);
  }
  QAction* chosen = menu.exec(global);
  if (chosen == nullptr) {
    return;
  }
  if (chosen == all && m_data.has_value()) {
    m_picked.clear();
    for (const auto& [frame, state] : m_data->states) {
      if (state == librecam::TrackerState::kUserKey || state == librecam::TrackerState::kStart ||
          state == librecam::TrackerState::kEnd) {
        m_picked.insert(frame);
      }
    }
    update();
  } else if (chosen == del) {
    emit keysDeleteRequested(pickedFrames());
  } else if (chosen == off) {
    emit framesEnableRequested(pickedFrames(), false);
  } else if (chosen == on) {
    emit framesEnableRequested(pickedFrames(), true);
  } else if (chosen == fill) {
    emit fillRequested(pickedFrames());
  } else if (chosen == dead) {
    emit fillDeadRequested();
  } else if (chosen == split) {
    emit splitRequested(pickedFrames());
  } else if (chosen == clear) {
    m_picked.clear();
    update();
  } else if (chosen == untrackStart) {
    emit untrackableStartRequested();
  } else if (chosen == untrackEnd) {
    emit untrackableEndRequested();
  } else if (chosen == untrackRemove) {
    emit untrackableRemoveRequested();
  }
}

void GroupTimeline::setUntrackable(std::vector<std::pair<int, int>> sections, std::optional<int> pendingStart) {
  if (sections == m_untrackable && pendingStart == m_untrackableStart) {
    return;
  }
  m_untrackable = std::move(sections);
  m_untrackableStart = pendingStart;
  update();
}

QSize GroupTimeline::sizeHint() const {
  return {900, kAxisHeight + 6 * kRowHeight};
}

void GroupTimeline::setRange(int first, int last) {
  m_first = first;
  m_last = std::max(first, last);
  update();
}

void GroupTimeline::setCurrent(int frame) {
  m_current = frame;
  update();
}

void GroupTimeline::setData(std::optional<TimelineData> data) {
  m_data = std::move(data);
  update();
}

void GroupTimeline::setWorkRange(std::optional<std::pair<int, int>> range) {
  m_work = range;
  update();
}

void GroupTimeline::setCachedFrames(std::vector<int> frames) {
  m_cached = std::move(frames);
  update();
}

void GroupTimeline::setThinFrames(std::vector<int> frames) {
  if (frames == m_thin) {
    return;
  }
  m_thin = std::move(frames);
  update();
}

void GroupTimeline::setGroups(std::vector<TimelineGroup> groups, int totalTracks) {
  m_groups = std::move(groups);
  m_totalTracks = totalTracks;
  rebuildRows();
  clampScroll();
  update();
}

void GroupTimeline::setActiveGroups(std::set<int> ids) {
  m_active = std::move(ids);
  update();
}

double GroupTimeline::cellWidth() const {
  return std::max(1.0, width() - canvasLeft() - 14.0) / static_cast<double>(m_last - m_first + 1);
}

int GroupTimeline::frameAt(double x) const {
  const int f = m_first + static_cast<int>(std::floor((x - canvasLeft()) / cellWidth()));
  return std::clamp(f, m_first, m_last);
}

int GroupTimeline::rowAt(double y) const {
  if (y < kAxisHeight + kRowHeight) {
    return -2;  // the axis or the header
  }
  const int row = static_cast<int>(std::floor((y - (kAxisHeight + kRowHeight) + m_scroll) / kRowHeight));
  return row >= 0 && row < rowCount() ? row : -1;
}

void GroupTimeline::mousePressEvent(QMouseEvent* event) {
  const QPointF at = event->position();
  if (event->button() == Qt::RightButton) {
    if (at.x() >= kListWidth && rowAt(at.y()) == 0) {
      showPickMenu(event->globalPosition().toPoint());
    }
    return;
  }
  if (event->button() != Qt::LeftButton) {
    return;
  }
  // The selected track's strip picks frames: drag across them (Shift keeps what was picked), Ctrl-click
  // toggles one. The playhead goes to the frame under the press as well.
  if (at.x() >= kListWidth && rowAt(at.y()) == 0 && m_data.has_value()) {
    const int f = frameAt(at.x());
    setFocus();
    if (event->modifiers() & Qt::ControlModifier) {
      if (!m_picked.erase(f)) {
        m_picked.insert(f);
      }
    } else {
      m_pickedBase = (event->modifiers() & Qt::ShiftModifier) ? m_picked : std::set<int>{};
      m_pickFrom = f;
      m_picking = true;
      m_picked = m_pickedBase;
      m_picked.insert(f);
    }
    update();
    emit frameRequested(f);
    return;
  }
  if (at.x() < kListWidth) {
    const int row = rowAt(at.y());
    if (row >= 1) {
      const RowRef ref = m_rows[static_cast<std::size_t>(row - 1)];
      const TimelineGroup& g = m_groups[ref.group];
      const bool additive = (event->modifiers() & Qt::ShiftModifier) != 0;
      if (ref.member >= 0) {
        emit trackClicked(g.members[static_cast<std::size_t>(ref.member)].id, additive);
      } else if (at.x() < 14) {
        // The arrow: fold the group into one row, or list its tracks again.
        if (!m_folded.erase(g.id)) {
          m_folded.insert(g.id);
        }
        rebuildRows();
        clampScroll();
        update();
      } else if (at.x() > kListWidth - 30) {
        emit groupVisibilityChanged(g.id, !g.visible);  // the eye
      } else {
        emit groupClicked(g.id, additive);
      }
    }
    return;
  }
  m_scrubbing = true;
  emit frameRequested(frameAt(at.x()));
}

void GroupTimeline::mouseMoveEvent(QMouseEvent* event) {
  if (m_picking && (event->buttons() & Qt::LeftButton)) {
    const int f = frameAt(event->position().x());
    m_picked = m_pickedBase;
    for (int i = std::min(m_pickFrom, f); i <= std::max(m_pickFrom, f); ++i) {
      m_picked.insert(i);
    }
    update();
    return;
  }
  if (m_scrubbing && (event->buttons() & Qt::LeftButton)) {
    emit frameRequested(frameAt(event->position().x()));
  }
}

void GroupTimeline::mouseReleaseEvent(QMouseEvent* /*event*/) {
  m_scrubbing = false;
  m_picking = false;
}

void GroupTimeline::wheelEvent(QWheelEvent* event) {
  m_scroll -= event->angleDelta().y() / 4;
  clampScroll();
  update();
  event->accept();
}

void GroupTimeline::paintEvent(QPaintEvent* /*event*/) {
  QPainter p(this);
  const QColor text = palette().color(QPalette::WindowText);
  const QColor muted = palette().color(QPalette::Disabled, QPalette::WindowText);
  const QColor list_bg = palette().color(QPalette::Window);
  const QColor canvas_bg = palette().color(QPalette::Base);
  p.fillRect(rect(), canvas_bg);
  p.fillRect(QRect(0, 0, kListWidth, height()), list_bg);

  const double cw = cellWidth();
  const double left = canvasLeft();
  const double right = left + cw * (m_last - m_first + 1);
  const auto x_of = [&](double frame) { return left + (frame - m_first) * cw; };

  // Rows are clipped under the axis and the header.
  p.save();
  p.setClipRect(QRect(0, kAxisHeight + kRowHeight, width(), std::max(0, height() - kAxisHeight - kRowHeight)));

  // Row 0: the selected track's frames.
  {
    const int top = rowTop(0);
    p.setPen(muted);
    if (!m_data.has_value()) {
      p.drawText(QRect(14, top, kListWidth - 20, kRowHeight), Qt::AlignVCenter | Qt::AlignLeft, tr("Selected track"));
      p.drawText(QRectF(left, top, right - left, kRowHeight), Qt::AlignCenter, tr("Select a point to see its frames"));
    } else {
      p.setPen(text);
      p.drawText(QRect(14, top, kListWidth - 20, kRowHeight), Qt::AlignVCenter | Qt::AlignLeft,
                 p.fontMetrics().elidedText(m_data->name, Qt::ElideRight, kListWidth - 24));
      using librecam::TrackerState;
      for (const auto& [frame, state] : m_data->states) {
        QColor c;
        switch (state) {
          case TrackerState::kStart:
          case TrackerState::kEnd:
          case TrackerState::kUserKey:
            c = QColor(194, 163, 90);  // keys: the user's decisions
            break;
          case TrackerState::kTracked:
            c = QColor(0, 158, 115);
            break;
          case TrackerState::kInterpolated:
            c = QColor(111, 134, 174);
            break;
          case TrackerState::kInvalid:
            c = m_data->outdated.count(frame) != 0 ? QColor(160, 120, 210) : QColor(213, 94, 0);
            break;
        }
        p.fillRect(QRectF(x_of(frame), top + 6, std::max(1.0, cw - (cw > 4 ? 1.0 : 0.0)), kRowHeight - 12), c);
      }
      // The picked frames: a frame, an outline, so what is picked reads over any colour.
      for (const int f : m_picked) {
        if (f >= m_first && f <= m_last) {
          p.fillRect(QRectF(x_of(f), top + 2, std::max(1.0, cw), kRowHeight - 4), QColor(255, 255, 255, 70));
          p.setPen(QPen(QColor(255, 255, 255, 230), 1));
          p.setBrush(Qt::NoBrush);
          p.drawRect(QRectF(x_of(f), top + 2, std::max(1.0, cw) - 1.0, kRowHeight - 5));
        }
      }
      for (const librecam::FrameRange& r : m_data->disabled) {
        const int a = std::max(r.first, m_first);
        const int b = std::min(r.last, m_last);
        if (b >= a) {
          p.fillRect(QRectF(x_of(a), top + 4, (b - a + 1) * cw, kRowHeight - 8),
                     QBrush(QColor(10, 10, 12, 190), Qt::BDiagPattern));
        }
      }
    }
  }

  // The group rows.
  int busiest = 1;
  for (const TimelineGroup& g : m_groups) {
    for (const int n : g.coverage) {
      busiest = std::max(busiest, n);
    }
  }
  for (std::size_t i = 0; i < m_rows.size(); ++i) {
    const RowRef& ref = m_rows[i];
    const TimelineGroup& g = m_groups[ref.group];
    const int top = rowTop(static_cast<int>(i) + 1);
    if (top + kRowHeight < kAxisHeight || top > height()) {
      continue;
    }
    if (ref.member >= 0) {
      // One track: its name, indented under the group, and its usable stretches with the keys on them.
      const TimelineTrack& t = g.members[static_cast<std::size_t>(ref.member)];
      const bool selected = m_selectedTracks.count(t.id) != 0;
      if (selected) {
        QColor band = palette().color(QPalette::Highlight);
        band.setAlpha(70);
        p.fillRect(QRect(0, top, width(), kRowHeight), band);
        p.fillRect(QRect(0, top, 3, kRowHeight), palette().color(QPalette::Highlight));
      }
      const bool dim = !g.visible || t.hidden || t.off;
      p.setPen(dim ? muted : text);
      p.drawText(QRect(40, top, kListWidth - 46, kRowHeight), Qt::AlignVCenter | Qt::AlignLeft,
                 p.fontMetrics().elidedText(t.off ? tr("%1  (off)").arg(t.name) : t.name, Qt::ElideRight,
                                            kListWidth - 46));
      QColor bar = g.colour;
      bar.setAlpha(dim ? 55 : (selected ? 235 : 170));
      p.setPen(Qt::NoPen);
      for (const auto& [a, b] : t.ranges) {
        const int lo = std::max(a, m_first);
        const int hi = std::min(b, m_last);
        if (hi >= lo) {
          p.fillRect(QRectF(x_of(lo), top + 8, (hi - lo + 1) * cw, kRowHeight - 16), bar);
        }
      }
      QColor key(194, 163, 90);
      key.setAlpha(dim ? 90 : 255);
      for (const int k : t.keys) {
        if (k >= m_first && k <= m_last) {
          p.fillRect(QRectF(x_of(k + 0.5) - std::max(1.0, cw / 2.0), top + 5, std::max(2.0, cw), kRowHeight - 10), key);
        }
      }
      continue;
    }
    const bool active = m_active.count(g.id) != 0;
    if (active) {
      p.fillRect(QRect(0, top, kListWidth, kRowHeight), palette().color(QPalette::Button));
      p.fillRect(QRect(0, top, 3, kRowHeight), palette().color(QPalette::Highlight));
    }
    // The group: an arrow to fold or unfold its tracks.
    {
      const bool folded = m_folded.count(g.id) != 0;
      const double cx = 7.0;
      const double cy = top + kRowHeight / 2.0;
      QPainterPath arrow;
      if (folded) {
        arrow.moveTo(cx - 2.5, cy - 4.0);
        arrow.lineTo(cx + 3.0, cy);
        arrow.lineTo(cx - 2.5, cy + 4.0);
      } else {
        arrow.moveTo(cx - 4.0, cy - 2.5);
        arrow.lineTo(cx + 4.0, cy - 2.5);
        arrow.lineTo(cx, cy + 3.0);
      }
      arrow.closeSubpath();
      p.setRenderHint(QPainter::Antialiasing);
      p.fillPath(arrow, g.members.empty() ? muted : text);
      p.setRenderHint(QPainter::Antialiasing, false);
    }
    // The list side: swatch, name and count, the eye.
    p.setPen(Qt::NoPen);
    p.setBrush(g.visible ? g.colour : g.colour.darker(250));
    p.drawRoundedRect(QRectF(16, top + 8, 10, 10), 2, 2);
    p.setPen(g.visible ? text : muted);
    p.drawText(QRect(36, top, kListWidth - 36 - 34, kRowHeight), Qt::AlignVCenter | Qt::AlignLeft,
               p.fontMetrics().elidedText(QStringLiteral("%1 (%2)").arg(g.name).arg(g.tracks), Qt::ElideRight,
                                          kListWidth - 36 - 34));
    draw_eye(p, QPointF(kListWidth - 18, top + kRowHeight / 2.0), g.visible, g.visible ? text : muted);

    // The timeline side: a faint line, the live tracks as an area, a dot where tracks begin.
    p.setPen(QPen(g.colour.darker(300), 1));
    p.drawLine(QPointF(left, top + kRowHeight / 2.0), QPointF(right, top + kRowHeight / 2.0));
    QColor fill = g.colour;
    fill.setAlpha(g.visible ? 120 : 30);
    QColor line = g.colour;
    line.setAlpha(g.visible ? 230 : 70);
    QPainterPath area;
    const double base = top + kRowHeight - 4.0;
    const double span = kRowHeight - 9.0;
    area.moveTo(left, base);
    for (std::size_t f = 0; f < g.coverage.size(); ++f) {
      const double h = span * std::sqrt(static_cast<double>(g.coverage[f]) / busiest);
      area.lineTo(x_of(static_cast<double>(f) + m_first), base - h);
      area.lineTo(x_of(static_cast<double>(f) + m_first + 1.0), base - h);
    }
    area.lineTo(right, base);
    area.closeSubpath();
    p.fillPath(area, fill);
    p.setPen(QPen(line, 1.2));
    p.setBrush(Qt::NoBrush);
    p.drawPath(area);
    p.setPen(Qt::NoPen);
    p.setBrush(line);
    for (const int b : g.births) {
      p.drawEllipse(QPointF(x_of(b + 0.5), top + kRowHeight / 2.0), 1.6, 1.6);
    }
  }
  p.restore();

  // The header: the whole set.
  p.setPen(text);
  QFont bold = p.font();
  bold.setPointSizeF(std::max(7.0, bold.pointSizeF() - 1.0));
  bold.setBold(true);
  p.setFont(bold);
  p.drawText(QRect(14, kAxisHeight, kListWidth - 20, kRowHeight), Qt::AlignVCenter | Qt::AlignLeft,
             tr("TRACKS (%1)").arg(m_totalTracks));
  p.setFont(font());
  p.setPen(QPen(palette().color(QPalette::Mid), 1));
  p.drawLine(0, kAxisHeight + kRowHeight, width(), kAxisHeight + kRowHeight);
  p.drawLine(kListWidth, 0, kListWidth, height());

  // The axis: labels at round numbers.
  p.setPen(muted);
  const double per_label = 70.0;
  const double frames_per_label = std::max(1.0, per_label / cw);
  double step = 1.0;
  for (const double nice : {1.0, 2.0, 5.0, 10.0, 25.0, 50.0, 100.0, 250.0, 500.0, 1000.0}) {
    step = nice;
    if (nice >= frames_per_label) {
      break;
    }
  }
  for (double f = std::ceil(m_first / step) * step; f <= m_last; f += step) {
    const double x = x_of(f + 0.5);
    p.drawLine(QPointF(x, kAxisHeight - 6), QPointF(x, kAxisHeight - 2));
    p.drawText(QRectF(x - 30, 2, 60, kAxisHeight - 9), Qt::AlignCenter, QString::number(static_cast<int>(f)));
  }

  // Frames held in the cache: a thin band under the axis.
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(111, 134, 174));
  for (const int f : m_cached) {
    if (f >= m_first && f <= m_last) {
      p.drawRect(QRectF(x_of(f), kAxisHeight - 2, std::max(1.0, cw), 2));
    }
  }
  p.setBrush(QColor(213, 94, 0));
  for (const int f : m_thin) {
    if (f >= m_first && f <= m_last) {
      p.drawRect(QRectF(x_of(f), kAxisHeight - 5, std::max(1.0, cw), 3));
    }
  }
  // Untrackable sections: hatched across every row, with their ends marked; the camera there is filled in.
  for (const auto& [a0, b0] : m_untrackable) {
    if (b0 < m_first || a0 > m_last) {
      continue;
    }
    const double a = x_of(std::max(a0, m_first));
    const double b = x_of(std::min(b0, m_last) + 1.0);
    const QRectF band(a, kAxisHeight, b - a, height() - kAxisHeight);
    p.fillRect(band, QColor(200, 70, 70, 45));
    p.fillRect(band, QBrush(QColor(220, 90, 90, 110), Qt::BDiagPattern));
    p.setPen(QPen(QColor(230, 100, 100, 220), 1.5));
    p.drawLine(QPointF(a, kAxisHeight), QPointF(a, height()));
    p.drawLine(QPointF(b, kAxisHeight), QPointF(b, height()));
    if (b - a > 70) {
      p.drawText(QRectF(a + 4, kAxisHeight + 2, b - a - 8, 14), Qt::AlignLeft | Qt::AlignVCenter, tr("untrackable"));
    }
  }
  if (m_untrackableStart && *m_untrackableStart >= m_first && *m_untrackableStart <= m_last) {
    const double a = x_of(*m_untrackableStart);
    p.setPen(QPen(QColor(230, 100, 100, 230), 2.0, Qt::DashLine));
    p.drawLine(QPointF(a, kAxisHeight), QPointF(a, height()));
    p.drawLine(QPointF(a, kAxisHeight + 1), QPointF(a + 8, kAxisHeight + 1));
  }
  // The work range: outside it is dimmed, the ends are bracketed.
  if (m_work.has_value()) {
    const int lo = std::clamp(m_work->first, m_first, m_last);
    const int hi = std::clamp(m_work->second, m_first, m_last);
    const double a = x_of(lo);
    const double b = x_of(hi + 1.0);
    const QRectF body(left, kAxisHeight, right - left, height() - kAxisHeight);
    p.fillRect(QRectF(body.left(), body.top(), a - body.left(), body.height()), QColor(0, 0, 0, 110));
    p.fillRect(QRectF(b, body.top(), body.right() - b, body.height()), QColor(0, 0, 0, 110));
    p.setPen(QPen(QColor(255, 255, 255, 210), 2));
    p.drawLine(QPointF(a, kAxisHeight), QPointF(a, height()));
    p.drawLine(QPointF(b, kAxisHeight), QPointF(b, height()));
  }

  // The playhead, with its frame number.
  const double px = x_of(m_current + 0.5);
  const QColor accent = palette().color(QPalette::Highlight);
  p.setPen(QPen(accent, 1.5));
  p.drawLine(QPointF(px, kAxisHeight - 4), QPointF(px, height()));
  const QString label = QString::number(m_current);
  const double bw = p.fontMetrics().horizontalAdvance(label) + 14;
  p.setPen(Qt::NoPen);
  p.setBrush(accent);
  p.drawRoundedRect(QRectF(px - bw / 2, 1, bw, kAxisHeight - 6), 4, 4);
  p.setPen(Qt::white);
  p.drawText(QRectF(px - bw / 2, 1, bw, kAxisHeight - 6), Qt::AlignCenter, label);
}

}  // namespace LibreCam
