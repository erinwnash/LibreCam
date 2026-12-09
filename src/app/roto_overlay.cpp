#include "roto_overlay.hpp"

#include <QObject>
#include <QPainter>
#include <QPainterPath>
#include <algorithm>
#include <cmath>

namespace LibreCam {

using librecam::RotoShape;
using librecam::RotoVertex;
using librecam::Vec2;

namespace {

Vec2 vec(const QPointF& p) {
  return Vec2(p.x(), p.y());
}

double dist(const Vec2& a, const Vec2& b) {
  return (a - b).norm();
}

}  // namespace

void RotoOverlay::setShapes(std::vector<RotoShape> shapes, int frame) {
  if (m_drag != Drag::kNone && m_drag != Drag::kDraftHandle) {
    return;  // a drag in progress keeps its own copy until it ends
  }
  m_shapes = std::move(shapes);
  m_frame = frame;
  if (find(m_selected) == nullptr) {
    m_selected = -1;
    m_vertex = -1;
  } else if (m_vertex >= static_cast<int>(find(m_selected)->points.size())) {
    m_vertex = -1;
  }
}

void RotoOverlay::setSelected(int id) {
  if (id != m_selected) {
    m_vertex = -1;
  }
  m_selected = find(id) != nullptr ? id : -1;
}

void RotoOverlay::reset() {
  m_draft.clear();
  m_drag = Drag::kNone;
  m_moved = false;
}

RotoShape* RotoOverlay::find(int id) {
  const auto it = std::find_if(m_shapes.begin(), m_shapes.end(), [&](const RotoShape& s) { return s.id == id; });
  return it == m_shapes.end() ? nullptr : &*it;
}

const RotoShape* RotoOverlay::find(int id) const {
  const auto it = std::find_if(m_shapes.begin(), m_shapes.end(), [&](const RotoShape& s) { return s.id == id; });
  return it == m_shapes.end() ? nullptr : &*it;
}

void RotoOverlay::commit(const RotoShape& shape) {
  if (m_cb.edited) {
    m_cb.edited(shape);
  }
}

void RotoOverlay::closeDraft() {
  if (m_draft.size() < 3) {
    if (m_cb.hint) {
      m_cb.hint(QObject::tr("A mask needs at least three points"));
    }
    return;
  }
  std::vector<RotoVertex> done = std::move(m_draft);
  m_draft.clear();
  m_drag = Drag::kNone;
  if (m_cb.created) {
    m_cb.created(std::move(done));
  }
}

bool RotoOverlay::press(const QPointF& plate, Qt::KeyboardModifiers mods, double pixelsPerPlatePixel) {
  m_grab = 8.0 / std::max(1e-6, pixelsPerPlatePixel);
  const Vec2 p = vec(plate);
  m_dragFrom = plate;
  m_moved = false;
  m_breakHandles = (mods & Qt::AltModifier) != 0;

  // Drawing: close on the first point, otherwise add a point (a drag pulls its handles).
  if (!m_draft.empty()) {
    if (m_draft.size() >= 3 && dist(p, m_draft.front().point) <= m_grab) {
      closeDraft();
      return true;
    }
    m_draft.push_back(RotoVertex{p});
    m_drag = Drag::kDraftHandle;
    return true;
  }

  // The selected shape: its selected point's handles, then its points, then (Ctrl) a new point on the outline.
  if (RotoShape* s = find(m_selected)) {
    const std::vector<RotoVertex> v = librecam::shape_at(*s, m_frame);
    if (m_vertex >= 0 && m_vertex < static_cast<int>(v.size())) {
      const RotoVertex& sel = v[static_cast<std::size_t>(m_vertex)];
      if (sel.out.norm() > 0.0 && dist(p, sel.point + sel.out) <= m_grab) {
        m_before = *s;
        m_drag = Drag::kHandleOut;
        return true;
      }
      if (sel.in.norm() > 0.0 && dist(p, sel.point + sel.in) <= m_grab) {
        m_before = *s;
        m_drag = Drag::kHandleIn;
        return true;
      }
    }
    if ((mods & Qt::ControlModifier) != 0) {
      if (const auto hit = librecam::nearest_segment(v, p); hit && hit->distance <= m_grab) {
        RotoShape changed = *s;
        if (librecam::insert_point(changed, hit->segment, std::clamp(hit->t, 0.02, 0.98))) {
          m_vertex = static_cast<int>(hit->segment) + 1;
          commit(changed);
        }
        return true;
      }
    }
  }
  // Any shape's point (the selected shape first).
  std::vector<RotoShape*> order;
  if (RotoShape* s = find(m_selected)) {
    order.push_back(s);
  }
  for (RotoShape& s : m_shapes) {
    if (s.id != m_selected) {
      order.push_back(&s);
    }
  }
  for (RotoShape* s : order) {
    const std::vector<RotoVertex> v = librecam::shape_at(*s, m_frame);
    for (std::size_t i = 0; i < v.size(); ++i) {
      if (dist(p, v[i].point) <= m_grab) {
        if (s->id != m_selected && m_cb.picked) {
          m_selected = s->id;
          m_cb.picked(s->id);
        }
        m_selected = s->id;
        m_vertex = static_cast<int>(i);
        m_before = *s;
        m_drag = Drag::kPoint;
        return true;
      }
    }
  }
  // Inside a shape: select it and drag all of it.
  for (RotoShape* s : order) {
    const std::vector<RotoVertex> v = librecam::shape_at(*s, m_frame);
    if (v.size() >= 3 && librecam::outline_contains(librecam::roto_outline(v), p)) {
      if (s->id != m_selected) {
        m_selected = s->id;
        m_vertex = -1;
        if (m_cb.picked) {
          m_cb.picked(s->id);
        }
      }
      m_before = *s;
      m_drag = Drag::kShape;
      return true;
    }
  }
  // Empty plate: let go of a selection, or start a new shape.
  if (m_selected >= 0) {
    m_selected = -1;
    m_vertex = -1;
    if (m_cb.picked) {
      m_cb.picked(-1);
    }
    return true;
  }
  m_draft.push_back(RotoVertex{p});
  m_drag = Drag::kDraftHandle;
  if (m_cb.hint) {
    m_cb.hint(QObject::tr("Drawing a mask: click to add corners, drag for curves; click the first point or press "
                          "Enter to close it, Escape to drop it"));
  }
  return true;
}

bool RotoOverlay::move(const QPointF& plate, Qt::KeyboardModifiers mods) {
  m_hover = plate;
  if (m_drag == Drag::kNone) {
    return !m_draft.empty();  // repaint the rubber band to the cursor
  }
  const Vec2 p = vec(plate);
  if ((plate - m_dragFrom).manhattanLength() > 0.0) {
    m_moved = true;
  }
  m_breakHandles = m_breakHandles || (mods & Qt::AltModifier) != 0;
  if (m_drag == Drag::kDraftHandle) {
    RotoVertex& v = m_draft.back();
    const Vec2 out = p - v.point;
    if (out.norm() * 1.0 > m_grab * 0.5) {
      v.out = out;
      v.in = -out;
    }
    return true;
  }
  RotoShape* s = find(m_selected);
  if (s == nullptr) {
    return false;
  }
  RotoShape changed = m_before;
  const Vec2 delta = p - vec(m_dragFrom);
  if (m_drag == Drag::kShape) {
    librecam::move_shape(changed, m_frame, delta);
  } else if (m_vertex >= 0 && m_vertex < static_cast<int>(changed.points.size())) {
    const auto index = static_cast<std::size_t>(m_vertex);
    RotoVertex v = librecam::point_at(changed.points[index], m_frame);
    if (m_drag == Drag::kPoint) {
      v.point += delta;
    } else {
      const bool out = m_drag == Drag::kHandleOut;
      Vec2& moved = out ? v.out : v.in;
      Vec2& other = out ? v.in : v.out;
      moved = p - v.point;
      if (!m_breakHandles && moved.norm() > 0.0) {
        other = -moved.normalized() * other.norm();  // the other handle turns with it, keeping its length
      }
    }
    librecam::key_point(changed, index, m_frame, v);
  }
  *s = std::move(changed);
  return true;
}

bool RotoOverlay::release(const QPointF& plate) {
  (void)plate;
  const Drag was = m_drag;
  m_drag = Drag::kNone;
  if (was == Drag::kNone || was == Drag::kDraftHandle) {
    return was == Drag::kDraftHandle;
  }
  if (m_moved) {
    if (const RotoShape* s = find(m_selected)) {
      commit(*s);
    }
  }
  return true;
}

bool RotoOverlay::doubleClick() {
  if (m_draft.size() >= 3) {
    // The double click's second press added a point on top of the last one: take it back, then close.
    if (m_draft.size() > 3 && dist(m_draft.back().point, m_draft[m_draft.size() - 2].point) <= m_grab) {
      m_draft.pop_back();
    }
    closeDraft();
    return true;
  }
  return false;
}

bool RotoOverlay::wantsKey(int key) const {
  if (!m_draft.empty()) {
    return key == Qt::Key_Return || key == Qt::Key_Enter || key == Qt::Key_Escape || key == Qt::Key_Backspace;
  }
  return (key == Qt::Key_Delete || key == Qt::Key_Backspace) && m_vertex >= 0 && find(m_selected) != nullptr;
}

bool RotoOverlay::key(int key) {
  if (!m_draft.empty()) {
    if (key == Qt::Key_Return || key == Qt::Key_Enter) {
      closeDraft();
      return true;
    }
    if (key == Qt::Key_Escape) {
      m_draft.clear();
      m_drag = Drag::kNone;
      return true;
    }
    if (key == Qt::Key_Backspace) {
      m_draft.pop_back();
      return true;
    }
    return false;
  }
  if ((key == Qt::Key_Delete || key == Qt::Key_Backspace) && m_vertex >= 0) {
    if (const RotoShape* s = find(m_selected)) {
      if (s->points.size() <= 3) {
        if (m_cb.hint) {
          m_cb.hint(QObject::tr("A mask keeps at least three points (Masks > Delete Mask removes all of it)"));
        }
        return true;
      }
      RotoShape changed = *s;
      librecam::remove_point(changed, static_cast<std::size_t>(m_vertex));
      m_vertex = -1;
      commit(changed);
      return true;
    }
  }
  return false;
}

void RotoOverlay::paint(QPainter& painter, const std::function<QPointF(const Vec2&)>& toWidget, bool active) const {
  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);
  for (const RotoShape& s : m_shapes) {
    const std::vector<RotoVertex> v = librecam::shape_at(s, m_frame);
    if (v.size() < 2) {
      continue;
    }
    const bool selected = s.id == m_selected;
    const bool live = s.enabled && (!s.life || (m_frame >= s.life->first && m_frame <= s.life->last));
    QPainterPath path;
    path.moveTo(toWidget(v[0].point));
    for (std::size_t i = 0; i < v.size(); ++i) {
      const RotoVertex& a = v[i];
      const RotoVertex& b = v[(i + 1) % v.size()];
      path.cubicTo(toWidget(a.point + a.out), toWidget(b.point + b.in), toWidget(b.point));
    }
    QColor line = selected ? QColor(255, 220, 60) : QColor(255, 120, 200);
    if (!live) {
      line = QColor(150, 150, 150);
    }
    painter.setPen(QPen(line, selected ? 2.0 : 1.5, live ? Qt::SolidLine : Qt::DashLine));
    QColor fill = line;
    fill.setAlpha(live && !s.inverted ? 45 : 0);
    painter.setBrush(fill);
    painter.drawPath(path);
    if (!active && !selected) {
      continue;
    }
    // Points: filled where this point has a key on the frame shown, hollow where it is interpolated.
    for (std::size_t i = 0; i < v.size(); ++i) {
      const QPointF c = toWidget(v[i].point);
      const bool keyed = s.points[i].keys.count(m_frame) > 0;
      const bool picked = selected && static_cast<int>(i) == m_vertex;
      painter.setPen(QPen(picked ? QColor(255, 255, 255) : line, 1.2));
      painter.setBrush(keyed ? (picked ? QColor(255, 255, 255) : line) : Qt::NoBrush);
      painter.drawRect(QRectF(c.x() - 3.5, c.y() - 3.5, 7.0, 7.0));
      if (picked) {
        painter.setPen(QPen(QColor(255, 255, 255, 200), 1.0));
        for (const Vec2& h : {v[i].in, v[i].out}) {
          if (h.norm() > 0.0) {
            const QPointF e = toWidget(v[i].point + h);
            painter.drawLine(c, e);
            painter.setBrush(QColor(255, 255, 255));
            painter.drawEllipse(e, 3.0, 3.0);
          }
        }
      }
    }
    if (selected && !s.name.empty()) {
      painter.setPen(line);
      painter.drawText(path.boundingRect().topLeft() + QPointF(2.0, -4.0), QString::fromStdString(s.name));
    }
  }
  // The shape being drawn, with a rubber band to the cursor.
  if (!m_draft.empty()) {
    const QColor draw(120, 230, 255);
    QPainterPath path;
    path.moveTo(toWidget(m_draft[0].point));
    for (std::size_t i = 1; i < m_draft.size(); ++i) {
      const RotoVertex& a = m_draft[i - 1];
      const RotoVertex& b = m_draft[i];
      path.cubicTo(toWidget(a.point + a.out), toWidget(b.point + b.in), toWidget(b.point));
    }
    painter.setBrush(Qt::NoBrush);
    painter.setPen(QPen(draw, 1.5));
    painter.drawPath(path);
    if (m_hover && m_drag == Drag::kNone) {
      painter.setPen(QPen(draw, 1.0, Qt::DashLine));
      painter.drawLine(toWidget(m_draft.back().point), toWidget(vec(*m_hover)));
    }
    for (std::size_t i = 0; i < m_draft.size(); ++i) {
      const QPointF c = toWidget(m_draft[i].point);
      painter.setPen(QPen(draw, 1.2));
      painter.setBrush(i == 0 ? draw : QColor(0, 0, 0, 0));
      painter.drawRect(QRectF(c.x() - 3.5, c.y() - 3.5, 7.0, 7.0));
    }
  }
  painter.restore();
}

}  // namespace LibreCam
