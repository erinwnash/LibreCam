#include "group_outline.hpp"

#include <QPainter>
#include <QPainterPath>
#include <QPainterPathStroker>
#include <QPen>
#include <QPolygonF>
#include <algorithm>
#include <array>

namespace LibreCam {

QColor groupColour(int index) {
  // Soft, well separated hues; drawn thin and part transparent, so they sit behind the markers.
  static const std::array<QColor, 8> colours = {QColor(120, 190, 255), QColor(255, 170, 90),  QColor(150, 230, 140),
                                                QColor(235, 130, 210), QColor(250, 225, 110), QColor(120, 225, 215),
                                                QColor(190, 160, 255), QColor(255, 135, 135)};
  const std::size_t n = colours.size();
  return colours[static_cast<std::size_t>(((index % static_cast<int>(n)) + static_cast<int>(n)) % static_cast<int>(n))];
}

namespace {

double cross(const QPointF& o, const QPointF& a, const QPointF& b) {
  return (a.x() - o.x()) * (b.y() - o.y()) - (a.y() - o.y()) * (b.x() - o.x());
}

/// The convex hull (Andrew's monotone chain), counter-clockwise.
QPolygonF hull(std::vector<QPointF> p) {
  std::sort(p.begin(), p.end(), [](const QPointF& a, const QPointF& b) {
    return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
  });
  p.erase(std::unique(p.begin(), p.end()), p.end());
  if (p.size() < 3) {
    return QPolygonF(QList<QPointF>(p.begin(), p.end()));
  }
  std::vector<QPointF> h(2 * p.size());
  std::size_t k = 0;
  for (const QPointF& q : p) {
    while (k >= 2 && cross(h[k - 2], h[k - 1], q) <= 0.0) {
      --k;
    }
    h[k++] = q;
  }
  for (std::size_t i = p.size() - 1, t = k + 1; i > 0; --i) {
    const QPointF& q = p[i - 1];
    while (k >= t && cross(h[k - 2], h[k - 1], q) <= 0.0) {
      --k;
    }
    h[k++] = q;
  }
  h.resize(k - 1);
  return QPolygonF(QList<QPointF>(h.begin(), h.end()));
}

}  // namespace

void drawGroupOutlines(QPainter& painter, const std::vector<std::vector<QPointF>>& groups, double margin,
                       const GroupStyle& style) {
  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);
  painter.setBrush(Qt::NoBrush);
  const Qt::PenStyle line = style.line == GroupStyle::Line::kSolid    ? Qt::SolidLine
                            : style.line == GroupStyle::Line::kDashed ? Qt::DashLine
                                                                      : Qt::DotLine;
  const auto penFor = [&](int g) {
    QColor c = groupColour(g);
    c.setAlpha(style.thick ? 210 : 150);
    QPen pen(c, style.thick ? 2.5 : 1.0, line);
    pen.setCosmetic(true);
    return pen;
  };
  for (std::size_t g = 0; g < groups.size(); ++g) {
    if (groups[g].empty()) {
      continue;
    }
    if (style.aroundPoints) {
      // A ring round each point of the group, in the group's colour.
      painter.setPen(penFor(static_cast<int>(g)));
      const double r = std::max(4.0, 0.6 * margin);
      for (const QPointF& p : groups[g]) {
        painter.drawEllipse(p, r, r);
      }
      continue;
    }
    // The hull widened by the margin with round corners: the hull's own stroke at twice the margin, its outer edge.
    const QPolygonF h = hull(groups[g]);
    QPainterPath core;
    if (h.size() == 1) {
      core.addEllipse(h.front(), 0.5, 0.5);
    } else {
      core.addPolygon(h);
      core.closeSubpath();
    }
    QPainterPathStroker stroker;
    stroker.setWidth(2.0 * margin);
    stroker.setJoinStyle(Qt::RoundJoin);
    stroker.setCapStyle(Qt::RoundCap);
    const QPainterPath outline = stroker.createStroke(core).united(core).simplified();
    painter.setPen(penFor(static_cast<int>(g)));
    painter.drawPath(outline);
  }
  painter.restore();
}

}  // namespace LibreCam
