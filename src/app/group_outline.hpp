#pragma once

// The outline drawn around a group of points (a coplanar group): a thin dotted line a little way out from the
// points, rounded, in the group's own colour. Shared by the plate view (tracking, QC) and the 3D view.

#include <QColor>
#include <QPointF>
#include <vector>

class QPainter;

namespace LibreCam {

/// The colour of group `index`: the colours cycle, so neighbouring groups differ.
[[nodiscard]] QColor groupColour(int index);

/// How the outlines are drawn (View > Group outline style, or a long press on Show groups).
struct GroupStyle {
  enum class Line { kDotted, kDashed, kSolid };
  Line line = Line::kDotted;
  bool thick = false;         ///< Thicker, stronger lines.
  bool aroundPoints = false;  ///< A ring round each point instead of one outline round the whole group.
};

/// Draws each group's outline around its points (screen coordinates), `margin` pixels out from them. A group
/// with no points on screen draws nothing.
void drawGroupOutlines(QPainter& painter, const std::vector<std::vector<QPointF>>& groups, double margin = 14.0,
                       const GroupStyle& style = {});

}  // namespace LibreCam
