// Real cameras do not jump. After a solve the camera path is checked for the two ways a wrong frame
// shows itself, whatever the reprojection error there says:
//   * a bump: the camera centre sits off the line its neighbours draw;
//   * a flip: the camera's rotation differs from its neighbours' by far more than a camera can turn
//     in a frame (a half turn, or 361 degrees after 1 as a wrapped angle would read).
// The frames named here are the ones to take out and place again from their neighbours.

#pragma once

#include <set>
#include <vector>

#include "librecam/project.hpp"

namespace librecam {

struct PathCheckOptions {
  /// A bump is a centre this far from the median of its neighbours: the larger of this many times the
  /// typical deviation of the path and `bump_extent_fraction` of the path's size.
  double bump_factor = 6.0;
  double bump_extent_fraction = 0.06;
  /// A rotation step above this many degrees (and well above the typical step) is a flip.
  double flip_degrees = 20.0;
  double flip_factor = 8.0;
  int window = 3;  ///< Frames on each side that a frame is compared with.
};

struct PathFaults {
  std::vector<int> bumps;  ///< Frames whose camera position is off the path, ascending.
  std::vector<int> flips;  ///< Frames whose rotation is off, ascending.
  double extent = 0.0;     ///< How far the path ranges from its middle (90th percentile).
  [[nodiscard]] bool any() const {
    return !bumps.empty() || !flips.empty();
  }
  /// Every faulty frame, once.
  [[nodiscard]] std::set<int> frames() const;
};

/// Looks at the registered cameras only; fewer than five give no verdict.
[[nodiscard]] PathFaults check_camera_path(const Project& project, const PathCheckOptions& options = {});

}  // namespace librecam
