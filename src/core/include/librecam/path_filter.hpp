// Stabilising points and path post-processing (chunk 07L): a frequency-domain low-pass of the
// solved path with separate strengths for position, orientation and zoom, and a report of how far
// the filtered path moved so over-smoothing is visible.

#pragma once

#include <vector>

#include "librecam/path_prior.hpp"
#include "librecam/project.hpp"
#include "librecam/zoom.hpp"

namespace librecam {

/// 0 leaves a channel alone; 1 keeps only the slowest drift. In between, the cut-off falls from
/// the Nyquist frequency (0) to one cycle over the shot (1).
struct PathFilterStrengths {
  double position = 0.0;
  double orientation = 0.0;
  double zoom = 0.0;
};

/// How far the filtered path may move before it is flagged as over-smoothed.
struct DeviationBudget {
  double position_fraction_of_extent = 0.02;  ///< Of the path's largest extent.
  double rotation_degrees = 1.0;
};

struct FilteredPath {
  std::vector<Sophus::SE3d> cameras;  ///< camera_from_world, same frames as the input.
  ZoomCurve zoom;
  PathDeviation deviation;    ///< Filtered against unfiltered.
  bool oversmoothed = false;  ///< The deviation exceeds the budget.
};

/// Filter a path. `frames` and `cameras` are parallel and ascending; `zoom` may be empty. Ends are
/// handled by odd reflection so they do not sag. Zero strengths return the input untouched.
[[nodiscard]] FilteredPath filter_path(const std::vector<int>& frames,
                                       const std::vector<Sophus::SE3d>& cameras,
                                       const ZoomCurve& zoom, const PathFilterStrengths& strengths,
                                       const DeviationBudget& budget = {});

/// Tracks to stabilise on: long, well fitted by the solve and spread over the frame. Needs the
/// project's poses, points and intrinsics; ranks by length / (1 + RMS) and then picks the most
/// widely spaced ones in the middle frame. Fewer tracks than `count` are returned when fewer
/// qualify.
[[nodiscard]] std::vector<int> select_stabilising_points(const Project& shot, int count);

}  // namespace librecam
