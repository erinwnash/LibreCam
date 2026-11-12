// Pure nodal pan: a camera that turns on the spot has no parallax, so depth and translation do
// not exist. This solves rotations, a focal length and a direction per track from tracks alone,
// and refuses to invent translation.

#pragma once

#include <vector>

#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/sfm.hpp"
#include "librecam/zoom.hpp"

namespace librecam {

struct NodalOptions {
  unsigned seed = 1;
  bool refine_focal = true;  ///< Solve the focal length from rotation consistency.
  double homography_threshold_px = 3.0;
  int min_shared_tracks = 12;  ///< Tracks a frame must share with the reference frame.
  /// The focal length changes over the shot (a zoom): every frame gets its own, tied to its
  /// neighbours by `focal_smoothness_sigma` (pixels per frame squared).
  bool variable_focal = false;
  double focal_smoothness_sigma = 1.0;
  int ba_iterations = 40;
  LossConfig loss{LossKind::kCauchy, 2.0};
};

struct NodalResult {
  /// The input with rotation-only poses (translation exactly zero) and points on the unit sphere.
  Project project;
  double focal_px = 0.0;  ///< The first frame's focal length.
  ZoomCurve zoom;         ///< Per frame; constant unless NodalOptions::variable_focal.
  double rms_px = 0.0;
  std::vector<int> unregistered;
  std::vector<SfmDiagnostic> diagnostics;
};

/// Solve a nodal shot. The first frame (lowest id) defines the world orientation. Frames sharing
/// too few tracks with it are chained through their neighbours; frames that still cannot be placed
/// are listed in `unregistered`.
[[nodiscard]] Result<NodalResult> solve_nodal(const Project& project, const NodalOptions& options);

}  // namespace librecam
