// Robust two-view initialisation: the five point relative pose fitted with MAGSAC++ and verified
// by a cheirality check, so every inlier triangulates in front of both cameras.
//
// The solvers are OpenCV's (calib3d USAC: the five point minimal solver with MAGSAC++ scoring and
// sigma-consensus local optimisation, Apache-2.0); this file adds the deterministic setup, the
// inlier set and the parallax measurement.

#pragma once

#include <cstdint>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// One matched correspondence between the first and the second view, in pixels.
struct Match {
  Vec2 a = Vec2::Zero();  ///< In the first view.
  Vec2 b = Vec2::Zero();  ///< In the second view.
};

struct TwoViewOptions {
  int max_trials = 5000;      ///< Most minimal models sampled.
  double threshold_px = 3.0;  ///< The largest noise scale MAGSAC++ considers, in pixels.
  int min_inliers = 12;       ///< Fewest agreeing matches for the fit to count.
  Intrinsics calibration;     ///< Pinhole intrinsics of both views (same camera). Required.
  std::uint64_t seed = 1;     ///< Seeds the sampler: the same input and seed give the same fit.
};

struct TwoViewResult {
  /// The second camera from the first (first = identity). The translation has unit length: two
  /// views fix the direction of motion, not its size.
  Pose relative;
  std::vector<int> inliers;     ///< Indices into the matches, passing the cheirality check.
  double parallax_angle = 0.0;  ///< Median angle at a point between the two viewing rays, radians.
};

/// Fit the relative pose. An error for fewer than 8 matches, unusable intrinsics, or when fewer
/// than `min_inliers` matches agree with any pose.
[[nodiscard]] Result<TwoViewResult> estimate_relative_pose(const std::vector<Match>& matches,
                                                           const TwoViewOptions& options);

/// Whether two views are a good start for a free-camera solve, by the geometric robust information
/// criterion (GRIC, Torr 1998): a fundamental matrix (any camera motion) is compared with a
/// homography (a pure turn, or a plane) on the same matches, each scored by its robust residual plus a
/// penalty for the parameters it uses. When the homography scores no worse the two views do not
/// measure the camera's position, only its turn, and the baseline a pose estimate returns for them is
/// noise. `gric_homography` and `gric_fundamental` are the two scores (lower is better).
struct PairDegeneracy {
  bool degenerate = false;
  double gric_homography = 0.0;
  double gric_fundamental = 0.0;
};
[[nodiscard]] PairDegeneracy assess_pair(const std::vector<Match>& matches, double sigma_px = 1.0);

}  // namespace librecam
