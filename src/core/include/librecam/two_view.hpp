// Robust two-view initialisation: a five point relative pose fitted with MAGSAC++ and verified by a
// cheirality check, so every accepted correspondence triangulates in front of both cameras.

#pragma once

#include <cstdint>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// One matched correspondence between the first and second view, both in pixels.
struct Match {
  Vec2 a = Vec2::Zero();  ///< Correspondence in the first view, pixels about the image centre.
  Vec2 b = Vec2::Zero();  ///< Correspondence in the second view.
};

/// Tunables for the robust five point relative pose fitter.
struct TwoViewOptions {
  int max_trials = 20000;     ///< Maximum sampled minimal five point models.
  double threshold_px = 3.0;  ///< Inlier threshold on the Sampson distance in pixels.
  int min_inliers = 8;        ///< Smallest number of agreeing matches to call the fit valid.
  Intrinsics
      calibration{};  ///< Pinhole intrinsics used to backproject pixel correspondences into rays.
  std::uint64_t seed = 20260111;  ///< Seed for the deterministic sampler.
};

/// Outcome of the two view initialiser: the winning motion plus the inlier set and geometry stats.
struct TwoViewResult {
  Pose relative{};             ///< Winning motion of the second view relative to the first.
  std::vector<int> inliers{};  ///< Indices of the agreeing matches kept after the cheirality check.
  double parallax_angle = 0.0;  ///< Mean angle between the backprojected rays of inlier points.
  int candidate_models = 0;     ///< Minimal models sampled while fitting.
};

Result<TwoViewResult> estimateRelativePose(const std::vector<Match>& matches,
                                           const TwoViewOptions& options);

}  // namespace librecam
