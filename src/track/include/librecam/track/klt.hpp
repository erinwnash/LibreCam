#pragma once

#include <Eigen/Core>

#include "librecam/geometry.hpp"
#include "librecam/track/zncc.hpp"

namespace librecam::track {

/// Affine warp of the pattern: a pattern pixel at offset d from the reference centre is found
/// in the target at `translation + linear * d`. `translation` is the tracked position.
struct AffineWarp {
  Eigen::Matrix2d linear = Eigen::Matrix2d::Identity();
  Vec2 translation = Vec2::Zero();
};

struct KltOptions {
  int half_width = 10;  ///< Pattern is (2 * half + 1) pixels each way.
  int half_height = 10;
  int max_iterations = 50;
  /// Converged when an update moves no pattern corner by more than this many pixels.
  double tolerance_px = 1e-3;
  /// Estimate the linear part. False tracks translation only and keeps `linear` as given.
  bool affine = true;
  /// Give up when the linear part's determinant leaves [1 / max_scale^2, max_scale^2].
  double max_scale = 4.0;
};

struct KltResult {
  bool converged = false;
  AffineWarp warp;
  int iterations = 0;
  double residual_rms = 0.0;  ///< After gain and offset compensation, in reference units.
  double score = -1.0;        ///< ZNCC of the pattern with the warped target window.
};

/// Inverse-compositional Lucas-Kanade: the pattern's gradients and Hessian are computed once,
/// and each iteration warps the target, compensates gain and offset in closed form, and
/// composes the inverse of the solved increment onto the warp. Starts from `initial`, which
/// must land within the pattern's basin of convergence (about a pixel or two of corner motion).
/// CPU reference implementation; deterministic. Projective warps are not implemented.
[[nodiscard]] KltResult track_klt(const GrayImage& reference, const Vec2& reference_centre,
                                  const GrayImage& target, const AffineWarp& initial,
                                  const KltOptions& options = {});

}  // namespace librecam::track
