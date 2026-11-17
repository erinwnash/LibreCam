#pragma once

#include <Eigen/Core>

#include "librecam/geometry.hpp"
#include "librecam/track/zncc.hpp"

namespace librecam::track {

/// Which part of the pattern warp the tracker estimates.
enum class WarpModel {
  kTranslation,  ///< Position only; the rest of the warp stays as given.
  kAffine,       ///< Position and the linear part: roll, scale, shear.
  kProjective,   ///< Full plane-to-plane warp, for a surface turning towards or away.
};

/// Warp of the pattern: a pattern pixel at offset d from the reference centre is found in the
/// target at (translation + linear * d) / (1 + perspective . d). `translation` is the tracked
/// position; with `perspective` zero the warp is affine.
struct PatternWarp {
  Eigen::Matrix2d linear = Eigen::Matrix2d::Identity();
  Vec2 translation = Vec2::Zero();
  Vec2 perspective = Vec2::Zero();

  [[nodiscard]] Vec2 apply(const Vec2& offset) const;
  /// The same warp as a homography on (dx, dy, 1), last element 1.
  [[nodiscard]] Eigen::Matrix3d homography() const;
  [[nodiscard]] static PatternWarp from_homography(const Eigen::Matrix3d& h);
};

struct KltOptions {
  int half_width = 10;  ///< Pattern is (2 * half + 1) pixels each way.
  int half_height = 10;
  int max_iterations = 50;
  /// Converged when an update moves no pattern corner by more than this many pixels.
  double tolerance_px = 1e-3;
  WarpModel model = WarpModel::kAffine;
  /// Give up when the linear part's determinant leaves [1 / max_scale^2, max_scale^2].
  double max_scale = 4.0;
  /// Iteratively re-weighted (Huber) fit: pixels whose error is far above the typical one, such as
  /// grain, a passing highlight or a part of the pattern that is covered, count for less, so they
  /// do not drag the result. Gain and offset (exposure, flicker) are compensated either way.
  bool robust = false;
  double robust_k = 1.345;  ///< Huber threshold in units of the robust spread of the error.
};

struct KltResult {
  bool converged = false;
  PatternWarp warp;
  int iterations = 0;
  double residual_rms = 0.0;  ///< After gain and offset compensation, in reference units.
  double score = -1.0;        ///< ZNCC of the pattern with the warped target window.
  /// One-sigma uncertainty of the position, in pixels: the residual noise through the inverse of
  /// the fit's Hessian (the curvature of the match surface). -1 when not converged.
  double position_sigma_px = -1.0;
};

/// What the tracker computes once per pattern, before iterating: the zero-mean pattern, the
/// steepest-descent images and their Hessian. Shared with batch implementations on other devices.
struct KltTemplate {
  int half_width = 0;
  int half_height = 0;
  double unit = 1.0;  ///< Pattern offsets are divided by this when the increment is solved.
  int parameters = 0;
  Eigen::VectorXd centred_pattern;  ///< Row order, mean removed.
  Eigen::MatrixXd descent;          ///< pixels x parameters.
  Eigen::MatrixXd hessian;          ///< parameters x parameters.
};

/// False when `track_klt` would return without iterating: the pattern leaves the image, has no
/// contrast, or has too little texture to pin the warp.
[[nodiscard]] bool prepare_klt_template(const GrayImage& reference, const Vec2& reference_centre,
                                        const KltOptions& options, KltTemplate& out);

/// Inverse-compositional Lucas-Kanade: the pattern's gradients and Hessian are computed once,
/// and each iteration warps the target, compensates gain and offset in closed form, and
/// composes the inverse of the solved increment onto the warp. Starts from `initial`, which
/// must land within the pattern's basin of convergence (about a pixel or two of corner motion).
/// CPU reference implementation; deterministic.
[[nodiscard]] KltResult track_klt(const GrayImage& reference, const Vec2& reference_centre,
                                  const GrayImage& target, const PatternWarp& initial,
                                  const KltOptions& options = {});

}  // namespace librecam::track
