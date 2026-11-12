// Path smoothness priors and spline camera paths (chunk 07H). Real camera paths are smooth; noisy
// tracks are not. These terms add that knowledge to the solve as soft residuals with a strength
// per axis, and report how far the smoothed path moved from the unsmoothed one, so over-smoothing
// is visible instead of silent.

#pragma once

#include <memory>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/problem.hpp"
#include "librecam/solve_terms.hpp"

namespace librecam {

/// Penalise acceleration: the second difference of the camera centre (world units per frame
/// squared) and of the camera orientation (degrees per frame squared, about the camera axes).
/// A sigma of zero or less switches that axis off; a smaller sigma is a stronger prior.
struct SmoothnessPrior {
  Vec3 position_sigma = Vec3::Zero();
  Vec3 rotation_sigma_degrees = Vec3::Zero();

  [[nodiscard]] bool any() const;
};

/// Constrain the camera centre to a cubic B-spline with one control point per `knot_spacing`
/// frames, fitted together with the poses. Fewer knots mean a stiffer path.
struct SplinePathPrior {
  int knot_spacing = 8;  ///< Frames between control points (>= 2).
  double sigma = 0.01;   ///< How far a camera may sit from the spline, world units.
};

/// How far one path moved from another.
struct PathDeviation {
  Vec3 position_rms = Vec3::Zero();  ///< Per world axis, world units.
  double position_max = 0.0;
  double rotation_rms_degrees = 0.0;
  double rotation_max_degrees = 0.0;
};

/// Add the smoothness terms to the problem (frames are taken in ascending id order).
void add_smoothness_prior(SolveProblem& problem, const SmoothnessPrior& prior);

/// Add a spline path term. The returned handle exposes the fitted control points after the solve
/// (empty before). Keep it alive as long as the problem.
class SplinePathTerm;
std::shared_ptr<const SplinePathTerm> add_spline_path_prior(SolveProblem& problem,
                                                            const SplinePathPrior& prior);

class SplinePathTerm : public SolveTerm {
 public:
  /// Control points as they stood at the last solve built from this term.
  [[nodiscard]] virtual std::vector<Vec3> control_points() const = 0;
};

/// Camera centre and orientation differences between two paths over the same frames.
[[nodiscard]] PathDeviation path_deviation(const std::vector<Sophus::SE3d>& a,
                                           const std::vector<Sophus::SE3d>& b);

}  // namespace librecam
