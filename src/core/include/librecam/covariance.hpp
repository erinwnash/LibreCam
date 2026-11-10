#pragma once

#include <Eigen/Core>
#include <vector>

#include "librecam/result.hpp"
#include "librecam/solver.hpp"

namespace librecam {

/// Parameter covariance at a bundle adjustment solution (Gauss-Newton approximation, in the
/// gauge chosen by the solver options). Units: pixels^2 for intrinsics, world units^2 for points.
struct CovarianceResult {
  /// Intrinsics [fx, fy, cx, cy]. Rows / columns of fixed parameters are zero.
  Eigen::Matrix4d intrinsics = Eigen::Matrix4d::Zero();
  /// Lens parameters in `lens.model->parameters()` order (empty when there is no lens block).
  /// Rows / columns of fixed parameters are zero.
  Eigen::MatrixXd lens;
  std::vector<Eigen::Matrix3d> points;  ///< One per problem point, same order.
  double noise_sigma_px = 1.0;          ///< Observation noise std used to scale the result.
  bool rank_deficient = false;          ///< True when unobservable directions were pseudo-inverted.
};

/// Compute covariance at `solved`. When `noise_sigma_px` is not positive it is estimated from the
/// residuals (sigma^2 = 2 * cost / degrees of freedom).
Result<CovarianceResult> compute_covariance(const SolveOutput& solved, const SolverOptions& options,
                                            double noise_sigma_px = -1.0);

}  // namespace librecam
