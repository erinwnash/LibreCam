#pragma once

// Private to the core library: construction of the Ceres problem shared by solve() and the
// covariance computation, so both always see exactly the same cost function.

#include <ceres/ceres.h>

#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "librecam/gauge.hpp"
#include "librecam/problem.hpp"
#include "librecam/solver.hpp"

namespace librecam::detail {

/// Owns the optimisation variables and the Ceres problem built over them. Heap buffers keep stable
/// addresses when this struct is moved.
struct BuiltProblem {
  std::vector<CameraParams> cameras;
  std::vector<Vec3> points;
  std::vector<double> intrinsics;
  std::vector<std::vector<double>>
      extra_intrinsics;         ///< Parallel to SolveProblem::extra_intrinsics.
  std::vector<double> readout;  ///< One value when rolling shutter is on.
  std::vector<double> lens;     ///< Lens parameters; empty when the problem has no lens block.
  std::unique_ptr<ceres::Problem> problem;
  std::vector<std::pair<std::string, std::vector<ceres::ResidualBlockId>>> term_blocks;
  std::vector<ceres::ResidualBlockId> reprojection_blocks;  ///< One per observation, in order.
};

/// Build the Ceres problem for `input` (reprojection residuals, intrinsic priors, gauge, fixed
/// intrinsics). Variables are initialised from `input`.
std::unique_ptr<BuiltProblem> build_ceres_problem(const SolveProblem& input,
                                                  const SolverOptions& options);

/// Pick the Ceres linear solver for the Schur system (see LinearSolver).
ceres::LinearSolverType choose_linear_solver(const SolveProblem& problem, LinearSolver requested);
/// Fraction of camera pairs that share at least one point (0 to 1); 1 for fewer than two cameras'
/// worth of pairs is never returned, it is 0.
double camera_coupling_density(const SolveProblem& problem);

}  // namespace librecam::detail

#include "librecam/covariance.hpp"

namespace librecam::detail {
/// The general covariance path (Ceres, dense SVD of the whole Jacobian), kept as the fallback of
/// `compute_covariance` and as the reference its marginalised path is compared with in tests.
Result<CovarianceResult> compute_covariance_ceres(const SolveOutput& solved, const SolverOptions& options,
                                                  double noise_sigma_px);
/// The marginalised path alone: a result, or nullopt when its assumptions do not hold.
std::optional<CovarianceResult> try_marginal_covariance(const SolveOutput& solved, const SolverOptions& options,
                                                        double noise_sigma_px);
}  // namespace librecam::detail
