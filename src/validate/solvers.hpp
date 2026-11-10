#pragma once

#include <memory>
#include <string>
#include <vector>

#include "librecam/metrics.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam::validate {

struct SolverOptions {
  std::string name;
  unsigned seed = 1;
  /// Scale of the synthetic perturbation for perturbed-truth (metres of camera/point noise).
  double noise = 0.01;
  /// Robust loss for bundle-adjust: none, huber, cauchy or tukey, with its scale in pixels.
  std::string loss = "none";
  double loss_scale_px = 2.0;
  int max_iterations = 50;
  /// Hold fx, fy, cx, cy at the project values (typical when the lens is known).
  bool fix_intrinsics = false;
};

/// One recovered lens parameter.
struct LensParameterResult {
  std::string name;
  double truth = 0.0;
  double estimate = 0.0;
  double sigma = 0.0;  ///< 1-sigma from compute_covariance; 0 for fixed parameters.
  bool free = true;
};

/// Result of a lens-recovery run.
struct LensRecovery {
  std::string lens_id;
  std::vector<LensParameterResult> parameters;
  double noise_sigma_px = 0.0;  ///< Observation noise estimated from the residuals.
  bool rank_deficient = false;
  int iterations = 0;
  bool converged = false;
};

/// Build a lens model by family id (identity, brown_conrady, division, fisheye_equidistant,
/// fisheye_equisolid) through the family factories; the registry only knows `identity` (see 03N).
Result<std::shared_ptr<const LensModel>> make_lens_by_id(const std::string& id);

/// Lens recovery: lens family and fixed parameters come from `truth.lens`, observations from
/// `input`, lens start = ideal (default parameters). Poses and points start from the perturbed
/// truth as in bundle-adjust; intrinsics are held at the project values. Reports the recovered
/// parameters with their 1-sigma values.
Result<LensRecovery> run_lens_recovery(const SolverOptions& options, const Project& input,
                                       const Truth& truth);

/// Names of the built-in stand-in solvers, for help text.
std::vector<std::string> solver_names();

/// Run a stand-in solver. Real solvers arrive in sprint S01; these exist so the measuring
/// stick can be tested before any solver does.
///   identity-truth:  returns the ground truth (must score about zero).
///   perturbed-truth: returns the ground truth with seeded noise (scores a known nonzero value).
///   bundle-adjust:   perturbed-truth start, then the real bundle adjustment on the observations.
Result<Project> run_solver(const SolverOptions& options, const Project& input, const Truth& truth);

}  // namespace librecam::validate
