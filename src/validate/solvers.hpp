#pragma once

#include <string>
#include <vector>

#include "librecam/metrics.hpp"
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

/// Names of the built-in stand-in solvers, for help text.
std::vector<std::string> solver_names();

/// Run a stand-in solver. Real solvers arrive in sprint S01; these exist so the measuring
/// stick can be tested before any solver does.
///   identity-truth:  returns the ground truth (must score about zero).
///   perturbed-truth: returns the ground truth with seeded noise (scores a known nonzero value).
///   bundle-adjust:   perturbed-truth start, then the real bundle adjustment on the observations.
Result<Project> run_solver(const SolverOptions& options, const Project& input, const Truth& truth);

}  // namespace librecam::validate
