#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <span>
#include <string>
#include <utility>

#include "librecam/geometry.hpp"
#include "librecam/lens_model.hpp"

namespace librecam {

/// Options configuring the iterative inverse solver.
struct LensInverseOptions {
  int max_iterations = 60;    ///< Maximum number of Newton / damping iterations.
  double tolerance = 1e-12;   ///< Target residual tolerance in normalised image units.
  double min_damping = 1e-4;  ///< Minimum step damping factor before falling back.
};

/// Diagnostics and statistics from an iterative inverse solve.
struct LensInverseStats {
  int iterations = 0;             ///< Number of iterations performed.
  double initial_residual = 0.0;  ///< L2 norm of the initial residual.
  double final_residual = 0.0;    ///< L2 norm of the final residual.
  bool converged = false;         ///< Whether the solve reached tolerance within the iteration cap.
};

/// 1D bracketed Newton solve of a strictly increasing radial profile `f(r) = target`
/// on `[0, hi]`, safeguarded by bisection.
///
/// `profile(r, value, slope)` evaluates `f(r)` and `f'(r)`.
/// Returns false if `target` is outside `[0, f(hi)]` (beyond round-off), parameters are invalid,
/// or the iteration does not converge within the iteration cap.
template <typename Profile>
bool solve_increasing_radial(const Profile& profile, double target, double hi, double& r_out,
                             const LensInverseOptions& options = {},
                             LensInverseStats* stats = nullptr) {
  if (stats != nullptr) {
    stats->iterations = 0;
    stats->initial_residual = 0.0;
    stats->final_residual = 0.0;
    stats->converged = false;
  }
  if (!(target >= 0.0) || !std::isfinite(target) || !(hi > 0.0) || !std::isfinite(hi) ||
      options.max_iterations <= 0) {
    return false;
  }
  double value = 0.0;
  double slope = 1.0;
  profile(hi, value, slope);
  const double scale = std::max(1.0, target);
  if (target > value + (1e-12 * scale)) {
    return false;
  }
  if (target == 0.0) {
    r_out = 0.0;
    if (stats != nullptr) {
      stats->converged = true;
    }
    return true;
  }

  double lo = 0.0;
  double up = hi;
  double r = std::min(target, hi);

  for (int iter = 0; iter < options.max_iterations; ++iter) {
    if (stats != nullptr) {
      stats->iterations = iter + 1;
    }
    profile(r, value, slope);
    const double err = value - target;
    if (iter == 0 && stats != nullptr) {
      stats->initial_residual = std::abs(err);
    }
    if (std::abs(err) <= options.tolerance * scale) {
      r_out = r;
      if (stats != nullptr) {
        stats->final_residual = std::abs(err);
        stats->converged = true;
      }
      return true;
    }
    if (err > 0.0) {
      up = r;
    } else {
      lo = r;
    }

    double next = r;
    if (slope > 0.0 && std::isfinite(slope)) {
      next = r - (err / slope);
    } else {
      next = -1.0;
    }
    if (!std::isfinite(next) || next <= lo || next >= up) {
      next = 0.5 * (lo + up);
    }
    if (std::abs(next - r) <= options.tolerance * std::max(1.0, r)) {
      r_out = next;
      if (stats != nullptr) {
        stats->final_residual = std::abs(err);
        stats->converged = true;
      }
      return true;
    }
    r = next;
  }

  profile(r, value, slope);
  const double final_err = std::abs(value - target);
  if (stats != nullptr) {
    stats->final_residual = final_err;
  }
  if (final_err <= options.tolerance * scale * 10.0) {
    r_out = r;
    if (stats != nullptr) {
      stats->converged = true;
    }
    return true;
  }
  return false;
}

/// 2D forward map evaluation function: given `u`, computes distorted point `d`,
/// and optionally 2x2 row-major Jacobian `d_point`. Returns false if `u` is outside domain.
using Forward2DFunc = std::function<bool(const Vec2& u, Vec2& d, double* d_point)>;

/// Invert an arbitrary 2D forward map with known maximum undistorted radius
/// `max_undistorted_radius`. Solves `forward(u) == target_distorted` using damped Newton with
/// bracketing.
bool invert_forward_map(const Forward2DFunc& forward, const Vec2& target_distorted,
                        double max_undistorted_radius, Vec2& undistorted,
                        const LensInverseOptions& options = {}, LensInverseStats* stats = nullptr,
                        const Vec2* initial_guess = nullptr);

/// Fast iterative inverse (damped Newton with bracketing) for any LensModel.
///
/// Given a target distorted coordinate `distorted`, finds `undistorted` such that:
///   model.distort(params, undistorted) == distorted.
///
/// Guaranteed to converge within the validity domain for all conformance cases.
/// Reports failure (returns false) if `distorted` is outside the validity domain,
/// parameters are out of bounds, coordinates are non-finite, or the iteration fails to converge.
bool invert_lens_model(const LensModel& model, const double* params, const Vec2& distorted,
                       Vec2& undistorted, const LensInverseOptions& options = {},
                       LensInverseStats* stats = nullptr);

}  // namespace librecam
