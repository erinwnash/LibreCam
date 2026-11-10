#include "librecam/lens_inverse.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>

namespace librecam {

namespace {

using Mat2 = Eigen::Matrix2d;

constexpr double kSafetyMargin = 0.9999;  // Stay slightly inside the validity boundary.

/// Solve for the maximum step scale alpha in [0, 1] such that ||u + alpha * delta|| <= max_radius.
double bracket_step_to_radius(const Vec2& u, const Vec2& delta, double max_radius) {
  const double r2 = max_radius * max_radius;
  const double u2 = u.squaredNorm();
  if (u2 >= r2) {
    return 0.0;
  }
  const Vec2 trial = u + delta;
  if (trial.squaredNorm() <= r2) {
    return 1.0;
  }
  // Solve ||u + alpha * delta||^2 = r2
  // A alpha^2 + 2 B alpha + C = 0 with A = ||delta||^2, B = u . delta, C = ||u||^2 - r2 <= 0.
  const double a = delta.squaredNorm();
  if (!(a > 1e-30)) {
    return 0.0;
  }
  const double b = u.dot(delta);
  const double c = u2 - r2;
  const double disc = (b * b) - (a * c);
  if (!(disc >= 0.0)) {
    return 0.0;
  }
  const double alpha = (-b + std::sqrt(disc)) / a;
  return std::clamp(alpha, 0.0, 1.0);
}

}  // namespace

bool invert_forward_map(const Forward2DFunc& forward, const Vec2& target_distorted,
                        double max_undistorted_radius, Vec2& undistorted,
                        const LensInverseOptions& options, LensInverseStats* stats,
                        const Vec2* initial_guess) {
  if (stats != nullptr) {
    stats->iterations = 0;
    stats->initial_residual = 0.0;
    stats->final_residual = 0.0;
    stats->converged = false;
  }
  if (!target_distorted.allFinite() || !(max_undistorted_radius > 0.0) ||
      !std::isfinite(max_undistorted_radius) || options.max_iterations <= 0 ||
      !(options.tolerance > 0.0)) {
    return false;
  }

  const double r_safe = kSafetyMargin * max_undistorted_radius;

  // Determine initial estimate.
  Vec2 u = Vec2::Zero();
  if (initial_guess != nullptr && initial_guess->allFinite()) {
    u = *initial_guess;
    if (u.norm() > r_safe) {
      u *= r_safe / u.norm();
    }
  } else {
    u = target_distorted;
    if (u.norm() > r_safe) {
      u *= r_safe / u.norm();
    }
  }

  // Verify that forward is evaluable at initial point, or fall back to smaller radii / zero.
  Vec2 d = Vec2::Zero();
  std::array<double, 4> j_data{};
  if (!forward(u, d, j_data.data())) {
    u = 0.5 * u;
    if (!forward(u, d, j_data.data())) {
      u = Vec2::Zero();
      if (!forward(u, d, j_data.data())) {
        return false;
      }
    }
  }

  double residual_norm = (d - target_distorted).norm();
  if (stats != nullptr) {
    stats->initial_residual = residual_norm;
    stats->final_residual = residual_norm;
  }

  if (residual_norm <= options.tolerance) {
    undistorted = u;
    if (stats != nullptr) {
      stats->converged = true;
    }
    return true;
  }

  for (int iter = 0; iter < options.max_iterations; ++iter) {
    if (stats != nullptr) {
      stats->iterations = iter + 1;
    }

    const Vec2 residual = d - target_distorted;
    residual_norm = residual.norm();
    if (residual_norm <= options.tolerance) {
      undistorted = u;
      if (stats != nullptr) {
        stats->final_residual = residual_norm;
        stats->converged = true;
      }
      return true;
    }

    Mat2 j;
    j << j_data[0], j_data[1], j_data[2], j_data[3];
    const double det = j.determinant();

    Vec2 delta = Vec2::Zero();
    if (std::abs(det) > 1e-12) {
      delta = -j.inverse() * residual;
    } else {
      // Damped pseudo-inverse fallback for ill-conditioned Jacobian.
      const Mat2 reg = (j.transpose() * j) + (1e-4 * Mat2::Identity());
      delta = -reg.inverse() * (j.transpose() * residual);
    }

    if (!delta.allFinite()) {
      // Steepest descent fallback.
      delta = -j.transpose() * residual;
      const double g_norm = delta.norm();
      if (g_norm > 1e-15) {
        delta *= std::min(0.1 * r_safe, residual_norm) / g_norm;
      } else {
        break;
      }
    }

    // Bracket step within the validity domain.
    const double alpha_bound = bracket_step_to_radius(u, delta, r_safe);
    double alpha = std::min(1.0, 0.999 * alpha_bound);

    // Damped line search (Armijo backtracking).
    bool step_accepted = false;
    Vec2 best_u = u;
    Vec2 best_d = d;
    std::array<double, 4> best_j = j_data;
    double best_res = residual_norm;

    while (alpha >= options.min_damping) {
      const Vec2 trial_u = u + (alpha * delta);
      Vec2 trial_d = Vec2::Zero();
      std::array<double, 4> trial_j{};
      if (forward(trial_u, trial_d, trial_j.data())) {
        const double trial_res = (trial_d - target_distorted).norm();
        if (trial_res < best_res) {
          best_res = trial_res;
          best_u = trial_u;
          best_d = trial_d;
          best_j = trial_j;
          step_accepted = true;
          break;
        }
      }
      alpha *= 0.5;
    }

    if (step_accepted) {
      u = best_u;
      d = best_d;
      j_data = best_j;
      residual_norm = best_res;
    } else {
      // Gradient step safeguard if Newton step failed to reduce residual.
      const Vec2 grad_dir = -j.transpose() * residual;
      const double g_norm = grad_dir.norm();
      if (g_norm > 1e-15) {
        const Vec2 grad_step = grad_dir * (std::min(0.05 * r_safe, 0.5 * residual_norm) / g_norm);
        const double alpha_g = bracket_step_to_radius(u, grad_step, r_safe);
        const Vec2 trial_u = u + (0.999 * alpha_g * grad_step);
        Vec2 trial_d = Vec2::Zero();
        std::array<double, 4> trial_j{};
        if (forward(trial_u, trial_d, trial_j.data()) &&
            (trial_d - target_distorted).norm() < residual_norm) {
          u = trial_u;
          d = trial_d;
          j_data = trial_j;
          residual_norm = (trial_d - target_distorted).norm();
          continue;
        }
      }
      // Cannot make further progress.
      break;
    }
  }

  residual_norm = (d - target_distorted).norm();
  if (stats != nullptr) {
    stats->final_residual = residual_norm;
  }

  if (residual_norm <= options.tolerance * 10.0) {
    undistorted = u;
    if (stats != nullptr) {
      stats->converged = true;
    }
    return true;
  }

  return false;
}

bool invert_lens_model(const LensModel& model, const double* params, const Vec2& distorted,
                       Vec2& undistorted, const LensInverseOptions& options,
                       LensInverseStats* stats) {
  if (stats != nullptr) {
    stats->iterations = 0;
    stats->initial_residual = 0.0;
    stats->final_residual = 0.0;
    stats->converged = false;
  }
  if (params == nullptr || !model.parameters_within_bounds(params) || !distorted.allFinite()) {
    return false;
  }

  const ValidityDomain dom = model.validity_domain(params);
  if (!dom.contains_distorted(distorted) || !model.is_valid_distorted(params, distorted)) {
    return false;
  }
  if (!(dom.max_undistorted_radius > 0.0) || !std::isfinite(dom.max_undistorted_radius)) {
    return false;
  }

  const auto forward = [&](const Vec2& u, Vec2& d, double* d_point) -> bool {
    if (!dom.contains_undistorted(u) || !model.is_valid_undistorted(params, u)) {
      return false;
    }
    return model.distort(params, u, d, nullptr, d_point);
  };

  return invert_forward_map(forward, distorted, dom.max_undistorted_radius, undistorted, options,
                            stats);
}

}  // namespace librecam
