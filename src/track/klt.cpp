#include "librecam/track/klt.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

namespace librecam::track {

namespace {

using Vector = Eigen::VectorXd;

bool inside(const GrayImage& image, const Vec2& p, double margin) {
  return p.x() >= margin && p.y() >= margin && p.x() <= image.width - 1.0 - margin &&
         p.y() <= image.height - 1.0 - margin;
}

// True when every corner of the warped pattern is inside the image.
bool warp_inside(const GrayImage& image, const AffineWarp& warp, int hw, int hh) {
  for (const int sx : {-1, 1}) {
    for (const int sy : {-1, 1}) {
      const Vec2 corner = warp.translation + warp.linear * Vec2(sx * hw, sy * hh);
      if (!inside(image, corner, 1.0)) {
        return false;
      }
    }
  }
  return true;
}

Vector warped_window(const GrayImage& image, const AffineWarp& warp, int hw, int hh) {
  Vector out(static_cast<Eigen::Index>(2 * hw + 1) * (2 * hh + 1));
  Eigen::Index i = 0;
  for (int dy = -hh; dy <= hh; ++dy) {
    for (int dx = -hw; dx <= hw; ++dx) {
      const Vec2 p = warp.translation + warp.linear * Vec2(dx, dy);
      out(i++) = sample(image, p.x(), p.y());
    }
  }
  return out;
}

}  // namespace

KltResult track_klt(const GrayImage& reference, const Vec2& reference_centre,
                    const GrayImage& target, const AffineWarp& initial, const KltOptions& options) {
  KltResult result;
  result.warp = initial;
  const int hw = options.half_width;
  const int hh = options.half_height;
  if (hw < 1 || hh < 1 || options.max_iterations < 1 ||
      !inside(reference, reference_centre - Vec2(hw, hh), 1.0) ||
      !inside(reference, reference_centre + Vec2(hw, hh), 1.0)) {
    return result;
  }

  // Pattern, its gradients and the steepest-descent images, once.
  const Eigen::Index n = static_cast<Eigen::Index>(2 * hw + 1) * (2 * hh + 1);
  const int parameters = options.affine ? 6 : 2;
  Vector pattern(n);
  Eigen::MatrixXd descent(n, parameters);
  constexpr double kStep = 0.5;
  Eigen::Index row = 0;
  for (int dy = -hh; dy <= hh; ++dy) {
    for (int dx = -hw; dx <= hw; ++dx) {
      const double x = reference_centre.x() + dx;
      const double y = reference_centre.y() + dy;
      pattern(row) = sample(reference, x, y);
      const double gx =
          (sample(reference, x + kStep, y) - sample(reference, x - kStep, y)) / (2.0 * kStep);
      const double gy =
          (sample(reference, x, y + kStep) - sample(reference, x, y - kStep)) / (2.0 * kStep);
      // Parameters: translation (2), then the linear increment column by column (4).
      descent(row, 0) = gx;
      descent(row, 1) = gy;
      if (options.affine) {
        descent(row, 2) = gx * dx;
        descent(row, 3) = gy * dx;
        descent(row, 4) = gx * dy;
        descent(row, 5) = gy * dy;
      }
      ++row;
    }
  }
  const double pattern_mean = pattern.mean();
  const Vector centred_pattern = pattern.array() - pattern_mean;
  if (!(centred_pattern.squaredNorm() > 1e-12)) {
    return result;
  }
  const Eigen::MatrixXd hessian = descent.transpose() * descent;
  const Eigen::LDLT<Eigen::MatrixXd> solver(hessian);
  if (solver.info() != Eigen::Success || !solver.isPositive()) {
    return result;  // No texture to pin the warp.
  }

  const double max_det = options.max_scale * options.max_scale;
  AffineWarp warp = initial;
  for (int it = 0; it < options.max_iterations; ++it) {
    const double det = warp.linear.determinant();
    if (!std::isfinite(det) || det < 1.0 / max_det || det > max_det ||
        !warp_inside(target, warp, hw, hh)) {
      break;
    }
    const Vector values = warped_window(target, warp, hw, hh);
    const double mean = values.mean();
    const Vector centred = values.array() - mean;
    const double variance = centred.squaredNorm();
    if (!(variance > 1e-12)) {
      break;
    }
    const double gain = centred.dot(centred_pattern) / variance;
    const Vector error = gain * centred - centred_pattern;
    result.warp = warp;
    result.iterations = it + 1;
    result.residual_rms = std::sqrt(error.squaredNorm() / static_cast<double>(n));
    result.score = std::clamp(
        centred.dot(centred_pattern) / std::sqrt(variance * centred_pattern.squaredNorm()), -1.0,
        1.0);

    const Vector dp = solver.solve(descent.transpose() * error);
    if (!dp.allFinite()) {
      break;
    }
    AffineWarp delta;
    delta.translation = dp.head<2>();
    if (options.affine) {
      delta.linear(0, 0) += dp(2);
      delta.linear(1, 0) += dp(3);
      delta.linear(0, 1) += dp(4);
      delta.linear(1, 1) += dp(5);
    }
    if (std::abs(delta.linear.determinant()) < 1e-6) {
      break;
    }
    // Compose with the inverse increment: W <- W o dW^-1.
    const Eigen::Matrix2d inverse = delta.linear.inverse();
    warp.linear = warp.linear * inverse;
    warp.translation = warp.translation - warp.linear * delta.translation;

    double moved = 0.0;
    for (const int sx : {-1, 1}) {
      for (const int sy : {-1, 1}) {
        const Vec2 corner(sx * hw, sy * hh);
        moved = std::max(
            moved,
            ((delta.linear - Eigen::Matrix2d::Identity()) * corner + delta.translation).norm());
      }
    }
    if (moved < options.tolerance_px) {
      result.warp = warp;
      result.converged = true;
      break;
    }
  }
  return result;
}

}  // namespace librecam::track
