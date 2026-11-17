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

// Homography applied to a pattern offset. False when the point is at or behind the horizon.
bool project(const Eigen::Matrix3d& h, double dx, double dy, Vec2& out) {
  const double w = h(2, 0) * dx + h(2, 1) * dy + h(2, 2);
  if (!(w > 1e-6)) {
    return false;
  }
  out = Vec2((h(0, 0) * dx + h(0, 1) * dy + h(0, 2)) / w,
             (h(1, 0) * dx + h(1, 1) * dy + h(1, 2)) / w);
  return true;
}

// True when every corner of the warped pattern is in front of the horizon and inside the image.
bool warp_inside(const GrayImage& image, const Eigen::Matrix3d& h, int hw, int hh) {
  for (const int sx : {-1, 1}) {
    for (const int sy : {-1, 1}) {
      Vec2 corner;
      if (!project(h, sx * hw, sy * hh, corner) || !inside(image, corner, 1.0)) {
        return false;
      }
    }
  }
  return true;
}

Vector warped_window(const GrayImage& image, const Eigen::Matrix3d& h, int hw, int hh) {
  Vector out(static_cast<Eigen::Index>(2 * hw + 1) * (2 * hh + 1));
  Eigen::Index i = 0;
  Vec2 p = Vec2::Zero();
  for (int dy = -hh; dy <= hh; ++dy) {
    for (int dx = -hw; dx <= hw; ++dx) {
      project(h, dx, dy, p);
      out(i++) = sample(image, p.x(), p.y());
    }
  }
  return out;
}

int parameter_count(WarpModel model) {
  switch (model) {
    case WarpModel::kTranslation:
      return 2;
    case WarpModel::kAffine:
      return 6;
    case WarpModel::kProjective:
      return 8;
  }
  return 2;
}

}  // namespace

Vec2 PatternWarp::apply(const Vec2& offset) const {
  return (translation + linear * offset) / (1.0 + perspective.dot(offset));
}

Eigen::Matrix3d PatternWarp::homography() const {
  Eigen::Matrix3d h = Eigen::Matrix3d::Identity();
  h.topLeftCorner<2, 2>() = linear;
  h.topRightCorner<2, 1>() = translation;
  h.bottomLeftCorner<1, 2>() = perspective.transpose();
  return h;
}

PatternWarp PatternWarp::from_homography(const Eigen::Matrix3d& h) {
  const Eigen::Matrix3d n = h / h(2, 2);
  PatternWarp warp;
  warp.linear = n.topLeftCorner<2, 2>();
  warp.translation = n.topRightCorner<2, 1>();
  warp.perspective = n.bottomLeftCorner<1, 2>().transpose();
  return warp;
}

bool prepare_klt_template(const GrayImage& reference, const Vec2& reference_centre,
                          const KltOptions& options, KltTemplate& out) {
  const int hw = options.half_width;
  const int hh = options.half_height;
  if (hw < 1 || hh < 1 || !inside(reference, reference_centre - Vec2(hw, hh), 1.0) ||
      !inside(reference, reference_centre + Vec2(hw, hh), 1.0)) {
    return false;
  }
  // The increment is solved on pattern offsets divided by `unit`, which keeps the perspective
  // terms on the same footing as the others.
  const double unit = std::max(hw, hh);
  const Eigen::Index n = static_cast<Eigen::Index>(2 * hw + 1) * (2 * hh + 1);
  const int parameters = parameter_count(options.model);
  Vector pattern(n);
  Eigen::MatrixXd descent(n, parameters);
  constexpr double kStep = 0.5;
  Eigen::Index row = 0;
  for (int dy = -hh; dy <= hh; ++dy) {
    for (int dx = -hw; dx <= hw; ++dx) {
      const double x = reference_centre.x() + dx;
      const double y = reference_centre.y() + dy;
      pattern(row) = sample(reference, x, y);
      // Gradients per unit of the scaled offset.
      const double gx = unit * (sample(reference, x + kStep, y) - sample(reference, x - kStep, y)) /
                        (2.0 * kStep);
      const double gy = unit * (sample(reference, x, y + kStep) - sample(reference, x, y - kStep)) /
                        (2.0 * kStep);
      const double u = dx / unit;
      const double v = dy / unit;
      // Parameters: translation (2), the linear increment column by column (4), perspective (2).
      descent(row, 0) = gx;
      descent(row, 1) = gy;
      if (parameters >= 6) {
        descent(row, 2) = gx * u;
        descent(row, 3) = gy * u;
        descent(row, 4) = gx * v;
        descent(row, 5) = gy * v;
      }
      if (parameters == 8) {
        descent(row, 6) = -u * (gx * u + gy * v);
        descent(row, 7) = -v * (gx * u + gy * v);
      }
      ++row;
    }
  }
  const double pattern_mean = pattern.mean();
  const Vector centred_pattern = pattern.array() - pattern_mean;
  if (!(centred_pattern.squaredNorm() > 1e-12)) {
    return false;
  }
  const Eigen::MatrixXd hessian = descent.transpose() * descent;
  const Eigen::LDLT<Eigen::MatrixXd> solver(hessian);
  if (solver.info() != Eigen::Success || !solver.isPositive()) {
    return false;  // No texture to pin the warp.
  }
  out.half_width = hw;
  out.half_height = hh;
  out.unit = unit;
  out.parameters = parameters;
  out.centred_pattern = centred_pattern;
  out.descent = descent;
  out.hessian = hessian;
  return true;
}

KltResult track_klt(const GrayImage& reference, const Vec2& reference_centre,
                    const GrayImage& target, const PatternWarp& initial,
                    const KltOptions& options) {
  KltResult result;
  result.warp = initial;
  const int hw = options.half_width;
  const int hh = options.half_height;
  KltTemplate prepared;
  if (options.max_iterations < 1 ||
      !prepare_klt_template(reference, reference_centre, options, prepared)) {
    return result;
  }
  const double unit = prepared.unit;
  const Eigen::Index n = prepared.descent.rows();
  const int parameters = prepared.parameters;
  const Vector& centred_pattern = prepared.centred_pattern;
  const Eigen::MatrixXd& descent = prepared.descent;
  const Eigen::LDLT<Eigen::MatrixXd> solver(prepared.hessian);

  const Eigen::Matrix3d to_unit = Eigen::Vector3d(1.0 / unit, 1.0 / unit, 1.0).asDiagonal();
  const Eigen::Matrix3d from_unit = Eigen::Vector3d(unit, unit, 1.0).asDiagonal();
  const double max_det = options.max_scale * options.max_scale;
  Eigen::Matrix3d h = initial.homography();
  for (int it = 0; it < options.max_iterations; ++it) {
    const double det = h.topLeftCorner<2, 2>().determinant();
    if (!h.allFinite() || det < 1.0 / max_det || det > max_det || !warp_inside(target, h, hw, hh)) {
      break;
    }
    const Vector values = warped_window(target, h, hw, hh);
    const double mean = values.mean();
    const Vector centred = values.array() - mean;
    const double variance = centred.squaredNorm();
    if (!(variance > 1e-12)) {
      break;
    }
    const double gain = centred.dot(centred_pattern) / variance;
    const Vector error = gain * centred - centred_pattern;
    result.warp = PatternWarp::from_homography(h);
    result.iterations = it + 1;
    result.residual_rms = std::sqrt(error.squaredNorm() / static_cast<double>(n));
    result.score = std::clamp(
        centred.dot(centred_pattern) / std::sqrt(variance * centred_pattern.squaredNorm()), -1.0,
        1.0);

    Vector dp;
    if (options.robust) {
      // Huber weights from the robust spread (median absolute error) of this iteration.
      std::vector<double> magnitude(static_cast<std::size_t>(n));
      for (Eigen::Index i = 0; i < n; ++i) {
        magnitude[static_cast<std::size_t>(i)] = std::abs(error(i));
      }
      std::nth_element(magnitude.begin(), magnitude.begin() + magnitude.size() / 2, magnitude.end());
      const double spread = std::max(1.4826 * magnitude[magnitude.size() / 2], 1e-6);
      const double limit = options.robust_k * spread;
      Vector weight(n);
      for (Eigen::Index i = 0; i < n; ++i) {
        const double e = std::abs(error(i));
        weight(i) = e <= limit ? 1.0 : limit / e;
      }
      const Eigen::MatrixXd weighted = descent.array().colwise() * weight.array();
      const Eigen::LDLT<Eigen::MatrixXd> robust_solver(descent.transpose() * weighted);
      dp = robust_solver.info() == Eigen::Success ? Vector(robust_solver.solve(weighted.transpose() * error))
                                                  : Vector(solver.solve(descent.transpose() * error));
    } else {
      dp = solver.solve(descent.transpose() * error);
    }
    if (!dp.allFinite()) {
      break;
    }
    Eigen::Matrix3d delta = Eigen::Matrix3d::Identity();
    delta(0, 2) = dp(0);
    delta(1, 2) = dp(1);
    if (parameters >= 6) {
      delta(0, 0) += dp(2);
      delta(1, 0) = dp(3);
      delta(0, 1) = dp(4);
      delta(1, 1) += dp(5);
    }
    if (parameters == 8) {
      delta(2, 0) = dp(6);
      delta(2, 1) = dp(7);
    }
    if (std::abs(delta.determinant()) < 1e-6) {
      break;
    }
    // Compose with the inverse increment: W <- W o dW^-1, back on pixel offsets.
    h = h * from_unit * delta.inverse() * to_unit;
    if (std::abs(h(2, 2)) < 1e-12) {
      break;
    }
    h /= h(2, 2);

    double moved = 0.0;
    bool valid = true;
    for (const int sx : {-1, 1}) {
      for (const int sy : {-1, 1}) {
        const Vec2 corner(sx * hw / unit, sy * hh / unit);
        Vec2 to = Vec2::Zero();
        valid = valid && project(delta, corner.x(), corner.y(), to);
        moved = std::max(moved, unit * (to - corner).norm());
      }
    }
    if (!valid) {
      break;
    }
    if (moved < options.tolerance_px) {
      result.warp = PatternWarp::from_homography(h);
      result.converged = true;
      // The position's spread: pixel noise (the residual, which also holds what the warp cannot
      // explain, so it errs on the high side) through the inverse curvature of the match.
      const Eigen::MatrixXd covariance = prepared.hessian.inverse();
      const double translation_variance = 0.5 * (covariance(0, 0) + covariance(1, 1));
      if (std::isfinite(translation_variance) && translation_variance > 0.0) {
        result.position_sigma_px = result.residual_rms * std::sqrt(translation_variance);
      }
      break;
    }
  }
  return result;
}

}  // namespace librecam::track
