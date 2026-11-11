#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

#include "librecam/track/modes.hpp"

namespace librecam::track {

FeatureLocation locate_corner(const GrayImage& image, const Vec2& predicted,
                              const ModeOptions& options) {
  FeatureLocation out;
  out.position = predicted;
  if (options.half_width < 2 || options.half_height < 2) {
    return out;
  }
  const auto inside = [&](const Vec2& c) {
    return c.x() - options.half_width - 1 >= 0.0 && c.y() - options.half_height - 1 >= 0.0 &&
           c.x() + options.half_width + 1 <= image.width - 1.0 &&
           c.y() + options.half_height + 1 <= image.height - 1.0;
  };
  const double sigma_x = 0.5 * options.half_width;
  const double sigma_y = 0.5 * options.half_height;
  Vec2 centre = predicted;
  Eigen::Matrix2d tensor = Eigen::Matrix2d::Zero();
  double gradient_sum = 0.0;
  bool converged = false;
  // Along an edge through the apex q the gradient is perpendicular to (p - q), so q solves
  // sum w g g^T (p - q) = 0. The window follows the estimate until it stops moving.
  for (int iteration = 0; iteration < options.max_iterations && !converged; ++iteration) {
    if (!inside(centre)) {
      return out;
    }
    tensor.setZero();
    Vec2 rhs = Vec2::Zero();
    gradient_sum = 0.0;
    for (int j = -options.half_height; j <= options.half_height; ++j) {
      for (int i = -options.half_width; i <= options.half_width; ++i) {
        const double x = centre.x() + i;
        const double y = centre.y() + j;
        const Vec2 g(0.5 * (sample(image, x + 1.0, y) - sample(image, x - 1.0, y)),
                     0.5 * (sample(image, x, y + 1.0) - sample(image, x, y - 1.0)));
        const double w =
            std::exp(-0.5 * ((i * i) / (sigma_x * sigma_x) + (j * j) / (sigma_y * sigma_y)));
        const Eigen::Matrix2d gg = w * g * g.transpose();
        tensor += gg;
        rhs += gg * Vec2(i, j);
        gradient_sum += g.norm();
      }
    }
    if (std::abs(tensor.determinant()) < 1e-18) {
      return out;
    }
    const Vec2 step = tensor.ldlt().solve(rhs);
    if (!step.allFinite()) {
      return out;
    }
    centre += step;
    out.iterations = iteration + 1;
    converged = step.norm() < options.tolerance_px;
  }
  const bool in_search = std::abs(centre.x() - predicted.x()) <= options.search_half_width &&
                         std::abs(centre.y() - predicted.y()) <= options.search_half_height;
  if (!converged || !in_search || !inside(centre)) {
    return out;
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eigen(tensor);
  const double low = std::max(0.0, eigen.eigenvalues()(0));
  const double high = eigen.eigenvalues()(1);
  const double count = static_cast<double>(2 * options.half_width + 1) *
                       static_cast<double>(2 * options.half_height + 1);
  out.position = centre;
  out.score = high > 0.0 ? 2.0 * low / (low + high) : 0.0;
  out.found = gradient_sum / count >= options.min_contrast && out.score >= options.min_score;
  return out;
}

}  // namespace librecam::track
