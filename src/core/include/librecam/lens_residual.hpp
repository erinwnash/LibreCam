#pragma once

#include <ceres/ceres.h>

#include <memory>

#include "librecam/geometry.hpp"
#include "librecam/lens_model.hpp"

namespace librecam {

/// Pixel reprojection residual of one observation through a lens model.
///
/// LensModel::distort is virtual and works on doubles, so this cost function uses the models'
/// analytic Jacobians instead of autodiff. Parameter blocks:
///   0: camera rotation, Eigen quaternion [x, y, z, w] (camera_from_world)
///   1: camera translation [x, y, z] (camera_from_world)
///   2: world point [x, y, z]
///   3: intrinsics [fx, fy, cx, cy]
///   4: lens parameters (model->parameter_count() of them)
/// Residual (2): weight * (K * distort(xc.xy / xc.z) - observed), in pixels. Evaluation fails for
/// points at or behind the camera plane and for points outside the lens validity domain.
class LensReprojectionCost final : public ceres::CostFunction {
 public:
  static constexpr int kMaxLensParameters = 32;

  LensReprojectionCost(std::shared_ptr<const LensModel> model, Vec2 observed, double weight);

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override;

  static ceres::CostFunction* create(std::shared_ptr<const LensModel> model, const Vec2& observed,
                                     double weight = 1.0) {
    return new LensReprojectionCost(std::move(model), observed, weight);
  }

 private:
  std::shared_ptr<const LensModel> model_;
  Vec2 observed_;
  double weight_;
};

/// Gaussian prior on one element of a lens parameter block of `block_size` entries.
class LensPriorCost final : public ceres::CostFunction {
 public:
  LensPriorCost(int block_size, int index, double value, double sigma);

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override;

  static ceres::CostFunction* create(int block_size, int index, double value, double sigma) {
    return new LensPriorCost(block_size, index, value, sigma);
  }

 private:
  int block_size_;
  int index_;
  double value_;
  double inv_sigma_;
};

}  // namespace librecam
