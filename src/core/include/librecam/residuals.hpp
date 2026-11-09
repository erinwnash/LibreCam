#pragma once

#include <ceres/ceres.h>

#include "librecam/geometry.hpp"

namespace librecam {

/// Pixel reprojection residual of one observation, for the pinhole model.
///
/// Parameter blocks (all passed as raw doubles, Ceres convention):
///   0: camera rotation, Eigen quaternion layout [x, y, z, w] (camera_from_world)
///   1: camera translation [x, y, z] (camera_from_world)
///   2: world point [x, y, z]
///   3: intrinsics [fx, fy, cx, cy]
/// Residual (2): weight * (projected - observed), in pixels.
/// Evaluation fails (returns false) for points at or behind the camera plane.
class ReprojectionCost {
 public:
  static constexpr int kResidualDim = 2;
  static constexpr int kRotationDim = 4;
  static constexpr int kTranslationDim = 3;
  static constexpr int kPointDim = 3;
  static constexpr int kIntrinsicsDim = 4;

  ReprojectionCost(const Vec2& observed, double weight) : observed_(observed), weight_(weight) {}

  template <typename T>
  bool operator()(const T* rotation, const T* translation, const T* point, const T* intrinsics,
                  T* residual) const {
    const Eigen::Quaternion<T> q(rotation[3], rotation[0], rotation[1], rotation[2]);
    const Eigen::Matrix<T, 3, 1> x_world(point[0], point[1], point[2]);
    const Eigen::Matrix<T, 3, 1> t(translation[0], translation[1], translation[2]);
    const Eigen::Matrix<T, 3, 1> xc = q * x_world + t;
    if (xc.z() <= T(1e-9)) {
      return false;
    }
    const T u = intrinsics[0] * xc.x() / xc.z() + intrinsics[2];
    const T v = intrinsics[1] * xc.y() / xc.z() + intrinsics[3];
    residual[0] = T(weight_) * (u - T(observed_.x()));
    residual[1] = T(weight_) * (v - T(observed_.y()));
    return true;
  }

  /// Autodiff cost function owned by the caller / Ceres problem.
  static ceres::CostFunction* create(const Vec2& observed, double weight = 1.0) {
    return new ceres::AutoDiffCostFunction<ReprojectionCost, kResidualDim, kRotationDim,
                                           kTranslationDim, kPointDim, kIntrinsicsDim>(
        new ReprojectionCost(observed, weight));
  }

 private:
  Vec2 observed_;
  double weight_;
};

}  // namespace librecam
