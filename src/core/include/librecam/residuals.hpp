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

/// Rolling-shutter reprojection residual. Each image row is exposed `readout * row / height` frame
/// periods after the top row, so the camera pose that saw an observation lies between this frame's
/// pose and its neighbour's (before this frame's for the last frame, extrapolated). Poses are
/// interpolated linearly in camera centre and along the geodesic in rotation.
///
/// Parameter blocks: 0 q, 1 t of this camera; 2 q, 3 t of the neighbour; 4 world point;
/// 5 intrinsics [fx, fy, cx, cy]; 6 readout [1], in frame periods for the full image height.
/// `frame_gap` is neighbour frame minus this frame (signed, non-zero).
class RollingShutterReprojectionCost {
 public:
  RollingShutterReprojectionCost(const Vec2& observed, double weight, double row_fraction,
                                 double frame_gap)
      : observed_(observed), weight_(weight), row_(row_fraction), gap_(frame_gap) {}

  template <typename T>
  bool operator()(const T* qa, const T* ta, const T* qb, const T* tb, const T* point,
                  const T* intrinsics, const T* readout, T* residual) const {
    const Eigen::Quaternion<T> a(qa[3], qa[0], qa[1], qa[2]);
    const Eigen::Quaternion<T> b(qb[3], qb[0], qb[1], qb[2]);
    const Eigen::Matrix<T, 3, 1> centre_a =
        -(a.conjugate() * Eigen::Matrix<T, 3, 1>(ta[0], ta[1], ta[2]));
    const Eigen::Matrix<T, 3, 1> centre_b =
        -(b.conjugate() * Eigen::Matrix<T, 3, 1>(tb[0], tb[1], tb[2]));
    const T time = readout[0] * T(row_) / T(gap_);  // Fraction of the way to the neighbour.
    Eigen::Quaternion<T> delta = a.conjugate() * b;
    if (delta.w() < T(0.0)) {
      delta.coeffs() = -delta.coeffs();
    }
    const Eigen::Matrix<T, 3, 1> v = delta.vec();
    const T sin_half = ceres::sqrt(v.squaredNorm() + T(1e-24));
    const T angle = T(2.0) * ceres::atan2(sin_half, delta.w());
    const Eigen::Matrix<T, 3, 1> axis_angle = (angle / sin_half) * v * time;
    const T half = ceres::sqrt(axis_angle.squaredNorm() + T(1e-24));
    Eigen::Quaternion<T> step;
    step.w() = ceres::cos(half / T(2.0));
    step.vec() = (ceres::sin(half / T(2.0)) / half) * axis_angle;
    const Eigen::Quaternion<T> q = a * step;
    const Eigen::Matrix<T, 3, 1> centre = centre_a + time * (centre_b - centre_a);
    const Eigen::Matrix<T, 3, 1> x(point[0], point[1], point[2]);
    const Eigen::Matrix<T, 3, 1> xc = q * (x - centre);
    if (xc.z() <= T(1e-9)) {
      return false;
    }
    residual[0] = T(weight_) * (intrinsics[0] * xc.x() / xc.z() + intrinsics[2] - T(observed_.x()));
    residual[1] = T(weight_) * (intrinsics[1] * xc.y() / xc.z() + intrinsics[3] - T(observed_.y()));
    return true;
  }

  static ceres::CostFunction* create(const Vec2& observed, double weight, double row_fraction,
                                     double frame_gap) {
    return new ceres::AutoDiffCostFunction<RollingShutterReprojectionCost, 2, 4, 3, 4, 3, 3, 4, 1>(
        new RollingShutterReprojectionCost(observed, weight, row_fraction, frame_gap));
  }

 private:
  Vec2 observed_;
  double weight_;
  double row_;
  double gap_;
};

}  // namespace librecam
