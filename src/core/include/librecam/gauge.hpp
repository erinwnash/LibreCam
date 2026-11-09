#pragma once

#include <ceres/ceres.h>

#include <vector>

#include "librecam/geometry.hpp"

namespace librecam {

/// Camera pose in the raw layout Ceres optimises: rotation as an Eigen quaternion [x, y, z, w]
/// and translation, both for camera_from_world.
struct CameraParams {
  double q[4] = {0.0, 0.0, 0.0, 1.0};
  double t[3] = {0.0, 0.0, 0.0};
};

CameraParams to_params(const Sophus::SE3d& pose);
Sophus::SE3d to_pose(const CameraParams& params);

/// Bundle adjustment is invariant to a similarity of the world (7 degrees of freedom). A gauge
/// removes it by holding some parameters fixed.
enum class GaugeKind {
  /// Hold camera 0 completely (6 DoF) and one translation component of camera 1 (scale).
  kFixFirstCameraAndScale,
  /// Hold camera 0 only; use when the scale is pinned elsewhere (survey, known distance).
  kFixFirstCamera,
};

struct GaugeConfig {
  GaugeKind kind = GaugeKind::kFixFirstCameraAndScale;
};

/// Index (0..2) of the translation component of camera 1 to hold so scale cannot drift: the
/// component with the largest baseline from camera 0 expressed in camera 1 coordinates.
int scale_fix_index(const Sophus::SE3d& camera0, const Sophus::SE3d& camera1);

/// Apply the gauge to a Ceres problem whose camera parameter blocks are already added, with
/// rotation blocks carrying an EigenQuaternionManifold. `cameras` storage must outlive the problem.
void apply_gauge(ceres::Problem& problem, std::vector<CameraParams>& cameras,
                 const GaugeConfig& config);

}  // namespace librecam
