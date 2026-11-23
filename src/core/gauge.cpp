#include "librecam/gauge.hpp"

#include <cmath>

namespace librecam {

CameraParams to_params(const Sophus::SE3d& pose) {
  CameraParams p;
  const Eigen::Quaterniond q = pose.unit_quaternion();
  p.q[0] = q.x();
  p.q[1] = q.y();
  p.q[2] = q.z();
  p.q[3] = q.w();
  const Vec3& t = pose.translation();
  p.t[0] = t.x();
  p.t[1] = t.y();
  p.t[2] = t.z();
  return p;
}

Sophus::SE3d to_pose(const CameraParams& p) {
  const Eigen::Quaterniond q(p.q[3], p.q[0], p.q[1], p.q[2]);
  return Sophus::SE3d(q.normalized(), Vec3(p.t[0], p.t[1], p.t[2]));
}

int scale_fix_index(const Sophus::SE3d& camera0, const Sophus::SE3d& camera1) {
  // World scaling about camera 0 changes camera 1 translation by (s - 1) times the baseline
  // expressed in camera 1 coordinates: t1 + R1 * c0 = R1 * (c0 - c1).
  const Vec3 c0 = camera0.inverse().translation();
  const Vec3 baseline_cam1 = camera1.translation() + camera1.so3() * c0;
  int best = 0;
  for (int k = 1; k < 3; ++k) {
    if (std::abs(baseline_cam1[k]) > std::abs(baseline_cam1[best])) {
      best = k;
    }
  }
  return best;
}

int scale_fix_camera(const std::vector<CameraParams>& cameras) {
  if (cameras.size() < 2) {
    return 0;
  }
  const Vec3 c0 = to_pose(cameras[0]).inverse().translation();
  int best = 1;
  double best_distance = -1.0;
  for (std::size_t i = 1; i < cameras.size(); ++i) {
    const double d = (to_pose(cameras[i]).inverse().translation() - c0).norm();
    if (d > best_distance) {
      best_distance = d;
      best = static_cast<int>(i);
    }
  }
  return best;
}

void apply_gauge(ceres::Problem& problem, std::vector<CameraParams>& cameras,
                 const GaugeConfig& config) {
  if (cameras.empty() || config.kind == GaugeKind::kNone) {
    return;
  }
  // A camera left with no observations (all of them could not be evaluated) is not in the problem: only blocks that
  // are there are held, or Ceres stops the program.
  if (problem.HasParameterBlock(cameras[0].q)) {
    problem.SetParameterBlockConstant(cameras[0].q);
  }
  if (problem.HasParameterBlock(cameras[0].t)) {
    problem.SetParameterBlockConstant(cameras[0].t);
  }
  if (config.kind == GaugeKind::kFixFirstCameraAndScale && cameras.size() >= 2) {
    const auto far_index = static_cast<std::size_t>(scale_fix_camera(cameras));
    const int k = scale_fix_index(to_pose(cameras[0]), to_pose(cameras[far_index]));
    if (problem.HasParameterBlock(cameras[far_index].t)) {
      problem.SetManifold(cameras[far_index].t, new ceres::SubsetManifold(3, {k}));
    }
  }
}

}  // namespace librecam
