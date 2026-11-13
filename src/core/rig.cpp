#include "librecam/rig.hpp"

#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <utility>

namespace librecam {

namespace {

using Pose6 = std::array<double, 6>;  // angle-axis, translation: camera_from_world

constexpr double kScaleWeightPerLength = 1e6;
constexpr int kPoseSize = 6;

Pose6 to_pose6(const Sophus::SE3d& pose) {
  const Eigen::AngleAxisd aa(pose.unit_quaternion());
  const Vec3 r = aa.angle() * aa.axis();
  return {
      r.x(), r.y(), r.z(), pose.translation().x(), pose.translation().y(), pose.translation().z()};
}

Sophus::SE3d from_pose6(const Pose6& p) {
  const Vec3 r(p[0], p[1], p[2]);
  const double angle = r.norm();
  const Eigen::Quaterniond q = angle < 1e-15
                                   ? Eigen::Quaterniond::Identity()
                                   : Eigen::Quaterniond(Eigen::AngleAxisd(angle, r / angle));
  return {q, Vec3(p[3], p[4], p[5])};
}

template <typename T>
using Mat3 = Eigen::Matrix<T, 3, 3>;
template <typename T>
using Vec3T = Eigen::Matrix<T, 3, 1>;

template <typename T>
Mat3<T> rotation_of(const T* p) {
  Mat3<T> r;
  ceres::AngleAxisToRotationMatrix(p, r.data());
  return r;
}

template <typename T>
Vec3T<T> centre_of(const Mat3<T>& r, const T* p) {
  return -(r.transpose() * Vec3T<T>(p[3], p[4], p[5]));
}

/// Reprojection of one point seen by one camera of the rig at its frame.
struct RigReprojection {
  RigReprojection(Vec2 uv, double frame, double time_i, double time_j)
      : uv_(std::move(uv)), frame_(frame), time_i_(time_i), time_j_(time_j) {}

  template <typename T>
  bool operator()(const T* pose_i, const T* pose_j, const T* cam, const T* k, const T* sync,
                  const T* point, T* residual) const {
    const T alpha = (T(frame_) + sync[0] - T(time_i_)) / T(time_j_ - time_i_);
    const Mat3<T> ri = rotation_of(pose_i);
    const Mat3<T> rj = rotation_of(pose_j);
    // Rotation along the geodesic, position linearly.
    const Mat3<T> rel = ri.transpose() * rj;
    std::array<T, 3> axis_angle;
    ceres::RotationMatrixToAngleAxis(rel.data(), axis_angle.data());
    const std::array<T, 3> scaled = {alpha * axis_angle[0], alpha * axis_angle[1],
                                     alpha * axis_angle[2]};
    Mat3<T> step;
    ceres::AngleAxisToRotationMatrix(scaled.data(), step.data());
    const Mat3<T> rig_r = ri * step;
    const Vec3T<T> centre = (T(1) - alpha) * centre_of(ri, pose_i) + alpha * centre_of(rj, pose_j);
    const Vec3T<T> rig_t = -(rig_r * centre);

    const Mat3<T> cam_r = rotation_of(cam);
    const Vec3T<T> x = cam_r * (rig_r * Vec3T<T>(point[0], point[1], point[2]) + rig_t) +
                       Vec3T<T>(cam[3], cam[4], cam[5]);
    if (x.z() <= T(1e-9)) {
      residual[0] = residual[1] = T(1e3);  // behind the camera: a large, finite penalty
      return true;
    }
    residual[0] = k[0] * x.x() / x.z() + k[2] - T(uv_.x());
    residual[1] = k[1] * x.y() / x.z() + k[3] - T(uv_.y());
    return true;
  }

 private:
  Vec2 uv_;
  double frame_;
  double time_i_;
  double time_j_;
};

/// The distance between the first and the last rig positions equals `length`.
struct ScaleResidual {
  explicit ScaleResidual(double length) : length_(length) {}

  template <typename T>
  bool operator()(const T* first, const T* last, T* residual) const {
    const Vec3T<T> c0 = centre_of(rotation_of(first), first);
    const Vec3T<T> c1 = centre_of(rotation_of(last), last);
    const T d = (c1 - c0).norm();
    residual[0] = (d - T(length_)) * T(kScaleWeightPerLength);
    return true;
  }

 private:
  double length_;
};

Status validate(const RigProblem& p) {
  const auto fail = [](const std::string& m) { return Status(Error{m}); };
  if (p.cameras.empty()) {
    return fail("The rig needs at least one camera.");
  }
  if (p.lenses.empty()) {
    return fail("The rig needs at least one lens.");
  }
  for (const RigLens& l : p.lenses) {
    const Intrinsics& k = l.intrinsics;
    if (!(k.fx > 0.0) || !(k.fy > 0.0) || !std::isfinite(k.cx) || !std::isfinite(k.cy)) {
      return fail("Every lens needs positive focal lengths in its intrinsics.");
    }
  }
  for (const RigCameraSpec& c : p.cameras) {
    if (c.lens < 0 || static_cast<std::size_t>(c.lens) >= p.lenses.size()) {
      return fail("Camera '" + c.name + "' names a lens that does not exist.");
    }
  }
  const RigCameraSpec& ref = p.cameras.front();
  if ((ref.camera_from_rig.matrix() - Sophus::SE3d().matrix()).norm() > 1e-12) {
    return fail("The reference camera (the first) must have an identity transform to the rig.");
  }
  if (ref.solve_sync || ref.sync_offset != 0.0) {
    return fail("The reference camera defines the rig time: its sync offset is 0 and fixed.");
  }
  if (p.times.size() < 2) {
    return fail("The rig path needs at least two times.");
  }
  for (std::size_t i = 1; i < p.times.size(); ++i) {
    if (p.times[i] <= p.times[i - 1]) {
      return fail("The times must be strictly ascending.");
    }
  }
  if (p.rig_from_world.size() != p.times.size()) {
    return fail("There must be one initial pose per time.");
  }
  if (!(p.scale_length >= 0.0) || !std::isfinite(p.scale_length)) {
    return fail("The scale length must be 0 (hold the initial distance) or positive.");
  }
  if (p.observations.empty()) {
    return fail("The rig has no observations.");
  }
  for (const RigObservation& o : p.observations) {
    if (o.camera < 0 || static_cast<std::size_t>(o.camera) >= p.cameras.size()) {
      return fail("An observation names a camera that does not exist.");
    }
    if (o.point < 0 || static_cast<std::size_t>(o.point) >= p.points.size()) {
      return fail("An observation names a point that does not exist.");
    }
    if (!o.uv.allFinite()) {
      return fail("An observation is not finite.");
    }
  }
  return ok_status();
}

}  // namespace

double RigSolution::baseline(int camera) const {
  return camera_from_rig.at(static_cast<std::size_t>(camera)).translation().norm();
}

Result<RigSolution> solve_rig(const RigProblem& problem, const RigOptions& options) {
  if (const Status s = validate(problem); !s.ok()) {
    return Error{s.error().message};
  }
  const std::size_t n_times = problem.times.size();
  std::vector<Pose6> rig;
  rig.reserve(n_times);
  for (const Sophus::SE3d& p : problem.rig_from_world) {
    rig.push_back(to_pose6(p));
  }
  std::vector<Pose6> relative;
  std::vector<double> sync;
  for (const RigCameraSpec& c : problem.cameras) {
    relative.push_back(to_pose6(c.camera_from_rig));
    sync.push_back(c.sync_offset);
  }
  std::vector<std::array<double, 4>> lenses;
  lenses.reserve(problem.lenses.size());
  for (const RigLens& l : problem.lenses) {
    lenses.push_back({l.intrinsics.fx, l.intrinsics.fy, l.intrinsics.cx, l.intrinsics.cy});
  }
  std::vector<Vec3> points = problem.points;

  ceres::Problem ceres_problem;
  const auto segment_of = [&](double tau) {
    const auto it = std::ranges::upper_bound(problem.times, static_cast<int>(std::floor(tau)));
    const auto idx = static_cast<std::size_t>(it - problem.times.begin());
    return std::clamp<std::size_t>(idx == 0 ? 0 : idx - 1, 0, n_times - 2);
  };
  std::vector<ceres::ResidualBlockId> observation_blocks;
  for (const RigObservation& o : problem.observations) {
    const RigCameraSpec& cam = problem.cameras[static_cast<std::size_t>(o.camera)];
    const std::size_t i = segment_of(o.frame + cam.sync_offset);
    auto* cost = new ceres::AutoDiffCostFunction<RigReprojection, 2, kPoseSize, kPoseSize,
                                                 kPoseSize, 4, 1, 3>(
        new RigReprojection(o.uv, o.frame, problem.times[i], problem.times[i + 1]));
    observation_blocks.push_back(
        ceres_problem.AddResidualBlock(cost, nullptr, rig[i].data(), rig[i + 1].data(),
                                       relative[static_cast<std::size_t>(o.camera)].data(),
                                       lenses[static_cast<std::size_t>(cam.lens)].data(),
                                       &sync[static_cast<std::size_t>(o.camera)],
                                       points[static_cast<std::size_t>(o.point)].data()));
  }

  // Scale: the first and last rig positions stay the given distance apart. The longest stretch of
  // the path pins the scale best; a short one would pass the noise of its ends on to the world.
  double scale = problem.scale_length;
  if (scale == 0.0) {
    const Vec3 c0 = problem.rig_from_world[0].inverse().translation();
    const Vec3 c1 = problem.rig_from_world.back().inverse().translation();
    scale = (c1 - c0).norm();
  }
  if (scale > 0.0 && ceres_problem.HasParameterBlock(rig[0].data()) &&
      ceres_problem.HasParameterBlock(rig.back().data())) {
    ceres_problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<ScaleResidual, 1, kPoseSize, kPoseSize>(
            new ScaleResidual(scale)),
        nullptr, rig[0].data(), rig.back().data());
  }

  // What is held. The first pose is the world's origin.
  if (ceres_problem.HasParameterBlock(rig[0].data())) {
    ceres_problem.SetParameterBlockConstant(rig[0].data());
  }
  for (std::size_t c = 0; c < problem.cameras.size(); ++c) {
    const RigCameraSpec& spec = problem.cameras[c];
    if (ceres_problem.HasParameterBlock(relative[c].data()) && (c == 0 || spec.fix_relative)) {
      ceres_problem.SetParameterBlockConstant(relative[c].data());
    }
    if (ceres_problem.HasParameterBlock(&sync[c]) && (c == 0 || !spec.solve_sync)) {
      ceres_problem.SetParameterBlockConstant(&sync[c]);
    }
  }
  for (std::size_t l = 0; l < lenses.size(); ++l) {
    if (ceres_problem.HasParameterBlock(lenses[l].data()) && !problem.lenses[l].solve) {
      ceres_problem.SetParameterBlockConstant(lenses[l].data());
    }
  }

  ceres::Solver::Options solver_options;
  solver_options.linear_solver_type = ceres::SPARSE_SCHUR;
  solver_options.max_num_iterations = options.max_iterations;
  solver_options.num_threads = options.num_threads;
  solver_options.function_tolerance = 1e-12;
  solver_options.gradient_tolerance = 1e-14;
  solver_options.parameter_tolerance = 1e-12;
  ceres::Solver::Summary summary;
  ceres::Solve(solver_options, &ceres_problem, &summary);
  if (!summary.IsSolutionUsable()) {
    return Error{"The rig solve failed: " + summary.message};
  }

  RigSolution out;
  for (const Pose6& p : rig) {
    out.rig_from_world.push_back(from_pose6(p));
  }
  out.points = points;
  for (const Pose6& p : relative) {
    out.camera_from_rig.push_back(from_pose6(p));
  }
  out.sync_offsets = sync;
  for (const auto& k : lenses) {
    out.lenses.push_back(Intrinsics{.fx = k[0], .fy = k[1], .cx = k[2], .cy = k[3]});
  }
  out.iterations = static_cast<int>(summary.iterations.size());
  out.converged = summary.termination_type == ceres::CONVERGENCE;

  double sum_sq = 0.0;
  for (const ceres::ResidualBlockId id : observation_blocks) {
    double cost = 0.0;
    std::vector<double> residuals(2);
    ceres_problem.EvaluateResidualBlock(id, false, &cost, residuals.data(), nullptr);
    sum_sq += residuals[0] * residuals[0] + residuals[1] * residuals[1];
  }
  out.rms_px = std::sqrt(sum_sq / (2.0 * static_cast<double>(observation_blocks.size())));
  return out;
}

}  // namespace librecam
