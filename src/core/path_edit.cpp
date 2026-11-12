#include "librecam/path_edit.hpp"

#include <ceres/ceres.h>

#include <cmath>

#include "librecam/residuals.hpp"
#include "librecam/solver.hpp"

namespace librecam {

namespace {

struct RotationCost {
  RotationCost(const Vec3& x, const Vec2& uv, const Intrinsics& k, const Vec3& centre)
      : x_(x), uv_(uv), k_(k), c_(centre) {}
  template <typename T>
  bool operator()(const T* q, T* r) const {
    const Eigen::Quaternion<T> rotation(q[3], q[0], q[1], q[2]);
    const Eigen::Matrix<T, 3, 1> xc = rotation * (x_.cast<T>() - c_.cast<T>());
    if (xc.z() <= T(1e-9)) {
      return false;
    }
    r[0] = T(k_.fx) * xc.x() / xc.z() + T(k_.cx) - T(uv_.x());
    r[1] = T(k_.fy) * xc.y() / xc.z() + T(k_.cy) - T(uv_.y());
    return true;
  }
  Vec3 x_;
  Vec2 uv_;
  Intrinsics k_;
  Vec3 c_;
};

struct PositionCost {
  PositionCost(const Vec3& x, const Vec2& uv, const Intrinsics& k, const Sophus::SO3d& rotation)
      : x_(x), uv_(uv), k_(k), q_(rotation.unit_quaternion()) {}
  template <typename T>
  bool operator()(const T* c, T* r) const {
    const Eigen::Matrix<T, 3, 1> xc =
        q_.cast<T>() * (x_.cast<T>() - Eigen::Matrix<T, 3, 1>(c[0], c[1], c[2]));
    if (xc.z() <= T(1e-9)) {
      return false;
    }
    r[0] = T(k_.fx) * xc.x() / xc.z() + T(k_.cx) - T(uv_.x());
    r[1] = T(k_.fy) * xc.y() / xc.z() + T(k_.cy) - T(uv_.y());
    return true;
  }
  Vec3 x_;
  Vec2 uv_;
  Intrinsics k_;
  Eigen::Quaterniond q_;
};

}  // namespace

PathEditor::PathEditor(const Project& solved) : base_(solved) {
  k_ = Intrinsics{solved.camera.fx, solved.camera.fy, solved.camera.cx, solved.camera.cy};
  for (const FramePose& p : solved.poses) {
    poses_[p.frame] = p.camera_from_world;
  }
  for (const PointEntry& p : solved.points) {
    points_[p.track_id] = p.position;
  }
  for (const Track& t : solved.tracks) {
    for (const Observation& o : t.observations) {
      by_frame_[o.frame].emplace_back(t.id, o.uv);
    }
  }
}

double PathEditor::deviation(int frame) const {
  const auto pose = poses_.find(frame);
  const auto observations = by_frame_.find(frame);
  if (pose == poses_.end() || observations == by_frame_.end()) {
    return 0.0;
  }
  double sum = 0.0;
  int used = 0;
  for (const auto& [track, uv] : observations->second) {
    const auto x = points_.find(track);
    if (x == points_.end()) {
      continue;
    }
    const auto projected = librecam::project(Pose{pose->second}, k_, x->second);
    sum += projected ? (*projected - uv).squaredNorm() : 1e8;
    ++used;
  }
  return used > 0 ? std::sqrt(sum / used) : 0.0;
}

std::optional<Sophus::SE3d> PathEditor::pose(int frame) const {
  const auto it = poses_.find(frame);
  if (it == poses_.end()) {
    return std::nullopt;
  }
  return it->second;
}

bool PathEditor::apply(int frame, const Sophus::SE3d& pose) {
  const auto it = poses_.find(frame);
  if (it == poses_.end()) {
    return false;
  }
  undo_.push_back(Change{frame, it->second, pose});
  redo_.clear();
  it->second = pose;
  return true;
}

bool PathEditor::edit_position(int frame, const Vec3& new_centre) {
  const auto p = pose(frame);
  return p && apply(frame, Sophus::SE3d(p->so3(), -(p->so3() * new_centre)));
}

bool PathEditor::edit_rotation(int frame, const Sophus::SO3d& camera_from_world) {
  const auto p = pose(frame);
  if (!p) {
    return false;
  }
  const Vec3 centre = p->inverse().translation();
  return apply(frame, Sophus::SE3d(camera_from_world, -(camera_from_world * centre)));
}

bool PathEditor::restore_rotation(int frame) {
  const auto p = pose(frame);
  const auto observations = by_frame_.find(frame);
  if (!p || observations == by_frame_.end()) {
    return false;
  }
  const Vec3 centre = p->inverse().translation();
  double q[4];
  const Eigen::Quaterniond start = p->so3().unit_quaternion();
  q[0] = start.x();
  q[1] = start.y();
  q[2] = start.z();
  q[3] = start.w();
  ceres::Problem problem;
  problem.AddParameterBlock(q, 4, new ceres::EigenQuaternionManifold);
  int added = 0;
  for (const auto& [track, uv] : observations->second) {
    const auto x = points_.find(track);
    if (x != points_.end()) {
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<RotationCost, 2, 4>(
                                   new RotationCost(x->second, uv, k_, centre)),
                               new ceres::HuberLoss(3.0), q);
      ++added;
    }
  }
  if (added < 2) {
    return false;
  }
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_QR;
  options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  const Sophus::SO3d rotation(Eigen::Quaterniond(q[3], q[0], q[1], q[2]).normalized());
  return apply(frame, Sophus::SE3d(rotation, -(rotation * centre)));
}

bool PathEditor::restore_position(int frame) {
  const auto p = pose(frame);
  const auto observations = by_frame_.find(frame);
  if (!p || observations == by_frame_.end()) {
    return false;
  }
  double c[3];
  const Vec3 start = p->inverse().translation();
  for (int i = 0; i < 3; ++i) {
    c[i] = start(i);
  }
  ceres::Problem problem;
  int added = 0;
  for (const auto& [track, uv] : observations->second) {
    const auto x = points_.find(track);
    if (x != points_.end()) {
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<PositionCost, 2, 3>(
                                   new PositionCost(x->second, uv, k_, p->so3())),
                               new ceres::HuberLoss(3.0), c);
      ++added;
    }
  }
  if (added < 2) {
    return false;
  }
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_QR;
  options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  return apply(frame, Sophus::SE3d(p->so3(), -(p->so3() * Vec3(c[0], c[1], c[2]))));
}

bool PathEditor::undo() {
  if (undo_.empty()) {
    return false;
  }
  const Change change = undo_.back();
  undo_.pop_back();
  poses_[change.frame] = change.before;
  redo_.push_back(change);
  return true;
}

bool PathEditor::redo() {
  if (redo_.empty()) {
    return false;
  }
  const Change change = redo_.back();
  redo_.pop_back();
  poses_[change.frame] = change.after;
  undo_.push_back(change);
  return true;
}

Project PathEditor::project() const {
  Project out = base_;
  for (FramePose& p : out.poses) {
    p.camera_from_world = poses_.at(p.frame);
  }
  return out;
}

}  // namespace librecam
