#include "librecam/passive_points.hpp"

#include <algorithm>
#include <cmath>
#include <map>

#include <Eigen/LU>

#include "librecam/geometry.hpp"

namespace librecam {

PassiveResult triangulate_passive(const Project& solved, const std::vector<Track>& passive,
                                  const PassiveOptions& options) {
  PassiveResult result;
  std::map<int, const Sophus::SE3d*> pose_of;
  for (const FramePose& p : solved.poses) {
    pose_of[p.frame] = &p.camera_from_world;
  }
  const Intrinsics k{solved.camera.fx, solved.camera.fy, solved.camera.cx, solved.camera.cy};
  for (const Track& track : passive) {
    // Sum over views of (I - d d^T) x = (I - d d^T) c: the point nearest all the viewing rays.
    Eigen::Matrix3d a = Eigen::Matrix3d::Zero();
    Vec3 b = Vec3::Zero();
    int views = 0;
    for (const Observation& o : track.observations) {
      const auto it = pose_of.find(o.frame);
      if (it == pose_of.end()) {
        continue;
      }
      const Sophus::SE3d& pose = *it->second;
      const Vec3 centre = pose.inverse().translation();
      const Vec3 direction = (pose.so3().inverse() * unproject(k, o.uv)).normalized();
      const Eigen::Matrix3d m = Eigen::Matrix3d::Identity() - direction * direction.transpose();
      a += m;
      b += m * centre;
      ++views;
    }
    if (views < options.min_views) {
      result.skipped.push_back({track.id, "seen from fewer than " + std::to_string(options.min_views) +
                                              " solved frames"});
      continue;
    }
    Eigen::FullPivLU<Eigen::Matrix3d> lu(a);
    lu.setThreshold(1e-9);
    if (!lu.isInvertible()) {
      result.skipped.push_back({track.id, "the viewing rays are parallel: no depth"});
      continue;
    }
    const Vec3 x = lu.solve(b);
    double sum = 0.0;
    int count = 0;
    bool in_front = true;
    for (const Observation& o : track.observations) {
      const auto it = pose_of.find(o.frame);
      if (it == pose_of.end()) {
        continue;
      }
      const auto px = project(Pose{*it->second}, k, x);
      if (!px) {
        in_front = false;
        break;
      }
      sum += (*px - o.uv).squaredNorm();
      ++count;
    }
    if (!in_front) {
      result.skipped.push_back({track.id, "the point lands behind a camera that sees it"});
      continue;
    }
    const double rms = std::sqrt(sum / std::max(1, count));
    if (rms > options.max_rms_px) {
      result.skipped.push_back({track.id, "reprojects with " + std::to_string(rms) + " px error"});
      continue;
    }
    result.points.push_back({track.id, x, rms, views});
  }
  return result;
}

}  // namespace librecam
