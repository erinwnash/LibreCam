#include "librecam/rigid_object.hpp"

#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <set>

#include "librecam/geometry.hpp"
#include "librecam/metrics.hpp"
#include "librecam/residuals.hpp"

namespace librecam {

namespace {

constexpr double kRobustSigma = 1.4826;  // standard deviation from the median absolute deviation, for a normal

struct Obs {
  int track = 0;
  Vec2 uv = Vec2::Zero();
};

using FrameObs = std::map<int, std::vector<Obs>>;

FrameObs gather(const Project& project, const std::vector<int>& tracks) {
  const std::set<int> wanted(tracks.begin(), tracks.end());
  FrameObs out;
  for (const Track& t : project.tracks) {
    if (!wanted.contains(t.id) || !(t.weight > 0.0)) {
      continue;
    }
    for (const Observation& o : t.observations) {
      if (o.uv.allFinite()) {
        out[o.frame].push_back(Obs{.track = t.id, .uv = o.uv});
      }
    }
  }
  return out;
}

std::map<int, Sophus::SE3d> camera_poses(const Project& project) {
  std::map<int, Sophus::SE3d> out;
  for (const FramePose& p : project.poses) {
    out[p.frame] = p.camera_from_world;
  }
  return out;
}

std::optional<Vec2> project_point(const CameraDef& k, const Sophus::SE3d& camera_from_object, const Vec3& point) {
  const Vec3 c = camera_from_object * point;
  if (!(c.z() > 1e-9)) {
    return std::nullopt;
  }
  return Vec2(k.fx * c.x() / c.z() + k.cx, k.fy * c.y() / c.z() + k.cy);
}

/// A frame's pose from the object points it sees: RANSAC PnP, then a refinement on the inliers. Nothing when too few
/// agree.
std::optional<Sophus::SE3d> place_by_pnp(const std::vector<Obs>& obs, const std::map<int, Vec3>& points,
                                         const CameraDef& k, const RigidObjectOptions& options) {
  std::vector<cv::Point3d> object;
  std::vector<cv::Point2d> image;
  for (const Obs& o : obs) {
    const auto p = points.find(o.track);
    if (p != points.end()) {
      object.emplace_back(p->second.x(), p->second.y(), p->second.z());
      image.emplace_back(o.uv.x(), o.uv.y());
    }
  }
  const int need = std::max(4, options.min_points_per_frame);
  if (static_cast<int>(object.size()) < need) {
    return std::nullopt;
  }
  const cv::Mat camera = (cv::Mat_<double>(3, 3) << k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1);
  cv::Mat rvec;
  cv::Mat tvec;
  std::vector<int> inliers;
  // EPnP wants a few more than the minimum; with only four or five points the P3P-based solver is the better guess.
  const int method = object.size() >= 6 ? cv::SOLVEPNP_EPNP : cv::SOLVEPNP_AP3P;
  bool ok = false;
  try {
    ok = cv::solvePnPRansac(object, image, camera, cv::noArray(), rvec, tvec, false, 500,
                            static_cast<float>(options.ransac_threshold_px), 0.999, inliers, method);
  } catch (const cv::Exception&) {
    ok = false;
  }
  if (!ok || static_cast<int>(inliers.size()) < need) {
    return std::nullopt;
  }
  std::vector<cv::Point3d> object_in;
  std::vector<cv::Point2d> image_in;
  for (const int i : inliers) {
    object_in.push_back(object[static_cast<std::size_t>(i)]);
    image_in.push_back(image[static_cast<std::size_t>(i)]);
  }
  try {
    cv::solvePnPRefineLM(object_in, image_in, camera, cv::noArray(), rvec, tvec);
  } catch (const cv::Exception&) {
    return std::nullopt;
  }
  cv::Mat rotation;
  cv::Rodrigues(rvec, rotation);
  Eigen::Matrix3d r;
  for (int a = 0; a < 3; ++a) {
    for (int b = 0; b < 3; ++b) {
      r(a, b) = rotation.at<double>(a, b);
    }
  }
  const Sophus::SE3d pose(rotation_from_matrix(r), Vec3(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)));
  // In front of the camera, on average: PnP can return the mirror solution on a nearly flat set.
  int in_front = 0;
  for (const cv::Point3d& p : object_in) {
    in_front += (pose * Vec3(p.x, p.y, p.z)).z() > 0.0 ? 1 : 0;
  }
  if (2 * in_front <= static_cast<int>(object_in.size())) {
    return std::nullopt;
  }
  return pose;
}

/// Linear triangulation (DLT) of one track from the views given. Nothing when the solution is at infinity.
std::optional<Vec3> triangulate_dlt(const std::vector<std::pair<Sophus::SE3d, Vec2>>& views, const CameraDef& k) {
  Eigen::MatrixXd a(2 * views.size(), 4);
  for (std::size_t i = 0; i < views.size(); ++i) {
    const Eigen::Matrix<double, 3, 4> rt = views[i].first.matrix3x4();
    const double x = (views[i].second.x() - k.cx) / k.fx;
    const double y = (views[i].second.y() - k.cy) / k.fy;
    a.row(static_cast<Eigen::Index>(2 * i)) = x * rt.row(2) - rt.row(0);
    a.row(static_cast<Eigen::Index>(2 * i + 1)) = y * rt.row(2) - rt.row(1);
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(a, Eigen::ComputeFullV);
  const Eigen::Vector4d h = svd.matrixV().col(3);
  if (std::abs(h[3]) < 1e-12) {
    return std::nullopt;
  }
  return Vec3(h.head<3>() / h[3]);
}

/// The views a point lands within `max_px` of (in front of the camera).
std::vector<std::size_t> agreeing_views(const std::vector<std::pair<Sophus::SE3d, Vec2>>& views, const CameraDef& k,
                                        const Vec3& p, double max_px) {
  std::vector<std::size_t> out;
  for (std::size_t i = 0; i < views.size(); ++i) {
    const auto proj = project_point(k, views[i].first, p);
    if (proj && (*proj - views[i].second).norm() <= max_px) {
      out.push_back(i);
    }
  }
  return out;
}

/// Robust triangulation of one track from the frames it is seen in: the point of the pair of views most others agree
/// with, refitted on those, so a stretch where the tracker slid off does not pull the point away (the stretch is then
/// set aside by the fit and proposed for a gate). Then a check that it lands in front of every camera, within
/// `max_px` of most observations, and is seen from directions that differ.
std::optional<Vec3> triangulate(const std::vector<std::pair<Sophus::SE3d, Vec2>>& views, const CameraDef& k,
                                double max_px) {
  if (views.size() < 2) {
    return std::nullopt;
  }
  // Every pair when there are few views, otherwise pairs at a spread of separations (deterministic).
  const std::size_t n = views.size();
  const std::size_t step = n <= 24 ? 1 : (n + 23) / 24;
  std::vector<std::size_t> best;
  for (std::size_t i = 0; i < n; i += step) {
    for (std::size_t j = i + 1; j < n; j += step) {
      const auto p = triangulate_dlt({views[i], views[j]}, k);
      if (!p) {
        continue;
      }
      auto agree = agreeing_views(views, k, *p, max_px);
      if (agree.size() > best.size()) {
        best = std::move(agree);
      }
    }
  }
  std::optional<Vec3> fitted;
  if (best.size() >= 2) {
    std::vector<std::pair<Sophus::SE3d, Vec2>> kept;
    kept.reserve(best.size());
    for (const std::size_t i : best) {
      kept.push_back(views[i]);
    }
    fitted = triangulate_dlt(kept, k);
  }
  if (!fitted) {
    fitted = triangulate_dlt(views, k);
  }
  if (!fitted) {
    return std::nullopt;
  }
  const Vec3 p = *fitted;
  // The views must see it from directions that differ, or the depth is a guess.
  Vec3 first_ray = Vec3::Zero();
  double widest = 0.0;
  int good = 0;
  for (const auto& [pose, uv] : views) {
    const auto proj = project_point(k, pose, p);
    if (!proj) {
      return std::nullopt;
    }
    good += (*proj - uv).norm() <= max_px ? 1 : 0;
    const Vec3 ray = (p - pose.inverse().translation()).normalized();
    if (first_ray.isZero()) {
      first_ray = ray;
    } else {
      widest = std::max(widest, std::acos(std::clamp(first_ray.dot(ray), -1.0, 1.0)));
    }
  }
  constexpr double kMinAngle = 0.5 * 3.14159265358979323846 / 180.0;  // half a degree
  if (widest < kMinAngle || 2 * good < static_cast<int>(views.size())) {
    return std::nullopt;
  }
  return p;
}

/// Points for the object's tracks that have none yet, from the frames already placed.
void triangulate_missing(const FrameObs& obs, const CameraDef& k, RigidObjectState& state, double max_px,
                         const std::set<std::pair<int, int>>& excluded) {
  std::map<int, std::vector<std::pair<Sophus::SE3d, Vec2>>> views;
  for (const auto& [frame, list] : obs) {
    const auto pose = state.camera_from_object.find(frame);
    if (pose == state.camera_from_object.end()) {
      continue;
    }
    for (const Obs& o : list) {
      if (!state.points.contains(o.track) && !excluded.contains({o.track, frame})) {
        views[o.track].emplace_back(pose->second, o.uv);
      }
    }
  }
  for (const auto& [track, v] : views) {
    if (const auto p = triangulate(v, k, max_px)) {
      state.points[track] = *p;
    }
  }
}

/// Second difference of the object's motion in the world over three consecutive frames: the change of its velocity,
/// in position and in rotation.
struct SmoothnessCost {
  SmoothnessCost(const std::array<Sophus::SE3d, 3>& world_from_camera, double weight)
      : world_from_camera_(world_from_camera), weight_(weight) {}

  template <typename T>
  bool operator()(const T* q0, const T* t0, const T* q1, const T* t1, const T* q2, const T* t2, T* residual) const {
    const std::array<const T*, 3> qs = {q0, q1, q2};
    const std::array<const T*, 3> ts = {t0, t1, t2};
    std::array<Eigen::Quaternion<T>, 3> rot;
    std::array<Eigen::Matrix<T, 3, 1>, 3> pos;
    for (std::size_t i = 0; i < 3; ++i) {
      const Eigen::Quaternion<T> q(qs[i][3], qs[i][0], qs[i][1], qs[i][2]);
      const Eigen::Matrix<T, 3, 1> t(ts[i][0], ts[i][1], ts[i][2]);
      const Eigen::Quaternion<T> wc = world_from_camera_[i].unit_quaternion().template cast<T>();
      const Eigen::Matrix<T, 3, 1> wt = world_from_camera_[i].translation().template cast<T>();
      rot[i] = wc * q;
      pos[i] = wc * t + wt;
    }
    const Eigen::Matrix<T, 3, 1> dp = pos[0] - T(2) * pos[1] + pos[2];
    const auto step = [](const Eigen::Quaternion<T>& a, const Eigen::Quaternion<T>& b) {
      const Eigen::Quaternion<T> rel = a.conjugate() * b;
      const T wxyz[4] = {rel.w(), rel.x(), rel.y(), rel.z()};
      Eigen::Matrix<T, 3, 1> aa;
      ceres::QuaternionToAngleAxis(wxyz, aa.data());
      return aa;
    };
    const Eigen::Matrix<T, 3, 1> dr = step(rot[1], rot[2]) - step(rot[0], rot[1]);
    for (int i = 0; i < 3; ++i) {
      residual[i] = T(weight_) * dp[i];
      residual[3 + i] = T(weight_) * dr[i];
    }
    return true;
  }

 private:
  std::array<Sophus::SE3d, 3> world_from_camera_;
  double weight_;
};

/// Holds the distance between two points near its current value: fixes the object's scale when nothing else does.
struct DistanceCost {
  DistanceCost(double distance, double weight) : distance_(distance), weight_(weight) {}
  template <typename T>
  bool operator()(const T* a, const T* b, T* residual) const {
    const Eigen::Matrix<T, 3, 1> d(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    residual[0] = T(weight_) * (d.norm() - T(distance_));
    return true;
  }

 private:
  double distance_;
  double weight_;
};

struct PoseBlock {
  std::array<double, 4> q{};  // x y z w
  std::array<double, 3> t{};
};

PoseBlock to_block(const Sophus::SE3d& pose) {
  PoseBlock b;
  const Eigen::Quaterniond q = pose.unit_quaternion();
  b.q = {q.x(), q.y(), q.z(), q.w()};
  b.t = {pose.translation().x(), pose.translation().y(), pose.translation().z()};
  return b;
}

Sophus::SE3d from_block(const PoseBlock& b) {
  Eigen::Quaterniond q(b.q[3], b.q[0], b.q[1], b.q[2]);
  q.normalize();
  return {q, Vec3(b.t[0], b.t[1], b.t[2])};
}

/// One robust bundle adjustment of the object's poses and points, the camera held.
void adjust(const FrameObs& obs, const Project& project, const std::map<int, Sophus::SE3d>& camera_from_world,
            RigidObjectState& state, const RigidObjectOptions& options,
            const std::set<std::pair<int, int>>& excluded, bool scale_fixed) {
  std::map<int, PoseBlock> poses;
  for (const auto& [frame, pose] : state.camera_from_object) {
    poses[frame] = to_block(pose);
  }
  std::map<int, std::array<double, 3>> points;
  for (const auto& [track, p] : state.points) {
    points[track] = {p.x(), p.y(), p.z()};
  }
  std::array<double, 4> intrinsics = {project.camera.fx, project.camera.fy, project.camera.cx, project.camera.cy};

  ceres::Problem problem;
  std::map<int, int> seen_per_track;
  for (const auto& [frame, list] : obs) {
    const auto pose = poses.find(frame);
    if (pose == poses.end()) {
      continue;
    }
    for (const Obs& o : list) {
      const auto point = points.find(o.track);
      if (point == points.end() || excluded.contains({o.track, frame})) {
        continue;
      }
      problem.AddResidualBlock(ReprojectionCost::create(o.uv), make_loss(options.loss), pose->second.q.data(),
                               pose->second.t.data(), point->second.data(), intrinsics.data());
      ++seen_per_track[o.track];
    }
  }
  if (problem.NumResidualBlocks() == 0) {
    return;
  }
  problem.SetParameterBlockConstant(intrinsics.data());
  for (auto& [frame, b] : poses) {
    if (problem.HasParameterBlock(b.q.data())) {
      problem.SetManifold(b.q.data(), new ceres::EigenQuaternionManifold);
    }
  }
  bool any_point_free = false;
  for (auto& [track, p] : points) {
    if (!problem.HasParameterBlock(p.data())) {
      continue;
    }
    const bool known = options.known_points.contains(track);
    if (!options.refine_points || (known && options.hold_known)) {
      problem.SetParameterBlockConstant(p.data());
    } else {
      any_point_free = true;
    }
  }
  // The object's own frame is free (any rigid move of it, undone by every pose): unless held points fix it, the first
  // placed frame's pose is held. Its scale likewise: the distance between the two best-seen points is held softly.
  const bool frame_fixed = !any_point_free || [&] {
    int held = 0;
    for (const auto& [track, p] : points) {
      held += problem.HasParameterBlock(p.data()) && problem.IsParameterBlockConstant(p.data()) ? 1 : 0;
    }
    return held >= 3;
  }();
  if (!frame_fixed) {
    for (auto& [frame, b] : poses) {
      if (problem.HasParameterBlock(b.q.data())) {
        problem.SetParameterBlockConstant(b.q.data());
        problem.SetParameterBlockConstant(b.t.data());
        break;
      }
    }
  }
  if (!scale_fixed && any_point_free && !frame_fixed) {
    std::vector<std::pair<int, int>> by_seen;
    for (const auto& [track, n] : seen_per_track) {
      by_seen.emplace_back(n, track);
    }
    std::ranges::sort(by_seen, std::greater<>());
    if (by_seen.size() >= 2) {
      double* a = points[by_seen[0].second].data();
      double* b = points[by_seen[1].second].data();
      const double d = (Vec3(a[0], a[1], a[2]) - Vec3(b[0], b[1], b[2])).norm();
      if (d > 1e-9) {
        problem.AddResidualBlock(new ceres::AutoDiffCostFunction<DistanceCost, 1, 3, 3>(new DistanceCost(d, 1e3 / d)),
                                 nullptr, a, b);
      }
    }
  }
  if (options.smoothness > 0.0) {
    for (auto it = poses.begin(); it != poses.end(); ++it) {
      const auto n1 = std::next(it);
      if (n1 == poses.end()) {
        break;
      }
      const auto n2 = std::next(n1);
      if (n2 == poses.end()) {
        break;
      }
      if (n1->first != it->first + 1 || n2->first != n1->first + 1) {
        continue;
      }
      const auto c0 = camera_from_world.find(it->first);
      const auto c1 = camera_from_world.find(n1->first);
      const auto c2 = camera_from_world.find(n2->first);
      if (c0 == camera_from_world.end() || c1 == camera_from_world.end() || c2 == camera_from_world.end() ||
          !problem.HasParameterBlock(it->second.q.data()) || !problem.HasParameterBlock(n1->second.q.data()) ||
          !problem.HasParameterBlock(n2->second.q.data())) {
        continue;
      }
      const std::array<Sophus::SE3d, 3> wc = {c0->second.inverse(), c1->second.inverse(), c2->second.inverse()};
      problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<SmoothnessCost, 6, 4, 3, 4, 3, 4, 3>(
              new SmoothnessCost(wc, options.smoothness)),
          nullptr, it->second.q.data(), it->second.t.data(), n1->second.q.data(), n1->second.t.data(),
          n2->second.q.data(), n2->second.t.data());
    }
  }

  ceres::Solver::Options solver;
  solver.max_num_iterations = options.iterations;
  solver.linear_solver_type = ceres::SPARSE_SCHUR;
  solver.num_threads = 1;  // deterministic
  ceres::Solver::Summary summary;
  ceres::Solve(solver, &problem, &summary);

  for (auto& [frame, b] : poses) {
    state.camera_from_object[frame] = from_block(b);
  }
  for (const auto& [track, p] : points) {
    state.points[track] = Vec3(p[0], p[1], p[2]);
  }
}

double median(std::vector<double> v) {
  if (v.empty()) {
    return 0.0;
  }
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}

}  // namespace

Result<RigidObjectState> seed_from_known_points(const Project& project, const std::vector<int>& tracks,
                                                const RigidObjectOptions& options) {
  const FrameObs obs = gather(project, tracks);
  RigidObjectState state;
  for (const int t : tracks) {
    if (const auto it = options.known_points.find(t); it != options.known_points.end()) {
      state.points[t] = it->second;
    }
  }
  if (static_cast<int>(state.points.size()) < 4) {
    return Error{"rigid object: fewer than four of its tracks have known positions"};
  }
  for (const auto& [frame, list] : obs) {
    if (const auto pose = place_by_pnp(list, state.points, project.camera, options)) {
      state.camera_from_object[frame] = *pose;
    }
  }
  if (state.camera_from_object.empty()) {
    return Error{"rigid object: no frame sees enough of the known points to be placed"};
  }
  return state;
}

std::optional<double> align_to_known_points(RigidObjectState& state, const std::map<int, Vec3>& known) {
  std::vector<Vec3> src;
  std::vector<Vec3> dst;
  for (const auto& [track, p] : state.points) {
    if (const auto it = known.find(track); it != known.end()) {
      src.push_back(p);
      dst.push_back(it->second);
    }
  }
  if (src.size() < 3) {
    return std::nullopt;
  }
  const auto fit = align_similarity(src, dst);
  if (!fit.ok() || !(fit.value().scale > 0.0)) {
    return std::nullopt;
  }
  const Similarity& s = fit.value();
  for (auto& [track, p] : state.points) {
    p = s.scale * (s.rotation * p) + s.translation;
  }
  // A camera-relative pose of the old object frame becomes one of the new: x_cam = s (R_c p + t_c) is the same
  // picture, and p = R^T (p' - t) / s, so x_cam = R_c R^T p' + (s t_c - R_c R^T t).
  for (auto& [frame, pose] : state.camera_from_object) {
    const Eigen::Matrix3d rc = pose.rotationMatrix() * s.rotation.transpose();
    const Vec3 tc = s.scale * pose.translation() - rc * s.translation;
    pose = Sophus::SE3d(rotation_from_matrix(rc), tc);
  }
  return s.scale;
}

Result<RigidObjectReport> refine_rigid_object(const Project& project, const std::vector<int>& tracks,
                                              RigidObjectState& state, const RigidObjectOptions& options) {
  const FrameObs obs = gather(project, tracks);
  const std::map<int, Sophus::SE3d> camera = camera_poses(project);
  const CameraDef& k = project.camera;
  if (!(k.fx > 0.0) || !(k.fy > 0.0)) {
    return Error{"rigid object: the camera has no focal length"};
  }
  RigidObjectReport report;

  // Known points fix the frame and the scale of an estimate that has enough of them.
  bool scale_fixed = false;
  if (!options.known_points.empty()) {
    if (const auto scale = align_to_known_points(state, options.known_points)) {
      report.used_known_geometry = true;
      report.aligned_scale = *scale;
      scale_fixed = true;
      for (const auto& [track, p] : options.known_points) {
        if (std::ranges::find(tracks, track) != tracks.end()) {
          state.points[track] = p;
        }
      }
    }
  }

  // Place every frame that sees enough of the points; fill in points for tracks that have none.
  const std::set<std::pair<int, int>> none;
  for (const auto& [frame, list] : obs) {
    if (!camera.contains(frame) || state.camera_from_object.contains(frame)) {
      continue;
    }
    if (const auto pose = place_by_pnp(list, state.points, k, options)) {
      state.camera_from_object[frame] = *pose;
      report.placed_by_pnp.push_back(frame);
    }
  }
  // Poses of frames the camera has none for cannot be put in the world.
  std::erase_if(state.camera_from_object, [&](const auto& kv) { return !camera.contains(kv.first); });
  triangulate_missing(obs, k, state, options.ransac_threshold_px, none);
  if (state.camera_from_object.empty() || state.points.size() < 3) {
    return Error{"rigid object: no frame could be placed from its points"};
  }

  // Fit, set aside what is far off, fit again.
  std::set<std::pair<int, int>> excluded;
  const int rounds = std::max(1, options.rounds);
  for (int round = 0; round < rounds; ++round) {
    adjust(obs, project, camera, state, options, excluded, scale_fixed);
    std::vector<double> deviations;
    std::vector<RigidOutlier> far;
    for (const auto& [frame, list] : obs) {
      const auto pose = state.camera_from_object.find(frame);
      if (pose == state.camera_from_object.end()) {
        continue;
      }
      for (const Obs& o : list) {
        const auto p = state.points.find(o.track);
        if (p == state.points.end()) {
          continue;
        }
        const auto proj = project_point(k, pose->second, p->second);
        const double d = proj ? (*proj - o.uv).norm() : std::numeric_limits<double>::infinity();
        if (!excluded.contains({o.track, frame}) && std::isfinite(d)) {
          deviations.push_back(d);
        }
        far.push_back(RigidOutlier{.track = o.track, .frame = frame, .deviation_px = d});
      }
    }
    const double threshold = std::max(options.outlier_floor_px, options.outlier_sigmas * kRobustSigma * median(deviations));
    report.outlier_threshold_px = threshold;
    excluded.clear();
    report.outliers.clear();
    for (const RigidOutlier& o : far) {
      if (o.deviation_px > threshold) {
        excluded.insert({o.track, o.frame});
        report.outliers.push_back(o);
      }
    }
    if (round + 1 < rounds) {
      // A frame left with too few observations is no longer measured: take it out rather than let it float.
      for (auto it = state.camera_from_object.begin(); it != state.camera_from_object.end();) {
        int kept = 0;
        if (const auto seen = obs.find(it->first); seen != obs.end()) {
          for (const Obs& o : seen->second) {
            kept += state.points.contains(o.track) && !excluded.contains({o.track, it->first}) ? 1 : 0;
          }
        }
        if (kept < 3 && options.smoothness <= 0.0) {
          it = state.camera_from_object.erase(it);
        } else {
          ++it;
        }
      }
    }
  }
  if (state.camera_from_object.empty()) {
    return Error{"rigid object: every frame was set aside"};
  }

  // Statistics over the observations kept.
  double sum = 0.0;
  int n = 0;
  std::map<int, std::pair<double, int>> per_track;
  std::set<int> placed_frames;
  for (const auto& [frame, list] : obs) {
    const auto pose = state.camera_from_object.find(frame);
    if (pose == state.camera_from_object.end()) {
      if (camera.contains(frame)) {
        report.unplaced.push_back(frame);
      }
      continue;
    }
    double fsum = 0.0;
    int fn = 0;
    for (const Obs& o : list) {
      const auto p = state.points.find(o.track);
      if (p == state.points.end() || excluded.contains({o.track, frame})) {
        continue;
      }
      const auto proj = project_point(k, pose->second, p->second);
      if (!proj) {
        continue;
      }
      const double d2 = (*proj - o.uv).squaredNorm();
      fsum += d2;
      ++fn;
      per_track[o.track].first += d2;
      ++per_track[o.track].second;
    }
    if (fn > 0) {
      report.frame_rms_px[frame] = std::sqrt(fsum / fn);
      sum += fsum;
      n += fn;
    }
  }
  report.rms_px = n > 0 ? std::sqrt(sum / n) : 0.0;
  for (const auto& [track, sn] : per_track) {
    report.track_rms_px[track] = std::sqrt(sn.first / sn.second);
  }

  // Runs of set-aside observations on one track, in the order the track is seen, become gate proposals.
  std::map<int, std::vector<int>> frames_of_track;
  for (const auto& [frame, list] : obs) {
    for (const Obs& o : list) {
      frames_of_track[o.track].push_back(frame);
    }
  }
  std::map<std::pair<int, int>, double> deviation_of;
  for (const RigidOutlier& o : report.outliers) {
    deviation_of[{o.track, o.frame}] = o.deviation_px;
  }
  for (auto& [track, frames] : frames_of_track) {
    std::ranges::sort(frames);
    std::size_t i = 0;
    while (i < frames.size()) {
      if (!excluded.contains({track, frames[i]})) {
        ++i;
        continue;
      }
      std::size_t j = i;
      double worst = 0.0;
      while (j < frames.size() && excluded.contains({track, frames[j]})) {
        worst = std::max(worst, deviation_of[{track, frames[j]}]);
        ++j;
      }
      if (static_cast<int>(j - i) >= options.min_gate_frames) {
        report.gate_proposals.push_back(
            RigidGateProposal{.track = track, .first = frames[i], .last = frames[j - 1], .worst_px = worst});
      }
      i = j;
    }
  }
  std::ranges::sort(report.placed_by_pnp);
  return report;
}

std::optional<Sophus::SE3d> object_pose_at(const std::map<int, Sophus::SE3d>& world_from_object, int frame,
                                           int extrapolate) {
  if (world_from_object.empty()) {
    return std::nullopt;
  }
  const auto exact = world_from_object.find(frame);
  if (exact != world_from_object.end()) {
    return exact->second;
  }
  const auto after = world_from_object.upper_bound(frame);
  // Between two placed frames: along the geodesic.
  if (after != world_from_object.end() && after != world_from_object.begin()) {
    const auto before = std::prev(after);
    const double t = static_cast<double>(frame - before->first) / (after->first - before->first);
    // Rotation along its geodesic and position along a straight line, each in the world: a coupled (screw)
    // interpolation would swing the position of a turning object off the line between its placed positions.
    const Sophus::SO3d turn = before->second.so3().inverse() * after->second.so3();
    return Sophus::SE3d(before->second.so3() * Sophus::SO3d::exp(t * turn.log()),
                        before->second.translation() + t * (after->second.translation() - before->second.translation()));
  }
  // Past an end: the last motion carried on, a few frames only.
  const bool past_end = after == world_from_object.end();
  const auto edge = past_end ? std::prev(world_from_object.end()) : world_from_object.begin();
  const int gap = std::abs(frame - edge->first);
  if (gap > extrapolate) {
    return std::nullopt;
  }
  const auto inner = past_end ? (edge == world_from_object.begin() ? edge : std::prev(edge))
                              : std::next(edge) == world_from_object.end() ? edge : std::next(edge);
  const int spacing = std::abs(inner->first - edge->first);
  if (inner == edge || spacing > extrapolate) {
    return edge->second;  // no velocity to carry (or only one measured too far back to trust): hold
  }
  // The motion between the two placed frames at the end, per frame, carried on away from the inner one. They need
  // not be adjacent: with every other frame placed, the end's neighbour is two frames back.
  const double steps = static_cast<double>(gap) / spacing;
  const Sophus::SO3d turn = inner->second.so3().inverse() * edge->second.so3();
  const Vec3 moved = edge->second.translation() - inner->second.translation();
  return Sophus::SE3d(edge->second.so3() * Sophus::SO3d::exp(steps * turn.log()),
                      edge->second.translation() + steps * moved);
}

std::optional<Vec2> predict_object_track(const std::map<int, Sophus::SE3d>& world_from_object, const Vec3& object_point,
                                         const CameraDef& camera,
                                         const std::map<int, Sophus::SE3d>& camera_from_world, int frame,
                                         int extrapolate) {
  const auto object = object_pose_at(world_from_object, frame, extrapolate);
  const auto cam = camera_from_world.find(frame);
  if (!object || cam == camera_from_world.end()) {
    return std::nullopt;
  }
  return project_point(camera, cam->second * *object, object_point);
}

}  // namespace librecam
