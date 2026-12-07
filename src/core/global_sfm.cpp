#include "librecam/global_sfm.hpp"

#include <ceres/ceres.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <map>
#include <queue>
#include <set>

#include "librecam/focal_init.hpp"
#include "librecam/two_view.hpp"
#include "sfm_internal.hpp"

namespace librecam {

namespace {

struct Edge {
  int a = 0;  // Index into the frame list.
  int b = 0;
  Eigen::Matrix3d relative_rotation;  // camera_b from camera_a.
  Vec3 relative_translation;          // Unit, same convention.
  double weight = 1.0;
};

struct RotationEdgeCost {
  RotationEdgeCost(const Eigen::Quaterniond& relative, double weight) : q_(relative), w_(weight) {}
  template <typename T>
  bool operator()(const T* qa, const T* qb, T* r) const {
    const Eigen::Quaternion<T> a(qa[3], qa[0], qa[1], qa[2]);
    const Eigen::Quaternion<T> b(qb[3], qb[0], qb[1], qb[2]);
    // b = relative * a  =>  b * a^-1 * relative^-1 = identity.
    Eigen::Quaternion<T> d = b * a.conjugate() * q_.conjugate().template cast<T>();
    if (d.w() < T(0.0)) {
      d.coeffs() = -d.coeffs();
    }
    for (int i = 0; i < 3; ++i) {
      r[i] = T(w_) * T(2.0) * d.vec()(i);
    }
    return true;
  }
  Eigen::Quaterniond q_;
  double w_;
};

}  // namespace

const char* to_string(SolveStrategy strategy) {
  switch (strategy) {
    case SolveStrategy::kAuto:
      return "auto";
    case SolveStrategy::kIncremental:
      return "incremental";
    case SolveStrategy::kGlobal:
      return "global";
  }
  return "auto";
}

Result<SfmResult> solve_global(const Project& project, const GlobalSfmOptions& options) {
  SfmResult result;
  result.project = project;
  Intrinsics k{project.camera.fx, project.camera.fy, project.camera.cx, project.camera.cy};
  if (!(k.fx > 0.0) || !(k.fy > 0.0)) {
    return Error{"global sfm: the camera needs a focal length (a guess is fine)"};
  }
  const SfmOptions& sfm = options.sfm;
  if (sfm.refine_intrinsics) {
    const auto focal = estimate_focal_from_project(project);
    if (focal.ok() && !focal.value().low_confidence && focal.value().focal_px > 0.0) {
      const double aspect = camera_pixel_aspect(project.camera);  // anamorphic: fx = fy / squeeze
      k.fy = focal.value().focal_px;
      k.fx = k.fy / aspect;
    }
  }
  detail::FrameObservationMap observations;
  detail::TrackViews by_track;
  for (const Track& t : project.tracks) {
    for (const Observation& o : t.observations) {
      observations[o.frame][t.id] = o.uv;
      by_track[t.id].emplace_back(o.frame, o.uv);
    }
  }
  std::vector<int> frames;
  for (const auto& [f, obs] : observations) {
    frames.push_back(f);
  }
  const int n = static_cast<int>(frames.size());
  if (n < 3) {
    return Error{"global sfm: needs observations in at least three frames [code: too_few_frames]"};
  }

  // ---- Pairwise relative poses.
  std::vector<Edge> edges;
  const auto stopped = [&options] { return options.sfm.cancel != nullptr && options.sfm.cancel->load(); };
  const auto matches_of = [&](int i, int j) {
    const auto& oa = observations[frames[static_cast<std::size_t>(i)]];
    const auto& ob = observations[frames[static_cast<std::size_t>(j)]];
    std::vector<Match> matches;
    for (const auto& [track, uv] : oa) {
      const auto other = ob.find(track);
      if (other != ob.end()) {
        matches.push_back(Match{uv, other->second});
      }
    }
    return matches;
  };
  // The pairs to try: the fixed strides, then for every frame the nearest partner ahead whose parallax reaches the
  // target (a slow, steady move shows almost none at the fixed strides, so nearly every such pair is refused).
  std::vector<std::pair<int, int>> pairs;
  std::set<std::pair<int, int>> tried;
  for (const int stride : options.frame_strides) {
    for (int i = 0; i + stride < n; ++i) {
      if (tried.emplace(i, i + stride).second) {
        pairs.emplace_back(i, i + stride);
      }
    }
  }
  if (options.parallax_partners && options.target_parallax_degrees > 0.0) {
    for (int i = 0; i < n; ++i) {
      if (stopped()) {
        return cancelled_error();
      }
      // Gaps grow by about half each step, so a long shot costs a few tries per frame.
      for (int gap = 2; i + gap < n && gap <= options.max_partner_gap;
           gap = std::max(gap + 1, static_cast<int>(std::lround(gap * 1.5)))) {
        const std::vector<Match> m = matches_of(i, i + gap);
        if (static_cast<int>(m.size()) < options.min_pair_matches) {
          break;  // further on shares even fewer tracks
        }
        if (detail::residual_parallax_degrees(m, k) >= options.target_parallax_degrees) {
          if (tried.emplace(i, i + gap).second) {
            pairs.emplace_back(i, i + gap);
          }
          break;
        }
      }
    }
  }
  for (const auto& [i, j] : pairs) {
    if (stopped()) {
      return cancelled_error();
    }
    {
      const int stride = j - i;
      const std::vector<Match> matches = matches_of(i, j);
      if (static_cast<int>(matches.size()) < options.min_pair_matches) {
        continue;
      }
      TwoViewOptions two;
      two.calibration = k;
      two.seed = sfm.seed;
      two.threshold_px = 2.0;
      const auto fit = estimate_relative_pose(matches, two);
      if (!fit.ok()) {
        continue;
      }
      Edge e;
      e.a = i;
      e.b = i + stride;
      e.relative_rotation = fit.value().relative.camera_from_world.rotationMatrix();
      e.relative_translation = fit.value().relative.camera_from_world.translation();
      e.weight = std::sqrt(static_cast<double>(fit.value().inliers.size()));
      edges.push_back(e);
    }
  }
  if (edges.empty()) {
    return Error{
        "global sfm: no frame pair had enough shared tracks and parallax [code: no_pairs]"};
  }

  // ---- Rotation averaging: spanning tree for a start, robust least squares to finish.
  std::vector<std::vector<std::size_t>> adjacency(static_cast<std::size_t>(n));
  for (std::size_t e = 0; e < edges.size(); ++e) {
    adjacency[static_cast<std::size_t>(edges[e].a)].push_back(e);
    adjacency[static_cast<std::size_t>(edges[e].b)].push_back(e);
  }
  std::vector<Eigen::Matrix3d> rotation(static_cast<std::size_t>(n), Eigen::Matrix3d::Identity());
  std::vector<bool> placed(static_cast<std::size_t>(n), false);
  // The chain of frame relations starts at the first frame, as it always has, when that frame is
  // connected to any other. A slate, a held first frame or a start with no parallax is not: then it
  // starts from the best connected frame instead, and the isolated frames are reported unregistered
  // below. Starting from a frame with no neighbours would place nothing and leave nothing to average.
  int root = 0;
  if (adjacency[0].empty()) {
    for (int i = 1; i < n; ++i) {
      if (adjacency[static_cast<std::size_t>(i)].size() > adjacency[static_cast<std::size_t>(root)].size()) {
        root = i;
      }
    }
  }
  std::queue<int> queue;
  placed[static_cast<std::size_t>(root)] = true;
  queue.push(root);
  while (!queue.empty()) {
    const int i = queue.front();
    queue.pop();
    for (const std::size_t e : adjacency[static_cast<std::size_t>(i)]) {
      const Edge& edge = edges[e];
      const int j = edge.a == i ? edge.b : edge.a;
      if (placed[static_cast<std::size_t>(j)]) {
        continue;
      }
      rotation[static_cast<std::size_t>(j)] =
          edge.a == i
              ? Eigen::Matrix3d(edge.relative_rotation * rotation[static_cast<std::size_t>(i)])
              : Eigen::Matrix3d(edge.relative_rotation.transpose() *
                                rotation[static_cast<std::size_t>(i)]);
      placed[static_cast<std::size_t>(j)] = true;
      queue.push(j);
    }
  }
  std::vector<std::array<double, 4>> q(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    const Eigen::Quaterniond quaternion(rotation[static_cast<std::size_t>(i)]);
    q[static_cast<std::size_t>(i)] = {quaternion.x(), quaternion.y(), quaternion.z(),
                                      quaternion.w()};
  }
  ceres::Problem problem;
  for (int i = 0; i < n; ++i) {
    if (placed[static_cast<std::size_t>(i)]) {
      problem.AddParameterBlock(q[static_cast<std::size_t>(i)].data(), 4,
                                new ceres::EigenQuaternionManifold);
    }
  }
  for (const Edge& e : edges) {
    if (placed[static_cast<std::size_t>(e.a)] && placed[static_cast<std::size_t>(e.b)]) {
      problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<RotationEdgeCost, 3, 4, 4>(
              new RotationEdgeCost(Eigen::Quaterniond(e.relative_rotation), e.weight)),
          new ceres::HuberLoss(0.05 * e.weight), q[static_cast<std::size_t>(e.a)].data(),
          q[static_cast<std::size_t>(e.b)].data());
    }
  }
  problem.SetParameterBlockConstant(q[static_cast<std::size_t>(root)].data());
  ceres::Solver::Options so;
  so.linear_solver_type = ceres::DENSE_QR;
  so.logging_type = ceres::SILENT;
  so.max_num_iterations = 50;
  ceres::Solver::Summary summary;
  ceres::Solve(so, &problem, &summary);
  for (int i = 0; i < n; ++i) {
    const auto& v = q[static_cast<std::size_t>(i)];
    rotation[static_cast<std::size_t>(i)] =
        Eigen::Quaterniond(v[3], v[0], v[1], v[2]).normalized().toRotationMatrix();
  }

  if (stopped()) {
    return cancelled_error();
  }
  // ---- Translation averaging: camera centres whose baselines point along the measured directions.
  std::vector<Eigen::Index> index_of(static_cast<std::size_t>(n), -1);
  Eigen::Index variables = 0;
  for (int i = 0; i < n; ++i) {  // The root frame is the origin.
    if (i != root && placed[static_cast<std::size_t>(i)]) {
      index_of[static_cast<std::size_t>(i)] = variables++;
    }
  }
  std::vector<Edge> usable;
  for (const Edge& e : edges) {
    if (placed[static_cast<std::size_t>(e.a)] && placed[static_cast<std::size_t>(e.b)]) {
      usable.push_back(e);
    }
  }
  if (variables == 0 || usable.empty()) {
    // An SVD of an empty matrix is undefined (it reads out of bounds in a release build).
    return Error{
        "global sfm: no frame is connected to another by enough shared tracks and parallax to "
        "average a camera path [code: no_connected_frames]"};
  }
  Eigen::MatrixXd a =
      Eigen::MatrixXd::Zero(3 * static_cast<Eigen::Index>(usable.size()), 3 * variables);
  std::vector<Vec3> direction(usable.size());
  for (std::size_t r = 0; r < usable.size(); ++r) {
    const Edge& e = usable[r];
    // Camera b's centre in camera a's frame is -R_ab^T t_ab; in the world that is R_a^T of it.
    direction[r] = (rotation[static_cast<std::size_t>(e.a)].transpose() *
                    (-(e.relative_rotation.transpose() * e.relative_translation)))
                       .normalized();
    const Eigen::Matrix3d projector =
        Eigen::Matrix3d::Identity() - direction[r] * direction[r].transpose();
    const Eigen::Index ja = index_of[static_cast<std::size_t>(e.a)];
    const Eigen::Index jb = index_of[static_cast<std::size_t>(e.b)];
    const auto row = 3 * static_cast<Eigen::Index>(r);
    if (jb >= 0) {
      a.block<3, 3>(row, 3 * jb) += e.weight * projector;
    }
    if (ja >= 0) {
      a.block<3, 3>(row, 3 * ja) -= e.weight * projector;
    }
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(a, Eigen::ComputeThinV);
  Eigen::VectorXd centres = svd.matrixV().col(3 * variables - 1);
  // Sign: baselines must run along their measured directions.
  double agreement = 0.0;
  for (std::size_t r = 0; r < usable.size(); ++r) {
    const Edge& e = usable[r];
    const Eigen::Index ja = index_of[static_cast<std::size_t>(e.a)];
    const Eigen::Index jb = index_of[static_cast<std::size_t>(e.b)];
    const Vec3 ca = ja >= 0 ? Vec3(centres.segment<3>(3 * ja)) : Vec3::Zero();
    const Vec3 cb = jb >= 0 ? Vec3(centres.segment<3>(3 * jb)) : Vec3::Zero();
    agreement += direction[r].dot(cb - ca);
  }
  if (agreement < 0.0) {
    centres = -centres;
  }
  // Unit scale: the longest span between camera centres is 1 (the scale is arbitrary anyway).
  double extent = 1e-12;
  for (Eigen::Index i = 0; i < variables; ++i) {
    extent = std::max(extent, Vec3(centres.segment<3>(3 * i)).norm());
  }
  centres /= extent;

  detail::SfmModel model;
  for (int i = 0; i < n; ++i) {
    if (!placed[static_cast<std::size_t>(i)]) {
      result.unregistered.push_back(frames[static_cast<std::size_t>(i)]);
      result.diagnostics.push_back({"frame_unregistered",
                                    "frame " + std::to_string(frames[static_cast<std::size_t>(i)]) +
                                        " has no usable pair with the rest of the shot",
                                    frames[static_cast<std::size_t>(i)], -1});
      continue;
    }
    const Vec3 c = index_of[static_cast<std::size_t>(i)] >= 0
                       ? Vec3(centres.segment<3>(3 * index_of[static_cast<std::size_t>(i)]))
                       : Vec3::Zero();
    model.cameras[frames[static_cast<std::size_t>(i)]] =
        Sophus::SE3d(rotation_from_matrix(rotation[static_cast<std::size_t>(i)]),
                     -(rotation[static_cast<std::size_t>(i)] * c));
    result.registered.push_back(frames[static_cast<std::size_t>(i)]);
  }

  // ---- Structure and a final bundle adjustment, shared with the incremental strategy.
  double rms = 0.0;
  detail::sfm_retriangulate(by_track, model, k, sfm);
  if (model.points.size() < 10) {
    return Error{"global sfm: the averaged poses triangulated too few points [code: weak_poses]"};
  }
  detail::sfm_bundle_adjust(observations, model, k, sfm, false, nullptr, &rms);
  detail::sfm_retriangulate(by_track, model, k, sfm);
  Intrinsics refined = k;
  detail::sfm_bundle_adjust(observations, model, k, sfm, sfm.refine_intrinsics, &refined, &rms);
  if (sfm.refine_intrinsics) {
    result.project.camera.fx = refined.fx;
    result.project.camera.fy = refined.fy;
    result.project.camera.cx = refined.cx;
    result.project.camera.cy = refined.cy;
    result.project.camera.source = ParamSource::kSolved;
  }
  result.project.poses.clear();
  for (const auto& [frame, pose] : model.cameras) {
    result.project.poses.push_back(FramePose{frame, pose});
  }
  result.project.points.clear();
  for (const auto& [track, x] : model.points) {
    result.project.points.push_back(PointEntry{track, x});
  }
  result.points = static_cast<int>(model.points.size());
  result.rms_px = rms;
  return result;
}

Result<SfmResult> solve_shot(const Project& project, const StrategyOptions& options,
                             SolveStrategy* used) {
  std::set<int> frames;
  for (const Track& t : project.tracks) {
    for (const Observation& o : t.observations) {
      frames.insert(o.frame);
    }
  }
  SolveStrategy choice = options.strategy;
  if (choice == SolveStrategy::kAuto) {
    choice = static_cast<int>(frames.size()) >= options.auto_global_min_frames
                 ? SolveStrategy::kGlobal
                 : SolveStrategy::kIncremental;
  }
  if (choice == SolveStrategy::kGlobal) {
    GlobalSfmOptions global;
    global.sfm = options.sfm;
    auto solved = solve_global(project, global);
    if (options.strategy == SolveStrategy::kGlobal) {
      if (used != nullptr) {
        *used = SolveStrategy::kGlobal;
      }
      return solved;
    }
    // Auto: a global solve that places most of the shot is kept. One that fails (a weak pair graph), or that places
    // under half the frames, is checked against the incremental solve, and the one placing more frames is kept (the
    // lower error on a tie). A short placement is otherwise final when too few points come out for the later steps
    // to place the rest: a real shot went from all its frames to two on a change of a few observations.
    // Most of the frames, and points for a fair share of the tracks: a real shot's global solve once placed every frame
    // on 15 points of about 270 tracks (an exact 0 px error), which the later steps cannot build on. A thin result like
    // that, or one with no error at all, is checked against the incremental solve like a short one.
    std::size_t usable_tracks = 0;
    for (const Track& t : project.tracks) {
      if (t.observations.size() >= 3) {
        ++usable_tracks;
      }
    }
    const bool most = solved.ok() && 2 * solved.value().registered.size() >= frames.size() &&
                      3 * static_cast<std::size_t>(solved.value().points) >= usable_tracks &&
                      solved.value().rms_px > 0.0;
    if (most) {
      if (used != nullptr) {
        *used = SolveStrategy::kGlobal;
      }
      return solved;
    }
    if (options.sfm.cancel != nullptr && options.sfm.cancel->load()) {
      return solved.ok() ? solved : solved.error();
    }
    auto incremental = solve_from_tracks(project, options.sfm);
    // The one placing more frames, unless it has far fewer points (a few points fit any cameras); on a tie the one with
    // more points, then the lower error.
    const auto thin = [](const SfmResult& a, const SfmResult& b) { return 2 * a.points < b.points; };
    if (solved.ok() &&
        (!incremental.ok() ||
         (solved.value().registered.size() > incremental.value().registered.size() &&
          !thin(solved.value(), incremental.value())) ||
         (solved.value().registered.size() == incremental.value().registered.size() &&
          !thin(solved.value(), incremental.value()) &&
          (solved.value().points > incremental.value().points ||
           (solved.value().points == incremental.value().points && solved.value().rms_px <= incremental.value().rms_px))))) {
      if (used != nullptr) {
        *used = SolveStrategy::kGlobal;
      }
      return solved;
    }
    if (used != nullptr) {
      *used = SolveStrategy::kIncremental;
    }
    return incremental;
  }
  if (used != nullptr) {
    *used = SolveStrategy::kIncremental;
  }
  return solve_from_tracks(project, options.sfm);
}

}  // namespace librecam
