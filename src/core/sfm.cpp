#include "librecam/sfm.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <map>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <set>
#include <string>

#include "librecam/focal_init.hpp"
#include "librecam/metrics.hpp"
#include "librecam/problem.hpp"
#include "librecam/solver.hpp"
#include "librecam/two_view.hpp"
#include "sfm_internal.hpp"

namespace librecam {

namespace {

constexpr double kPi = 3.14159265358979323846;

using FrameObs = std::map<int, Vec2>;  // track id -> pixel

struct Model {
  std::map<int, Sophus::SE3d> cameras;  // frame -> camera_from_world
  std::map<int, Vec3> points;           // track id -> world position
};

double reprojection_error(const Sophus::SE3d& pose, const Intrinsics& k, const Vec3& x,
                          const Vec2& uv) {
  const auto p = project(Pose{pose}, k, x);
  return p ? (*p - uv).norm() : 1e9;
}

// Linear multi-view triangulation of one track from the given (pose, pixel) views.
bool triangulate(const std::vector<std::pair<Sophus::SE3d, Vec2>>& views, const Intrinsics& k,
                 double threshold, Vec3& out) {
  std::vector<std::pair<Sophus::SE3d, Vec2>> use = views;
  for (int round = 0; round < 4 && use.size() >= 2; ++round) {
    const auto views_count = static_cast<Eigen::Index>(use.size());
    Eigen::MatrixXd a(2 * views_count, 4);
    for (Eigen::Index i = 0; i < views_count; ++i) {
      const auto& view = use[static_cast<std::size_t>(i)];
      const Eigen::Matrix<double, 3, 4> p = view.first.matrix3x4();
      const Vec2 n((view.second.x() - k.cx) / k.fx, (view.second.y() - k.cy) / k.fy);
      a.row(2 * i) = n.x() * p.row(2) - p.row(0);
      a.row(2 * i + 1) = n.y() * p.row(2) - p.row(1);
    }
    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(a, Eigen::ComputeThinV);
    const Eigen::Vector4d h = svd.matrixV().col(3);
    if (std::abs(h(3)) < 1e-12) {
      return false;
    }
    const Vec3 x = h.head<3>() / h(3);
    std::size_t worst = 0;
    double worst_error = -1.0;
    bool in_front = true;
    for (std::size_t i = 0; i < use.size(); ++i) {
      in_front = in_front && (use[i].first * x).z() > 0.0;
      const double e = reprojection_error(use[i].first, k, x, use[i].second);
      if (e > worst_error) {
        worst_error = e;
        worst = i;
      }
    }
    if (in_front && worst_error <= threshold) {
      out = x;
      return true;
    }
    if (use.size() <= 2 || worst_error <= threshold) {
      return false;
    }
    use.erase(use.begin() + static_cast<std::ptrdiff_t>(worst));  // Drop the worst view and retry.
  }
  return false;
}

double max_parallax_degrees(const std::vector<std::pair<Sophus::SE3d, Vec2>>& views,
                            const Vec3& x) {
  double best = 0.0;
  for (std::size_t i = 0; i < views.size(); ++i) {
    const Vec3 ci = views[i].first.inverse().translation();
    for (std::size_t j = i + 1; j < views.size(); ++j) {
      const Vec3 cj = views[j].first.inverse().translation();
      const Vec3 a = (ci - x).normalized();
      const Vec3 b = (cj - x).normalized();
      best = std::max(best, std::acos(std::clamp(a.dot(b), -1.0, 1.0)) * 180.0 / kPi);
    }
  }
  return best;
}

// Bundle adjustment over every registered camera and triangulated point.
bool bundle_adjust(const std::map<int, FrameObs>& observations, Model& model, const Intrinsics& k,
                   const SfmOptions& options, bool free_intrinsics, Intrinsics* refined,
                   double* rms) {
  SolveProblem sp;
  std::map<int, int> camera_of;
  for (const auto& [frame, pose] : model.cameras) {
    camera_of[frame] = static_cast<int>(sp.frames.size());
    sp.frames.push_back(frame);
    sp.cameras.push_back(pose);
  }
  std::map<int, int> point_of;
  for (const auto& [track, x] : model.points) {
    point_of[track] = static_cast<int>(sp.track_ids.size());
    sp.track_ids.push_back(track);
    sp.points.push_back(x);
  }
  for (const auto& [frame, obs] : observations) {
    const auto cam = camera_of.find(frame);
    if (cam == camera_of.end()) {
      continue;
    }
    for (const auto& [track, uv] : obs) {
      const auto pt = point_of.find(track);
      if (pt != point_of.end()) {
        const auto w = options.track_weights.find(track);
        sp.observations.push_back(ProblemObservation{
            cam->second, pt->second, uv, w != options.track_weights.end() ? w->second : 1.0});
      }
    }
  }
  if (sp.cameras.size() < 2 || sp.observations.empty()) {
    return false;
  }
  sp.intrinsics = ParamBlock::from_intrinsics(k);
  if (!free_intrinsics) {
    for (int i = 0; i < 4; ++i) {
      sp.intrinsics.fix(i);
    }
  } else {
    sp.pixel_aspect_sigma = 1e-3;
    sp.pixel_aspect = k.fx > 0.0 ? k.fy / k.fx : 1.0;  // the aspect the camera starts with: 1, or the squeeze
    sp.intrinsics.fix(2);
    sp.intrinsics.fix(3);
  }
  SolverOptions so;
  so.loss = options.loss;
  so.max_iterations = options.ba_iterations;
  so.cancel = options.cancel;
  const auto solved = solve(sp, so);
  if (!solved.ok()) {
    return false;
  }
  const SolveProblem& out = solved.value().problem;
  for (std::size_t i = 0; i < out.frames.size(); ++i) {
    model.cameras[out.frames[i]] = out.cameras[i];
  }
  for (std::size_t i = 0; i < out.track_ids.size(); ++i) {
    model.points[out.track_ids[i]] = out.points[i];
  }
  if (refined != nullptr) {
    const std::vector<double>& v = out.intrinsics.values;
    *refined = Intrinsics{v[0], v[1], v[2], v[3]};
  }
  if (rms != nullptr) {
    *rms = solved.value().summary.rms_px;
  }
  return true;
}

// Triangulate every track with at least two registered views that has no point yet.
int triangulate_new(const std::map<int, FrameObs>& observations,
                    const std::map<int, std::vector<std::pair<int, Vec2>>>& by_track, Model& model,
                    const Intrinsics& k, const SfmOptions& options) {
  int added = 0;
  for (const auto& [track, views] : by_track) {
    if (model.points.count(track) != 0) {
      continue;
    }
    std::vector<std::pair<Sophus::SE3d, Vec2>> use;
    for (const auto& [frame, uv] : views) {
      const auto cam = model.cameras.find(frame);
      if (cam != model.cameras.end()) {
        use.emplace_back(cam->second, uv);
      }
    }
    Vec3 x;
    if (use.size() >= 2 && triangulate(use, k, options.reprojection_threshold_px, x) &&
        max_parallax_degrees(use, x) >= 0.5) {
      model.points[track] = x;
      ++added;
    }
  }
  (void)observations;
  return added;
}

// Rebuild every point from all its registered views with the worst views dropped, so a point
// first triangulated from a pair that contained an outlier is corrected once more views exist.
void retriangulate_all(const std::map<int, std::vector<std::pair<int, Vec2>>>& by_track,
                       Model& model, const Intrinsics& k, const SfmOptions& options) {
  std::map<int, Vec3> rebuilt;
  for (const auto& [track, views] : by_track) {
    std::vector<std::pair<Sophus::SE3d, Vec2>> use;
    for (const auto& [frame, uv] : views) {
      const auto cam = model.cameras.find(frame);
      if (cam != model.cameras.end()) {
        use.emplace_back(cam->second, uv);
      }
    }
    Vec3 x;
    if (use.size() >= 2 && triangulate(use, k, options.reprojection_threshold_px, x) &&
        max_parallax_degrees(use, x) >= 0.5) {
      rebuilt[track] = x;
    }
  }
  model.points = std::move(rebuilt);
}

// Pose of a frame from the points the model already knows (RANSAC PnP, then a refinement on the
// inliers). `known` is how many of the frame's tracks had a point; false when too few agree.
bool register_by_pnp(const FrameObs& obs, const Model& model, const Intrinsics& k,
                     const SfmOptions& options, Sophus::SE3d& pose, int& inlier_count, int& known) {
  std::vector<cv::Point3d> object;
  std::vector<cv::Point2d> image;
  for (const auto& [track, uv] : obs) {
    const auto pt = model.points.find(track);
    if (pt != model.points.end()) {
      object.emplace_back(pt->second.x(), pt->second.y(), pt->second.z());
      image.emplace_back(uv.x(), uv.y());
    }
  }
  known = static_cast<int>(object.size());
  inlier_count = 0;
  if (known < 4) {
    return false;
  }
  const cv::Mat camera = (cv::Mat_<double>(3, 3) << k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1);
  cv::Mat rvec;
  cv::Mat tvec;
  std::vector<int> inliers;
  const bool ok = cv::solvePnPRansac(object, image, camera, cv::noArray(), rvec, tvec, false, 300,
                                     static_cast<float>(options.reprojection_threshold_px), 0.999,
                                     inliers, cv::SOLVEPNP_EPNP);
  inlier_count = static_cast<int>(inliers.size());
  if (!ok || inlier_count < std::min(options.min_registration_points, known)) {
    return false;
  }
  std::vector<cv::Point3d> object_in;
  std::vector<cv::Point2d> image_in;
  for (const int i : inliers) {
    object_in.push_back(object[static_cast<std::size_t>(i)]);
    image_in.push_back(image[static_cast<std::size_t>(i)]);
  }
  cv::solvePnPRefineLM(object_in, image_in, camera, cv::noArray(), rvec, tvec);
  cv::Mat rotation;
  cv::Rodrigues(rvec, rotation);
  Eigen::Matrix3d r;
  for (int a = 0; a < 3; ++a) {
    for (int b = 0; b < 3; ++b) {
      r(a, b) = rotation.at<double>(a, b);
    }
  }
  pose = Sophus::SE3d(rotation_from_matrix(r),
                      Vec3(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)));
  return true;
}

}  // namespace

Result<ExtendSolveResult> extend_solve(const Project& solved, const SfmOptions& given) {
  ExtendSolveResult result;
  result.project = solved;
  const Intrinsics k{solved.camera.fx, solved.camera.fy, solved.camera.cx, solved.camera.cy};
  if (!(k.fx > 0.0) || !(k.fy > 0.0)) {
    return Error{"extend: the camera needs a focal length"};
  }
  if (solved.poses.size() < 2 || solved.points.size() < 4) {
    return Error{"extend: there is no earlier solve to extend (solve the shot first)"};
  }
  SfmOptions options = given;
  for (const Track& t : solved.tracks) {
    options.track_weights.emplace(t.id, t.weight);
  }
  cv::setRNGSeed(static_cast<int>(options.seed));

  std::set<int> track_ids;
  std::map<int, FrameObs> observations;
  std::map<int, std::vector<std::pair<int, Vec2>>> by_track;
  for (const Track& t : solved.tracks) {
    track_ids.insert(t.id);
    for (const Observation& o : t.observations) {
      observations[o.frame][t.id] = o.uv;
      by_track[t.id].emplace_back(o.frame, o.uv);
    }
  }
  Model model;
  for (const FramePose& p : solved.poses) {
    model.cameras[p.frame] = p.camera_from_world;
  }
  for (const PointEntry& p : solved.points) {
    if (track_ids.count(p.track_id) != 0) {
      model.points[p.track_id] = p.position;
    }
  }
  const std::map<int, Sophus::SE3d> cameras_before = model.cameras;
  const std::map<int, Vec3> points_before = model.points;

  std::set<int> remaining;
  for (const auto& [frame, obs] : observations) {
    if (model.cameras.count(frame) == 0) {
      remaining.insert(frame);
    }
  }
  double rms = 0.0;
  int since_ba = 0;
  while (!remaining.empty()) {
    if (options.cancel != nullptr && options.cancel->load()) {
      return cancelled_error();
    }
    int pick = -1;
    int pick_count = 0;
    for (const int f : remaining) {
      int count = 0;
      for (const auto& [track, uv] : observations[f]) {
        count += model.points.count(track) != 0 ? 1 : 0;
      }
      if (count > pick_count) {
        pick_count = count;
        pick = f;
      }
    }
    if (pick < 0 || pick_count < 4) {
      break;
    }
    Sophus::SE3d pose;
    int inliers = 0;
    int known = 0;
    const bool ok = register_by_pnp(observations[pick], model, k, options, pose, inliers, known);
    remaining.erase(pick);
    if (!ok) {
      result.unregistered.push_back(pick);
      result.diagnostics.push_back(
          {"frame_unregistered",
           "frame " + std::to_string(pick) + ": only " + std::to_string(inliers) + " of " +
               std::to_string(known) + " known points agree with any pose",
           pick, -1});
      continue;
    }
    model.cameras[pick] = pose;
    result.added.push_back(pick);
    result.new_points += triangulate_new(observations, by_track, model, k, options);
    if (++since_ba >= options.ba_every) {
      bundle_adjust(observations, model, k, options, false, nullptr, &rms);
      since_ba = 0;
    }
  }
  for (const int f : remaining) {
    result.unregistered.push_back(f);
    result.diagnostics.push_back(
        {"frame_unregistered",
         "frame " + std::to_string(f) + " shares too few solved tracks with the earlier solve", f,
         -1});
  }
  result.new_points += triangulate_new(observations, by_track, model, k, options);
  if (!bundle_adjust(observations, model, k, options, false, nullptr, &rms)) {
    result.diagnostics.push_back(
        {"extend_no_refit", "the extended problem could not be refined; poses are as registered",
         -1, -1});
  }
  result.rms_px = rms;

  // Hold the earlier solve in place: the refit may have turned or slid the whole world a little,
  // so map the result back onto the earlier cameras and points (a similarity of the world).
  std::vector<Vec3> now;
  std::vector<Vec3> then;
  for (const auto& [frame, pose] : cameras_before) {
    const auto it = model.cameras.find(frame);
    if (it != model.cameras.end()) {
      now.push_back(it->second.inverse().translation());
      then.push_back(pose.inverse().translation());
    }
  }
  for (const auto& [track, x] : points_before) {
    const auto it = model.points.find(track);
    if (it != model.points.end()) {
      now.push_back(it->second);
      then.push_back(x);
    }
  }
  const auto similarity = align_similarity(now, then);
  if (similarity.ok()) {
    const Similarity& s = similarity.value();
    for (auto& [frame, pose] : model.cameras) {
      const Eigen::Matrix3d r = pose.rotationMatrix() * s.rotation.transpose();
      const Vec3 t = s.scale * pose.translation() - r * s.translation;
      pose = Sophus::SE3d(Sophus::SO3d(Eigen::Quaterniond(r).normalized()), t);
    }
    for (auto& [track, x] : model.points) {
      x = s.scale * (s.rotation * x) + s.translation;
    }
    result.aligned = true;
  } else {
    result.diagnostics.push_back(
        {"extend_not_aligned",
         "the extended solve could not be aligned back onto the earlier one: " +
             similarity.error().message,
         -1, -1});
  }

  // How much of the earlier camera moved after all.
  Vec3 lo = Vec3::Constant(1e300);
  Vec3 hi = Vec3::Constant(-1e300);
  for (const auto& [frame, pose] : cameras_before) {
    const Vec3 c = pose.inverse().translation();
    lo = lo.cwiseMin(c);
    hi = hi.cwiseMax(c);
  }
  const double extent = std::max((hi - lo).norm(), 1e-9);
  for (const auto& [frame, before] : cameras_before) {
    const auto it = model.cameras.find(frame);
    if (it == model.cameras.end()) {
      continue;
    }
    const double degrees = (before.so3().inverse() * it->second.so3()).log().norm() * 180.0 / kPi;
    const double centre =
        (it->second.inverse().translation() - before.inverse().translation()).norm() / extent;
    result.max_rotation_drift_deg = std::max(result.max_rotation_drift_deg, degrees);
    result.max_centre_drift = std::max(result.max_centre_drift, centre);
  }

  result.project.poses.clear();
  for (const auto& [frame, pose] : model.cameras) {
    result.project.poses.push_back(FramePose{frame, pose});
  }
  result.project.points.clear();
  for (const auto& [track, x] : model.points) {
    result.project.points.push_back(PointEntry{track, x});
  }
  return result;
}

Result<SfmResult> solve_from_tracks(const Project& project, const SfmOptions& options) {
  SfmResult result;
  result.project = project;
  Intrinsics k0{project.camera.fx, project.camera.fy, project.camera.cx, project.camera.cy};
  if (!(k0.fx > 0.0) || !(k0.fy > 0.0)) {
    return Error{"sfm: the camera needs a focal length (a guess is fine)"};
  }
  if (options.refine_intrinsics) {
    // The tracks alone say roughly what the focal length is; start from that, not the guess.
    const auto focal = estimate_focal_from_project(project);
    if (focal.ok() && !focal.value().low_confidence && focal.value().focal_px > 0.0) {
      const double aspect = camera_pixel_aspect(project.camera);  // anamorphic: fx = fy / squeeze
      k0.fy = focal.value().focal_px;
      k0.fx = k0.fy / aspect;
      result.diagnostics.push_back(
          {"focal_from_tracks",
           "starting focal length " + std::to_string(k0.fx) + " px estimated from the tracks", -1,
           -1});
    } else {
      result.diagnostics.push_back({"focal_from_guess",
                                    "the tracks do not pin the focal length; starting from the "
                                    "value given",
                                    -1, -1});
    }
  }
  cv::setRNGSeed(static_cast<int>(options.seed));

  std::map<int, FrameObs> observations;  // frame -> track -> pixel
  std::map<int, std::vector<std::pair<int, Vec2>>> by_track;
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
  if (frames.size() < 2) {
    return Error{"sfm: needs observations in at least two frames [code: too_few_frames]"};
  }

  // ---- Initial pair: the candidate with the most inliers weighted by parallax.
  const int n = static_cast<int>(frames.size());
  std::set<std::pair<int, int>> candidates;
  for (const int i : {0, n / 8, n / 4}) {
    for (const int j : {n / 4, n / 2, (3 * n) / 4, n - 1}) {
      if (j - i >= std::max(1, n / 8)) {
        candidates.emplace(i, j);
      }
    }
  }
  struct Pair {
    int a = -1;
    int b = -1;
    double score = 0.0;
    TwoViewResult fit;
    std::vector<int> tracks;
  } best;
  for (const auto& [ia, ib] : candidates) {
    if (options.cancel != nullptr && options.cancel->load()) {
      return cancelled_error();
    }
    const int fa = frames[static_cast<std::size_t>(ia)];
    const int fb = frames[static_cast<std::size_t>(ib)];
    std::vector<Match> matches;
    std::vector<int> shared;
    for (const auto& [track, uv] : observations[fa]) {
      const auto other = observations[fb].find(track);
      if (other != observations[fb].end()) {
        matches.push_back(Match{uv, other->second});
        shared.push_back(track);
      }
    }
    if (static_cast<int>(matches.size()) < options.min_pair_matches) {
      continue;
    }
    TwoViewOptions two;
    two.calibration = k0;
    two.seed = options.seed;
    two.threshold_px = 2.0;
    const auto fit = estimate_relative_pose(matches, two);
    if (!fit.ok()) {
      continue;
    }
    const double parallax = fit.value().parallax_angle * 180.0 / kPi;
    if (parallax < options.min_parallax_degrees) {
      continue;
    }
    double score = static_cast<double>(fit.value().inliers.size()) * std::min(parallax, 10.0);
    // A pair a homography explains as well as a fundamental matrix measures the camera's turn, not
    // its position: the baseline it returns is noise, and a path built on it jumps. Such a pair is
    // used only when nothing better exists.
    const PairDegeneracy pair_quality = assess_pair(matches);
    if (pair_quality.degenerate) {
      score *= 0.02;
      result.diagnostics.push_back(SfmDiagnostic{
          "turn_pair",
          "frames " + std::to_string(fa) + " and " + std::to_string(fb) +
              " are mostly a turn (a homography explains them as well as a general motion), so the "
              "pair ranks last as a starting pair",
          fa, -1});
    }
    if (score > best.score) {
      best = Pair{fa, fb, score, fit.value(), {}};
      for (const int idx : fit.value().inliers) {
        best.tracks.push_back(shared[static_cast<std::size_t>(idx)]);
      }
    }
  }
  if (best.a < 0) {
    return Error{
        "sfm: no initial pair with enough shared tracks and parallax [code: no_initial_pair] "
        "(low parallax or a pure rotation: try nodal mode; too few tracks: track more)"};
  }
  result.pair_first = best.a;
  result.pair_second = best.b;

  Model model;
  model.cameras[best.a] = Sophus::SE3d();
  model.cameras[best.b] = best.fit.relative.camera_from_world;
  result.registered = {best.a, best.b};
  if (triangulate_new(observations, by_track, model, k0, options) < 10) {
    return Error{"sfm: the initial pair triangulated too few points [code: weak_initial_pair]"};
  }
  Intrinsics k = k0;
  double rms = 0.0;
  {
    Intrinsics refined_k = k;
    bundle_adjust(observations, model, k, options, options.refine_intrinsics, &refined_k, &rms);
    if (options.refine_intrinsics) {
      k = refined_k;
    }
  }

  // ---- Register the remaining frames, best-supported first.
  std::set<int> remaining(frames.begin(), frames.end());
  remaining.erase(best.a);
  remaining.erase(best.b);
  int since_ba = 0;
  while (!remaining.empty()) {
    if (options.cancel != nullptr && options.cancel->load()) {
      return cancelled_error();
    }
    int pick = -1;
    int pick_count = 0;
    for (const int f : remaining) {
      int count = 0;
      for (const auto& [track, uv] : observations[f]) {
        count += model.points.count(track) != 0 ? 1 : 0;
      }
      if (count > pick_count) {
        pick_count = count;
        pick = f;
      }
    }
    if (pick < 0 || pick_count < options.min_registration_points) {
      break;
    }
    std::vector<cv::Point3d> object;
    std::vector<cv::Point2d> image;
    for (const auto& [track, uv] : observations[pick]) {
      const auto pt = model.points.find(track);
      if (pt != model.points.end()) {
        object.emplace_back(pt->second.x(), pt->second.y(), pt->second.z());
        image.emplace_back(uv.x(), uv.y());
      }
    }
    const cv::Mat camera = (cv::Mat_<double>(3, 3) << k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1);
    cv::Mat rvec;
    cv::Mat tvec;
    std::vector<int> inliers;
    const bool ok = cv::solvePnPRansac(object, image, camera, cv::noArray(), rvec, tvec, false, 300,
                                       static_cast<float>(options.reprojection_threshold_px), 0.999,
                                       inliers, cv::SOLVEPNP_EPNP);
    remaining.erase(pick);
    if (options.progress) {
      options.progress(1.0 - static_cast<double>(remaining.size()) / static_cast<double>(frames.size()));
    }
    if (!ok || static_cast<int>(inliers.size()) < options.min_registration_points) {
      result.unregistered.push_back(pick);
      result.diagnostics.push_back(
          {"frame_unregistered",
           "frame " + std::to_string(pick) + ": only " + std::to_string(inliers.size()) + " of " +
               std::to_string(object.size()) + " known points agree with any pose",
           pick, -1});
      continue;
    }
    std::vector<cv::Point3d> object_in;
    std::vector<cv::Point2d> image_in;
    for (const int i : inliers) {
      object_in.push_back(object[static_cast<std::size_t>(i)]);
      image_in.push_back(image[static_cast<std::size_t>(i)]);
    }
    cv::solvePnPRefineLM(object_in, image_in, camera, cv::noArray(), rvec, tvec);
    cv::Mat rotation;
    cv::Rodrigues(rvec, rotation);
    Eigen::Matrix3d r;
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) {
        r(a, b) = rotation.at<double>(a, b);
      }
    }
    model.cameras[pick] = Sophus::SE3d(
        rotation_from_matrix(r), Vec3(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)));
    result.registered.push_back(pick);
    triangulate_new(observations, by_track, model, k, options);
    if (++since_ba >= options.ba_every) {
      retriangulate_all(by_track, model, k, options);
      Intrinsics refined_k = k;
      bundle_adjust(observations, model, k, options, options.refine_intrinsics, &refined_k, &rms);
      if (options.refine_intrinsics) {
        k = refined_k;
      }
      since_ba = 0;
    }
  }
  for (const int f : remaining) {
    result.unregistered.push_back(f);
    result.diagnostics.push_back(
        {"frame_unregistered",
         "frame " + std::to_string(f) + " shares too few tracks with the registered frames", f,
         -1});
  }

  // ---- Final solve, optionally with the focal length free.
  retriangulate_all(by_track, model, k, options);
  Intrinsics refined = k;
  bundle_adjust(observations, model, k, options, options.refine_intrinsics, &refined, &rms);
  if (options.refine_intrinsics) {
    k = refined;
    result.project.camera.fx = k.fx;
    result.project.camera.fy = k.fy;
    result.project.camera.cx = k.cx;
    result.project.camera.cy = k.cy;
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
  if (!result.unregistered.empty()) {
    result.diagnostics.push_back({"partial_solve",
                                  std::to_string(result.unregistered.size()) + " of " +
                                      std::to_string(frames.size()) + " frames have no pose",
                                  -1, -1});
  }
  return result;
}

namespace detail {

void sfm_retriangulate(const TrackViews& by_track, SfmModel& model, const Intrinsics& k,
                       const SfmOptions& options) {
  Model m{model.cameras, model.points};
  retriangulate_all(by_track, m, k, options);
  model.points = std::move(m.points);
}

bool sfm_bundle_adjust(const FrameObservationMap& observations, SfmModel& model,
                       const Intrinsics& k, const SfmOptions& options, bool free_intrinsics,
                       Intrinsics* refined, double* rms) {
  Model m{model.cameras, model.points};
  const bool ok = bundle_adjust(observations, m, k, options, free_intrinsics, refined, rms);
  model.cameras = std::move(m.cameras);
  model.points = std::move(m.points);
  return ok;
}

double residual_parallax_degrees(const std::vector<Match>& matches, const Intrinsics& k) {
  if (matches.size() < 8 || !(k.fx > 0.0) || !(k.fy > 0.0)) {
    return 0.0;
  }
  std::vector<cv::Point2d> a;
  std::vector<cv::Point2d> b;
  a.reserve(matches.size());
  b.reserve(matches.size());
  for (const Match& m : matches) {
    a.emplace_back(m.a.x(), m.a.y());
    b.emplace_back(m.b.x(), m.b.y());
  }
  cv::Mat h;
  try {
    h = cv::findHomography(a, b, cv::RANSAC, 2.0);
  } catch (const cv::Exception&) {
    return 0.0;
  }
  if (h.empty()) {
    return 0.0;
  }
  std::vector<double> off;
  off.reserve(matches.size());
  for (std::size_t i = 0; i < a.size(); ++i) {
    const double w = h.at<double>(2, 0) * a[i].x + h.at<double>(2, 1) * a[i].y + h.at<double>(2, 2);
    if (std::abs(w) < 1e-12) {
      continue;
    }
    const double x = (h.at<double>(0, 0) * a[i].x + h.at<double>(0, 1) * a[i].y + h.at<double>(0, 2)) / w;
    const double y = (h.at<double>(1, 0) * a[i].x + h.at<double>(1, 1) * a[i].y + h.at<double>(1, 2)) / w;
    off.push_back(std::hypot(x - b[i].x, y - b[i].y));
  }
  if (off.empty()) {
    return 0.0;
  }
  const auto mid = off.begin() + static_cast<std::ptrdiff_t>(off.size() / 2);
  std::nth_element(off.begin(), mid, off.end());
  const double focal = 0.5 * (k.fx + k.fy);
  return std::atan(*mid / focal) * 180.0 / 3.14159265358979323846;
}

}  // namespace detail

}  // namespace librecam
