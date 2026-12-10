#include "librecam/mocap_align.hpp"

#include <ceres/ceres.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <Eigen/SVD>
#include <limits>
#include <numeric>

namespace librecam {

namespace {

/// One observation: a bound tracker on a plate frame, with the joint's clip position at that frame's clip time.
struct Seen {
  int frame = 0;
  int track = 0;
  int joint = 0;
  Vec2 uv = Vec2::Zero();
  Vec3 x = Vec3::Zero();  ///< Clip position.
};

struct Camera {
  Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
  Vec3 t = Vec3::Zero();
};

std::map<int, Sophus::SE3d> camera_poses(const Project& project) {
  std::map<int, Sophus::SE3d> out;
  for (const FramePose& p : project.poses) {
    out[p.frame] = p.camera_from_world;
  }
  return out;
}

Eigen::Matrix3d skew(const Vec3& v) {
  Eigen::Matrix3d m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}

/// The plate frame's camera that a target point is seen through: the solved one for a world clip, the identity for
/// a camera clip (the target is the camera's own frame).
Camera camera_for(MocapSpace space, const Sophus::SE3d& camera_from_world) {
  Camera c;
  if (space == MocapSpace::kWorld) {
    c.r = camera_from_world.rotationMatrix();
    c.t = camera_from_world.translation();
  }
  return c;
}

std::vector<Seen> gather(const Project& project, const MocapClip& clip, const std::vector<MocapBinding>& bindings,
                         double rate, double offset) {
  std::map<int, std::vector<int>> joints_of;
  for (const MocapBinding& b : bindings) {
    if (b.joint >= 0 && b.joint < static_cast<int>(clip.joints.size())) {
      joints_of[b.track].push_back(b.joint);
    }
  }
  std::set<int> solved;
  for (const FramePose& p : project.poses) {
    solved.insert(p.frame);
  }
  std::vector<Seen> out;
  for (const Track& t : project.tracks) {
    const auto j = joints_of.find(t.id);
    if (j == joints_of.end() || !(t.weight > 0.0)) {
      continue;
    }
    for (const Observation& o : t.observations) {
      if (!solved.contains(o.frame) || !o.uv.allFinite()) {
        continue;
      }
      for (const int joint : j->second) {
        if (const auto x = clip_position(clip, joint, (o.frame - offset) / rate)) {
          out.push_back(Seen{o.frame, t.id, joint, o.uv, *x});
        }
      }
    }
  }
  return out;
}

/// Nearest scaled rotation to M: returns (s, R) with M ~ s R.
std::pair<double, Eigen::Matrix3d> scaled_rotation(const Eigen::Matrix3d& m) {
  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(m, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d d = Eigen::Matrix3d::Identity();
  d(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant() < 0.0 ? -1.0 : 1.0;
  const Eigen::Matrix3d r = svd.matrixU() * d * svd.matrixV().transpose();
  return {svd.singularValues().mean(), r};
}

/// Least-squares translation for a known s R: every ray must pass through the camera-space point.
Vec3 solve_translation(const std::vector<Seen>& seen, const std::map<int, Sophus::SE3d>& cams, const CameraDef& k,
                       MocapSpace space, double s, const Eigen::Matrix3d& r) {
  Eigen::Matrix3d ata = Eigen::Matrix3d::Zero();
  Vec3 atb = Vec3::Zero();
  for (const Seen& o : seen) {
    const Camera c = camera_for(space, cams.at(o.frame));
    const Vec3 b = Vec3((o.uv.x() - k.cx) / k.fx, (o.uv.y() - k.cy) / k.fy, 1.0).normalized();
    const Eigen::Matrix3d a = skew(b) * c.r;
    const Vec3 rhs = -skew(b) * (c.r * (s * r * o.x) + c.t);
    ata += a.transpose() * a;
    atb += a.transpose() * rhs;
  }
  return ata.ldlt().solve(atb);
}

/// Linear start: s R and t from every ray at once (12 unknowns). Nothing when the evidence is degenerate.
std::optional<MocapAlignment> linear_start(const std::vector<Seen>& seen, const std::map<int, Sophus::SE3d>& cams,
                                           const CameraDef& k, const MocapAlignOptions& options) {
  if (static_cast<int>(seen.size()) < 6) {
    return std::nullopt;
  }
  const auto n = static_cast<Eigen::Index>(seen.size());
  Eigen::MatrixXd a(3 * n, 12);
  Eigen::VectorXd rhs(3 * n);
  for (Eigen::Index i = 0; i < n; ++i) {
    const Seen& o = seen[static_cast<std::size_t>(i)];
    const Camera c = camera_for(options.space, cams.at(o.frame));
    const Vec3 b = Vec3((o.uv.x() - k.cx) / k.fx, (o.uv.y() - k.cy) / k.fy, 1.0).normalized();
    const Eigen::Matrix3d bc = skew(b) * c.r;
    for (int col = 0; col < 3; ++col) {
      a.block<3, 3>(3 * i, 3 * col) = bc * o.x[col];  // vec(M), column-major
    }
    a.block<3, 3>(3 * i, 9) = bc;
    rhs.segment<3>(3 * i) = -skew(b) * c.t;
  }
  Eigen::VectorXd v;
  if (options.space == MocapSpace::kWorld) {
    v = a.colPivHouseholderQr().solve(rhs);
  } else {
    // Homogeneous (the camera is at the origin): the solution is known up to its size, which the units fix.
    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(a, Eigen::ComputeThinV);
    v = svd.matrixV().col(11);
  }
  if (!v.allFinite()) {
    return std::nullopt;
  }
  Eigen::Matrix3d m;
  for (int col = 0; col < 3; ++col) {
    m.col(col) = v.segment<3>(3 * col);
  }
  Vec3 t = v.segment<3>(9);
  if (options.space == MocapSpace::kCamera) {
    // In front of the camera on most observations.
    int front = 0;
    for (const Seen& o : seen) {
      front += (m * o.x + t).z() > 0.0 ? 1 : 0;
    }
    if (2 * front < static_cast<int>(seen.size())) {
      m = -m;
      t = -t;
    }
  }
  auto [s, r] = scaled_rotation(m);
  if (!(s > 0.0) || !std::isfinite(s)) {
    return std::nullopt;
  }
  if (options.space == MocapSpace::kCamera || !options.solve_scale) {
    s = options.units_scale;
  }
  MocapAlignment out;
  out.space = options.space;
  out.scale = s;
  out.rotation = r;
  out.translation = solve_translation(seen, cams, k, options.space, s, r);
  return out;
}

struct MocapCost {
  MocapCost(const Vec3& x, const Camera& c, const CameraDef& k, const Vec2& uv)
      : x_(x), r_(c.r), t_(c.t), fx_(k.fx), fy_(k.fy), cx_(k.cx), cy_(k.cy), uv_(uv) {}

  template <typename T>
  bool operator()(const T* q, const T* t, const T* log_s, const T* drift, T* residual) const {
    const Eigen::Quaternion<T> rot(q[3], q[0], q[1], q[2]);
    const Eigen::Matrix<T, 3, 1> target = exp(log_s[0]) * (rot * x_.cast<T>()) +
                                          Eigen::Matrix<T, 3, 1>(t[0], t[1], t[2]) +
                                          Eigen::Matrix<T, 3, 1>(drift[0], drift[1], drift[2]);
    const Eigen::Matrix<T, 3, 1> xc = r_.cast<T>() * target + t_.cast<T>();
    const T z = xc.z() > T(1e-6) ? xc.z() : T(1e-6);
    residual[0] = T(fx_) * xc.x() / z + T(cx_) - T(uv_.x());
    residual[1] = T(fy_) * xc.y() / z + T(cy_) - T(uv_.y());
    return true;
  }

 private:
  Vec3 x_;
  Eigen::Matrix3d r_;
  Vec3 t_;
  double fx_, fy_, cx_, cy_;
  Vec2 uv_;
};

struct DriftSmooth {
  explicit DriftSmooth(double w) : w_(w) {}
  template <typename T>
  bool operator()(const T* a, const T* b, const T* c, T* r) const {
    for (int i = 0; i < 3; ++i) {
      r[i] = T(w_) * (a[i] - T(2) * b[i] + c[i]);
    }
    return true;
  }
  double w_;
};

struct DriftShrink {
  explicit DriftShrink(double w) : w_(w) {}
  template <typename T>
  bool operator()(const T* a, T* r) const {
    for (int i = 0; i < 3; ++i) {
      r[i] = T(w_) * a[i];
    }
    return true;
  }
  double w_;
};

/// Robust refinement of an alignment on the observations; returns the mean robust cost per observation.
double refine(const std::vector<Seen>& seen, const std::map<int, Sophus::SE3d>& cams, const CameraDef& k,
              const MocapAlignOptions& options, MocapAlignment& a, bool hold_scale, bool with_drift) {
  Eigen::Quaterniond q0(a.rotation);
  q0.normalize();
  std::array<double, 4> q = {q0.x(), q0.y(), q0.z(), q0.w()};
  std::array<double, 3> t = {a.translation.x(), a.translation.y(), a.translation.z()};
  std::array<double, 1> log_s = {std::log(a.scale)};
  std::array<double, 3> zero = {0, 0, 0};
  std::map<int, std::array<double, 3>> drift;
  if (with_drift && !seen.empty()) {
    int lo = std::numeric_limits<int>::max();
    int hi = std::numeric_limits<int>::min();
    for (const Seen& o : seen) {
      lo = std::min(lo, o.frame);
      hi = std::max(hi, o.frame);
    }
    for (int f = lo; f <= hi; ++f) {
      const auto old = a.drift.find(f);
      drift[f] = old != a.drift.end() ? std::array<double, 3>{old->second.x(), old->second.y(), old->second.z()}
                                      : std::array<double, 3>{0, 0, 0};
    }
  }
  ceres::Problem problem;
  for (const Seen& o : seen) {
    const Camera c = camera_for(options.space, cams.at(o.frame));
    double* d = with_drift ? drift.at(o.frame).data() : zero.data();
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<MocapCost, 2, 4, 3, 1, 3>(new MocapCost(o.x, c, k, o.uv)),
                             make_loss(options.loss), q.data(), t.data(), log_s.data(), d);
  }
  if (problem.NumResidualBlocks() == 0) {
    return std::numeric_limits<double>::infinity();
  }
  problem.SetManifold(q.data(), new ceres::EigenQuaternionManifold);
  if (hold_scale) {
    problem.SetParameterBlockConstant(log_s.data());
  }
  if (!with_drift) {
    problem.SetParameterBlockConstant(zero.data());
  } else {
    // Weights in pixels: a drift d at the actor's distance z moves the picture by about f d / z.
    std::vector<double> depth;
    for (const Seen& o : seen) {
      const Camera c = camera_for(options.space, cams.at(o.frame));
      depth.push_back((c.r * (a.scale * a.rotation * o.x + a.translation) + c.t).z());
    }
    std::nth_element(depth.begin(), depth.begin() + static_cast<std::ptrdiff_t>(depth.size() / 2), depth.end());
    const double z = std::max(1e-6, std::abs(depth[depth.size() / 2]));
    const double px = 0.5 * (k.fx + k.fy) / z;
    for (auto it = drift.begin(); it != drift.end(); ++it) {
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<DriftShrink, 3, 3>(new DriftShrink(options.drift_prior * px)),
                               nullptr, it->second.data());
      const auto n1 = std::next(it);
      if (n1 == drift.end() || std::next(n1) == drift.end()) {
        continue;
      }
      const auto n2 = std::next(n1);
      problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<DriftSmooth, 3, 3, 3, 3>(new DriftSmooth(options.drift_smoothness * px)),
          nullptr, it->second.data(), n1->second.data(), n2->second.data());
    }
  }
  ceres::Solver::Options solver;
  solver.max_num_iterations = options.iterations;
  solver.linear_solver_type = with_drift ? ceres::SPARSE_NORMAL_CHOLESKY : ceres::DENSE_QR;
  solver.num_threads = 1;  // deterministic
  ceres::Solver::Summary summary;
  ceres::Solve(solver, &problem, &summary);
  Eigen::Quaterniond qq(q[3], q[0], q[1], q[2]);
  qq.normalize();
  a.rotation = qq.toRotationMatrix();
  a.translation = Vec3(t[0], t[1], t[2]);
  a.scale = std::exp(log_s[0]);
  if (with_drift) {
    a.drift.clear();
    for (const auto& [f, d] : drift) {
      a.drift[f] = Vec3(d[0], d[1], d[2]);
    }
  }
  return summary.final_cost / static_cast<double>(seen.size());
}

Vec3 drift_at(const MocapAlignment& a, int frame) {
  if (a.drift.empty()) {
    return Vec3::Zero();
  }
  const auto it = a.drift.lower_bound(frame);
  if (it == a.drift.end()) {
    return std::prev(it)->second;
  }
  return it->second;  // frames before the first take the first; frames are contiguous inside
}

/// The target-space point of a clip point on a plate frame.
Vec3 to_target(const MocapAlignment& a, const Vec3& x, int frame) {
  return a.scale * (a.rotation * x) + a.translation + drift_at(a, frame);
}

std::optional<Vec2> project_target(const MocapAlignment& a, const std::map<int, Sophus::SE3d>& cams,
                                   const CameraDef& k, const Vec3& x, int frame) {
  const auto cam = cams.find(frame);
  if (cam == cams.end()) {
    return std::nullopt;
  }
  const Camera c = camera_for(a.space, cam->second);
  const Vec3 xc = c.r * to_target(a, x, frame) + c.t;
  if (!(xc.z() > 1e-9)) {
    return std::nullopt;
  }
  return Vec2(k.fx * xc.x() / xc.z() + k.cx, k.fy * xc.y() / xc.z() + k.cy);
}

void report(const std::vector<Seen>& seen, const std::map<int, Sophus::SE3d>& cams, const CameraDef& k,
            MocapAlignment& a) {
  double sum = 0.0;
  int n = 0;
  std::map<int, std::pair<double, int>> per_track;
  std::map<int, std::pair<double, int>> per_frame;
  for (const Seen& o : seen) {
    const auto uv = project_target(a, cams, k, o.x, o.frame);
    if (!uv) {
      continue;
    }
    const double d2 = (*uv - o.uv).squaredNorm();
    sum += d2;
    ++n;
    per_track[o.track].first += d2;
    ++per_track[o.track].second;
    per_frame[o.frame].first += d2;
    ++per_frame[o.frame].second;
  }
  a.observations = n;
  a.rms_px = n > 0 ? std::sqrt(sum / n) : 0.0;
  a.track_rms_px.clear();
  a.frame_rms_px.clear();
  for (const auto& [t, sn] : per_track) {
    a.track_rms_px[t] = std::sqrt(sn.first / sn.second);
  }
  for (const auto& [f, sn] : per_frame) {
    a.frame_rms_px[f] = std::sqrt(sn.first / sn.second);
  }
}

nlohmann::json mat_json(const Eigen::Matrix3d& m) {
  return {{m(0, 0), m(0, 1), m(0, 2)}, {m(1, 0), m(1, 1), m(1, 2)}, {m(2, 0), m(2, 1), m(2, 2)}};
}

}  // namespace

std::optional<Vec3> clip_position(const MocapClip& clip, int joint, double clip_time) {
  const int n = clip.frame_count();
  if (n == 0 || joint < 0 || joint >= static_cast<int>(clip.joints.size()) || !std::isfinite(clip_time) ||
      clip_time < -1e-9 || clip_time > n - 1 + 1e-9) {
    return std::nullopt;
  }
  const double c = std::clamp(clip_time, 0.0, static_cast<double>(n - 1));
  const int i0 = std::min(static_cast<int>(std::floor(c)), n - 1);
  const int i1 = std::min(i0 + 1, n - 1);
  const double w = c - i0;
  const Vec3& a = clip.positions[static_cast<std::size_t>(i0)][static_cast<std::size_t>(joint)];
  const Vec3& b = clip.positions[static_cast<std::size_t>(i1)][static_cast<std::size_t>(joint)];
  if (!a.allFinite() || (w > 0.0 && !b.allFinite())) {
    return std::nullopt;
  }
  return w > 0.0 ? Vec3((1.0 - w) * a + w * b) : a;
}

std::optional<Vec3> mocap_world_position(const MocapClip& clip, const MocapAlignment& a,
                                         const std::map<int, Sophus::SE3d>& camera_from_world, int joint,
                                         int plate_frame) {
  const auto x = clip_position(clip, joint, mocap_clip_time(a, plate_frame));
  if (!x) {
    return std::nullopt;
  }
  const Vec3 target = to_target(a, *x, plate_frame);
  if (a.space == MocapSpace::kWorld) {
    return target;
  }
  const auto cam = camera_from_world.find(plate_frame);
  if (cam == camera_from_world.end()) {
    return std::nullopt;
  }
  return cam->second.inverse() * target;
}

MocapAlignment mocap_initial_alignment(MocapSpace space, const std::string& convention, double units_scale,
                                       double rate, double offset, const Vec3& world_up) {
  MocapAlignment a;
  a.space = space;
  a.scale = units_scale;
  a.rate = rate;
  a.offset = offset;
  if (space == MocapSpace::kCamera) {
    if (convention == "opengl") {
      a.rotation = Vec3(1, -1, -1).asDiagonal();
    }
    // A body a few metres in front of the camera, whatever the clip's own placement.
  } else {
    const Vec3 clip_up = convention == "z_up" ? Vec3(0, 0, 1) : Vec3(0, 1, 0);
    a.rotation = Eigen::Quaterniond::FromTwoVectors(clip_up, world_up.normalized()).toRotationMatrix();
  }
  return a;
}

Result<MocapAlignment> align_mocap(const Project& project, const MocapClip& clip,
                                   const std::vector<MocapBinding>& bindings, const MocapAlignOptions& options) {
  const CameraDef& k = project.camera;
  if (!(k.fx > 0.0) || !(k.fy > 0.0)) {
    return Error{"mocap: the camera has no focal length"};
  }
  if (project.poses.empty()) {
    return Error{"mocap: solve the camera first"};
  }
  if (clip.frame_count() == 0) {
    return Error{"mocap: the clip has no frames"};
  }
  if (!(options.rate > 0.0) || !std::isfinite(options.rate) || !std::isfinite(options.offset) ||
      !(options.units_scale > 0.0) || options.search_frames < 0 || options.search_frames > 100000) {
    return Error{"mocap: the rate and units must be positive and the offset finite"};
  }
  const std::map<int, Sophus::SE3d> cams = camera_poses(project);

  // Whole-frame offsets: a linear start for each, ranked by the median distance of the picture to the tracks.
  struct Candidate {
    double offset;
    double score;
    MocapAlignment start;
  };
  std::vector<Candidate> candidates;
  std::size_t most_seen = 0;
  for (int d = -options.search_frames; d <= options.search_frames; ++d) {
    const double offset = options.offset + d;
    const std::vector<Seen> seen = gather(project, clip, bindings, options.rate, offset);
    if (static_cast<int>(seen.size()) < options.min_observations) {
      continue;
    }
    auto start = linear_start(seen, cams, k, options);
    if (!start) {
      continue;
    }
    start->rate = options.rate;
    start->offset = offset;
    std::vector<double> err;
    for (const Seen& o : seen) {
      const auto uv = project_target(*start, cams, k, o.x, o.frame);
      err.push_back(uv ? (*uv - o.uv).norm() : 1e9);
    }
    std::nth_element(err.begin(), err.begin() + static_cast<std::ptrdiff_t>(err.size() / 2), err.end());
    candidates.push_back(Candidate{offset, err[err.size() / 2], *start});
    most_seen = std::max(most_seen, seen.size());
  }
  if (candidates.empty()) {
    return Error{"mocap: too few observations of the bound trackers over the clip (" +
                 std::to_string(options.min_observations) +
                 " needed): bind more trackers, or check the frame offset and rate"};
  }
  std::ranges::sort(candidates, [](const Candidate& a, const Candidate& b) { return a.score < b.score; });

  // Refine the best few and keep the lowest robust cost (only offsets that see most of the evidence compete).
  const bool hold_scale = options.space == MocapSpace::kCamera || !options.solve_scale;
  MocapAlignment best;
  double best_cost = std::numeric_limits<double>::infinity();
  for (std::size_t c = 0; c < std::min<std::size_t>(3, candidates.size()); ++c) {
    MocapAlignment a = candidates[c].start;
    const std::vector<Seen> seen = gather(project, clip, bindings, options.rate, a.offset);
    if (2 * seen.size() < most_seen) {
      continue;
    }
    const double cost = refine(seen, cams, k, options, a, hold_scale, false);
    if (cost < best_cost) {
      best_cost = cost;
      best = a;
    }
  }
  if (!std::isfinite(best_cost)) {
    return Error{"mocap: the alignment did not converge"};
  }

  // A fraction of a frame: golden-section search on the refined cost within a frame either side.
  if (options.refine_offset) {
    const auto cost_at = [&](double offset, MocapAlignment& a) {
      a.offset = offset;
      const std::vector<Seen> seen = gather(project, clip, bindings, options.rate, offset);
      if (2 * seen.size() < most_seen) {
        return std::numeric_limits<double>::infinity();
      }
      return refine(seen, cams, k, options, a, hold_scale, false);
    };
    const double g = (std::sqrt(5.0) - 1.0) / 2.0;
    double lo = best.offset - 1.0;
    double hi = best.offset + 1.0;
    MocapAlignment a1 = best;
    MocapAlignment a2 = best;
    double x1 = hi - g * (hi - lo);
    double x2 = lo + g * (hi - lo);
    double f1 = cost_at(x1, a1);
    double f2 = cost_at(x2, a2);
    for (int it = 0; it < 14; ++it) {
      if (f1 < f2) {
        hi = x2;
        x2 = x1;
        f2 = f1;
        a2 = a1;
        x1 = hi - g * (hi - lo);
        a1 = a2;
        f1 = cost_at(x1, a1);
      } else {
        lo = x1;
        x1 = x2;
        f1 = f2;
        a1 = a2;
        x2 = lo + g * (hi - lo);
        a2 = a1;
        f2 = cost_at(x2, a2);
      }
    }
    const MocapAlignment& pick = f1 < f2 ? a1 : a2;
    if (std::min(f1, f2) < best_cost) {
      best = pick;
      best_cost = std::min(f1, f2);
    }
  }

  const std::vector<Seen> seen = gather(project, clip, bindings, options.rate, best.offset);
  if (options.correct_drift) {
    refine(seen, cams, k, options, best, hold_scale, true);
  }
  best.rate = options.rate;
  best.space = options.space;
  best.bindings = bindings;
  report(seen, cams, k, best);

  // Is the scale measured? Hold it 5% off either way and let the rest settle: a measured scale costs clearly more.
  if (options.space == MocapSpace::kWorld && options.solve_scale) {
    double worse = std::numeric_limits<double>::infinity();
    for (const double f : {1.05, 1.0 / 1.05}) {
      MocapAlignment probe = best;
      probe.scale *= f;
      probe.drift.clear();
      worse = std::min(worse, refine(seen, cams, k, options, probe, true, false));
    }
    MocapAlignment again = best;
    again.drift.clear();
    const double here = refine(seen, cams, k, options, again, true, false);
    best.scale_measured = worse > 1.02 * here + 1e-12;
    if (!best.scale_measured) {
      best.notes.push_back("the camera barely moves against the actor, so the scale (and the distance) is not "
                           "measured; set the clip's units and align with the scale held");
    }
  } else if (options.space == MocapSpace::kCamera) {
    best.notes.push_back("a camera clip's distance is not measured by the picture: its scale is the clip's units");
  }
  if (!best.drift.empty()) {
    double largest = 0.0;
    for (const auto& [f, d] : best.drift) {
      largest = std::max(largest, d.norm());
    }
    best.notes.push_back("drift corrected: up to " + std::to_string(largest) + " scene units");
  }
  return best;
}

std::vector<MocapBinding> propose_mocap_bindings(const Project& project, const MocapClip& clip,
                                                 const MocapAlignment& a, const std::set<int>& skip, double max_px,
                                                 int min_frames) {
  const std::map<int, Sophus::SE3d> cams = camera_poses(project);
  const CameraDef& k = project.camera;
  std::vector<MocapBinding> out;
  if (!(k.fx > 0.0)) {
    return out;
  }
  // Joints that sit at the same place as another (an end site with no offset) are not told apart: skip the copies.
  std::vector<int> joints;
  for (int j = 0; j < static_cast<int>(clip.joints.size()); ++j) {
    bool same = false;
    for (const int other : joints) {
      double d = 0.0;
      int n = 0;
      for (int f = 0; f < clip.frame_count(); f += std::max(1, clip.frame_count() / 20)) {
        const Vec3& p = clip.positions[static_cast<std::size_t>(f)][static_cast<std::size_t>(j)];
        const Vec3& q = clip.positions[static_cast<std::size_t>(f)][static_cast<std::size_t>(other)];
        if (p.allFinite() && q.allFinite()) {
          d += (p - q).norm();
          ++n;
        }
      }
      same = same || (n > 0 && d / n < 1e-9);
    }
    if (!same) {
      joints.push_back(j);
    }
  }
  // A point with a solved 3D position is part of the still set, not of the actor.
  std::set<int> still;
  for (const PointEntry& p : project.points) {
    still.insert(p.track_id);
  }
  for (const Track& t : project.tracks) {
    if (skip.contains(t.id) || still.contains(t.id) || !(t.weight > 0.0)) {
      continue;
    }
    // A sample of its frames settles the median, and keeps long shots quick.
    const std::size_t step = std::max<std::size_t>(1, t.observations.size() / 48);
    std::vector<std::pair<double, int>> ranked;
    for (const int j : joints) {
      std::vector<double> d;
      for (std::size_t i = 0; i < t.observations.size(); i += step) {
        const Observation& o = t.observations[i];
        const auto x = clip_position(clip, j, mocap_clip_time(a, o.frame));
        if (!x) {
          continue;
        }
        if (const auto uv = project_target(a, cams, k, *x, o.frame)) {
          d.push_back((*uv - o.uv).norm());
        }
      }
      if (static_cast<int>(d.size()) < min_frames) {
        continue;
      }
      std::nth_element(d.begin(), d.begin() + static_cast<std::ptrdiff_t>(d.size() / 2), d.end());
      ranked.emplace_back(d[d.size() / 2], j);
    }
    if (ranked.empty()) {
      continue;
    }
    std::ranges::sort(ranked);
    const bool clear = ranked.size() == 1 || ranked[0].first < 0.6 * ranked[1].first;
    if (ranked[0].first <= max_px && clear) {
      out.push_back(MocapBinding{t.id, ranked[0].second});
    }
  }
  return out;
}

nlohmann::json mocap_alignment_to_json(const MocapAlignment& a) {
  nlohmann::json drift = nlohmann::json::array();
  for (const auto& [f, d] : a.drift) {
    drift.push_back({f, d.x(), d.y(), d.z()});
  }
  nlohmann::json bindings = nlohmann::json::array();
  for (const MocapBinding& b : a.bindings) {
    bindings.push_back({{"track", b.track}, {"joint", b.joint}});
  }
  nlohmann::json tracks = nlohmann::json::object();
  for (const auto& [t, r] : a.track_rms_px) {
    tracks[std::to_string(t)] = r;
  }
  return {{"space", a.space == MocapSpace::kWorld ? "world" : "camera"},
          {"scale", a.scale},
          {"rotation", mat_json(a.rotation)},
          {"translation", {a.translation.x(), a.translation.y(), a.translation.z()}},
          {"rate", a.rate},
          {"offset", a.offset},
          {"drift", drift},
          {"scale_measured", a.scale_measured},
          {"rms_px", a.rms_px},
          {"observations", a.observations},
          {"track_rms_px", tracks},
          {"bindings", bindings},
          {"notes", a.notes}};
}

Result<MocapAlignment> mocap_alignment_from_json(const nlohmann::json& j) {
  try {
    MocapAlignment a;
    const std::string space = j.at("space").get<std::string>();
    if (space != "world" && space != "camera") {
      return Error{"mocap alignment: \"space\" is \"world\" or \"camera\""};
    }
    a.space = space == "world" ? MocapSpace::kWorld : MocapSpace::kCamera;
    a.scale = j.at("scale").get<double>();
    const auto& r = j.at("rotation");
    for (int i = 0; i < 3; ++i) {
      for (int c = 0; c < 3; ++c) {
        a.rotation(i, c) = r.at(static_cast<std::size_t>(i)).at(static_cast<std::size_t>(c)).get<double>();
      }
    }
    const auto& t = j.at("translation");
    a.translation = Vec3(t.at(0).get<double>(), t.at(1).get<double>(), t.at(2).get<double>());
    a.rate = j.at("rate").get<double>();
    a.offset = j.at("offset").get<double>();
    if (!(a.scale > 0.0) || !(a.rate > 0.0) || !a.rotation.allFinite() || !a.translation.allFinite() ||
        !std::isfinite(a.offset) || std::abs(a.rotation.determinant() - 1.0) > 1e-6) {
      return Error{"mocap alignment: the transform is not valid"};
    }
    for (const auto& d : j.value("drift", nlohmann::json::array())) {
      a.drift[d.at(0).get<int>()] = Vec3(d.at(1).get<double>(), d.at(2).get<double>(), d.at(3).get<double>());
    }
    for (const auto& b : j.value("bindings", nlohmann::json::array())) {
      a.bindings.push_back(MocapBinding{b.at("track").get<int>(), b.at("joint").get<int>()});
    }
    a.scale_measured = j.value("scale_measured", false);
    a.rms_px = j.value("rms_px", 0.0);
    a.observations = j.value("observations", 0);
    const nlohmann::json per_track = j.value("track_rms_px", nlohmann::json::object());  // kept: items() refers to it
    for (const auto& [key, value] : per_track.items()) {
      a.track_rms_px[std::stoi(key)] = value.get<double>();
    }
    if (j.contains("notes")) {
      a.notes = j.at("notes").get<std::vector<std::string>>();
    }
    return a;
  } catch (const std::exception& e) {
    return Error{std::string("mocap alignment: ") + e.what()};
  }
}

MocapMotion aligned_motion(const MocapClip& clip, const MocapAlignment& a,
                           const std::map<int, Sophus::SE3d>& camera_from_world, int first, int last) {
  MocapMotion out;
  out.scale = a.scale;
  for (int f = first; f <= last; ++f) {
    const double ct = mocap_clip_time(a, f);
    if (ct < -1e-9 || ct > clip.frame_count() - 1 + 1e-9) {
      continue;
    }
    Eigen::Matrix3d world_rot = a.rotation;
    Vec3 world_t = a.translation + drift_at(a, f);
    if (a.space == MocapSpace::kCamera) {
      const auto cam = camera_from_world.find(f);
      if (cam == camera_from_world.end()) {
        continue;
      }
      const Sophus::SE3d w = cam->second.inverse();
      world_rot = w.rotationMatrix() * a.rotation;
      world_t = w * world_t;
    }
    MocapPose pose;
    if (!clip.has_motion()) {
      for (int j = 0; j < static_cast<int>(clip.joints.size()); ++j) {
        const auto x = clip_position(clip, j, ct);
        pose.positions.push_back(x ? Vec3(a.scale * (world_rot * *x) + world_t)
                                   : Vec3::Constant(std::numeric_limits<double>::quiet_NaN()));
      }
    } else {
      // The joints' local turns and places on the two clip frames around this time, blended, then chained.
      const double c = std::clamp(ct, 0.0, static_cast<double>(clip.frame_count() - 1));
      const int i0 = static_cast<int>(std::floor(c));
      const int i1 = std::min(i0 + 1, clip.frame_count() - 1);
      const double w = c - i0;
      const std::vector<Sophus::SE3d> f0 = bvh_joint_frames(clip, clip.motion[static_cast<std::size_t>(i0)]);
      const std::vector<Sophus::SE3d> f1 = bvh_joint_frames(clip, clip.motion[static_cast<std::size_t>(i1)]);
      for (std::size_t n = 0; n < clip.joints.size(); ++n) {
        const int p = clip.joints[n].parent;
        const auto local = [&](const std::vector<Sophus::SE3d>& g) {
          return p < 0 ? g[n] : g[static_cast<std::size_t>(p)].inverse() * g[n];
        };
        const Sophus::SE3d l0 = local(f0);
        const Sophus::SE3d l1 = local(f1);
        const Eigen::Quaterniond q = l0.unit_quaternion().slerp(w, l1.unit_quaternion());
        const Vec3 t = (1.0 - w) * l0.translation() + w * l1.translation();
        if (p < 0) {
          pose.positions.push_back(a.scale * (world_rot * t) + world_t);
          pose.rotations.push_back(world_rot * q.toRotationMatrix());
        } else {
          const Eigen::Matrix3d& g = pose.rotations[static_cast<std::size_t>(p)];
          pose.positions.push_back(pose.positions[static_cast<std::size_t>(p)] + a.scale * (g * t));
          pose.rotations.push_back(g * q.toRotationMatrix());
        }
      }
    }
    if (std::ranges::any_of(pose.positions, [](const Vec3& x) { return x.allFinite(); })) {
      out.frames.emplace(f, std::move(pose));
    }
  }
  return out;
}

nlohmann::json mocap_motion_to_json(const MocapMotion& motion) {
  nlohmann::json frames = nlohmann::json::object();
  for (const auto& [f, pose] : motion.frames) {
    nlohmann::json p = nlohmann::json::array();
    for (const Vec3& x : pose.positions) {
      p.push_back(x.allFinite() ? nlohmann::json{x.x(), x.y(), x.z()} : nlohmann::json(nullptr));
    }
    nlohmann::json q = nlohmann::json::array();
    for (const Eigen::Matrix3d& r : pose.rotations) {
      const Eigen::Quaterniond u(r);
      q.push_back({u.w(), u.x(), u.y(), u.z()});
    }
    frames[std::to_string(f)] = {{"p", std::move(p)}, {"q", std::move(q)}};
  }
  return {{"scale", motion.scale}, {"frames", std::move(frames)}};
}

std::optional<MocapPose> mocap_pose_from_json(const nlohmann::json& motion, int frame) {
  try {
    const auto frames = motion.find("frames");
    if (frames == motion.end() || !frames->is_object()) {
      return std::nullopt;
    }
    const auto at = frames->find(std::to_string(frame));
    if (at == frames->end()) {
      return std::nullopt;
    }
    MocapPose pose;
    for (const auto& p : at->at("p")) {
      pose.positions.push_back(p.is_null()
                                   ? Vec3(Vec3::Constant(std::numeric_limits<double>::quiet_NaN()))
                                   : Vec3(p.at(0).get<double>(), p.at(1).get<double>(), p.at(2).get<double>()));
    }
    for (const auto& q : at->at("q")) {
      pose.rotations.push_back(Eigen::Quaterniond(q.at(0).get<double>(), q.at(1).get<double>(),
                                                  q.at(2).get<double>(), q.at(3).get<double>())
                                   .normalized()
                                   .toRotationMatrix());
    }
    return pose;
  } catch (const nlohmann::json::exception&) {
    return std::nullopt;
  }
}

MocapMotion mocap_motion_from_json(const nlohmann::json& motion) {
  MocapMotion out;
  if (!motion.is_object()) {
    return out;
  }
  out.scale = motion.value("scale", 1.0);
  const nlohmann::json frames = motion.value("frames", nlohmann::json::object());
  for (const auto& [key, value] : frames.items()) {
    int f = 0;
    const auto [end, ec] = std::from_chars(key.data(), key.data() + key.size(), f);
    if (ec == std::errc() && end == key.data() + key.size()) {
      if (auto pose = mocap_pose_from_json(motion, f)) {
        out.frames.emplace(f, std::move(*pose));
      }
    }
  }
  return out;
}

Result<std::string> motion_bvh(const MocapClip& clip, const MocapMotion& motion, double plate_fps,
                               const Eigen::Matrix3d& out_from_world, double out_scale) {
  if (!clip.has_motion()) {
    return Error{"mocap: only a BVH clip can be written as BVH (export the aligned joints instead)"};
  }
  if (!(plate_fps > 0.0) || !(out_scale > 0.0)) {
    return Error{"mocap: the frame rate and scale must be valid"};
  }
  const auto is_rotation = [](BvhChannel c) {
    return c == BvhChannel::kXrotation || c == BvhChannel::kYrotation || c == BvhChannel::kZrotation;
  };
  // The written hierarchy: offsets scaled; every root moves (position channels first); each joint turns in its own
  // order, or Z X Y where the clip gave it fewer than three turns.
  const double s = motion.scale * out_scale;
  MocapClip out = clip;
  out.channel_count = 0;
  for (std::size_t n = 0; n < out.joints.size(); ++n) {
    MocapJoint& j = out.joints[n];
    if (!j.end_site) {
      std::vector<BvhChannel> rot;
      std::vector<BvhChannel> pos;
      for (const BvhChannel c : clip.joints[n].channels) {
        (is_rotation(c) ? rot : pos).push_back(c);
      }
      if (rot.size() != 3) {
        rot = {BvhChannel::kZrotation, BvhChannel::kXrotation, BvhChannel::kYrotation};
      }
      if (j.parent < 0) {
        pos = {BvhChannel::kXposition, BvhChannel::kYposition, BvhChannel::kZposition};
      }
      j.channels = pos;
      j.channels.insert(j.channels.end(), rot.begin(), rot.end());
    }
    j.offset = j.parent < 0 ? Vec3::Zero() : Vec3(s * j.offset);
    j.first_channel = out.channel_count;
    out.channel_count += static_cast<int>(j.channels.size());
  }
  std::vector<std::vector<double>> rows;
  std::vector<std::vector<double>> previous(clip.joints.size());
  for (const auto& [frame, pose] : motion.frames) {
    std::vector<double> row(static_cast<std::size_t>(out.channel_count), 0.0);
    for (std::size_t n = 0; n < out.joints.size(); ++n) {
      const MocapJoint& j = out.joints[n];
      if (j.end_site) {
        continue;
      }
      Eigen::Matrix3d local = pose.rotations[n];
      Vec3 position = out_scale * (out_from_world * pose.positions[n]);
      if (j.parent < 0) {
        local = out_from_world * local;
      } else {
        const auto p = static_cast<std::size_t>(j.parent);
        local = pose.rotations[p].transpose() * local;
        position = out_scale * (pose.rotations[p].transpose() * (pose.positions[n] - pose.positions[p]));
      }
      std::vector<BvhChannel> rot;
      for (const BvhChannel c : j.channels) {
        if (is_rotation(c)) {
          rot.push_back(c);
        }
      }
      const std::vector<double> angles = bvh_angles(rot, local, previous[n]);
      previous[n] = angles;
      std::size_t r = 0;
      for (std::size_t q = 0; q < j.channels.size(); ++q) {
        const auto at = static_cast<std::size_t>(j.first_channel) + q;
        const BvhChannel c = j.channels[q];
        if (is_rotation(c)) {
          row[at] = angles[r++];
        } else {
          const int axis = c == BvhChannel::kXposition ? 0 : c == BvhChannel::kYposition ? 1 : 2;
          row[at] = position[axis] - j.offset[axis];
        }
      }
    }
    rows.push_back(std::move(row));
  }
  if (rows.empty()) {
    return Error{"mocap: the clip has no frames in that range"};
  }
  return write_bvh(out, rows, 1.0 / plate_fps);
}

nlohmann::json motion_joints_json(const MocapClip& clip, const MocapMotion& motion,
                                  const Eigen::Matrix3d& out_from_world, double out_scale) {
  nlohmann::json joints = nlohmann::json::array();
  for (const MocapJoint& j : clip.joints) {
    joints.push_back({{"name", j.name}, {"parent", j.parent}});
  }
  nlohmann::json frames = nlohmann::json::array();
  for (const auto& [frame, pose] : motion.frames) {
    nlohmann::json positions = nlohmann::json::array();
    for (const Vec3& x : pose.positions) {
      if (x.allFinite()) {
        const Vec3 p = out_scale * (out_from_world * x);
        positions.push_back({p.x(), p.y(), p.z()});
      } else {
        positions.push_back(nullptr);
      }
    }
    frames.push_back({{"frame", frame}, {"positions", positions}});
  }
  return {{"format", "librecam-mocap-aligned"}, {"version", 1}, {"joints", joints}, {"frames", frames}};
}

}  // namespace librecam
