#include "librecam/planar_group.hpp"

#include <ceres/ceres.h>

#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iterator>
#include <limits>
#include <random>
#include <set>

namespace librecam {

namespace {

constexpr double kRobustSigma = 1.4826;  // standard deviation from the median absolute deviation, for a normal
constexpr int kInterpolateGap = 8;       // a frame between placed frames this far apart gets an interpolated plane
constexpr int kExtrapolate = 3;          // frames past either end that still get one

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

/// Hartley normalisation: centroid to the origin, mean distance sqrt(2).
Eigen::Matrix3d normaliser(const std::vector<Vec2>& pts) {
  Vec2 c = Vec2::Zero();
  for (const Vec2& p : pts) {
    c += p;
  }
  c /= static_cast<double>(pts.size());
  double d = 0.0;
  for (const Vec2& p : pts) {
    d += (p - c).norm();
  }
  d /= static_cast<double>(pts.size());
  const double s = d > 1e-12 ? std::sqrt(2.0) / d : 1.0;
  Eigen::Matrix3d t;
  t << s, 0, -s * c.x(), 0, s, -s * c.y(), 0, 0, 1;
  return t;
}

Eigen::Matrix3d normalised(const Eigen::Matrix3d& h) {
  return std::abs(h(2, 2)) > 1e-15 ? Eigen::Matrix3d(h / h(2, 2)) : Eigen::Matrix3d(h / h.norm());
}

double transfer_error(const Eigen::Matrix3d& h, const Vec2& from, const Vec2& to) {
  const auto m = apply_homography(h, from);
  return m ? (*m - to).norm() : std::numeric_limits<double>::infinity();
}

/// Robust homography from correspondences: RANSAC on 4-point samples (seeded, so a solve is repeatable), then a
/// least-squares refit on the inliers. The inlier indices are returned through `inliers`.
std::optional<Eigen::Matrix3d> ransac_homography(const std::vector<Vec2>& from, const std::vector<Vec2>& to,
                                                 double threshold, std::vector<int>& inliers, unsigned seed) {
  const int n = static_cast<int>(from.size());
  inliers.clear();
  if (n < 4) {
    return std::nullopt;
  }
  if (n == 4) {
    auto h = fit_homography(from, to);
    if (h) {
      inliers = {0, 1, 2, 3};
    }
    return h;
  }
  std::mt19937 rng(seed);
  std::uniform_int_distribution<int> pick(0, n - 1);
  std::optional<Eigen::Matrix3d> best;
  std::vector<int> best_in;
  int needed = 2000;
  for (int it = 0; it < needed && it < 2000; ++it) {
    std::array<int, 4> idx{};
    for (int k = 0; k < 4; ++k) {
      bool fresh = false;
      while (!fresh) {
        idx[k] = pick(rng);
        fresh = std::find(idx.begin(), idx.begin() + k, idx[k]) == idx.begin() + k;
      }
    }
    std::vector<Vec2> a;
    std::vector<Vec2> b;
    for (int k : idx) {
      a.push_back(from[k]);
      b.push_back(to[k]);
    }
    const auto h = fit_homography(a, b);
    if (!h) {
      continue;
    }
    std::vector<int> in;
    for (int i = 0; i < n; ++i) {
      if (transfer_error(*h, from[i], to[i]) < threshold) {
        in.push_back(i);
      }
    }
    if (in.size() > best_in.size()) {
      best_in = std::move(in);
      best = h;
      // Iterations for 99% confidence of an all-inlier sample at this inlier ratio.
      const double w = static_cast<double>(best_in.size()) / n;
      const double p_good = std::pow(w, 4);
      if (p_good > 1.0 - 1e-9) {
        break;
      }
      needed = static_cast<int>(std::ceil(std::log(0.01) / std::log(1.0 - std::max(p_good, 1e-9))));
    }
  }
  if (!best || best_in.size() < 4) {
    return std::nullopt;
  }
  // Refit on the inliers, then take the inliers of the refit (once).
  for (int pass = 0; pass < 2; ++pass) {
    std::vector<Vec2> a;
    std::vector<Vec2> b;
    for (int i : best_in) {
      a.push_back(from[i]);
      b.push_back(to[i]);
    }
    const auto refit = fit_homography(a, b);
    if (!refit) {
      break;
    }
    std::vector<int> in;
    for (int i = 0; i < n; ++i) {
      if (transfer_error(*refit, from[i], to[i]) < threshold) {
        in.push_back(i);
      }
    }
    if (in.size() < best_in.size()) {
      break;
    }
    best = refit;
    best_in = std::move(in);
  }
  inliers = best_in;
  return best;
}

/// Pixel residual of one observation: the plane point carried by the frame's homography (h22 fixed at 1).
struct PlaneCost {
  explicit PlaneCost(Vec2 uv) : uv_(std::move(uv)) {}
  template <typename T>
  bool operator()(const T* h, const T* p, T* r) const {
    using std::abs;
    const T w = h[6] * p[0] + h[7] * p[1] + T(1.0);
    if (abs(w) < T(1e-12)) {
      return false;
    }
    r[0] = (h[0] * p[0] + h[1] * p[1] + h[2]) / w - T(uv_.x());
    r[1] = (h[3] * p[0] + h[4] * p[1] + h[5]) / w - T(uv_.y());
    return true;
  }
  Vec2 uv_;
};

/// The same observation in the reference frame, whose homography is the identity and not a parameter.
struct ReferenceCost {
  explicit ReferenceCost(Vec2 uv) : uv_(std::move(uv)) {}
  template <typename T>
  bool operator()(const T* p, T* r) const {
    r[0] = p[0] - T(uv_.x());
    r[1] = p[1] - T(uv_.y());
    return true;
  }
  Vec2 uv_;
};

/// Smoothness: the corners of the plane carried by a frame's homography stay near the mean of where its neighbours
/// carry them (pixels, so the weight means the same on any plate).
struct SmoothCost {
  SmoothCost(std::array<Vec2, 4> corners, double weight) : corners_(corners), weight_(weight) {}
  template <typename T>
  static void map(const T* h, const Vec2& c, T* out) {
    const T w = h[6] * T(c.x()) + h[7] * T(c.y()) + T(1.0);
    out[0] = (h[0] * T(c.x()) + h[1] * T(c.y()) + h[2]) / w;
    out[1] = (h[3] * T(c.x()) + h[4] * T(c.y()) + h[5]) / w;
  }
  template <typename T>
  bool operator()(const T* prev, const T* cur, const T* next, T* r) const {
    for (int i = 0; i < 4; ++i) {
      T a[2];
      T b[2];
      T c[2];
      map(prev, corners_[i], a);
      map(cur, corners_[i], b);
      map(next, corners_[i], c);
      r[2 * i] = T(weight_) * (b[0] - (a[0] + c[0]) * T(0.5));
      r[2 * i + 1] = T(weight_) * (b[1] - (a[1] + c[1]) * T(0.5));
    }
    return true;
  }
  std::array<Vec2, 4> corners_;
  double weight_;
};

std::array<double, 8> to_params(const Eigen::Matrix3d& h) {
  const Eigen::Matrix3d n = normalised(h);
  return {n(0, 0), n(0, 1), n(0, 2), n(1, 0), n(1, 1), n(1, 2), n(2, 0), n(2, 1)};
}

Eigen::Matrix3d from_params(const std::array<double, 8>& p) {
  Eigen::Matrix3d h;
  h << p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], 1.0;
  return h;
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

std::optional<Vec2> apply_homography(const Eigen::Matrix3d& h, const Vec2& p) {
  const Eigen::Vector3d q = h * Eigen::Vector3d(p.x(), p.y(), 1.0);
  if (!(std::abs(q.z()) > 1e-12) || !q.allFinite()) {
    return std::nullopt;
  }
  return Vec2(q.x() / q.z(), q.y() / q.z());
}

std::optional<Eigen::Matrix3d> fit_homography(const std::vector<Vec2>& from, const std::vector<Vec2>& to) {
  const std::size_t n = from.size();
  if (n < 4 || to.size() != n) {
    return std::nullopt;
  }
  const Eigen::Matrix3d ta = normaliser(from);
  const Eigen::Matrix3d tb = normaliser(to);
  Eigen::MatrixXd a(2 * n, 9);
  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Vector3d p = ta * Eigen::Vector3d(from[i].x(), from[i].y(), 1.0);
    const Eigen::Vector3d q = tb * Eigen::Vector3d(to[i].x(), to[i].y(), 1.0);
    const auto r = static_cast<Eigen::Index>(2 * i);
    a.row(r) << 0, 0, 0, -p.x(), -p.y(), -1, q.y() * p.x(), q.y() * p.y(), q.y();
    a.row(r + 1) << p.x(), p.y(), 1, 0, 0, 0, -q.x() * p.x(), -q.x() * p.y(), -q.x();
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(a, Eigen::ComputeFullV);
  const Eigen::VectorXd s = svd.singularValues();
  // Degenerate configurations (three of four points in a line, coincident points) leave more than one null vector.
  if (s.size() >= 8 && s(7) < 1e-9 * std::max(1.0, s(0))) {
    return std::nullopt;
  }
  const Eigen::VectorXd v = svd.matrixV().col(8);
  Eigen::Matrix3d hn;
  hn << v(0), v(1), v(2), v(3), v(4), v(5), v(6), v(7), v(8);
  Eigen::Matrix3d h = tb.inverse() * hn * ta;
  if (!h.allFinite() || std::abs(h.determinant()) < 1e-15 * std::pow(h.norm(), 3)) {
    return std::nullopt;
  }
  return normalised(h);
}

Result<PlanarReport> solve_planar_group(const Project& project, const std::vector<int>& tracks,
                                        const PlanarOptions& options) {
  const FrameObs obs = gather(project, tracks);
  const int need = std::max(4, options.min_points_per_frame);
  if (obs.empty()) {
    return Error{"planar group: none of the tracks has a position"};
  }
  PlanarReport report;
  int ref = options.reference_frame;
  if (ref < 0 || !obs.contains(ref)) {
    std::size_t most = 0;
    for (const auto& [frame, list] : obs) {
      if (list.size() > most) {
        most = list.size();
        ref = frame;
      }
    }
  }
  if (static_cast<int>(obs.at(ref).size()) < need) {
    return Error{"planar group: no frame sees " + std::to_string(need) + " of the tracks (the most is " +
                 std::to_string(obs.at(ref).size()) + ")"};
  }
  report.reference_frame = ref;

  // --- Placement: each frame from the plane points it sees, outward from the reference -------------------------
  std::map<int, Vec2> plane;
  for (const Obs& o : obs.at(ref)) {
    plane[o.track] = o.uv;
  }
  std::map<int, Eigen::Matrix3d> h_of;
  h_of[ref] = Eigen::Matrix3d::Identity();
  std::vector<int> order;
  for (auto it = obs.upper_bound(ref); it != obs.end(); ++it) {
    order.push_back(it->first);
  }
  for (auto it = std::make_reverse_iterator(obs.find(ref)); it != obs.rend(); ++it) {
    order.push_back(it->first);
  }
  const auto place = [&](int frame) {
    std::vector<Vec2> from;
    std::vector<Vec2> to;
    for (const Obs& o : obs.at(frame)) {
      const auto p = plane.find(o.track);
      if (p != plane.end()) {
        from.push_back(p->second);
        to.push_back(o.uv);
      }
    }
    if (static_cast<int>(from.size()) < need) {
      return false;
    }
    std::vector<int> in;
    const auto h = ransac_homography(from, to, options.ransac_threshold_px, in, 1234U + static_cast<unsigned>(frame));
    if (!h || static_cast<int>(in.size()) < need) {
      return false;
    }
    h_of[frame] = *h;
    // Tracks this frame sees that are not on the plane yet go on it here.
    const Eigen::Matrix3d back = h->inverse();
    for (const Obs& o : obs.at(frame)) {
      if (!plane.contains(o.track)) {
        if (const auto p = apply_homography(back, o.uv)) {
          plane[o.track] = *p;
        }
      }
    }
    return true;
  };
  std::vector<int> missed;
  for (int frame : order) {
    if (!place(frame)) {
      missed.push_back(frame);
    }
  }
  // Tracks added later may now reach frames the sweep passed by.
  for (int frame : missed) {
    (void)place(frame);
  }

  // --- Refinement: every homography and plane point together, robustly ---------------------------------------
  std::set<std::pair<int, int>> excluded;  // (track, frame)
  std::map<std::pair<int, int>, double> error_of;
  const std::array<Vec2, 4> corners = [&] {
    report.plane_points = plane;
    return planar_bounds(report);
  }();
  if (options.refine && h_of.size() > 1) {
    std::map<int, std::array<double, 8>> hp;
    for (const auto& [frame, h] : h_of) {
      hp[frame] = to_params(h);
    }
    std::map<int, std::array<double, 2>> pp;
    for (const auto& [track, p] : plane) {
      pp[track] = {p.x(), p.y()};
    }
    for (int round = 0; round < std::max(1, options.rounds); ++round) {
      ceres::Problem problem;
      for (const auto& [frame, list] : obs) {
        const bool is_ref = frame == ref;
        if (!is_ref && !hp.contains(frame)) {
          continue;
        }
        for (const Obs& o : list) {
          if (!pp.contains(o.track) || excluded.contains({o.track, frame})) {
            continue;
          }
          auto* loss = new ceres::CauchyLoss(options.loss_scale_px);
          if (is_ref) {
            problem.AddResidualBlock(new ceres::AutoDiffCostFunction<ReferenceCost, 2, 2>(new ReferenceCost(o.uv)),
                                     loss, pp[o.track].data());
          } else {
            problem.AddResidualBlock(new ceres::AutoDiffCostFunction<PlaneCost, 2, 8, 2>(new PlaneCost(o.uv)), loss,
                                     hp[frame].data(), pp[o.track].data());
          }
        }
      }
      if (options.smoothness > 0.0) {
        for (auto it = hp.begin(); it != hp.end(); ++it) {
          const auto next = std::next(it);
          if (it == hp.begin() || next == hp.end()) {
            continue;
          }
          const auto prev = std::prev(it);
          if (prev->first != it->first - 1 || next->first != it->first + 1 || it->first == ref) {
            continue;
          }
          problem.AddResidualBlock(
              new ceres::AutoDiffCostFunction<SmoothCost, 8, 8, 8, 8>(new SmoothCost(corners, options.smoothness)),
              nullptr, prev->second.data(), it->second.data(), next->second.data());
        }
      }
      if (hp.contains(ref) && problem.HasParameterBlock(hp[ref].data())) {
        problem.SetParameterBlockConstant(hp[ref].data());
      }
      ceres::Solver::Options so;
      so.max_num_iterations = options.iterations;
      so.linear_solver_type = ceres::SPARSE_SCHUR;
      so.num_threads = 1;
      ceres::Solver::Summary summary;
      ceres::Solve(so, &problem, &summary);
      if (!summary.IsSolutionUsable()) {
        break;
      }
      report.refined = true;

      // Set aside what stands out, then fit again without it.
      std::vector<double> errors;
      error_of.clear();
      for (const auto& [frame, list] : obs) {
        const auto h = frame == ref ? std::optional(Eigen::Matrix3d::Identity().eval())
                                    : (hp.contains(frame) ? std::optional(from_params(hp[frame])) : std::nullopt);
        if (!h) {
          continue;
        }
        for (const Obs& o : list) {
          if (!pp.contains(o.track)) {
            continue;
          }
          const double e = transfer_error(*h, Vec2(pp[o.track][0], pp[o.track][1]), o.uv);
          error_of[{o.track, frame}] = e;
          if (!excluded.contains({o.track, frame})) {
            errors.push_back(e);
          }
        }
      }
      const double sigma = kRobustSigma * median(errors);
      report.outlier_threshold_px = std::max(options.outlier_floor_px, options.outlier_sigmas * sigma);
      if (round + 1 >= std::max(1, options.rounds)) {
        break;
      }
      bool more = false;
      for (const auto& [key, e] : error_of) {
        if (e > report.outlier_threshold_px && !excluded.contains(key)) {
          excluded.insert(key);
          more = true;
        }
      }
      // A frame left with too few kept observations is not placed.
      for (auto it = hp.begin(); it != hp.end();) {
        int kept = 0;
        for (const Obs& o : obs.at(it->first)) {
          kept += pp.contains(o.track) && !excluded.contains({o.track, it->first}) ? 1 : 0;
        }
        it = (kept < need && it->first != ref) ? hp.erase(it) : std::next(it);
      }
      if (!more) {
        break;
      }
    }
    h_of.clear();
    for (const auto& [frame, p] : hp) {
      h_of[frame] = from_params(p);
    }
    h_of[ref] = Eigen::Matrix3d::Identity();
    plane.clear();
    for (const auto& [track, p] : pp) {
      plane[track] = Vec2(p[0], p[1]);
    }
  }
  report.plane_points = plane;
  for (const auto& [key, e] : error_of) {
    if (excluded.contains(key)) {
      report.outliers.push_back(PlanarOutlier{.track = key.first, .frame = key.second, .error_px = e});
    }
  }

  // --- Statistics ----------------------------------------------------------------------------------------------
  double sum = 0.0;
  int n = 0;
  std::map<int, std::pair<double, int>> per_track;
  for (const auto& [frame, list] : obs) {
    const auto h = h_of.find(frame);
    if (h == h_of.end()) {
      report.unplaced.push_back(frame);
      continue;
    }
    PlanarFrame pf{.frame = frame, .plane_to_image = h->second};
    double fsum = 0.0;
    for (const Obs& o : list) {
      const auto p = plane.find(o.track);
      if (p == plane.end() || excluded.contains({o.track, frame})) {
        continue;
      }
      const double e = transfer_error(h->second, p->second, o.uv);
      if (!std::isfinite(e)) {
        continue;
      }
      fsum += e * e;
      ++pf.inliers;
      per_track[o.track].first += e * e;
      ++per_track[o.track].second;
    }
    pf.rms_px = pf.inliers > 0 ? std::sqrt(fsum / pf.inliers) : 0.0;
    sum += fsum;
    n += pf.inliers;
    report.frames.push_back(pf);
  }
  report.rms_px = n > 0 ? std::sqrt(sum / n) : 0.0;
  for (const auto& [track, sn] : per_track) {
    report.track_rms_px[track] = std::sqrt(sn.first / sn.second);
  }

  // --- Gate proposals: runs of set-aside observations on one track ---------------------------------------------
  std::map<int, std::vector<int>> frames_of_track;
  for (const auto& [frame, list] : obs) {
    for (const Obs& o : list) {
      frames_of_track[o.track].push_back(frame);
    }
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
        worst = std::max(worst, error_of[{track, frames[j]}]);
        ++j;
      }
      if (static_cast<int>(j - i) >= options.min_gate_frames) {
        report.gate_proposals.push_back(
            PlanarGateProposal{.track = track, .first = frames[i], .last = frames[j - 1], .worst_px = worst});
      }
      i = j;
    }
  }
  if (report.frames.empty()) {
    return Error{"planar group: no frame could be placed"};
  }
  return report;
}

std::optional<Eigen::Matrix3d> PlanarReport::homography_at(int frame) const {
  if (frames.empty()) {
    return std::nullopt;
  }
  const auto after =
      std::ranges::lower_bound(frames, frame, std::less<>{}, [](const PlanarFrame& f) { return f.frame; });
  if (after != frames.end() && after->frame == frame) {
    return after->plane_to_image;
  }
  const auto blend = [](const Eigen::Matrix3d& a, const Eigen::Matrix3d& b, double t) {
    return Eigen::Matrix3d(normalised(a) * (1.0 - t) + normalised(b) * t);
  };
  if (after != frames.end() && after != frames.begin()) {
    const auto before = std::prev(after);
    if (after->frame - before->frame > kInterpolateGap) {
      return std::nullopt;
    }
    const double t = static_cast<double>(frame - before->frame) / (after->frame - before->frame);
    return blend(before->plane_to_image, after->plane_to_image, t);
  }
  // Past an end: the last change carried on, a few frames only.
  const bool past_end = after == frames.end();
  const auto& edge = past_end ? frames.back() : frames.front();
  const int distance = std::abs(frame - edge.frame);
  if (distance > kExtrapolate) {
    return std::nullopt;
  }
  if (frames.size() < 2) {
    return edge.plane_to_image;
  }
  const auto& inner = past_end ? frames[frames.size() - 2] : frames[1];
  const double t = static_cast<double>(frame - edge.frame) / (edge.frame - inner.frame);
  return blend(edge.plane_to_image, edge.plane_to_image * 2.0 - normalised(inner.plane_to_image), t);
}

std::optional<Vec2> PlanarReport::map_point(const Vec2& plane_point, int frame) const {
  const auto h = homography_at(frame);
  return h ? apply_homography(*h, plane_point) : std::nullopt;
}

std::optional<Vec2> PlanarReport::predict_track(int track, int frame) const {
  const auto p = plane_points.find(track);
  return p == plane_points.end() ? std::nullopt : map_point(p->second, frame);
}

std::vector<CornerPinKey> planar_corner_pin(const PlanarReport& report, const std::array<Vec2, 4>& reference_corners) {
  std::vector<CornerPinKey> out;
  for (const PlanarFrame& f : report.frames) {
    CornerPinKey key{.frame = f.frame};
    bool ok = true;
    for (int i = 0; i < 4; ++i) {
      const auto m = apply_homography(f.plane_to_image, reference_corners[i]);
      if (!m) {
        ok = false;
        break;
      }
      key.corners[i] = *m;
    }
    if (ok) {
      out.push_back(key);
    }
  }
  return out;
}

std::array<Vec2, 4> planar_bounds(const PlanarReport& report) {
  Vec2 lo(std::numeric_limits<double>::max(), std::numeric_limits<double>::max());
  Vec2 hi = -lo;
  for (const auto& [track, p] : report.plane_points) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  }
  if (report.plane_points.empty()) {
    lo = Vec2::Zero();
    hi = Vec2(1.0, 1.0);
  }
  return {Vec2(lo.x(), lo.y()), Vec2(hi.x(), lo.y()), Vec2(hi.x(), hi.y()), Vec2(lo.x(), hi.y())};
}

std::string nuke_corner_pin(const PlanarReport& report, const std::array<Vec2, 4>& reference_corners,
                            int image_height, const std::string& name, int frame_offset) {
  // Nuke: pixel i covers [i, i+1], y up from the bottom edge; LibreCam: pixel i centred on i, y down.
  const auto nuke = [image_height](const Vec2& p) {
    return Vec2(p.x() + 0.5, static_cast<double>(image_height) - (p.y() + 0.5));
  };
  std::string node;
  for (const char c : name) {
    node += (std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_') ? c : '_';
  }
  if (node.empty() || std::isdigit(static_cast<unsigned char>(node.front())) != 0) {
    node = "plane_" + node;
  }
  const std::vector<CornerPinKey> keys = planar_corner_pin(report, reference_corners);
  const auto number = [](double v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.4f", v);
    return std::string(buf);
  };
  const auto curve = [&](int corner, int axis) {
    std::string out = "{curve";
    int expected = std::numeric_limits<int>::min();
    for (const CornerPinKey& k : keys) {
      const int f = k.frame + frame_offset;
      if (f != expected) {
        out += " x" + std::to_string(f);  // a key on a frame that does not follow the last one names its frame
      }
      out += " " + number(nuke(k.corners[corner])[axis]);
      expected = f + 1;
    }
    return out + "}";
  };
  std::string t = "CornerPin2D {\n";
  for (int i = 0; i < 4; ++i) {
    t += " to" + std::to_string(i + 1) + " {" + curve(i, 0) + " " + curve(i, 1) + "}\n";
  }
  for (int i = 0; i < 4; ++i) {
    const Vec2 f = nuke(reference_corners[i]);
    t += " from" + std::to_string(i + 1) + " {" + number(f.x()) + " " + number(f.y()) + "}\n";
  }
  t += " name CornerPin_" + node + "\n";
  t += " label \"LibreCam planar track, reference frame " + std::to_string(report.reference_frame + frame_offset) +
       "\"\n";
  t += "}\n";
  return t;
}

}  // namespace librecam
