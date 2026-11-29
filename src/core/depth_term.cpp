#include "librecam/depth_term.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

namespace librecam {

namespace {

struct DepthCost {
  DepthCost(double log_value, double weight, bool ray) : log_value_(log_value), w_(weight), ray_(ray) {}
  template <typename T>
  bool operator()(const T* q, const T* t, const T* x, const T* log_scale, T* r) const {
    const Eigen::Quaternion<T> rotation(q[3], q[0], q[1], q[2]);
    const Eigen::Matrix<T, 3, 1> point(x[0], x[1], x[2]);
    const Eigen::Matrix<T, 3, 1> cam = rotation * point + Eigen::Matrix<T, 3, 1>(t[0], t[1], t[2]);
    const T depth = ray_ ? cam.norm() : cam[2];
    if (!(depth > T(1e-9))) {
      r[0] = T(0.0);  // behind the camera: the reprojection terms deal with that
      return true;
    }
    r[0] = T(w_) * (T(log_value_) - log(depth) - log_scale[0]);
    return true;
  }
  double log_value_;
  double w_;
  bool ray_;
};

double median_of(std::vector<double> v) {
  if (v.empty()) {
    return 0.0;
  }
  const std::size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid), v.end());
  return v[mid];
}

}  // namespace

std::vector<DepthObservation> collect_depth_observations(const Project& project, const DepthPass& pass,
                                                         int plate_width, int plate_height, double edge_jump) {
  std::vector<DepthObservation> out;
  std::map<int, std::vector<std::pair<int, Vec2>>> by_frame;  // frame -> (track, uv)
  for (const auto& t : project.tracks) {
    if (!(t.weight > 0.0)) {
      continue;
    }
    for (const auto& o : t.observations) {
      by_frame[o.frame].push_back({t.id, o.uv});
    }
  }
  for (const auto& [frame, list] : by_frame) {
    if (!pass.has_frame(frame)) {
      continue;
    }
    auto frame_map = pass.frame(frame);
    if (!frame_map.ok()) {
      continue;
    }
    const DepthMap& map = *frame_map.value();
    for (const auto& [track, uv] : list) {
      float v = 0.0F;
      if (!map.sample(uv.x(), uv.y(), plate_width, plate_height, v) || !(v > 0.0F) || !std::isfinite(v)) {
        continue;
      }
      // Neighbours two pass pixels away, at the same plate position shifted: a depth edge here means the nearest pixel
      // may belong to the other side of it.
      bool edge = false;
      const double sx = static_cast<double>(plate_width) / std::max(1, map.width);
      const double sy = static_cast<double>(plate_height) / std::max(1, map.height);
      const double dx[4] = {2.0 * sx, -2.0 * sx, 0.0, 0.0};
      const double dy[4] = {0.0, 0.0, 2.0 * sy, -2.0 * sy};
      for (int k = 0; k < 4 && !edge; ++k) {
        float n = 0.0F;
        if (map.sample(uv.x() + dx[k], uv.y() + dy[k], plate_width, plate_height, n) && std::isfinite(n) &&
            std::abs(static_cast<double>(n) - static_cast<double>(v)) > edge_jump * static_cast<double>(v)) {
          edge = true;
        }
      }
      if (!edge) {
        out.push_back({frame, track, static_cast<double>(v)});
      }
    }
  }
  return out;
}

std::map<int, DepthFrameLine> smoothed_depth_lines(const DepthAlignment& a, int window) {
  std::map<int, DepthFrameLine> good;
  int first = std::numeric_limits<int>::max();
  int last = std::numeric_limits<int>::min();
  for (const auto& f : a.frames) {
    first = std::min(first, f.frame);
    last = std::max(last, f.frame);
    if (f.fit.ok && !f.scale_jump && std::isfinite(f.fit.scale) && f.fit.scale != 0.0) {
      good[f.frame] = DepthFrameLine{f.fit.scale, f.fit.shift};
    }
  }
  std::map<int, DepthFrameLine> out;
  if (good.empty()) {
    return out;
  }
  for (int frame = first; frame <= last; ++frame) {
    double scale = 0.0;
    double shift = 0.0;
    int n = 0;
    for (auto it = good.lower_bound(frame - window); it != good.end() && it->first <= frame + window; ++it) {
      scale += it->second.scale;
      shift += it->second.shift;
      ++n;
    }
    if (n > 0) {
      out[frame] = DepthFrameLine{scale / n, shift / n};
    }
  }
  return out;
}

std::optional<double> depth_like_value(DepthMeaning meaning, const DepthFrameLine& line, double value) {
  if (!std::isfinite(value) || line.scale == 0.0) {
    return std::nullopt;
  }
  double depth = 0.0;
  switch (meaning) {
    case DepthMeaning::kZ:
    case DepthMeaning::kRayDistance:
      depth = value / line.scale;
      break;
    case DepthMeaning::kRelative:
      depth = (value - line.shift) / line.scale;
      break;
    case DepthMeaning::kInverse:
      depth = value - line.shift != 0.0 ? line.scale / (value - line.shift) : 0.0;
      break;
  }
  if (!(depth > 0.0) || !std::isfinite(depth)) {
    return std::nullopt;
  }
  return depth;
}

std::vector<DepthObservation> depth_like_observations(const std::vector<DepthObservation>& raw, const DepthAlignment& a,
                                                      int window) {
  const auto lines = smoothed_depth_lines(a, window);
  std::vector<DepthObservation> out;
  for (const auto& o : raw) {
    const auto line = lines.find(o.frame);
    if (line == lines.end()) {
      continue;
    }
    if (const auto d = depth_like_value(a.meaning, line->second, o.value)) {
      out.push_back({o.frame, o.track, *d});
    }
  }
  return out;
}

std::vector<DepthObservation> collect_depth_like_observations(const Project& project, const DepthPass& pass,
                                                              int plate_width, int plate_height,
                                                              const DepthAlignment& a, int window, double edge_jump) {
  const auto lines = smoothed_depth_lines(a, window);
  std::vector<DepthObservation> out;
  std::map<int, std::vector<std::pair<int, Vec2>>> by_frame;  // frame -> (track, uv)
  for (const auto& t : project.tracks) {
    if (!(t.weight > 0.0)) {
      continue;
    }
    for (const auto& o : t.observations) {
      by_frame[o.frame].push_back({t.id, o.uv});
    }
  }
  for (const auto& [frame, list] : by_frame) {
    const auto line = lines.find(frame);
    if (line == lines.end() || !pass.has_frame(frame)) {
      continue;
    }
    auto frame_map = pass.frame(frame);
    if (!frame_map.ok()) {
      continue;
    }
    const DepthMap& map = *frame_map.value();
    const auto depth_at = [&](double x, double y) -> std::optional<double> {
      float v = 0.0F;
      if (!map.sample(x, y, plate_width, plate_height, v)) {
        return std::nullopt;
      }
      return depth_like_value(a.meaning, line->second, static_cast<double>(v));
    };
    const double sx = static_cast<double>(plate_width) / std::max(1, map.width);
    const double sy = static_cast<double>(plate_height) / std::max(1, map.height);
    for (const auto& [track, uv] : list) {
      const auto d = depth_at(uv.x(), uv.y());
      if (!d) {
        continue;
      }
      // A depth edge two pass pixels away: the sample may belong to the other side of it.
      bool edge = false;
      const double dx[4] = {2.0 * sx, -2.0 * sx, 0.0, 0.0};
      const double dy[4] = {0.0, 0.0, 2.0 * sy, -2.0 * sy};
      for (int k = 0; k < 4 && !edge; ++k) {
        if (const auto n = depth_at(uv.x() + dx[k], uv.y() + dy[k]); n && std::abs(*n - *d) > edge_jump * *d) {
          edge = true;
        }
      }
      if (!edge) {
        out.push_back({frame, track, *d});
      }
    }
  }
  return out;
}

DepthTermCheck depth_term_allowed(const DepthAlignment& a) {
  DepthTermCheck c;
  if (a.likely_meaning.has_value()) {
    c.reason = "the pass fits the solve better under another meaning: it may be mislabelled";
    return c;
  }
  if (a.frames_ok < 3) {
    c.reason = "the pass could not be fitted to the solve in enough frames";
    return c;
  }
  std::vector<double> residuals;
  for (const auto& f : a.frames) {
    if (f.fit.ok) {
      residuals.push_back(f.fit.relative_residual);
    }
  }
  if (median_of(residuals) > 0.15) {
    c.reason = "the pass and the solve disagree strongly, so the pass would pull the solve the wrong way";
    return c;
  }
  c.allowed = true;
  return c;
}

DepthTerm::DepthTerm(std::vector<DepthObservation> observations, DepthTermOptions options)
    : observations_(std::move(observations)), options_(options), scale_(std::make_shared<double>(0.0)) {}

std::string DepthTerm::name() const {
  return std::string("depth cue (") + depth_meaning_name(options_.meaning) + ", estimated)";
}

std::vector<ceres::ResidualBlockId> DepthTerm::add_to(TermContext& c) const {
  struct Item {
    int camera;
    int point;
    double log_value;
  };
  std::vector<Item> items;
  for (const auto& o : observations_) {
    const int camera = c.camera_of(o.frame);
    const int point = c.point_of(o.track);
    if (camera >= 0 && point >= 0 && o.value > 0.0 && std::isfinite(o.value)) {
      items.push_back({camera, point, std::log(o.value)});
    }
  }
  if (items.size() < 6 || !(options_.weight > 0.0) || !(options_.sigma_log > 0.0)) {
    return {};
  }
  const bool ray = options_.meaning == DepthMeaning::kRayDistance;
  // Start the shared scale where the data say it is, from the cameras and points as they are now.
  std::vector<double> starts;
  for (const auto& it : items) {
    const Sophus::SE3d pose = to_pose(c.cameras[static_cast<std::size_t>(it.camera)]);
    const Vec3 cam = pose * c.points[static_cast<std::size_t>(it.point)];
    const double depth = ray ? cam.norm() : cam.z();
    if (depth > 1e-9) {
      starts.push_back(it.log_value - std::log(depth));
    }
  }
  if (starts.empty()) {
    return {};
  }
  *scale_ = median_of(starts);
  const double weight = options_.weight / options_.sigma_log;
  std::vector<ceres::ResidualBlockId> ids;
  ids.reserve(items.size());
  for (const auto& it : items) {
    CameraParams& cam = c.cameras[static_cast<std::size_t>(it.camera)];
    ids.push_back(c.problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<DepthCost, 1, 4, 3, 3, 1>(new DepthCost(it.log_value, weight, ray)),
        new ceres::HuberLoss(options_.huber_sigmas), cam.q, cam.t, c.points[static_cast<std::size_t>(it.point)].data(),
        scale_.get()));
  }
  return ids;
}

std::shared_ptr<DepthTerm> add_depth_cue(SolveProblem& problem, std::vector<DepthObservation> observations,
                                         const DepthTermOptions& options) {
  if (!(options.weight > 0.0) || observations.size() < 6 ||
      (options.meaning != DepthMeaning::kZ && options.meaning != DepthMeaning::kRayDistance)) {
    return nullptr;
  }
  auto term = std::make_shared<DepthTerm>(std::move(observations), options);
  problem.terms.push_back(term);
  return term;
}

}  // namespace librecam
