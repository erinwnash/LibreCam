#include "librecam/scale_sources.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <unordered_map>

namespace librecam {

namespace {

constexpr double kMadToSigma = 1.4826;
constexpr int kMinFramesForPass = 3;
// Estimated: a pass's absolute scale is only as good as how it was made; never trust it better than this.
constexpr double kPassFloor = 0.10;
constexpr double kDisagreeMin = 0.10;
constexpr double kDisagreeSigmas = 2.0;
constexpr double kAlreadyMetric = 0.05;
constexpr std::size_t kMaxSurveyPoints = 60;

double median_of(std::vector<double> v) {
  if (v.empty()) {
    return 0.0;
  }
  const std::size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid), v.end());
  const double hi = v[mid];
  if (v.size() % 2 == 1) {
    return hi;
  }
  const double lo = *std::max_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid));
  return 0.5 * (lo + hi);
}

double robust_relative_spread(const std::vector<double>& v, double centre) {
  if (v.size() < 3 || !(centre > 0.0)) {
    return 0.0;
  }
  std::vector<double> dev;
  dev.reserve(v.size());
  for (double x : v) {
    dev.push_back(std::abs(x - centre));
  }
  return kMadToSigma * median_of(dev) / centre;
}

ScaleEstimate unavailable(ScaleSourceKind kind, const std::string& why) {
  ScaleEstimate e;
  e.kind = kind;
  e.unavailable_reason = why;
  return e;
}

std::string percent(double fraction) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.0f %%", fraction * 100.0);
  return buf;
}

std::string number(double v) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.4g", v);
  return buf;
}

}  // namespace

const char* scale_source_name(ScaleSourceKind kind) {
  switch (kind) {
    case ScaleSourceKind::kSurvey:
      return "survey distances";
    case ScaleSourceKind::kFocalPlane:
      return "focus distance";
    case ScaleSourceKind::kDepthPass:
      return "depth pass";
    case ScaleSourceKind::kInferred:
      return "inferred priors";
  }
  return "scale source";
}

ScaleEstimate scale_from_distances(const Project& project, const std::vector<KnownDistance>& distances,
                                   const std::vector<SurveyPoint>& survey) {
  std::unordered_map<int, Vec3> solved;
  for (const auto& p : project.points) {
    solved[p.track_id] = p.position;
  }
  std::vector<double> ratios;
  std::vector<double> sigmas;  // relative one-sigma of each ratio from the stated accuracy of the measure
  const auto add = [&](int a, int b, double measured, double sigma) {
    const auto pa = solved.find(a);
    const auto pb = solved.find(b);
    if (pa == solved.end() || pb == solved.end() || !(measured > 0.0)) {
      return;
    }
    const double d = (pa->second - pb->second).norm();
    if (!(d > 1e-9)) {
      return;
    }
    ratios.push_back(measured / d);
    sigmas.push_back(std::max(0.0, sigma) / measured);
  };
  for (const auto& k : distances) {
    add(k.track_a, k.track_b, k.distance, k.sigma);
  }
  const std::size_t n = std::min(survey.size(), kMaxSurveyPoints);
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = i + 1; j < n; ++j) {
      add(survey[i].track_id, survey[j].track_id, (survey[i].position - survey[j].position).norm(),
          std::hypot(survey[i].sigma, survey[j].sigma));
    }
  }
  if (ratios.empty()) {
    return unavailable(ScaleSourceKind::kSurvey,
                       "no measured distance between two solved points: mark a known distance, or survey points");
  }
  ScaleEstimate e;
  e.kind = ScaleSourceKind::kSurvey;
  e.available = true;
  e.measured = true;
  e.metres_per_unit = median_of(ratios);
  const double stated = median_of(sigmas) / std::sqrt(static_cast<double>(ratios.size()));
  e.relative_uncertainty = std::max(stated, robust_relative_spread(ratios, e.metres_per_unit));
  e.basis = std::to_string(ratios.size()) + " measured distance" + (ratios.size() == 1 ? "" : "s") +
            ", taken as metres, against the same points in the solve";
  return e;
}

ScaleEstimate scale_from_focal_plane(const Project& project, const FocalPlaneInput& in) {
  if (!(in.focus_distance_m > 0.0)) {
    return unavailable(ScaleSourceKind::kFocalPlane, "the focus distance must be a positive number of metres");
  }
  if (!(in.x1 > in.x0) || !(in.y1 > in.y0)) {
    return unavailable(ScaleSourceKind::kFocalPlane, "the in-focus region is empty");
  }
  const FramePose* pose = nullptr;
  for (const auto& p : project.poses) {
    if (p.frame == in.frame) {
      pose = &p;
      break;
    }
  }
  if (pose == nullptr) {
    return unavailable(ScaleSourceKind::kFocalPlane, "the chosen frame has no solved camera");
  }
  std::unordered_map<int, Vec3> solved;
  for (const auto& p : project.points) {
    solved[p.track_id] = p.position;
  }
  std::vector<double> depths;
  for (const auto& t : project.tracks) {
    const auto pt = solved.find(t.id);
    if (pt == solved.end()) {
      continue;
    }
    for (const auto& o : t.observations) {
      if (o.frame != in.frame || o.uv.x() < in.x0 || o.uv.x() > in.x1 || o.uv.y() < in.y0 || o.uv.y() > in.y1) {
        continue;
      }
      const double z = (pose->camera_from_world * pt->second).z();
      if (z > 0.0 && std::isfinite(z)) {
        depths.push_back(z);
      }
    }
  }
  if (depths.size() < 3) {
    return unavailable(ScaleSourceKind::kFocalPlane,
                       "fewer than 3 solved points lie in the in-focus region of that frame");
  }
  const double z = median_of(depths);
  ScaleEstimate e;
  e.kind = ScaleSourceKind::kFocalPlane;
  e.available = true;
  e.measured = false;
  e.metres_per_unit = in.focus_distance_m / z;
  const double spread = robust_relative_spread(depths, z);
  e.relative_uncertainty = std::hypot(std::max(0.0, in.tolerance), spread);
  e.basis = std::to_string(depths.size()) + " solved points in the in-focus region of frame " +
            std::to_string(in.frame) + ", assumed to lie at the focus distance of " + number(in.focus_distance_m) +
            " m";
  return e;
}

ScaleEstimate scale_from_depth_pass(const DepthAlignment& a) {
  if (a.meaning != DepthMeaning::kZ && a.meaning != DepthMeaning::kRayDistance) {
    return unavailable(ScaleSourceKind::kDepthPass,
                       "the pass is inverse or relative depth, so it has no absolute scale of its own");
  }
  if (a.likely_meaning.has_value()) {
    return unavailable(ScaleSourceKind::kDepthPass,
                       "the pass may be mislabelled (see the depth check), so its scale is not trusted");
  }
  if (a.frames_ok < kMinFramesForPass || !(a.median_scale > 0.0)) {
    return unavailable(ScaleSourceKind::kDepthPass, "the pass could not be fitted to the solve in enough frames");
  }
  ScaleEstimate e;
  e.kind = ScaleSourceKind::kDepthPass;
  e.available = true;
  e.measured = false;
  e.metres_per_unit = a.median_scale;
  e.relative_uncertainty = std::hypot(kPassFloor, a.scale_spread);
  e.basis = "the depth pass's scale against the solve over " + std::to_string(a.frames_ok) +
            " frames, in the unit the user stated for it";
  return e;
}

ScaleEstimate scale_inferred_unavailable() {
  return unavailable(ScaleSourceKind::kInferred,
                     "not built yet: the camera's height, known sizes or lens-based priors are not used");
}

ScaleReport compare_scale_sources(std::vector<ScaleEstimate> sources) {
  ScaleReport r;
  r.sources = std::move(sources);
  for (std::size_t i = 0; i < r.sources.size(); ++i) {
    if (r.sources[i].available) {
      r.best = static_cast<int>(i);
      break;
    }
  }
  if (r.best < 0) {
    r.findings.push_back(
        "No scale source is available. Mark one measured distance between two points (the strongest), or give a "
        "focus distance and the region in focus, or load a depth pass in metres.");
    return r;
  }
  const ScaleEstimate best = r.sources[static_cast<std::size_t>(r.best)];
  for (std::size_t i = 0; i < r.sources.size(); ++i) {
    for (std::size_t j = i + 1; j < r.sources.size(); ++j) {
      const ScaleEstimate& a = r.sources[i];
      const ScaleEstimate& b = r.sources[j];
      if (!a.available || !b.available || !(a.metres_per_unit > 0.0) || !(b.metres_per_unit > 0.0)) {
        continue;
      }
      const double ratio =
          std::max(a.metres_per_unit, b.metres_per_unit) / std::min(a.metres_per_unit, b.metres_per_unit);
      const double combined = std::hypot(a.relative_uncertainty, b.relative_uncertainty);
      if (ratio - 1.0 > kDisagreeMin && ratio - 1.0 > kDisagreeSigmas * combined) {
        r.findings.push_back(std::string("The ") + scale_source_name(a.kind) + " (" + number(a.metres_per_unit) +
                             " m per unit) and the " + scale_source_name(b.kind) + " (" + number(b.metres_per_unit) +
                             " m per unit) disagree by a factor of " + number(ratio) + ". The better source (" +
                             scale_source_name(best.kind) + ") is used; check the other one's inputs.");
      }
    }
  }
  if (std::abs(best.metres_per_unit - 1.0) <= kAlreadyMetric) {
    r.findings.push_back(std::string("The ") + scale_source_name(best.kind) +
                         " says the world is already in metres, to within " +
                         percent(std::max(kAlreadyMetric, best.relative_uncertainty)) + ".");
  }
  if (!best.measured) {
    r.findings.push_back(std::string("The scale rests on an estimate (") + scale_source_name(best.kind) + ", about " +
                         percent(best.relative_uncertainty) +
                         " uncertain), not a measurement. One measured distance would fix it.");
  }
  return r;
}

}  // namespace librecam
