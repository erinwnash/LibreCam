#include "librecam/focal_confidence.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <vector>

namespace librecam {

namespace {

/// Every n-th point and frame of the problem, with their observations.
SolveProblem sample(const SolveProblem& full, const FocalConfidenceOptions& options) {
  SolveProblem out = full;
  const auto stride = [](std::size_t have, int want) {
    return std::max<std::size_t>(1, (have + static_cast<std::size_t>(std::max(2, want)) - 1) /
                                        static_cast<std::size_t>(std::max(2, want)));
  };
  const std::size_t every_frame = stride(full.cameras.size(), options.max_frames);
  const std::size_t every_point = stride(full.points.size(), options.max_points);
  out.frames.clear();
  out.cameras.clear();
  out.camera_intrinsics.clear();
  out.track_ids.clear();
  out.points.clear();
  out.observations.clear();
  std::map<int, int> camera_at;
  std::map<int, int> point_at;
  for (std::size_t i = 0; i < full.cameras.size(); i += every_frame) {
    camera_at[static_cast<int>(i)] = static_cast<int>(out.cameras.size());
    out.frames.push_back(full.frames[i]);
    out.cameras.push_back(full.cameras[i]);
    if (!full.camera_intrinsics.empty()) {
      out.camera_intrinsics.push_back(full.camera_intrinsics[i]);
    }
  }
  for (std::size_t i = 0; i < full.points.size(); i += every_point) {
    point_at[static_cast<int>(i)] = static_cast<int>(out.points.size());
    out.track_ids.push_back(full.track_ids[i]);
    out.points.push_back(full.points[i]);
  }
  for (const ProblemObservation& o : full.observations) {
    const auto c = camera_at.find(o.camera_index);
    const auto p = point_at.find(o.point_index);
    if (c != camera_at.end() && p != point_at.end()) {
      ProblemObservation copy = o;
      copy.camera_index = c->second;
      copy.point_index = p->second;
      out.observations.push_back(copy);
    }
  }
  out.terms.clear();  // extra terms refer to the full problem's indices
  return out;
}

/// The focal length multiplied by k, with the scene stretched along the first camera's view to match: the change a
/// flat valley of the fit allows, so the solve starts near its floor.
SolveProblem at_focal(const SolveProblem& best, double k) {
  SolveProblem p = best;
  p.intrinsics.values[0] *= k;
  p.intrinsics.values[1] *= k;
  p.intrinsics.fix(0);
  p.intrinsics.fix(1);
  p.pixel_aspect_sigma = 0.0;  // both are held
  if (!p.cameras.empty()) {
    const Sophus::SE3d first = p.cameras.front();
    const Sophus::SE3d back = first.inverse();
    const auto stretch = [&](const Vec3& x) {
      Vec3 c = first * x;
      c.z() *= k;
      return Vec3(back * c);
    };
    for (Vec3& x : p.points) {
      x = stretch(x);
    }
    for (Sophus::SE3d& camera : p.cameras) {
      const Vec3 centre = stretch(camera.inverse().translation());
      camera.translation() = -(camera.so3() * centre);
    }
  }
  return p;
}

}  // namespace

double FocalConfidence::relative_half_width() const {
  return focal_px > 0.0 ? std::max(focal_px - low_px, high_px - focal_px) / focal_px : 0.0;
}

Result<FocalConfidence> focal_confidence(const SolveOutput& solved, const SolverOptions& options,
                                         const FocalConfidenceOptions& confidence) {
  const ParamBlock& k = solved.problem.intrinsics;
  if (k.values.size() < 2 || k.states.empty() || k.states[0].state == ParamState::kFixed) {
    return Error{"the focal length was held: there is nothing to measure"};
  }
  if (!(confidence.range > 1.0) || !(confidence.threshold > 0.0)) {
    return Error{"focal confidence: the range must be over 1 and the threshold positive"};
  }
  SolverOptions quick = options;
  quick.max_iterations = confidence.iterations;
  quick.function_tolerance = 1e-10;
  quick.parameter_tolerance = 1e-10;
  quick.on_iteration = nullptr;
  FocalConfidence out;
  const auto base = solve(sample(solved.problem, confidence), quick);
  if (!base.ok()) {
    return base.error();
  }
  ++out.solves;
  const SolveProblem& best = base.value().problem;
  out.focal_px = k.values[0];
  const double sampled_focal = best.intrinsics.values[0];
  const int residuals = 2 * static_cast<int>(best.observations.size());
  const int parameters = 6 * static_cast<int>(best.cameras.size()) + 3 * static_cast<int>(best.points.size());
  if (residuals - parameters < 20) {
    return Error{"focal confidence: too few observations"};
  }
  double floor_cost = base.value().summary.final_cost;
  const double variance = std::max(1e-6, 2.0 * floor_cost / (residuals - parameters));

  // Out from the solution in growing steps until the fit is worse than allowed, then close in on the edge.
  const auto edge = [&](bool up, bool& bounded) {
    const auto excess = [&](double factor, SolveProblem& warm) -> double {
      const auto at = solve(at_focal(warm, factor * sampled_focal / warm.intrinsics.values[0]), quick);
      ++out.solves;
      if (!at.ok()) {
        return confidence.threshold * 10.0;
      }
      warm = at.value().problem;
      return 2.0 * (at.value().summary.final_cost - floor_cost) / variance;
    };
    SolveProblem warm = best;
    double inside = 1.0;
    double step = 0.02;
    while (true) {
      const double factor = up ? 1.0 + step : 1.0 / (1.0 + step);
      const double limit = up ? confidence.range : 1.0 / confidence.range;
      const bool last = up ? factor >= limit : factor <= limit;
      SolveProblem next = warm;
      if (excess(last ? limit : factor, next) > confidence.threshold) {
        double outside = last ? limit : factor;
        for (int i = 0; i < 3; ++i) {
          const double middle = std::sqrt(inside * outside);
          SolveProblem probe = warm;
          if (excess(middle, probe) > confidence.threshold) {
            outside = middle;
          } else {
            inside = middle;
            warm = probe;
          }
        }
        bounded = true;
        return std::sqrt(inside * outside);
      }
      warm = next;
      inside = last ? limit : factor;
      if (last) {
        bounded = false;
        return limit;
      }
      step *= 2.0;
    }
  };
  out.high_px = out.focal_px * edge(true, out.bounded_high);
  out.low_px = out.focal_px * edge(false, out.bounded_low);
  return out;
}

}  // namespace librecam
