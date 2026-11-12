#include "librecam/pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>

#include "librecam/nodal.hpp"
#include "librecam/problem.hpp"
#include "librecam/solver.hpp"

namespace librecam {

namespace {

constexpr double kPi = 3.14159265358979323846;

double percentile(std::vector<double> v, double p) {
  if (v.empty()) {
    return 0.0;
  }
  std::sort(v.begin(), v.end());
  const double index = p * static_cast<double>(v.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(index));
  const auto hi = static_cast<std::size_t>(std::ceil(index));
  return v[lo] + (v[hi] - v[lo]) * (index - static_cast<double>(lo));
}

// Per-point widest ray angle (degrees) over the cameras that see it.
std::vector<double> point_parallax(const SolveProblem& problem) {
  std::vector<std::vector<Vec3>> centres(problem.points.size());
  for (const ProblemObservation& o : problem.observations) {
    centres[static_cast<std::size_t>(o.point_index)].push_back(
        problem.cameras[static_cast<std::size_t>(o.camera_index)].inverse().translation());
  }
  std::vector<double> angles;
  for (std::size_t j = 0; j < problem.points.size(); ++j) {
    double widest = 0.0;
    const std::vector<Vec3>& views = centres[j];
    // Sampled pairs keep long tracks cheap: first, last and a stride in between.
    const std::size_t step = std::max<std::size_t>(1, views.size() / 8);
    for (std::size_t a = 0; a < views.size(); a += step) {
      for (std::size_t b = a + 1; b < views.size(); b += step) {
        const Vec3 ra = (views[a] - problem.points[j]).normalized();
        const Vec3 rb = (views[b] - problem.points[j]).normalized();
        widest = std::max(widest, std::acos(std::clamp(ra.dot(rb), -1.0, 1.0)) * 180.0 / kPi);
      }
    }
    if (!views.empty()) {
      angles.push_back(widest);
    }
  }
  return angles;
}

}  // namespace

const char* to_string(PipelineMode mode) {
  switch (mode) {
    case PipelineMode::kGeneral:
      return "general";
    case PipelineMode::kPlanar:
      return "planar";
    case PipelineMode::kNodal:
      return "nodal";
  }
  return "general";
}

Result<PipelineResult> solve_pipeline(const Project& tracks, const PipelineOptions& options) {
  PipelineResult out;
  HealthReport& health = out.health;
  std::set<int> frames;
  for (const Track& t : tracks.tracks) {
    for (const Observation& o : t.observations) {
      frames.insert(o.frame);
    }
  }
  health.frames = static_cast<int>(frames.size());

  // ---- 1. Look at the shot.
  const ShotClassification shot = classify_shot(tracks);
  health.classified_as = shot.kind;
  health.notes.push_back(std::string("classified as ") + to_string(shot.kind) + ": " + shot.reason);
  PipelineMode mode = PipelineMode::kGeneral;
  if (options.force_mode) {
    mode = options.mode;
    health.notes.push_back(std::string("mode forced to ") + to_string(mode));
  } else if (shot.kind == ShotKind::kNodal) {
    mode = PipelineMode::kNodal;
  } else if (shot.kind == ShotKind::kPlanar) {
    mode = PipelineMode::kPlanar;
  }
  health.mode = mode;

  // ---- 2. Solve.
  if (mode == PipelineMode::kNodal) {
    NodalOptions nodal;
    nodal.refine_focal = options.self_calibrate;
    nodal.min_shared_tracks = 6;
    const auto solved = solve_nodal(tracks, nodal);
    if (!solved.ok()) {
      return Error{"pipeline (nodal): " + solved.error().message};
    }
    out.project = solved.value().project;
    health.registered_frames = static_cast<int>(solved.value().project.poses.size());
    health.points = static_cast<int>(solved.value().project.points.size());
    health.rms_px = solved.value().rms_px;
    health.strategy = SolveStrategy::kIncremental;
    health.notes.push_back("nodal solve: rotations and a focal length, no depth");
    health.warnings.push_back(IdentifiabilityWarning{
        Severity::kInfo, "nodal_mode",
        "The camera turns without moving, so points have directions but no depth.",
        "Add reference stills from another position, or move the camera, to get depth."});
    return out;
  }

  StrategyOptions strategy = options.strategy;
  strategy.sfm.refine_intrinsics = options.self_calibrate;
  SolveStrategy used = SolveStrategy::kIncremental;
  auto solved = solve_shot(tracks, strategy, &used);
  if (!solved.ok()) {
    return Error{"pipeline: " + solved.error().message};
  }
  health.strategy = used;
  health.notes.push_back(std::string("solved with the ") + to_string(used) + " strategy");
  out.project = solved.value().project;
  health.registered_frames = static_cast<int>(solved.value().registered.size());
  health.points = solved.value().points;
  health.rms_px = solved.value().rms_px;

  // ---- 3. Measure the result.
  auto problem = build_problem(out.project);
  if (!problem.ok()) {
    return Error{"pipeline: " + problem.error().message};
  }
  SolveProblem sp = problem.value();
  for (int i = 0; i < 4; ++i) {
    sp.intrinsics.fix(i);
  }
  SolverOptions robust;
  robust.loss = LossConfig{LossKind::kCauchy, 2.0};
  robust.max_iterations = 20;
  const auto polished = solve(sp, robust);
  if (polished.ok()) {
    sp = polished.value().problem;
    health.rms_px = polished.value().summary.rms_px;
    health.bad_tracks.clear();
    for (const TrackVerdict& v : detect_bad_tracks(polished.value(), options.bad_tracks)) {
      if (v.bad) {
        health.bad_tracks.push_back(v);
      }
    }
    if (options.remove_bad_tracks && !health.bad_tracks.empty()) {
      std::vector<int> ids;
      for (const TrackVerdict& v : health.bad_tracks) {
        ids.push_back(v.track_id);
      }
      const auto [reduced, changes] = remove_tracks(sp, ids);
      const auto again = solve(reduced, robust);
      if (again.ok()) {
        sp = again.value().problem;
        health.rms_px = again.value().summary.rms_px;
        health.tracks_removed = static_cast<int>(ids.size());
        health.notes.push_back("removed " + std::to_string(ids.size()) +
                               " tracks judged bad (opt-in)");
        out.project = apply_solution(out.project, again.value());
      }
    } else if (!health.bad_tracks.empty()) {
      health.notes.push_back(std::to_string(health.bad_tracks.size()) +
                             " tracks look bad; none removed, review them");
    }
  }
  const std::vector<double> parallax = point_parallax(sp);
  if (!parallax.empty()) {
    health.parallax = ParallaxDistribution{*std::min_element(parallax.begin(), parallax.end()),
                                           percentile(parallax, 0.5), percentile(parallax, 0.9),
                                           *std::max_element(parallax.begin(), parallax.end())};
    std::vector<double> uncertainty;
    for (const double degrees : parallax) {
      const double radians = std::max(degrees, 0.01) * kPi / 180.0;
      uncertainty.push_back(health.rms_px / (sp.intrinsics.values[0] * radians));
    }
    health.depth_uncertainty_median = percentile(uncertainty, 0.5);
    health.depth_uncertainty_p90 = percentile(uncertainty, 0.9);
  }
  const auto degeneracy = analyze_degeneracy(sp);
  if (degeneracy.ok()) {
    health.warnings = degeneracy.value().warnings;
  }
  return out;
}

}  // namespace librecam
