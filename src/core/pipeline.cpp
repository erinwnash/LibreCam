#include "librecam/pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>

#include "librecam/camera_model.hpp"
#include "librecam/nodal.hpp"
#include "librecam/problem.hpp"
#include "librecam/path_prior.hpp"
#include "librecam/sfm.hpp"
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

// Real cameras do not jump. The step of the camera centre per frame is compared with the typical
// step and with the size of the whole path; a step far above both is a frame the solve could not
// place, whatever the reprojection error there says.
struct PathCheck {
  std::vector<int> jumps;  ///< The first frame of each jump.
  double extent = 0.0;     ///< How far the path ranges from its middle (90th percentile).
};

PathCheck check_path(const Project& project) {
  PathCheck out;
  std::vector<const FramePose*> poses;
  for (const FramePose& p : project.poses) {
    poses.push_back(&p);
  }
  std::sort(poses.begin(), poses.end(),
            [](const FramePose* a, const FramePose* b) { return a->frame < b->frame; });
  if (poses.size() < 4) {
    return out;
  }
  std::vector<Vec3> centres;
  for (const FramePose* p : poses) {
    centres.push_back(p->camera_from_world.inverse().translation());
  }
  Vec3 middle = Vec3::Zero();
  for (int axis = 0; axis < 3; ++axis) {
    std::vector<double> v;
    for (const Vec3& c : centres) {
      v.push_back(c[axis]);
    }
    middle[axis] = percentile(v, 0.5);
  }
  std::vector<double> distances;
  for (const Vec3& c : centres) {
    distances.push_back((c - middle).norm());
  }
  out.extent = percentile(distances, 0.9);
  std::vector<double> steps;
  for (std::size_t i = 1; i < poses.size(); ++i) {
    const int gap = std::max(1, poses[i]->frame - poses[i - 1]->frame);
    steps.push_back((centres[i] - centres[i - 1]).norm() / gap);
  }
  const double limit = std::max(6.0 * percentile(steps, 0.5), 0.06 * out.extent);
  for (std::size_t i = 0; i < steps.size(); ++i) {
    if (steps[i] > limit) {
      out.jumps.push_back(poses[i]->frame);
    }
  }
  return out;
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
  health.notes.push_back(std::string("the shot looks ") + (shot.kind == ShotKind::kNodal ? "like a pure turn (nodal)" : to_string(shot.kind)) + ": " + shot.reason);
  PipelineMode mode = PipelineMode::kGeneral;
  if (options.force_mode) {
    mode = options.mode;
    health.notes.push_back(std::string("you chose ") + (mode == PipelineMode::kGeneral ? "a free camera" : to_string(mode)) +
                           "; solved that way whatever the shot looks like");
    if (mode == PipelineMode::kGeneral && shot.kind == ShotKind::kNodal) {
      health.notes.push_back(
          "the tracks look like a camera that only turns, so its position is weakly measured; "
          "expect the path to wander where the turn is largest");
    }
  } else if (shot.kind == ShotKind::kNodal) {
    mode = PipelineMode::kNodal;
  } else if (shot.kind == ShotKind::kPlanar) {
    mode = PipelineMode::kPlanar;
  }
  health.mode = mode;

  // ---- 2. Solve.
  if (mode == PipelineMode::kNodal) {
    NodalOptions nodal;
    nodal.refine_focal = options.self_calibrate || options.variable_focal;
    nodal.variable_focal = options.variable_focal;
    nodal.min_shared_tracks = 6;
    const auto solved = solve_nodal(tracks, nodal);
    // The look at the shot only compared the first frame with a later one. A nodal solve is
    // believed only when it explains every track: if the camera really moved, the rotation-only
    // model leaves errors of many pixels, and the general solve is used instead. A mode the user
    // forced is never overridden.
    constexpr double kNodalMaxRmsPx = 2.5;
    const bool fits = solved.ok() && solved.value().rms_px <= kNodalMaxRmsPx;
    if (options.force_mode || fits) {
      if (!solved.ok()) {
        return Error{"pipeline (nodal): " + solved.error().message};
      }
      out.project = solved.value().project;
      health.registered_frames = static_cast<int>(solved.value().project.poses.size());
      health.points = static_cast<int>(solved.value().project.points.size());
      health.rms_px = solved.value().rms_px;
      health.zoom = solved.value().zoom;
      health.strategy = SolveStrategy::kIncremental;
      health.notes.push_back("nodal solve: rotations and a focal length, no depth");
      health.warnings.push_back(IdentifiabilityWarning{
          Severity::kInfo, "nodal_mode",
          "The camera turns without moving, so points have directions but no depth.",
          "Add reference stills from another position, or move the camera, to get depth."});
      return out;
    }
    health.notes.push_back(
        solved.ok() ? "a nodal solve left " + std::to_string(solved.value().rms_px) +
                          " px of error, so the camera is moving through space, not just turning; "
                          "solved as a general shot instead"
                    : "a nodal solve failed (" + solved.error().message +
                          "); solved as a general shot instead");
    mode = PipelineMode::kGeneral;
    health.mode = mode;
  }

  StrategyOptions strategy = options.strategy;
  strategy.sfm.cancel = options.cancel;
  for (const Track& t : tracks.tracks) {
    if (t.weight != 1.0) {
      strategy.sfm.track_weights[t.id] = t.weight;
    }
  }
  SolveStrategy used = SolveStrategy::kIncremental;
  // The focal length is held at the value given first. Self-calibration then tries a free focal
  // length and keeps it only when it explains the tracks clearly better (the residual falls by
  // more than 30 %): a lateral dolly cannot tell focal length from depth, and a free focal length
  // there drifts to fit noise without improving the fit.
  strategy.sfm.refine_intrinsics = false;
  auto solved = solve_shot(tracks, strategy, &used);
  if (!solved.ok()) {
    return Error{"pipeline: " + solved.error().message};
  }
  const auto stopped = [&options] { return options.cancel != nullptr && options.cancel->load(); };
  bool calibrated = false;
  if (options.self_calibrate && solved.value().rms_px <= 0.5) {
    health.notes.push_back("the tracks already fit to within half a pixel; focal length held");
  } else if (options.self_calibrate) {
    StrategyOptions free_focal = options.strategy;
    free_focal.sfm.refine_intrinsics = true;
    free_focal.sfm.cancel = options.cancel;
    free_focal.sfm.track_weights = strategy.sfm.track_weights;
    SolveStrategy used_free = used;
    auto trial = solve_shot(tracks, free_focal, &used_free);
    if (!trial.ok() && is_cancelled(trial.error())) {
      return trial.error();
    }
    if (trial.ok() && trial.value().rms_px < 0.7 * solved.value().rms_px) {
      health.notes.push_back("a free focal length explained the tracks clearly better (" +
                             std::to_string(trial.value().rms_px) + " px against " +
                             std::to_string(solved.value().rms_px) + " px); kept it");
      solved = std::move(trial);
      used = used_free;
      calibrated = true;
    } else {
      health.notes.push_back(
          "a free focal length did not explain the tracks clearly better; "
          "the focal length given was kept");
    }
  }
  health.strategy = used;
  health.notes.push_back(std::string("solved with the ") + to_string(used) + " strategy" +
                         (calibrated ? ", focal length solved" : ", focal length held"));
  out.project = solved.value().project;
  health.registered_frames = static_cast<int>(solved.value().registered.size());
  health.points = solved.value().points;
  health.rms_px = solved.value().rms_px;

  // Frames the first pass could not place: register them against the points already solved. The
  // earlier camera is kept (the result is aligned back onto it); the extension is believed only if
  // the fit stays about as good.
  if (health.registered_frames < health.frames && out.project.points.size() >= 4 && !stopped()) {
    SfmOptions extend;
    extend.cancel = options.cancel;
    auto filled = extend_solve(out.project, extend);
    if (!filled.ok() && is_cancelled(filled.error())) {
      return filled.error();
    }
    if (filled.ok() && !filled.value().added.empty() &&
        filled.value().rms_px <= std::max(1.0, 1.5 * health.rms_px)) {
      health.notes.push_back("placed " + std::to_string(filled.value().added.size()) +
                             " frames the first pass left out, from the points already solved");
      out.project = filled.value().project;
      health.registered_frames = static_cast<int>(out.project.poses.size());
      health.points = static_cast<int>(out.project.points.size());
      health.rms_px = filled.value().rms_px;
    }
  }
  const PathCheck path_before = check_path(out.project);
  const bool path_jumps = !path_before.jumps.empty();

  // ---- 3. Measure the result.
  // Tracks that never triangulated take no part in the measurement; they are reported as bad (a
  // negative RMS says there was no fit at all) and stay in the project.
  Project measured = out.project;
  {
    std::set<int> has_point;
    for (const PointEntry& p : out.project.points) {
      has_point.insert(p.track_id);
    }
    measured.tracks.clear();
    for (const Track& t : out.project.tracks) {
      if (has_point.count(t.id) != 0) {
        measured.tracks.push_back(t);
      } else {
        TrackVerdict v;
        v.track_id = t.id;
        v.length = static_cast<int>(t.observations.size());
        v.rms_px = -1.0;
        v.badness = 1e9;
        v.bad = true;
        health.bad_tracks.push_back(v);
      }
    }
  }
  auto problem = build_problem(measured, ProblemOptions{.ignore_unplaced_frames = true});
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
  robust.cancel = options.cancel;
  if (stopped()) {
    return cancelled_error();
  }
  // A zoom or a rolling shutter changes the model, so the polish solves that model instead.
  if (options.variable_focal) {
    sp.intrinsics.states[0].state = ParamState::kFree;
    sp.intrinsics.states[1].state = ParamState::kFree;
    give_each_camera_own_focal(sp);
    add_focal_smoothness(sp, 1.0);
    robust.max_iterations = 80;
    health.notes.push_back("variable focal length: one focal per frame, smooth in time");
  }
  if (options.rolling_shutter_readout > 0.0) {
    sp.rolling_shutter.enabled = true;
    sp.rolling_shutter.readout = options.rolling_shutter_readout;
    sp.rolling_shutter.image_height = out.project.camera.image_height;
    robust.max_iterations = std::max(robust.max_iterations, 60);
    health.notes.push_back("rolling shutter: readout " +
                           std::to_string(options.rolling_shutter_readout) + " frame periods");
  }
  if (path_jumps) {
    // Frames whose camera jumps are weakly placed (often a stretch that is nearly a pure turn,
    // where the position is not measured). Pull the path smooth, against the tracks, and keep
    // the result; the strength follows the size of the path.
    SmoothnessPrior prior;
    prior.position_sigma = Vec3::Constant(std::max(1e-6, 0.03 * path_before.extent));
    add_smoothness_prior(sp, prior);
    robust.max_iterations = std::max(robust.max_iterations, 60);
    health.notes.push_back("the camera path jumps at " + std::to_string(path_before.jumps.size()) +
                           " frames (first: " + std::to_string(path_before.jumps.front()) +
                           "); solved again with a smoothness prior on the path");
  }
  const auto polished = solve(sp, robust);
  if (!polished.ok() && is_cancelled(polished.error())) {
    return polished.error();
  }
  if (polished.ok()) {
    sp = polished.value().problem;
    if (path_jumps || options.variable_focal || options.rolling_shutter_readout > 0.0) {
      out.project = apply_solution(out.project, polished.value());
      if (options.variable_focal) {
        health.zoom = zoom_curve_of(sp);
      }
    }
    if (path_jumps) {
      const PathCheck after = check_path(out.project);
      health.notes.push_back(after.jumps.empty()
                                 ? "the camera path is smooth now"
                                 : "the camera path still jumps at " +
                                       std::to_string(after.jumps.size()) + " frames");
      if (!after.jumps.empty()) {
        health.warnings.push_back(IdentifiabilityWarning{
            Severity::kWarning, "camera_path_jumps",
            "The camera position jumps at frame " + std::to_string(after.jumps.front()) +
                " (and " + std::to_string(after.jumps.size() - 1) +
                " more): there the position is not measured by the tracks, which is what a camera "
                "that turns more than it moves does. Treat those frames as unreliable.",
            "Track points at different depths there, or solve the turning stretch as nodal."});
      }
    }
    health.rms_px = polished.value().summary.rms_px;
    for (const TrackVerdict& v : detect_bad_tracks(polished.value(), options.bad_tracks)) {
      health.track_stats.push_back(v);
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
    health.warnings.insert(health.warnings.end(), degeneracy.value().warnings.begin(),
                           degeneracy.value().warnings.end());
  }
  return out;
}

}  // namespace librecam
