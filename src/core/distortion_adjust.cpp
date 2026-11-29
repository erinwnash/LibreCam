#include "librecam/distortion_adjust.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <future>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include "librecam/lens_block.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/problem.hpp"

namespace librecam {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kGolden = 0.6180339887498949;
constexpr int kAttemptIterations = 30;   ///< Iterations of one attempt of the scan (a warm start converges fast).
constexpr double kEdgeFraction = 0.6;    ///< "Near the edge" for the coverage note.
constexpr double kFineSigmaScale = 1.0;  ///< A fine-adjust term may move about 0.02 (preset_sigma) from its start.

Result<std::shared_ptr<const LensModel>> model_for(const std::string& id) {
  auto made = make_lens_model(id);
  if (!made.ok()) {
    return made.error();
  }
  return std::shared_ptr<const LensModel>(std::move(made.value()));
}

/// The tracks that have a solved point, and the points whose track takes part; the others stay out of the fit. A
/// track the caller left out (switched off after the solve) keeps its point in the caller's project, for proxies.
Project placed_only(const Project& p) {
  Project working = p;
  std::set<int> have_point;
  for (const PointEntry& point : working.points) {
    have_point.insert(point.track_id);
  }
  std::erase_if(working.tracks, [&](const Track& t) { return !have_point.contains(t.id); });
  std::set<int> have_track;
  for (const Track& t : working.tracks) {
    have_track.insert(t.id);
  }
  std::erase_if(working.points, [&](const PointEntry& point) { return !have_track.contains(point.track_id); });
  return working;
}

/// A camera fit with the lens held at `values`. `hold_focal` also fixes the focal length (both axes).
Result<SolveOutput> fit_with_lens(const SolveProblem& base, const std::shared_ptr<const LensModel>& model,
                                  const std::vector<double>& values, bool hold_focal, int iterations,
                                  const SolverOptions& options) {
  SolveProblem sp = base;
  sp.lens = make_lens_block(model);
  sp.lens.parameters.values = values;
  for (int i = 0; i < sp.lens.parameter_count(); ++i) {
    sp.lens.fix(i);
  }
  if (hold_focal) {
    sp.intrinsics.fix(0);
    sp.intrinsics.fix(1);
  }
  SolverOptions o = options;
  o.max_iterations = iterations;
  return solve(sp, o);
}

bool stopped(const SolverOptions& options) {
  return options.cancel != nullptr && options.cancel->load();
}

// The coarse scan ranks candidate lenses; it does not need every frame and every track to do that. A long shot is
// sampled (evenly spaced frames, the longest-lived tracks), the way the precision setting of a camera adjustment picks a
// subset of frames. A short problem is its own sample.
constexpr int kScanCameras = 24;
constexpr int kScanPoints = 120;
constexpr std::size_t kScanMinObservations = 1500;

SolveProblem scan_problem(const SolveProblem& full) {
  const int cameras = static_cast<int>(full.cameras.size());
  if (full.observations.size() < kScanMinObservations || cameras <= kScanCameras) {
    return full;
  }
  std::vector<int> camera_map(static_cast<std::size_t>(cameras), -1);
  int kept_cameras = 0;
  for (int i = 0; i < kScanCameras; ++i) {
    const int index = static_cast<int>(std::lround(static_cast<double>(i) * (cameras - 1) / (kScanCameras - 1)));
    if (camera_map[static_cast<std::size_t>(index)] < 0) {
      camera_map[static_cast<std::size_t>(index)] = kept_cameras++;
    }
  }
  std::vector<int> seen(full.points.size(), 0);  // observations of each point in the kept cameras
  for (const ProblemObservation& o : full.observations) {
    if (camera_map[static_cast<std::size_t>(o.camera_index)] >= 0) {
      ++seen[static_cast<std::size_t>(o.point_index)];
    }
  }
  std::vector<int> order;
  for (std::size_t i = 0; i < seen.size(); ++i) {
    if (seen[i] >= 3) {
      order.push_back(static_cast<int>(i));
    }
  }
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return seen[static_cast<std::size_t>(a)] > seen[static_cast<std::size_t>(b)]; });
  if (static_cast<int>(order.size()) > kScanPoints) {
    order.resize(static_cast<std::size_t>(kScanPoints));
  }
  if (order.size() < 12 || kept_cameras < 3) {
    return full;  // too little left to rank lenses on: use everything
  }
  std::vector<int> point_map(full.points.size(), -1);
  SolveProblem sub;
  sub.intrinsics = full.intrinsics;
  sub.extra_intrinsics = full.extra_intrinsics;
  sub.lens = full.lens;
  sub.pixel_aspect_sigma = full.pixel_aspect_sigma;
  sub.pixel_aspect = full.pixel_aspect;
  sub.rolling_shutter = full.rolling_shutter;
  sub.nodal = full.nodal;
  for (int i = 0; i < cameras; ++i) {
    if (camera_map[static_cast<std::size_t>(i)] >= 0) {
      sub.frames.push_back(full.frames[static_cast<std::size_t>(i)]);
      sub.cameras.push_back(full.cameras[static_cast<std::size_t>(i)]);
      if (!full.camera_intrinsics.empty()) {
        sub.camera_intrinsics.push_back(full.camera_intrinsics[static_cast<std::size_t>(i)]);
      }
    }
  }
  int kept_points = 0;
  for (const int index : order) {
    point_map[static_cast<std::size_t>(index)] = kept_points++;
    sub.track_ids.push_back(full.track_ids[static_cast<std::size_t>(index)]);
    sub.points.push_back(full.points[static_cast<std::size_t>(index)]);
  }
  for (const ProblemObservation& o : full.observations) {
    const int cam = camera_map[static_cast<std::size_t>(o.camera_index)];
    const int pt = point_map[static_cast<std::size_t>(o.point_index)];
    if (cam >= 0 && pt >= 0) {
      sub.observations.push_back(ProblemObservation{cam, pt, o.uv, o.weight});
    }
  }
  return sub;  // extra residual terms (survey, paths) are left out: they do not tell lenses apart
}

/// Is the lens map (undistorted radius -> distorted radius) increasing from the centre to the corner?
bool map_is_monotonic(const LensModel& model, const std::vector<double>& params, double corner_radius) {
  constexpr int kSteps = 96;
  // Along both axes: an anamorphic lens bends the two differently, and either can fold back first.
  for (const bool along_x : {true, false}) {
    double previous = 0.0;
    for (int i = 1; i <= kSteps; ++i) {
      const double r = corner_radius * static_cast<double>(i) / kSteps;
      Vec2 d = Vec2::Zero();
      if (!model.distort(params.data(), along_x ? Vec2(r, 0.0) : Vec2(0.0, r), d)) {
        return false;  // outside the lens's validity domain before the corner
      }
      const double along = along_x ? d.x() : d.y();
      if (!(along > previous)) {
        return false;
      }
      previous = along;
    }
  }
  return true;
}

}  // namespace

bool is_lens_distortion_term(std::string_view model_id, std::string_view term) {
  if (model_id != "anamorphic") {
    return true;
  }
  for (const std::string_view t : {"kx1", "kx2", "kx3", "ky1", "ky2", "ky3", "ex1", "ex2", "ex3", "ey1", "ey2", "ey3",
                                   "cyl_x", "cyl_y"}) {
    if (term == t) {
      return true;
    }
  }
  return false;
}

Result<DistortionCheck> check_distortion(const Project& solved, const SolverOptions& options) {
  const Project working = placed_only(solved);
  auto problem = build_problem(working, ProblemOptions{.ignore_unplaced_frames = true});
  if (!problem.ok()) {
    return problem.error();
  }
  const std::string model_id = solved.lens ? solved.lens->model : std::string("brown_conrady");
  // The lens the project carries, at its own version (a project from an older build keeps its older lens).
  auto model = [&]() -> Result<std::shared_ptr<const LensModel>> {
    if (!solved.lens) {
      return model_for(model_id);
    }
    auto made = make_lens_model(solved.lens->model, solved.lens->version);
    if (!made.ok()) {
      return made.error();
    }
    return std::shared_ptr<const LensModel>(std::move(made.value()));
  }();
  if (!model.ok()) {
    return model.error();
  }
  std::vector<double> given = model.value()->default_parameters();
  if (solved.lens && static_cast<int>(solved.lens->params.size()) == model.value()->parameter_count()) {
    given = solved.lens->params;
  }
  const std::vector<double> none = model.value()->default_parameters();
  const SolveProblem& base = problem.value();
  const bool hold_focal = base.intrinsics.states.size() >= 2 && base.intrinsics.states[0].state == ParamState::kFixed;
  const double corner_radius = std::hypot(0.5 * static_cast<double>(working.camera.image_width),
                                          0.5 * static_cast<double>(working.camera.image_height)) /
                               std::max(1.0, working.camera.fx);
  if (!map_is_monotonic(*model.value(), given, corner_radius)) {
    // Nothing can be fitted through a lens that folds back: say so without a solve.
    DistortionCheck folded;
    folded.monotonic = false;
    folded.verdict = DistortionVerdict::kContradicted;
    folded.notes.emplace_back(
        "The lens map stops increasing before the corners: undistorting would fold the picture back on itself. "
        "Lower the higher-order term.");
    return folded;
  }
  // Two refits, with the lens and without: the first half of the progress and the second.
  SolverOptions first = options;
  SolverOptions second = options;
  if (options.on_iteration) {
    first.on_iteration = [&options](int i, int most) { options.on_iteration(i, 2 * most); };
    second.on_iteration = [&options](int i, int most) { options.on_iteration(most + i, 2 * most); };
  }
  auto with = fit_with_lens(base, model.value(), given, hold_focal, 100, first);
  if (!with.ok()) {
    return with.error();
  }
  auto without = fit_with_lens(base, model.value(), none, hold_focal, 100, second);
  if (!without.ok()) {
    return without.error();
  }

  DistortionCheck check;
  check.rms_with_px = with.value().summary.rms_px;
  check.rms_without_px = without.value().summary.rms_px;
  const std::vector<double>& rw = with.value().summary.residuals_px;
  const std::vector<double>& ro = without.value().summary.residuals_px;
  const std::size_t n = std::min(rw.size(), ro.size()) / 2;
  check.observations = static_cast<int>(n);

  // Rings by distance from the image centre, as a fraction of the way to a corner.
  const double half_w = 0.5 * static_cast<double>(working.camera.image_width);
  const double half_h = 0.5 * static_cast<double>(working.camera.image_height);
  const double corner = std::max(1.0, std::hypot(half_w, half_h));
  constexpr int kBins = 5;
  std::vector<double> sum_with(kBins, 0.0);
  std::vector<double> sum_without(kBins, 0.0);
  std::vector<int> count(kBins, 0);
  int edge = 0;
  double rss_with = 0.0;
  double rss_without = 0.0;
  for (std::size_t i = 0; i < n && i < base.observations.size(); ++i) {
    const Vec2& uv = base.observations[i].uv;
    const double radius = std::hypot(uv.x() - half_w, uv.y() - half_h) / corner;
    const auto bin = static_cast<std::size_t>(std::clamp(static_cast<int>(radius * kBins), 0, kBins - 1));
    const double a = (rw[2 * i] * rw[2 * i]) + (rw[(2 * i) + 1] * rw[(2 * i) + 1]);
    const double b = (ro[2 * i] * ro[2 * i]) + (ro[(2 * i) + 1] * ro[(2 * i) + 1]);
    sum_with[bin] += a;
    sum_without[bin] += b;
    ++count[bin];
    rss_with += a;
    rss_without += b;
    edge += radius > kEdgeFraction ? 1 : 0;
  }
  for (std::size_t b = 0; b < static_cast<std::size_t>(kBins); ++b) {
    DistortionBin bin;
    bin.radius_from = static_cast<double>(b) / kBins;
    bin.radius_to = static_cast<double>(b + 1) / kBins;
    bin.count = count[b];
    if (bin.count > 0) {
      bin.rms_with_px = std::sqrt(sum_with[b] / (2.0 * bin.count));
      bin.rms_without_px = std::sqrt(sum_without[b] / (2.0 * bin.count));
    }
    check.bins.push_back(bin);
  }
  check.edge_share = n > 0 ? static_cast<double>(edge) / static_cast<double>(n) : 0.0;

  // Does the lens beat none, net of the terms it spends? (BIC over the 2n residuals.)
  int used = 0;
  for (std::size_t i = 0; i < given.size(); ++i) {
    used += given[i] != none[i] ? 1 : 0;
  }
  const double residuals = 2.0 * static_cast<double>(n);
  if (rss_with > 0.0 && rss_without > 0.0 && residuals > 0.0) {
    check.bic_gain = (residuals * std::log(rss_without / rss_with)) - (static_cast<double>(used) * std::log(residuals));
  }

  const double fx = std::max(1.0, working.camera.fx);
  check.monotonic = map_is_monotonic(*model.value(), given, corner / fx);

  const double ratio = check.rms_without_px > 0.0 ? check.rms_with_px / check.rms_without_px : 1.0;
  if (used == 0) {
    check.verdict = DistortionVerdict::kNoEvidence;
    check.notes.emplace_back("The lens has no distortion terms set.");
    const DistortionBin& outer = check.bins.back();
    const DistortionBin& inner = check.bins.front();
    if (outer.count > 0 && inner.count > 0 && outer.rms_with_px > 2.0 * std::max(inner.rms_with_px, 0.05)) {
      check.notes.emplace_back(
          "The tracks fit worse near the edges than in the middle, which is what distortion looks like: a "
          "distortion term is probably missing.");
    }
  } else if (ratio >= 1.03) {
    check.verdict = DistortionVerdict::kContradicted;
    check.notes.emplace_back("The tracks fit worse with this lens than with none: it does not belong to this shot.");
  } else if (ratio <= 0.97 && check.bic_gain > 10.0) {
    check.verdict = DistortionVerdict::kSupported;
  } else {
    check.verdict = DistortionVerdict::kNoEvidence;
    check.notes.emplace_back(
        "The tracks fit about as well with this lens as with none: they do not show it either way.");
  }
  if (!check.monotonic) {
    check.notes.emplace_back(
        "The lens map stops increasing before the corners: undistorting would fold the picture back on itself. "
        "Lower the higher-order term.");
  }
  if (check.edge_share < 0.05 && check.observations > 0) {
    check.notes.emplace_back(
        "Few tracks reach the edges of the frame, so the distortion there is not measured. Track features that "
        "travel out to the corners.");
  }
  return check;
}

Result<DistortionAdjustResult> adjust_distortion(const Project& solved, const DistortionAdjustOptions& options) {
  if (solved.lens && solved.lens->source == ParamSource::kKnown) {
    return Error{"the lens is a given (measured) one; adjusting from the tracks would overwrite it"};
  }
  const Project working = placed_only(solved);
  if (working.tracks.empty() || working.poses.empty()) {
    return Error{"solve the camera first: the distortion is adjusted from the solved tracks"};
  }
  auto problem = build_problem(working, ProblemOptions{.ignore_unplaced_frames = true});
  if (!problem.ok()) {
    return problem.error();
  }
  auto model = model_for(options.model);
  if (!model.ok()) {
    return model.error();
  }
  const int count = model.value()->parameter_count();
  std::vector<double> values = model.value()->default_parameters();
  for (std::size_t i = 0; i < values.size() && i < options.start.size(); ++i) {
    values[i] = options.start[i];
  }
  // Default states: the first radial term is searched for, every other term stays where it starts.
  std::vector<ParamPreset> states(static_cast<std::size_t>(count), ParamPreset::kFixed);
  if (options.states.empty()) {
    for (int i = 0; i < count; ++i) {
      // The main radial term: k1 for a spherical lens, the two per-axis terms (kx1, ky1) for an anamorphic one.
      const std::string_view name = model.value()->parameter_name(i);
      if (name == "k1" || name == "kx1" || name == "ky1") {
        states[static_cast<std::size_t>(i)] = ParamPreset::kUnknown;
      }
    }
  } else {
    for (std::size_t i = 0; i < states.size() && i < options.states.size(); ++i) {
      states[i] = options.states[i];
    }
  }

  // The base problem: the centre of distortion is held (it is only measurable with a grid or with plenty of
  // motion), and square pixels are assumed softly.
  SolveProblem base = std::move(problem.value());
  base.intrinsics.fix(2);
  base.intrinsics.fix(3);
  if (base.pixel_aspect_sigma <= 0.0) {
    base.pixel_aspect_sigma = 0.01;
  }
  if (!options.coplanar.empty()) {
    ConstraintSet planes;
    planes.coplanar = options.coplanar;
    add_constraints(base, planes);
  }
  const bool focal_given = base.intrinsics.states.size() >= 2 && base.intrinsics.states[0].state == ParamState::kFixed;

  DistortionAdjustResult result;
  const SolverOptions& so = options.solver;
  const auto bail = [&]() { return stopped(so); };

  // The reference: no lens, camera refitted.
  const std::vector<double> none = model.value()->default_parameters();
  {
    auto pin = fit_with_lens(base, model.value(), none, focal_given, 100, so);
    if (!pin.ok() && !bail()) {
      return pin.error();
    }
    result.rms_pinhole_px = pin.ok() ? pin.value().summary.rms_px : kInf;
  }

  struct Best {
    std::vector<double> values;
    double rms = kInf;
    std::optional<SolveOutput> output;
  };
  Best best;
  int number = 0;
  double reported_best = kInf;  // the best deviation seen so far, which never goes up
  const SolveProblem scan_base = scan_problem(base);
  const bool sampled = scan_base.cameras.size() != base.cameras.size() || scan_base.points.size() != base.points.size();
  const auto record = [&](DistortionLevel level, const std::vector<double>& tried, const Result<SolveOutput>& out) {
    DistortionAttempt a;
    a.number = ++number;
    a.level = level;
    a.params = tried;
    a.rms_px = out.ok() ? out.value().summary.rms_px : kInf;
    if (out.ok() && a.rms_px < best.rms) {
      best.values = tried;
      best.rms = a.rms_px;
      best.output = out.value();
    }
    reported_best = std::min(reported_best, a.rms_px);
    a.best_rms_px = reported_best;
    result.attempts.push_back(a);
    if (options.on_attempt) {
      options.on_attempt(a);
    }
  };
  const double corner_n = std::hypot(0.5 * static_cast<double>(working.camera.image_width),
                                     0.5 * static_cast<double>(working.camera.image_height)) /
                          std::max(1.0, working.camera.fx);
  const auto try_values = [&](DistortionLevel level, const std::vector<double>& tried) {
    if (!map_is_monotonic(*model.value(), tried, corner_n)) {
      // A lens that folds back (or cannot be evaluated) before the corners is not a candidate: no solve, no noise.
      record(level, tried, Error{"the lens map folds back before the corners"});
      return kInf;
    }
    auto out = fit_with_lens(scan_base, model.value(), tried, /*hold_focal=*/true, kAttemptIterations, so);
    const double rms = out.ok() ? out.value().summary.rms_px : kInf;
    record(level, tried, out);
    return rms;
  };

  // ---- Coarse level: every Unknown term, scanned around its start, then narrowed. ----
  bool any_unknown = false;
  double width = options.search_half_width;
  for (int term = 0; term < count && !bail(); ++term) {
    const auto t = static_cast<std::size_t>(term);
    if (states[t] != ParamPreset::kUnknown) {
      continue;
    }
    any_unknown = true;
    const double centre = values[t];
    const int steps = std::max(3, options.coarse_steps | 1);  // odd, so the start itself is a candidate
    const double step = 2.0 * width / static_cast<double>(steps - 1);
    double best_value = centre;
    double best_rms = kInf;
    for (int i = 0; i < steps && !bail(); ++i) {
      std::vector<double> tried = values;
      tried[t] = centre - width + (step * static_cast<double>(i));
      const double rms = try_values(DistortionLevel::kCoarse, tried);
      if (rms < best_rms) {
        best_rms = rms;
        best_value = tried[t];
      }
    }
    // Narrow the bracket around the best candidate (golden section).
    double lo = best_value - step;
    double hi = best_value + step;
    double x1 = hi - (kGolden * (hi - lo));
    double x2 = lo + (kGolden * (hi - lo));
    std::vector<double> t1 = values;
    std::vector<double> t2 = values;
    t1[t] = x1;
    t2[t] = x2;
    double f1 = bail() ? kInf : try_values(DistortionLevel::kCoarse, t1);
    double f2 = bail() ? kInf : try_values(DistortionLevel::kCoarse, t2);
    for (int i = 2; i < options.refine_attempts && !bail(); ++i) {
      if (f1 < f2) {
        hi = x2;
        x2 = x1;
        f2 = f1;
        x1 = hi - (kGolden * (hi - lo));
        t1[t] = x1;
        f1 = try_values(DistortionLevel::kCoarse, t1);
      } else {
        lo = x1;
        x1 = x2;
        f1 = f2;
        x2 = lo + (kGolden * (hi - lo));
        t2[t] = x2;
        f2 = try_values(DistortionLevel::kCoarse, t2);
      }
    }
    if (best.rms < kInf && !best.values.empty()) {
      values[t] = best.values[t];
    }
    width *= 0.5;  // each further term is searched over half the range
  }

  // The scan ranked lenses on a sample. The best one is refitted on the whole shot (cameras and points of every frame),
  // so what the joint pass below starts from, and is compared with, is the full problem.
  if (sampled && best.output.has_value() && !bail()) {
    auto whole = fit_with_lens(base, model.value(), best.values, /*hold_focal=*/true, 100, so);
    if (whole.ok()) {
      best.rms = whole.value().summary.rms_px;
      best.output = std::move(whole.value());
    }
  }

  // ---- Fine level: everything that is not fixed adjusted together; the focal length is freed unless given. ----
  if (!bail()) {
    SolveProblem joint = base;
    joint.lens = make_lens_block(model.value());
    joint.lens.parameters.values = best.values.empty() ? values : best.values;
    bool adjusts = false;
    for (int i = 0; i < count; ++i) {
      const ParamPreset state = states[static_cast<std::size_t>(i)];
      if (state == ParamPreset::kFixed) {
        joint.lens.fix(i);
      } else {
        adjusts = true;
        if (state == ParamPreset::kFineAdjust) {
          joint.lens.set_prior(i, values[static_cast<std::size_t>(i)],
                               preset_sigma(ParamPreset::kFineAdjust, kFineSigmaScale));
        }
      }
    }
    if (adjusts) {
      SolverOptions o = so;
      o.max_iterations = 100;
      auto out = solve(joint, o);
      if (out.ok() || !bail()) {
        const std::vector<double> tried =
            out.ok() ? out.value().problem.lens.parameters.values : joint.lens.parameters.values;
        // The joint result counts only when it is a valid map and no worse than the best scan attempt.
        const bool valid = out.ok() && map_is_monotonic(*model.value(), tried, 1.0);
        DistortionAttempt a;
        a.number = ++number;
        a.level = DistortionLevel::kFine;
        a.params = tried;
        a.rms_px = out.ok() ? out.value().summary.rms_px : kInf;
        if (valid && a.rms_px <= best.rms * 1.0005) {
          best.values = tried;
          best.rms = a.rms_px;
          best.output = out.value();
        }
        reported_best = std::min(reported_best, a.rms_px);
        a.best_rms_px = reported_best;
        result.attempts.push_back(a);
        if (options.on_attempt) {
          options.on_attempt(a);
        }
      }
    } else if (best.values.empty()) {
      // Nothing was searched and nothing adjusts: the lens is the start as given.
      auto out = fit_with_lens(base, model.value(), values, focal_given, 100, so);
      if (out.ok()) {
        record(DistortionLevel::kFine, values, out);
      }
    }
  }

  result.cancelled = bail();
  if (!best.output.has_value()) {
    if (bail()) {
      return cancelled_error();  // stopped before any attempt was made: there is nothing to keep
    }
    return Error{"no attempt of the distortion adjustment could be solved"};
  }
  result.params = best.values;
  result.rms_px = best.rms;
  result.project = apply_solution(solved, *best.output);
  result.project.lens = ProjectLens{std::string(model.value()->id()), model.value()->version(), best.values,
                                    ParamSource::kEstimated};
  if (!any_unknown) {
    result.notes.emplace_back(
        "No term was marked Unknown, so no search was made: the terms were adjusted from the start.");
  }
  if (!focal_given) {
    result.notes.emplace_back(
        "The focal length was not given, so it is solved too and can trade against the distortion: hold it if "
        "you know it.");
  }
  auto check = check_distortion(result.project, so);
  if (check.ok()) {
    result.check = check.value();
  }
  return result;
}

// ---- The thorough adjustment ----

namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kOverscanMargin = 0.15;  ///< The lens map is checked on the frame grown by this much on every side.
constexpr int kThoroughIterations = 200;  ///< Iterations of one solve: enough that it settles, not a cap that ranks.
constexpr int kTopStarts = 3;             ///< Candidates the joint pass starts from.
constexpr int kMaxWidenings = 3;          ///< Times the scan range doubles when its best value lies on an end.
constexpr int kMaxRounds = 4;             ///< Re-fits of every adjusted term until the deviation stops falling.

/// The lens map is finite and does not fold anywhere on the frame grown by `margin` (the overscan): the point
/// Jacobian stays positive on a grid, and the map keeps increasing outward along eight directions (the axes
/// and the diagonals, where a term that varies around the image folds first).
bool map_holds(const LensModel& model, const std::vector<double>& params, double half_x, double half_y, double margin) {
  constexpr int kGrid = 25;
  const double ex = half_x * (1.0 + margin);
  const double ey = half_y * (1.0 + margin);
  std::array<double, 4> jac{};
  for (int i = 0; i < kGrid; ++i) {
    for (int j = 0; j < kGrid; ++j) {
      const Vec2 u(ex * ((2.0 * i / (kGrid - 1)) - 1.0), ey * ((2.0 * j / (kGrid - 1)) - 1.0));
      Vec2 d = Vec2::Zero();
      if (!model.distort(params.data(), u, d, nullptr, jac.data()) || !d.allFinite()) {
        return false;
      }
      if (!((jac[0] * jac[3]) - (jac[1] * jac[2]) > 0.0)) {
        return false;
      }
    }
  }
  for (int k = 0; k < 8; ++k) {
    const double a = kTwoPi * k / 8.0;
    const Vec2 dir(std::cos(a) * ex, std::sin(a) * ey);
    const Vec2 unit = dir.normalized();
    double previous = 0.0;
    for (int step = 1; step <= 64; ++step) {
      Vec2 d = Vec2::Zero();
      if (!model.distort(params.data(), dir * (step / 64.0), d)) {
        return false;
      }
      const double along = d.dot(unit);
      if (!(along > previous)) {
        return false;
      }
      previous = along;
    }
  }
  return true;
}

/// Groups of terms the thorough adjustment frees one after the other, lowest order first. Only models whose
/// terms are ordered by how far out they act take part.
std::vector<std::vector<std::string>> term_stages(std::string_view model_id) {
  if (model_id == "anamorphic") {
    return {{"kx2", "ky2"}, {"ex1", "ey1"}, {"ex2", "ey2", "ex3", "ey3"}, {"kx3", "ky3"}, {"cyl_x", "cyl_y"}};
  }
  if (model_id == "brown_conrady") {
    return {{"k2"}, {"k3"}, {"k4"}, {"p1", "p2"}};
  }
  if (model_id == "division" || model_id == "rational" || model_id.starts_with("fisheye_")) {
    return {{"k2"}, {"k3"}, {"k4"}, {"k5"}, {"k6"}};
  }
  return {};
}

int term_index(const LensModel& model, std::string_view name) {
  for (int i = 0; i < model.parameter_count(); ++i) {
    if (model.parameter_name(i) == name) {
      return i;
    }
  }
  return -1;
}

/// Share of the observations beyond `fraction` of the way from the image centre to a corner.
double share_beyond(const SolveProblem& p, int width, int height, double fraction) {
  if (p.observations.empty()) {
    return 0.0;
  }
  const double half_w = 0.5 * width;
  const double half_h = 0.5 * height;
  const double corner = std::max(1.0, std::hypot(half_w, half_h));
  std::size_t out = 0;
  for (const ProblemObservation& o : p.observations) {
    out += std::hypot(o.uv.x() - half_w, o.uv.y() - half_h) / corner > fraction ? 1U : 0U;
  }
  return static_cast<double>(out) / static_cast<double>(p.observations.size());
}

std::string format_value(double v) {
  std::array<char, 32> text{};
  std::snprintf(text.data(), text.size(), "%.4g", v);
  return text.data();
}

}  // namespace

bool thorough_adjust_supported(std::string_view model_id) {
  return !term_stages(model_id).empty();
}

Result<DistortionAdjustResult> adjust_distortion_thorough(const Project& solved, const DistortionAdjustOptions& options) {
  if (!thorough_adjust_supported(options.model)) {
    // A free-form or composed model has no order to free its terms in: the standard adjustment does it.
    auto standard = adjust_distortion(solved, options);
    if (standard.ok()) {
      standard.value().notes.push_back("The " + options.model +
                                       " lens has no ordered terms to free one by one, so the standard adjustment "
                                       "was made.");
    }
    return standard;
  }
  if (solved.lens && solved.lens->source == ParamSource::kKnown) {
    return Error{"the lens is a given (measured) one; adjusting from the tracks would overwrite it"};
  }
  const Project working = placed_only(solved);
  if (working.tracks.empty() || working.poses.empty()) {
    return Error{"solve the camera first: the distortion is adjusted from the solved tracks"};
  }
  auto problem = build_problem(working, ProblemOptions{.ignore_unplaced_frames = true});
  if (!problem.ok()) {
    return problem.error();
  }
  auto made = model_for(options.model);
  if (!made.ok()) {
    return made.error();
  }
  const std::shared_ptr<const LensModel> model = made.value();
  const int count = model->parameter_count();
  const auto n = static_cast<std::size_t>(count);
  const std::vector<double> none = model->default_parameters();
  std::vector<double> values = none;
  for (std::size_t i = 0; i < n && i < options.start.size(); ++i) {
    values[i] = options.start[i];
  }

  // Which terms are searched (Unknown), refined near their start (Fine adjust), freed stage by stage (a Fixed
  // distortion term still at its neutral value) or given (Fixed at a value someone chose: held).
  std::vector<ParamPreset> states(n, ParamPreset::kFixed);
  if (options.states.empty()) {
    for (int i = 0; i < count; ++i) {
      const std::string_view name = model->parameter_name(i);
      if (name == "k1" || name == "kx1" || name == "ky1") {
        states[static_cast<std::size_t>(i)] = ParamPreset::kUnknown;
      }
    }
  } else {
    for (std::size_t i = 0; i < n && i < options.states.size(); ++i) {
      states[i] = options.states[i];
    }
  }
  // A Fixed term at a value of its own is a given; but the Distortion page shows the last fit's values as the start
  // (rounded), so a Fixed term still at the project's own estimated lens value is that fit, free to move again.
  std::vector<double> previous(n, std::numeric_limits<double>::quiet_NaN());
  if (solved.lens && solved.lens->model == options.model && solved.lens->source != ParamSource::kKnown) {
    if (auto old = make_lens_model(solved.lens->model, solved.lens->version); old.ok()) {
      for (int j = 0; j < old.value()->parameter_count() && static_cast<std::size_t>(j) < solved.lens->params.size(); ++j) {
        const int i = term_index(*model, old.value()->parameter_name(j));
        if (i >= 0) {
          previous[static_cast<std::size_t>(i)] = solved.lens->params[static_cast<std::size_t>(j)];
        }
      }
    }
  }
  std::vector<bool> held(n, false);  // given values the adjustment must not move
  for (std::size_t i = 0; i < n; ++i) {
    const std::string_view name = model->parameter_name(static_cast<int>(i));
    const bool from_last_fit = std::isfinite(previous[i]) && std::abs(values[i] - previous[i]) <= 1e-4;
    held[i] = states[i] == ParamPreset::kFixed &&
              (!is_lens_distortion_term(options.model, name) || (std::abs(values[i] - none[i]) > 1e-12 && !from_last_fit));
  }

  SolveProblem base = std::move(problem.value());
  base.intrinsics.fix(2);
  base.intrinsics.fix(3);
  if (base.pixel_aspect_sigma <= 0.0) {
    base.pixel_aspect_sigma = 0.01;
  }
  if (!options.coplanar.empty()) {
    ConstraintSet planes;
    planes.coplanar = options.coplanar;
    add_constraints(base, planes);
  }
  const bool focal_given = base.intrinsics.states.size() >= 2 && base.intrinsics.states[0].state == ParamState::kFixed;
  const int width = working.camera.image_width;
  const int height = working.camera.image_height;
  const double half_x = 0.5 * width / std::max(1.0, working.camera.fx);
  const double half_y = 0.5 * height / std::max(1.0, working.camera.fy);
  const auto valid = [&](const std::vector<double>& p) { return map_holds(*model, p, half_x, half_y, kOverscanMargin); };

  // Slipping tracks must not bend the lens: the fits weigh large residuals down (a robust loss); the last camera
  // fit uses the caller's own loss.
  SolverOptions so = options.solver;
  if (so.loss.kind == LossKind::kNone) {
    so.loss = LossConfig{LossKind::kHuber, 2.0};
  }
  const auto bail = [&]() { return stopped(so); };

  DistortionAdjustResult result;
  {
    auto pin = fit_with_lens(base, model, none, focal_given, kThoroughIterations, options.solver);
    if (!pin.ok() && !bail()) {
      return pin.error();
    }
    result.rms_pinhole_px = pin.ok() ? pin.value().summary.rms_px : kInf;
  }

  struct Best {
    std::vector<double> values;
    double rms = kInf;
    std::optional<SolveOutput> output;
  };
  Best best;
  int number = 0;
  double reported_best = kInf;
  const auto record = [&](DistortionLevel level, const std::vector<double>& tried, const Result<SolveOutput>& out,
                          bool candidate) {
    DistortionAttempt a;
    a.number = ++number;
    a.level = level;
    a.params = tried;
    a.rms_px = out.ok() ? out.value().summary.rms_px : kInf;
    if (candidate && out.ok() && a.rms_px < best.rms) {
      best.values = tried;
      best.rms = a.rms_px;
      best.output = out.value();
    }
    reported_best = std::min(reported_best, a.rms_px);
    a.best_rms_px = reported_best;
    result.attempts.push_back(a);
    if (options.on_attempt) {
      options.on_attempt(a);
    }
  };

  // Candidate lenses scored in parallel: every solve is single-threaded and the results are collected in the order
  // the candidates were made, so the outcome does not depend on the number of cores.
  const std::size_t cores = std::max(1U, std::thread::hardware_concurrency());
  const auto score = [&](const std::vector<std::vector<double>>& candidates) {
    std::vector<Result<SolveOutput>> outs;
    outs.reserve(candidates.size());
    for (std::size_t from = 0; from < candidates.size() && !bail(); from += cores) {
      std::vector<std::future<Result<SolveOutput>>> running;
      for (std::size_t i = from; i < std::min(candidates.size(), from + cores); ++i) {
        running.push_back(std::async(std::launch::async, [&, i]() -> Result<SolveOutput> {
          if (!valid(candidates[i])) {
            return Error{"the lens map folds back inside the overscan"};
          }
          return fit_with_lens(base, model, candidates[i], /*hold_focal=*/true, kThoroughIterations, so);
        }));
      }
      for (auto& f : running) {
        outs.push_back(f.get());
      }
    }
    std::vector<double> rms;
    for (std::size_t i = 0; i < outs.size(); ++i) {
      record(DistortionLevel::kCoarse, candidates[i], outs[i], true);
      rms.push_back(outs[i].ok() ? outs[i].value().summary.rms_px : kInf);
    }
    return rms;
  };

  // ---- 1. The main terms: a scan of the whole shot, widened while the best value lies on an end, then narrowed.
  struct Tried {
    std::vector<double> values;
    double rms;
  };
  std::vector<Tried> tried_all;
  double width_scan = options.search_half_width;
  for (int term = 0; term < count && !bail(); ++term) {
    const auto t = static_cast<std::size_t>(term);
    if (states[t] != ParamPreset::kUnknown) {
      continue;
    }
    const int steps = std::max(3, options.coarse_steps | 1);
    double centre = values[t];
    double half = width_scan;
    double best_value = centre;
    double step = 0.0;
    for (int widen = 0; widen <= kMaxWidenings && !bail(); ++widen) {
      step = 2.0 * half / static_cast<double>(steps - 1);
      std::vector<std::vector<double>> candidates;
      for (int i = 0; i < steps; ++i) {
        std::vector<double> c = values;
        c[t] = centre - half + (step * static_cast<double>(i));
        candidates.push_back(std::move(c));
      }
      const std::vector<double> rms = score(candidates);
      if (rms.empty()) {
        break;
      }
      std::size_t at = 0;
      for (std::size_t i = 0; i < rms.size(); ++i) {
        tried_all.push_back({candidates[i], rms[i]});
        if (rms[i] < rms[at]) {
          at = i;
        }
      }
      best_value = candidates[at][t];
      const bool on_end = at == 0 || at + 1 == rms.size();
      const LensParamMeta& meta = model->parameter_meta(term);
      if (!on_end || !std::isfinite(rms[at]) || centre - (2.0 * half) < meta.min_value ||
          centre + (2.0 * half) > meta.max_value) {
        break;
      }
      centre = best_value;  // the valley lies beyond the range: look further that way
      half *= 2.0;
    }
    // Golden section on the bracket around the best candidate.
    double lo = best_value - step;
    double hi = best_value + step;
    for (int i = 0; i < options.refine_attempts && !bail(); ++i) {
      const double x1 = hi - (kGolden * (hi - lo));
      const double x2 = lo + (kGolden * (hi - lo));
      std::vector<double> c1 = values;
      std::vector<double> c2 = values;
      c1[t] = x1;
      c2[t] = x2;
      const std::vector<double> rms = score({c1, c2});
      if (rms.size() < 2) {
        break;
      }
      tried_all.push_back({c1, rms[0]});
      tried_all.push_back({c2, rms[1]});
      if (rms[0] < rms[1]) {
        hi = x2;
      } else {
        lo = x1;
      }
    }
    if (!best.values.empty()) {
      values[t] = best.values[t];
    }
    width_scan *= 0.5;
  }

  // ---- 2. The joint pass from the best few candidates: the main terms, the fine-adjust ones and the focal length.
  std::vector<bool> freed(n, false);
  for (std::size_t i = 0; i < n; ++i) {
    freed[i] = !held[i] && states[i] != ParamPreset::kFixed;
  }
  const double edge_share = share_beyond(base, width, height, kEdgeFraction);
  const double corner_share = share_beyond(base, width, height, 0.8);
  // How freely a higher term may move: fully where tracks reach the edges, held close to zero where they do not.
  const double coverage = std::clamp(edge_share / 0.25, 0.15, 1.0);

  const auto joint_solve = [&](const std::vector<double>& start, const std::vector<bool>& free_terms) {
    SolveProblem joint = base;
    joint.lens = make_lens_block(model);
    joint.lens.parameters.values = start;
    for (int i = 0; i < count; ++i) {
      const auto ii = static_cast<std::size_t>(i);
      if (!free_terms[ii]) {
        joint.lens.fix(i);
      } else if (states[ii] == ParamPreset::kFineAdjust) {
        joint.lens.set_prior(i, values[ii], preset_sigma(ParamPreset::kFineAdjust, kFineSigmaScale));
      } else if (states[ii] != ParamPreset::kUnknown) {
        // A higher term: free, but pulled towards zero in proportion to how little of the frame's edge is tracked.
        joint.lens.set_prior(i, none[ii], model->parameter_meta(i).default_prior_sigma * coverage);
      }
    }
    SolverOptions o = so;
    o.max_iterations = kThoroughIterations;
    return solve(joint, o);
  };

  // A joint result is taken as far as the lens map allows: a step that folds the map is shortened, and the camera
  // refitted to the shortened lens.
  using Kept = std::optional<std::pair<std::vector<double>, SolveOutput>>;
  const auto accept = [&](const std::vector<double>& from, const Result<SolveOutput>& out, bool& shortened) -> Kept {
    shortened = false;
    if (!out.ok()) {
      return std::nullopt;
    }
    const std::vector<double>& to = out.value().problem.lens.parameters.values;
    if (valid(to)) {
      return std::make_pair(to, out.value());
    }
    shortened = true;
    for (const double t : {0.75, 0.5, 0.25, 0.125}) {
      std::vector<double> blend = from;
      for (std::size_t i = 0; i < n; ++i) {
        blend[i] = from[i] + (t * (to[i] - from[i]));
      }
      if (!valid(blend)) {
        continue;
      }
      auto refit = fit_with_lens(base, model, blend, focal_given, kThoroughIterations, so);
      if (refit.ok()) {
        return std::make_pair(blend, refit.value());
      }
    }
    return std::nullopt;
  };

  {
    std::stable_sort(tried_all.begin(), tried_all.end(), [](const Tried& a, const Tried& b) { return a.rms < b.rms; });
    std::vector<std::vector<double>> starts;
    for (const Tried& t : tried_all) {
      if (!std::isfinite(t.rms) || static_cast<int>(starts.size()) >= kTopStarts) {
        continue;
      }
      const bool distinct = std::none_of(starts.begin(), starts.end(), [&](const std::vector<double>& s) {
        double d = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
          d = std::max(d, std::abs(s[i] - t.values[i]));
        }
        return d < 1e-3;
      });
      if (distinct) {
        starts.push_back(t.values);
      }
    }
    if (starts.empty()) {
      starts.push_back(values);
    }
    std::vector<std::future<Result<SolveOutput>>> running;
    running.reserve(starts.size());
    for (const std::vector<double>& s : starts) {
      running.push_back(std::async(std::launch::async, [&, s]() { return joint_solve(s, freed); }));
    }
    for (std::size_t i = 0; i < running.size(); ++i) {
      const Result<SolveOutput> out = running[i].get();
      bool shortened = false;
      const Kept kept = accept(starts[i], out, shortened);
      if (kept) {
        record(DistortionLevel::kFine, kept->first, kept->second, true);
      } else {
        record(DistortionLevel::kFine, starts[i], Error{"the joint fit could not be solved inside the overscan"}, false);
      }
    }
  }
  if (best.values.empty() || !best.output.has_value()) {
    if (bail()) {
      return cancelled_error();
    }
    return Error{"no attempt of the distortion adjustment could be solved"};
  }

  // ---- 3. Higher terms, one group at a time, each kept when it brings the tracks closer.
  std::vector<std::string> pulled;
  for (const std::vector<std::string>& stage : term_stages(options.model)) {
    if (bail()) {
      break;
    }
    std::vector<bool> with = freed;
    bool any = false;
    for (const std::string& name : stage) {
      const int i = term_index(*model, name);
      if (i >= 0 && !held[static_cast<std::size_t>(i)] && !freed[static_cast<std::size_t>(i)]) {
        with[static_cast<std::size_t>(i)] = true;
        any = true;
      }
    }
    if (!any) {
      continue;
    }
    const std::vector<double> from = best.values;
    const double before = best.rms;
    const Result<SolveOutput> out = joint_solve(from, with);
    bool shortened = false;
    const Kept kept = accept(from, out, shortened);
    std::string names;
    for (const std::string& s : stage) {
      names += (names.empty() ? "" : ", ") + s;
    }
    if (kept && kept->second.summary.rms_px < before * 0.9995) {
      record(DistortionLevel::kFine, kept->first, kept->second, true);
      freed = with;
      if (shortened) {
        pulled.push_back(names + " (stopped short of folding the lens map in the overscan)");
      }
    } else if (kept) {
      record(DistortionLevel::kFine, kept->first, kept->second, false);
    } else {
      record(DistortionLevel::kFine, from, Error{"could not be solved inside the overscan"}, false);
    }
  }

  // ---- 4. Every adjusted term again, until the deviation stops falling (the robust loss settles the tracks).
  for (int round = 0; round < kMaxRounds && !bail(); ++round) {
    const double before = best.rms;
    const Result<SolveOutput> out = joint_solve(best.values, freed);
    bool shortened = false;
    const Kept kept = accept(best.values, out, shortened);
    if (!kept) {
      break;
    }
    record(DistortionLevel::kFine, kept->first, kept->second, true);
    if (!(best.rms < before * 0.999)) {
      break;
    }
  }

  // ---- 5. The camera fitted once more with the lens held, under the caller's own loss: what the user gets. The lens
  // the project already had is scored the same way, and kept when nothing found does better: never worse than the
  // start.
  bool kept_current = false;
  if (!bail()) {
    auto final_fit = fit_with_lens(base, model, best.values, focal_given, kThoroughIterations, options.solver);
    if (final_fit.ok()) {
      best.output = final_fit.value();
      best.rms = final_fit.value().summary.rms_px;
    }
    bool have_current = false;
    std::vector<double> current = none;
    for (std::size_t i = 0; i < n; ++i) {
      if (std::isfinite(previous[i])) {
        current[i] = previous[i];
        have_current = true;
      }
    }
    if (have_current && valid(current)) {
      auto current_fit = fit_with_lens(base, model, current, focal_given, kThoroughIterations, options.solver);
      if (current_fit.ok() && current_fit.value().summary.rms_px < best.rms) {
        best.values = current;
        best.rms = current_fit.value().summary.rms_px;
        best.output = current_fit.value();
        kept_current = true;
      }
    }
  }

  result.cancelled = bail();
  result.params = best.values;
  result.rms_px = best.rms;
  result.project = apply_solution(solved, *best.output);
  result.project.lens = ProjectLens{std::string(model->id()), model->version(), best.values, ParamSource::kEstimated};

  std::string terms;
  for (int i = 0; i < count; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    if (freed[ii] && is_lens_distortion_term(options.model, model->parameter_name(i))) {
      terms += (terms.empty() ? "" : ", ") + std::string(model->parameter_name(i)) + " " + format_value(best.values[ii]);
    }
  }
  if (kept_current) {
    result.notes.push_back("Nothing the search found fits the tracks better than the lens the project already had, so "
                           "that lens was kept.");
  }
  result.notes.push_back("Thorough adjustment: " + std::to_string(result.attempts.size()) +
                         " solves of the whole shot; terms used: " + (terms.empty() ? std::string("none") : terms) + ".");
  if (coverage < 1.0) {
    result.notes.push_back("Only " + std::to_string(static_cast<int>(std::lround(edge_share * 100.0))) +
                           "% of the track positions are beyond 60% of the way to the corners (" +
                           std::to_string(static_cast<int>(std::lround(corner_share * 100.0))) +
                           "% beyond 80%), so the higher terms were held close to zero where the edges are not "
                           "tracked. Track features out to the corners to pin them down.");
  }
  for (const std::string& p : pulled) {
    result.notes.push_back("Held back: " + p + ".");
  }
  if (!focal_given) {
    result.notes.push_back(
        "The focal length was not given, so it is solved too and can trade against the distortion: hold it if you "
        "know it.");
  }
  auto check = check_distortion(result.project, options.solver);
  if (check.ok()) {
    result.check = check.value();
  }
  return result;
}

Result<SolveOutput> solve_with_lens_safeguards(SolveProblem problem, const SolverOptions& options, int image_width,
                                              int image_height) {
  if (!problem.lens.model) {
    return solve(problem, options);
  }
  const std::shared_ptr<const LensModel> model = problem.lens.model;
  const std::string id(model->id());
  const int count = problem.lens.parameter_count();
  const auto n = static_cast<std::size_t>(count);
  const std::vector<double> none = model->default_parameters();
  const std::vector<double> start = problem.lens.parameters.values;
  const double edge_share = share_beyond(problem, image_width, image_height, kEdgeFraction);
  const double coverage = std::clamp(edge_share / 0.25, 0.15, 1.0);
  const auto& k0 = problem.intrinsics.values;
  const double half_x0 = 0.5 * image_width / (k0.size() > 1 ? std::max(1.0, k0[0]) : 1.0);
  const double half_y0 = 0.5 * image_height / (k0.size() > 1 ? std::max(1.0, k0[1]) : 1.0);
  // A lens that already folds in the overscan is not one to keep: every distortion term may then move to repair it
  // (still held near zero where the edges are not tracked), not only the ones in use.
  const bool usable = map_holds(*model, start, half_x0, half_y0, kOverscanMargin);
  for (int i = 0; i < count; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    if (ii < problem.lens.parameters.states.size() && problem.lens.parameters.states[ii].state == ParamState::kFixed) {
      continue;  // held by the caller (a measured lens): stays held
    }
    const std::string_view name = model->parameter_name(i);
    const bool unused = ii >= start.size() || std::abs(start[ii] - none[ii]) <= 1e-12;
    if (!is_lens_distortion_term(id, name) || (usable && unused)) {
      problem.lens.fix(i);  // not distortion, or a term the adjustment left unused
    } else if (name != "k1" && name != "kx1" && name != "ky1") {
      problem.lens.set_prior(i, none[ii], model->parameter_meta(i).default_prior_sigma * coverage);
    }
  }
  auto out = solve(problem, options);
  if (!out.ok()) {
    return out;
  }
  const std::vector<double>& to = out.value().problem.lens.parameters.values;
  const auto& k = out.value().problem.intrinsics.values;
  const double fx = k.size() > 1 ? std::max(1.0, k[0]) : 1.0;
  const double fy = k.size() > 1 ? std::max(1.0, k[1]) : 1.0;
  const double half_x = 0.5 * image_width / fx;
  const double half_y = 0.5 * image_height / fy;
  if (map_holds(*model, to, half_x, half_y, kOverscanMargin) || !map_holds(*model, start, half_x, half_y, kOverscanMargin)) {
    return out;  // a usable lens (or the start was not one either: nothing better to fall back to)
  }
  // The refine bent the lens until it folds in the overscan: go back towards the start until it does not.
  const auto refit = [&](const std::vector<double>& lens) {
    SolveProblem held = problem;
    held.lens.parameters.values = lens;
    for (int i = 0; i < count; ++i) {
      held.lens.fix(i);
    }
    return solve(held, options);
  };
  for (const double t : {0.75, 0.5, 0.25, 0.125}) {
    std::vector<double> blend = start;
    for (std::size_t i = 0; i < n && i < to.size(); ++i) {
      blend[i] = start[i] + (t * (to[i] - start[i]));
    }
    if (map_holds(*model, blend, half_x, half_y, kOverscanMargin)) {
      auto held = refit(blend);
      if (held.ok()) {
        return held;
      }
    }
  }
  return refit(start);
}

}  // namespace librecam
