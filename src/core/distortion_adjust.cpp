#include "librecam/distortion_adjust.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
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

/// The tracks that have a solved point; the others cannot enter the problem and stay out of the fit.
Project placed_only(const Project& p) {
  Project working = p;
  std::set<int> have_point;
  for (const PointEntry& point : working.points) {
    have_point.insert(point.track_id);
  }
  std::erase_if(working.tracks, [&](const Track& t) { return !have_point.contains(t.id); });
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

Result<DistortionCheck> check_distortion(const Project& solved, const SolverOptions& options) {
  const Project working = placed_only(solved);
  auto problem = build_problem(working, ProblemOptions{.ignore_unplaced_frames = true});
  if (!problem.ok()) {
    return problem.error();
  }
  const std::string model_id = solved.lens ? solved.lens->model : std::string("brown_conrady");
  auto model = model_for(model_id);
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
  auto with = fit_with_lens(base, model.value(), given, hold_focal, 100, options);
  if (!with.ok()) {
    return with.error();
  }
  auto without = fit_with_lens(base, model.value(), none, hold_focal, 100, options);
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

}  // namespace librecam
