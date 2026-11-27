#include "librecam/lens_stage.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <utility>

#include "librecam/calib_profile.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/problem.hpp"

namespace librecam {

Result<LensStageResult> calibrate_lens(const Project& solved, const LensStageOptions& options) {
  LensStageResult result;
  result.project = solved;
  result.chosen = "pinhole";
  if (solved.lens && solved.lens->source == ParamSource::kKnown) {
    return result;
  }
  // Tracks without a solved point cannot enter the problem; they stay in the project untouched.
  Project working = solved;
  std::set<int> have_point;
  for (const PointEntry& point : working.points) {
    have_point.insert(point.track_id);
  }
  std::erase_if(working.tracks, [&](const Track& t) { return !have_point.contains(t.id); });
  auto problem = build_problem(working, ProblemOptions{.ignore_unplaced_frames = true});
  if (!problem.ok()) {
    return problem.error();
  }
  auto made = make_lens_model("brown_conrady");
  if (!made.ok()) {
    return made.error();
  }
  const std::shared_ptr<const LensModel> model(std::move(made.value()));
  SolveProblem sp = std::move(problem.value());
  sp.lens = make_lens_block(model);
  sp.lens.parameters.values = model->default_parameters();
  sp.intrinsics.fix(2);
  sp.intrinsics.fix(3);
  sp.pixel_aspect_sigma = options.pixel_aspect_sigma;

  const std::vector<ModelCandidate> candidates = {
      ModelCandidate{.name = "pinhole", .lens_parameters = {}},
      ModelCandidate{.name = "radial1", .lens_parameters = {"k1"}},
      ModelCandidate{.name = "radial2", .lens_parameters = {"k1", "k2"}}};
  auto selection = select_lens_model(sp, candidates, options.solver, options.select);
  if (!selection.ok()) {
    return selection.error();
  }
  result.scores = selection.value().scores;
  result.chosen = candidates.at(selection.value().selected).name;
  if (selection.value().selected == 0) {
    return result;
  }
  const double gain = result.scores.at(0).criterion -
                      result.scores.at(selection.value().selected).criterion;
  if (gain < options.min_criterion_gain) {
    result.chosen = "pinhole";  // not decisive: keep the plain solve
    return result;
  }
  // A lens that ran into the end of a term's range, or whose map is not valid out to the frame corners, is the fit
  // bending the lens to explain something else (a degenerate shot, bad tracks): keep the plain solve instead.
  {
    const std::vector<double>& fitted = selection.value().output.problem.lens.parameters.values;
    bool at_bound = false;
    for (int i = 0; i < model->parameter_count() && static_cast<std::size_t>(i) < fitted.size(); ++i) {
      const LensParamMeta& meta = model->parameter_meta(i);
      const double v = fitted[static_cast<std::size_t>(i)];
      const double span = meta.max_value - meta.min_value;
      at_bound = at_bound || v <= meta.min_value + (1e-6 * span) || v >= meta.max_value - (1e-6 * span);
    }
    const auto& k = selection.value().output.problem.intrinsics.values;
    const double fx = k.size() > 1 ? std::max(1.0, k[0]) : 1.0;
    const double fy = k.size() > 1 ? std::max(1.0, k[1]) : 1.0;
    const double half_x = 0.5 * solved.camera.image_width / fx;
    const double half_y = 0.5 * solved.camera.image_height / fy;
    const ValidityDomain domain = model->validity_domain(fitted.data());
    const bool reaches_corners = domain.contains_undistorted(Vec2(half_x, half_y));
    if (at_bound || !reaches_corners) {
      result.chosen = "pinhole";
      result.notes.emplace_back(at_bound ? "the lens fit ran into the end of a term's range: not used"
                                         : "the fitted lens is not valid out to the frame corners: not used");
      return result;
    }
  }
  result.project = apply_solution(solved, selection.value().output);
  result.rms_px = selection.value().output.summary.rms_px;
  result.applied = true;
  return result;
}

}  // namespace librecam

namespace librecam {

Result<ProfileRefineResult> refine_lens_from_profile(const Project& solved, const ProjectLens& profile,
                                                     const ProfileRefineOptions& options) {
  auto made = make_lens_model(profile.model, profile.version);
  if (!made.ok()) {
    return made.error();
  }
  const std::shared_ptr<const LensModel> model(std::move(made.value()));
  if (static_cast<int>(profile.params.size()) != model->parameter_count()) {
    return Error{"lens profile has " + std::to_string(profile.params.size()) + " parameters, model " +
                 profile.model + " needs " + std::to_string(model->parameter_count())};
  }
  Project working = solved;
  working.lens.reset();
  std::set<int> have_point;
  for (const PointEntry& point : working.points) {
    have_point.insert(point.track_id);
  }
  std::erase_if(working.tracks, [&](const Track& t) { return !have_point.contains(t.id); });
  auto problem = build_problem(working, ProblemOptions{.ignore_unplaced_frames = true});
  if (!problem.ok()) {
    return problem.error();
  }
  SolveProblem base = std::move(problem.value());
  base.pixel_aspect_sigma = options.pixel_aspect_sigma;
  base.intrinsics.fix(2);
  base.intrinsics.fix(3);
  base.lens = make_lens_block(model);
  base.lens.parameters.values = profile.params;

  SolveProblem given = base;  // every lens parameter held at the profile
  for (int i = 0; i < model->parameter_count(); ++i) {
    given.lens.fix(i);
  }
  auto fixed_out = solve(given, options.solver);
  if (!fixed_out.ok()) {
    return fixed_out.error();
  }

  std::vector<double> sigma(profile.params.size());
  SolveProblem adjusting = base;
  for (std::size_t i = 0; i < profile.params.size(); ++i) {
    sigma[i] = std::max(options.relative_sigma * std::abs(profile.params[i]), options.absolute_sigma);
    if (i < options.profile_sigma.size()) {
      sigma[i] = std::max(sigma[i], options.profile_sigma[i]);  // never tighter than the calibration knew
    }
    adjusting.lens.set_prior(static_cast<int>(i), profile.params[i], sigma[i]);
  }
  auto out = solve(adjusting, options.solver);
  if (!out.ok()) {
    return out.error();
  }
  ProfileRefineResult result;
  result.project = apply_solution(solved, out.value());
  const std::vector<double>& refined = out.value().problem.lens.parameters.values;
  result.project.lens = ProjectLens{profile.model, profile.version, refined, ParamSource::kSolved};
  result.rms_px = out.value().summary.rms_px;
  result.rms_px_as_given = fixed_out.value().summary.rms_px;
  for (std::size_t i = 0; i < refined.size(); ++i) {
    double agree = std::max(options.agree_relative * std::abs(profile.params[i]), options.agree_absolute);
    if (i < options.profile_sigma.size()) {
      agree = std::max(agree, options.agree_sigmas * options.profile_sigma[i]);
    }
    const double d = std::abs(refined[i] - profile.params[i]) / agree;
    result.deviations.push_back(d);
    result.deviation_sigma = std::max(result.deviation_sigma, d);
  }
  return result;
}

Result<LoadedLensProfile> load_lens_profile_with_sigma(const std::filesystem::path& path) {
  LensProfile measured;
  if (auto cal = load_calibration_profile(path); cal.ok()) {
    measured = cal.value().profile;
  } else if (auto bare = load_lens_profile(path); bare.ok()) {
    measured = bare.value();
  } else {
    return Error{"not a lens profile (as calibration profile: " + cal.error().message +
                 "; as lens profile: " + bare.error().message + ")"};
  }
  LoadedLensProfile out;
  out.lens = ProjectLens{measured.model_id, measured.model_version, measured.parameters, ParamSource::kKnown};
  const std::size_t n = measured.parameters.size();
  if (measured.covariance.size() == n) {
    for (std::size_t i = 0; i < n; ++i) {
      if (measured.covariance[i].size() != n) {
        out.sigma.clear();
        break;
      }
      out.sigma.push_back(std::sqrt(std::max(0.0, measured.covariance[i][i])));
    }
  }
  return out;
}

Result<ProjectLens> load_lens_profile_file(const std::filesystem::path& path) {
  auto loaded = load_lens_profile_with_sigma(path);
  if (!loaded.ok()) {
    return loaded.error();
  }
  return loaded.value().lens;
}

}  // namespace librecam
