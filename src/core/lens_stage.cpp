#include "librecam/lens_stage.hpp"

#include <set>
#include <utility>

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
  auto problem = build_problem(working);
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
  result.project = apply_solution(solved, selection.value().output);
  result.rms_px = selection.value().output.summary.rms_px;
  result.applied = true;
  return result;
}

}  // namespace librecam
