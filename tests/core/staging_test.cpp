// Staged parameter release (S04 chunk 04C).

#include "librecam/staging.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "lens/brown_conrady.hpp"
#include "support/lens_shot.hpp"

using namespace librecam;
using librecam::testing::kLensShotIntrinsics;
using librecam::testing::lens_param_index;
using librecam::testing::make_lens_shot;

namespace {

std::shared_ptr<const LensModel> brown() {
  auto m = make_brown_conrady_lens_model(2);
  REQUIRE(m.ok());
  return std::shared_ptr<const LensModel>(std::move(m.value()));
}

std::vector<std::string> names(std::initializer_list<const char*> list) {
  return {list.begin(), list.end()};
}

// Truth k1 only; the returned problem starts from the ideal lens with k1 and focal adjustable.
SolveProblem unknown_lens_problem(const std::shared_ptr<const LensModel>& model, double k1,
                                  double focal_scale, double noise_px) {
  const auto i_k1 = static_cast<std::size_t>(lens_param_index(*model, "k1"));
  std::vector<double> truth = model->default_parameters();
  truth[i_k1] = k1;
  SolveProblem sp = make_lens_shot(model, truth, 10, 60, noise_px, 7);
  REQUIRE_FALSE(sp.observations.empty());
  sp.lens.parameters.values = model->default_parameters();
  for (int i = 0; i < model->parameter_count(); ++i) {
    if (static_cast<std::size_t>(i) != i_k1) {
      sp.lens.fix(i);
    }
  }
  sp.intrinsics.values[0] *= focal_scale;
  sp.intrinsics.values[1] *= focal_scale;
  sp.intrinsics.fix(2);
  sp.intrinsics.fix(3);
  return sp;
}

}  // namespace

TEST_CASE("staging: default schedule is focal, lens terms in order, then principal point",
          "[core][staging]") {
  const auto model = brown();
  SolveProblem sp = make_lens_shot(model, model->default_parameters(), 3, 8, 0.0, 1);
  sp.lens.fix(lens_param_index(*model, "p1"));
  const StageSchedule schedule = default_stage_schedule(sp);
  REQUIRE(schedule.stages.size() == 5);
  CHECK(schedule.stages[0].name == "focal");
  CHECK(schedule.stages[0].release == names({"fx", "fy"}));
  CHECK(schedule.stages[1].release == names({"k1"}));
  CHECK(schedule.stages[2].release == names({"k2"}));
  CHECK(schedule.stages[3].release == names({"p2"}));
  CHECK(schedule.stages[4].release == names({"cx", "cy"}));
}

TEST_CASE("staging: rejects an empty schedule and unknown parameters", "[core][staging]") {
  const auto model = brown();
  const SolveProblem sp = make_lens_shot(model, model->default_parameters(), 3, 8, 0.0, 1);
  CHECK_FALSE(solve_staged(sp, StageSchedule{}, SolverOptions{}).ok());
  StageSchedule bad;
  bad.stages.push_back(Stage{"oops", {"no_such_parameter"}});
  const auto result = solve_staged(sp, bad, SolverOptions{});
  REQUIRE_FALSE(result.ok());
  CHECK(result.error().message.find("no_such_parameter") != std::string::npos);
}

TEST_CASE("staging: recovers focal and k1 from 30% focal error and zero distortion",
          "[core][staging]") {
  const auto model = brown();
  constexpr double kTruthK1 = -0.12;
  const SolveProblem sp = unknown_lens_problem(model, kTruthK1, 1.3, 0.3);
  const StageSchedule schedule = default_stage_schedule(sp);
  REQUIRE(schedule.stages.size() == 2);

  SolverOptions opts;
  opts.max_iterations = 200;
  const Result<StagedOutput> staged = solve_staged(sp, schedule, opts);
  REQUIRE(staged.ok());
  const StagedOutput& out = staged.value();

  REQUIRE(out.log.size() == 2);
  CHECK_FALSE(out.stopped_early);
  CHECK(out.log[0].released == names({"fx", "fy"}));
  CHECK(out.log[1].released == names({"k1"}));
  CHECK(out.log[1].accepted);
  CHECK(out.log[1].relative_improvement > 0.5);
  CHECK(out.log[1].final_cost < out.log[0].final_cost);

  const SolveProblem& solved = out.output.problem;
  const auto i_k1 = static_cast<std::size_t>(lens_param_index(*model, "k1"));
  INFO("fx " << solved.intrinsics.values[0] << " fy " << solved.intrinsics.values[1] << " k1 "
             << solved.lens.parameters.values[i_k1] << " rms " << out.output.summary.rms_px);
  // fy is the weaker of the two on a sideways dolly: about 1% at this noise level.
  CHECK(solved.intrinsics.values[0] == Catch::Approx(kLensShotIntrinsics.fx).epsilon(0.01));
  CHECK(solved.intrinsics.values[1] == Catch::Approx(kLensShotIntrinsics.fy).epsilon(0.02));
  CHECK(solved.lens.parameters.values[i_k1] == Catch::Approx(kTruthK1).margin(0.01));
  CHECK(out.output.summary.rms_px < 0.5);
  // The caller's states come back, not the per-stage ones.
  CHECK(solved.lens.parameters.states[i_k1].state == ParamState::kFree);
  CHECK(solved.intrinsics.states[0].state == ParamState::kFree);

  const nlohmann::json log = stage_log_to_json(out.log);
  REQUIRE(log.size() == 2);
  CHECK(log[1]["name"] == "lens:k1");
  CHECK(log[1]["accepted"] == true);
}

TEST_CASE("staging: stops early and rolls back when a stage does not improve the cost",
          "[core][staging]") {
  const auto model = brown();
  const SolveProblem sp = unknown_lens_problem(model, 0.0, 1.3, 0.3);  // truly ideal lens
  StageSchedule schedule = default_stage_schedule(sp);
  schedule.stages.push_back(Stage{"never_reached", {"k1"}});
  schedule.min_relative_improvement = 0.05;

  SolverOptions opts;
  opts.max_iterations = 200;
  const Result<StagedOutput> staged = solve_staged(sp, schedule, opts);
  REQUIRE(staged.ok());
  const StagedOutput& out = staged.value();
  CHECK(out.stopped_early);
  REQUIRE(out.log.size() == 2);
  CHECK(out.log[0].accepted);
  CHECK_FALSE(out.log[1].accepted);
  const auto i_k1 = static_cast<std::size_t>(lens_param_index(*model, "k1"));
  CHECK(out.output.problem.lens.parameters.values[i_k1] == 0.0);
  CHECK(out.output.summary.final_cost == out.log[0].final_cost);
}
