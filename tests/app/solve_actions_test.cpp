#include "solve/solve_actions.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <memory>
#include <string>
#include <vector>

#include "jobs/job_system.hpp"
#include "librecam/metrics.hpp"
#include "librecam/project.hpp"
#include "model/undo.hpp"
#include "support/synth_scene.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;
using namespace librecam::synth;

namespace {

SceneSpec test_spec(int frames = 8, int points = 35) {
  SceneSpec spec;
  spec.frames = frames;
  spec.points = points;
  spec.noise_px = 0.1;
  return spec;
}

}  // namespace

TEST_CASE("solve_actions: one-key solve executes staged progress with live cost curve",
          "[solve_actions]") {
  const Scene scene = make_scene(test_spec());
  Project project = scene.project;

  // Initial project has no poses or points
  REQUIRE(project.poses.empty());
  REQUIRE(project.points.empty());

  std::vector<std::string> seen_stages;
  std::vector<double> seen_rms;

  SolveActions actions(project);
  actions.set_progress_callback([&](const SolveProgress& prog) {
    seen_stages.push_back(prog.stage_name);
    seen_rms.push_back(prog.current_rms);
  });

  const SolveResult res = actions.solve_sync();
  REQUIRE(res.status == SolveResultStatus::kConverged);
  CHECK_FALSE(res.was_stopped);
  CHECK(res.rms_px > 0.0);
  CHECK(res.rms_px < 1.0);

  // Solved project has filled poses and points
  CHECK(project.poses.size() == 8);
  CHECK_FALSE(project.points.empty());
  CHECK(project.camera.source == ParamSource::kSolved);

  // Cost curve records data points
  const CostCurve& curve = actions.cost_curve();
  CHECK_FALSE(curve.empty());
  CHECK(curve.size() >= 3);
  CHECK(curve.min_rms() > 0.0);
  CHECK(curve.min_cost() > 0.0);
  CHECK(curve.best_point().has_value());
  CHECK(curve.latest_point().has_value());
}

TEST_CASE(
    "solve_actions: Requirement 2 - Progress shows stage names (init, calibrate, refine) and "
    "current RMS",
    "[solve_actions][requirement2]") {
  const Scene scene = make_scene(test_spec());
  Project project = scene.project;

  std::vector<std::string> stage_names;
  std::vector<double> current_rms_values;

  SolveActions actions(project);
  actions.set_progress_callback([&](const SolveProgress& prog) {
    stage_names.push_back(prog.stage_name);
    current_rms_values.push_back(prog.current_rms);
    CHECK(prog.current_rms > 0.0);
  });

  const SolveResult res = actions.solve_sync();
  REQUIRE(res.status == SolveResultStatus::kConverged);

  // Must have recorded stages "init", "calibrate", and "refine"
  bool has_init = false;
  bool has_calibrate = false;
  bool has_refine = false;
  for (const auto& stage : stage_names) {
    if (stage == "init") has_init = true;
    if (stage == "calibrate") has_calibrate = true;
    if (stage == "refine") has_refine = true;
  }
  CHECK(has_init);
  CHECK(has_calibrate);
  CHECK(has_refine);

  // Check cost curve has entries for the three stage names and valid current RMS
  const CostCurve& curve = actions.cost_curve();
  bool curve_init = false;
  bool curve_calibrate = false;
  bool curve_refine = false;
  for (const CostCurvePoint& pt : curve.points()) {
    CHECK(pt.rms_px > 0.0);
    if (pt.stage_name == "init") curve_init = true;
    if (pt.stage_name == "calibrate") curve_calibrate = true;
    if (pt.stage_name == "refine") curve_refine = true;
  }
  CHECK(curve_init);
  CHECK(curve_calibrate);
  CHECK(curve_refine);
}

TEST_CASE("solve_actions: Requirement 1 - Stop returns the best state so far (synchronous stop)",
          "[solve_actions][requirement1]") {
  const Scene scene = make_scene(test_spec());
  Project project = scene.project;

  SolveActions actions(project);

  // Request stop inside the callback during calibrate stage
  int callback_count = 0;
  actions.set_progress_callback([&](const SolveProgress& prog) {
    ++callback_count;
    if (prog.stage_name == "calibrate") {
      actions.stop();
    }
  });

  const SolveResult res = actions.solve_sync();
  REQUIRE(res.status == SolveResultStatus::kStopped);
  REQUIRE(res.was_stopped);
  REQUIRE(res.best_state.is_valid);
  CHECK(res.rms_px > 0.0);
  CHECK_THAT(res.rms_px, WithinAbs(res.best_state.rms_px, 1e-6));

  // The project itself was updated to the best state so far
  CHECK_FALSE(project.poses.empty());
  CHECK_FALSE(project.points.empty());
  CHECK(project.poses.size() == res.best_state.poses.size());
  CHECK(project.points.size() == res.best_state.points.size());
}

TEST_CASE("solve_actions: Requirement 1 - Stop returns the best state so far (async job stop)",
          "[solve_actions][requirement1]") {
  const Scene scene = make_scene(test_spec());
  Project project = scene.project;

  LibreCam::JobSystem job_system;
  SolveActions actions(project, nullptr, &job_system);

  // Trigger solve asynchronously
  const auto job_id = actions.solve_async();
  REQUIRE(job_id.has_value());

  // Stop shortly after starting
  actions.stop();
  actions.wait();

  CHECK_FALSE(actions.is_running());
  const SolvedState& best = actions.best_state();
  if (best.is_valid) {
    CHECK(best.rms_px > 0.0);
    CHECK(project.poses.size() == best.poses.size());
  }
}

TEST_CASE("solve_actions: precision control configures rough pass frame participation",
          "[solve_actions][precision]") {
  const Scene scene = make_scene(test_spec());
  Project project = scene.project;

  SolveActions actions(project);

  // Default is full precision
  CHECK(actions.precision() == SolvePrecision::kFull);

  actions.set_precision(SolvePrecision::kFast);
  CHECK(actions.precision() == SolvePrecision::kFast);

  actions.set_precision(SolvePrecision::kMedium);
  CHECK(actions.precision() == SolvePrecision::kMedium);

  // Solve with fast precision
  actions.set_precision(SolvePrecision::kFast);
  const SolveResult res = actions.solve_sync();
  REQUIRE(res.status == SolveResultStatus::kConverged);
  CHECK(res.rms_px < 1.0);
}

TEST_CASE("solve_actions: fine-tuning cycles control re-optimisation passes in refine stage",
          "[solve_actions][fine_tuning]") {
  const Scene scene = make_scene(test_spec());
  Project project = scene.project;

  SolveActions actions(project);
  CHECK(actions.fine_tuning_cycles() == 2);

  actions.set_fine_tuning_cycles(3);
  CHECK(actions.fine_tuning_cycles() == 3);

  int refine_steps = 0;
  actions.set_progress_callback([&](const SolveProgress& prog) {
    if (prog.stage_name == "refine") {
      ++refine_steps;
    }
  });

  const SolveResult res = actions.solve_sync();
  REQUIRE(res.status == SolveResultStatus::kConverged);
  CHECK(refine_steps == 3);
}

TEST_CASE("solve_actions: undo and redo with EditStack restores prior and solved states",
          "[solve_actions][undo]") {
  const Scene scene = make_scene(test_spec());
  Project project = scene.project;

  EditStack edit_stack;
  SolveActions actions(project, &edit_stack);

  CHECK(project.poses.empty());
  CHECK(project.points.empty());

  const SolveResult res = actions.solve_sync();
  REQUIRE(res.status == SolveResultStatus::kConverged);
  CHECK_FALSE(project.poses.empty());
  CHECK_FALSE(project.points.empty());
  CHECK(edit_stack.can_undo());

  // Undo reverts to empty initial state
  REQUIRE(edit_stack.undo(project));
  CHECK(project.poses.empty());
  CHECK(project.points.empty());
  CHECK(edit_stack.can_redo());

  // Redo re-applies solved poses and points
  REQUIRE(edit_stack.redo(project));
  CHECK_FALSE(project.poses.empty());
  CHECK_FALSE(project.points.empty());
  CHECK(project.poses.size() == 8);
}

TEST_CASE("solve_actions: progress_panel registration, controls, readouts, and listeners",
          "[solve_actions][progress_panel][panes]") {
  const auto desc = ProgressPanel::descriptor();
  CHECK(desc.id == ProgressPanel::kPanelId);
  CHECK(desc.id == "solveProgress");
  CHECK_FALSE(desc.name.empty());

  const Scene scene = make_scene(test_spec());
  Project project = scene.project;

  ProgressPanel panel(project);
  CHECK(panel.stage_name() == "idle");
  CHECK(panel.formatted_stage_name() == "Idle");
  CHECK(panel.can_solve());
  CHECK_FALSE(panel.can_stop());
  CHECK(panel.formatted_current_rms() == "--");
  CHECK(panel.formatted_best_rms() == "--");

  int listener_notifications = 0;
  panel.add_listener([&]() { ++listener_notifications; });

  // Precision and fine-tuning adjustments via panel
  panel.set_precision(SolvePrecision::kMedium);
  CHECK(panel.precision() == SolvePrecision::kMedium);

  panel.set_fine_tuning_cycles(2);
  CHECK(panel.fine_tuning_cycles() == 2);
  CHECK(listener_notifications >= 2);

  // Trigger one-key solve
  const bool solved = panel.trigger_solve();
  REQUIRE(solved);
  CHECK(panel.current_rms() > 0.0);
  CHECK(panel.best_rms() > 0.0);
  CHECK_FALSE(panel.formatted_current_rms() == "--");
  CHECK_FALSE(panel.formatted_best_rms() == "--");
  CHECK(panel.progress_fraction() >= 0.99);
  CHECK_FALSE(panel.cost_curve().empty());
}
