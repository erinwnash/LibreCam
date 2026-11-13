#include "curves/lens_curves.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "curves/curve_editor.hpp"
#include "librecam/camera_model.hpp"
#include "librecam/geometry.hpp"
#include "librecam/lens_block.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "librecam/zoom.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

// Helper to construct a project with camera poses, zoom curve, and tracker observations.
Project make_test_zoom_project(int num_frames = 12, bool dolly_zoom = false) {
  Project project;
  project.camera.image_width = 1920;
  project.camera.image_height = 1080;
  project.camera.fx = 1200.0;
  project.camera.fy = 1200.0;
  project.camera.cx = 960.0;
  project.camera.cy = 540.0;

  ZoomCurve zc;
  for (int f = 0; f < num_frames; ++f) {
    zc.frames.push_back(f);
    // Focal zooms from 1200px to 2400px (or inverse for dolly zoom)
    const double focal = dolly_zoom ? 2400.0 - (1200.0 * f) / (num_frames - 1)
                                    : 1200.0 + (1200.0 * f) / (num_frames - 1);
    zc.focal.push_back(focal);

    // In a dolly zoom, camera translates along +Z (optical forward) while focal zooms out
    const Vec3 pos = dolly_zoom ? Vec3(0.0, 0.0, 1.0 + 3.0 * f / (num_frames - 1))
                                : Vec3(static_cast<double>(f) * 0.1, 0.0, 2.0);
    const Sophus::SO3d rot = Sophus::SO3d::exp(Vec3(0.0, 0.0, 0.0));
    project.poses.push_back(
        FramePose{.frame = f, .camera_from_world = Sophus::SE3d(rot, -(rot * pos))});
  }

  project.extra["zoom_curve"] = {
      {"frames", zc.frames},
      {"focal", zc.focal},
  };

  // Add 3D points and tracker tracks
  for (int t = 1; t <= 3; ++t) {
    const Vec3 pt3d(static_cast<double>(t) - 2.0, 0.5, 5.0);
    project.points.push_back(PointEntry{.track_id = t, .position = pt3d});

    Tracker tracker;
    tracker.id = t;
    tracker.name = "Track_" + std::to_string(t);
    Track track;
    track.id = t;

    for (int f = 0; f < num_frames; ++f) {
      const Sophus::SE3d& c_from_w = project.poses[static_cast<std::size_t>(f)].camera_from_world;
      const Vec3 p_cam = c_from_w * pt3d;
      const double f_curr = zc.at(f);
      const Vec2 uv(f_curr * p_cam.x() / p_cam.z() + 960.0, f_curr * p_cam.y() / p_cam.z() + 540.0);

      if (f == 0) {
        tracker.set_start(f, uv);
      } else if (f == num_frames - 1) {
        tracker.set_end(f, uv);
      } else {
        std::ignore = tracker.set_tracked(f, uv);
      }
      track.observations.push_back(Observation{.frame = f, .uv = uv});
    }

    project.trackers.push_back(std::move(tracker));
    project.tracks.push_back(std::move(track));
  }

  return project;
}

}  // namespace

TEST_CASE("lens_curves: Panel registry descriptor", "[lens_curves]") {
  const auto desc = LensCurves::descriptor();
  CHECK(desc.id == "lensCurves");
  CHECK(desc.name == "Lens Curves");

  LibreCam::PanelRegistry registry;
  registry.registerPanel(desc);
  CHECK(registry.isRegistered("lensCurves"));
  CHECK(registry.titleOf("lensCurves") == "Lens Curves");
}

TEST_CASE("lens_curves: Requirement 1 - Locking a curve changes its solver state",
          "[lens_curves]") {
  Project project = make_test_zoom_project(10);
  EditStack edit_stack;
  SelectionModel selection;

  LensCurves curves(&project, &edit_stack, &selection);

  // Initially unlocked
  CHECK_FALSE(curves.is_zoom_locked());
  CHECK(curves.zoom_solver_state() == ParamState::kFree);

  // 1. Lock zoom curve -> solver state becomes kFixed
  curves.lock_zoom();
  CHECK(curves.is_zoom_locked());
  CHECK(curves.zoom_solver_state() == ParamState::kFixed);

  // Sync to SolveProblem and verify parameter states
  auto problem_res = build_problem(project);
  REQUIRE(problem_res.ok());
  SolveProblem problem = problem_res.value();
  give_each_camera_own_focal(problem);

  curves.apply_to_problem(problem);
  CHECK(problem.intrinsics.states[0].state == ParamState::kFixed);
  CHECK(problem.intrinsics.states[1].state == ParamState::kFixed);
  for (const auto& extra : problem.extra_intrinsics) {
    CHECK(extra.states[0].state == ParamState::kFixed);
    CHECK(extra.states[1].state == ParamState::kFixed);
  }

  // 2. Unlock zoom curve -> solver state returns to kFree
  curves.unlock_zoom();
  CHECK_FALSE(curves.is_zoom_locked());
  CHECK(curves.zoom_solver_state() == ParamState::kFree);

  curves.apply_to_problem(problem);
  CHECK(problem.intrinsics.states[0].state == ParamState::kFree);
  CHECK(problem.intrinsics.states[1].state == ParamState::kFree);
  for (const auto& extra : problem.extra_intrinsics) {
    CHECK(extra.states[0].state == ParamState::kFree);
    CHECK(extra.states[1].state == ParamState::kFree);
  }

  // 3. Distortion curve locking
  auto model_res = make_lens_model("division");
  REQUIRE(model_res.ok());
  problem.lens = make_lens_block(std::shared_ptr<const LensModel>(std::move(model_res.value())));

  REQUIRE(curves.distortion_curve_count() >= 2);
  CHECK_FALSE(curves.is_distortion_locked(0));
  CHECK(curves.distortion_solver_state(0) == ParamState::kFree);

  curves.lock_distortion(0);
  CHECK(curves.is_distortion_locked(0));
  CHECK(curves.distortion_solver_state(0) == ParamState::kFixed);

  curves.apply_to_problem(problem);
  CHECK(problem.lens.parameters.states[0].state == ParamState::kFixed);
  CHECK(problem.lens.parameters.states[1].state == ParamState::kFree);

  curves.unlock_distortion(0);
  CHECK_FALSE(curves.is_distortion_locked(0));
  CHECK(curves.distortion_solver_state(0) == ParamState::kFree);

  curves.apply_to_problem(problem);
  CHECK(problem.lens.parameters.states[0].state == ParamState::kFree);

  // 4. Undo and redo of curve locking
  curves.lock_zoom();
  CHECK(curves.is_zoom_locked());
  CHECK(curves.zoom_solver_state() == ParamState::kFixed);

  REQUIRE(edit_stack.can_undo());
  REQUIRE(edit_stack.undo(project));
  CHECK_FALSE(curves.is_zoom_locked());
  CHECK(curves.zoom_solver_state() == ParamState::kFree);

  REQUIRE(edit_stack.can_redo());
  REQUIRE(edit_stack.redo(project));
  CHECK(curves.is_zoom_locked());
  CHECK(curves.zoom_solver_state() == ParamState::kFixed);

  // 5. Loading from problem with fixed parameters preserves solver state
  problem.intrinsics.states[0].state = ParamState::kFixed;
  problem.intrinsics.states[1].state = ParamState::kFixed;
  problem.lens.parameters.states[0].state = ParamState::kFixed;

  LensCurves from_prob;
  from_prob.load_from_problem(problem);
  CHECK(from_prob.is_zoom_locked());
  CHECK(from_prob.zoom_solver_state() == ParamState::kFixed);
  CHECK(from_prob.is_distortion_locked(0));
  CHECK(from_prob.distortion_solver_state(0) == ParamState::kFixed);
}

TEST_CASE("lens_curves: Requirement 2 - Shows relation between zoom curve, path and deviation",
          "[lens_curves]") {
  // Construct a dolly-zoom shot: camera dollies along +Z while focal length zooms out
  constexpr int kFrames = 15;
  Project project = make_test_zoom_project(kFrames, /*dolly_zoom=*/true);

  LensCurves curves(&project);

  // Set deviation overlay with a peak spike at frame 7 during rapid zoom
  DeviationOverlay dev;
  dev.name = "Test Reprojection Deviation";
  dev.threshold_px = 2.0;
  for (int f = 0; f < kFrames; ++f) {
    const double err = (f == 7) ? 4.8 : (0.5 + 0.05 * f);
    dev.points.push_back(DeviationPoint{.frame = f, .deviation_px = err, .flagged = (err > 2.0)});
  }
  curves.set_deviation_overlay(std::move(dev));

  // Compute relation
  const ZoomPathRelation rel = curves.compute_relation();

  // 1. Basic zoom characteristics
  CHECK(rel.is_zoom_shot);
  CHECK(curves.is_zoom_shot());
  CHECK_THAT(rel.min_focal_px, WithinAbs(1200.0, 1e-4));
  CHECK_THAT(rel.max_focal_px, WithinAbs(2400.0, 1e-4));
  CHECK_THAT(rel.zoom_range_ratio, WithinAbs(2.0, 1e-4));

  // 2. Dolly-zoom relationship detection
  CHECK(rel.has_dolly_zoom);
  CHECK(curves.is_dolly_zoom_detected());
  CHECK(rel.dolly_zoom_score > 0.5);
  CHECK(curves.dolly_zoom_score() > 0.5);

  // 3. Correlations
  CHECK(std::abs(rel.zoom_path_correlation) > 0.5);
  CHECK(curves.zoom_path_correlation() != 0.0);
  CHECK(curves.zoom_deviation_correlation() != 0.0);

  // 4. Worst frame identification
  CHECK(rel.worst_deviation_frame == 7);
  CHECK_THAT(rel.worst_deviation_px, WithinAbs(4.8, 1e-4));

  // 5. Per-frame relation points
  const auto* sample_f7 = curves.relation_at_frame(7);
  REQUIRE(sample_f7 != nullptr);
  CHECK(sample_f7->frame == 7);
  CHECK(sample_f7->is_deviation_flagged);
  CHECK(sample_f7->is_dolly_zoom);
  CHECK_THAT(sample_f7->deviation_px, WithinAbs(4.8, 1e-4));
  CHECK(sample_f7->path_speed > 0.0);

  const auto* sample_f0 = curves.relation_at_frame(0);
  REQUIRE(sample_f0 != nullptr);
  CHECK_FALSE(sample_f0->is_deviation_flagged);

  // 6. Descriptive summary text showing relation
  const std::string summary = curves.relation_summary();
  CHECK_FALSE(summary.empty());
  CHECK(summary.find("Zoom Shot") != std::string::npos);
  CHECK(summary.find("Dolly-zoom") != std::string::npos);
  CHECK(summary.find("Zoom-deviation correlation") != std::string::npos);
}

TEST_CASE("lens_curves: Zoom and distortion curve editing operations", "[lens_curves]") {
  Project project = make_test_zoom_project(10);
  EditStack edit_stack;
  LensCurves curves(&project, &edit_stack);

  // 1. Direct point edit on zoom curve
  const double orig_f3 = curves.focal_at(3);
  REQUIRE(curves.set_zoom_focal(3, 1850.0));
  CHECK_THAT(curves.focal_at(3), WithinAbs(1850.0, 1e-4));

  REQUIRE(edit_stack.undo(project));
  CHECK_THAT(curves.focal_at(3), WithinAbs(orig_f3, 1e-4));

  REQUIRE(edit_stack.redo(project));
  CHECK_THAT(curves.focal_at(3), WithinAbs(1850.0, 1e-4));

  // 2. Drag zoom with smooth cosine falloff
  REQUIRE(curves.drag_zoom(5, 2100.0, /*falloff_frames=*/2));
  CHECK_THAT(curves.focal_at(5), WithinAbs(2100.0, 1e-4));
  CHECK(curves.focal_at(4) > 1200.0);
  CHECK(curves.focal_at(6) > 1200.0);

  // 3. Interactive drag session folding
  const std::size_t stack_len_before = edit_stack.length();
  curves.begin_drag();
  for (int step = 0; step < 8; ++step) {
    curves.drag_to(5, 2100.0 + step * 10.0, 2);
  }
  curves.end_drag();
  CHECK(edit_stack.length() == stack_len_before + 1);

  // 4. Distortion curve edits
  REQUIRE(curves.distortion_curve_count() >= 1);
  const auto* k1 = curves.find_distortion_curve(0);
  REQUIRE(k1 != nullptr);
  const double orig_k1_f4 = k1->at(4);

  REQUIRE(curves.set_distortion_value(0, 4, -0.08));
  CHECK_THAT(curves.find_distortion_curve(0)->at(4), WithinAbs(-0.08, 1e-4));

  REQUIRE(edit_stack.undo(project));
  CHECK_THAT(curves.find_distortion_curve(0)->at(4), WithinAbs(orig_k1_f4, 1e-4));

  REQUIRE(edit_stack.redo(project));
  CHECK_THAT(curves.find_distortion_curve(0)->at(4), WithinAbs(-0.08, 1e-4));

  // Drag distortion with falloff
  REQUIRE(curves.drag_distortion(0, 4, -0.12, /*falloff_frames=*/2));
  CHECK_THAT(curves.find_distortion_curve(0)->at(4), WithinAbs(-0.12, 1e-4));
}

TEST_CASE("lens_curves: Filtering and smoothing operations", "[lens_curves]") {
  LensCurves curves;

  // Build noisy zoom curve with gentle slope + high-frequency noise
  ZoomCurve noisy;
  for (int f = 0; f < 30; ++f) {
    noisy.frames.push_back(f);
    const double base = 1200.0 + 2.0 * f;
    const double noise = (f % 2 == 0) ? 15.0 : -15.0;
    noisy.focal.push_back(base + noise);
  }
  curves.set_zoom_curve(noisy);

  double var_before = 0.0;
  for (std::size_t i = 1; i < curves.zoom_curve().focal.size(); ++i) {
    var_before += std::abs(curves.zoom_curve().focal[i] - curves.zoom_curve().focal[i - 1]);
  }

  // 1. Moving average smoothing
  REQUIRE(curves.smooth_zoom(/*window_size=*/5, /*strength=*/1.0));
  double var_smoothed = 0.0;
  for (std::size_t i = 1; i < curves.zoom_curve().focal.size(); ++i) {
    var_smoothed += std::abs(curves.zoom_curve().focal[i] - curves.zoom_curve().focal[i - 1]);
  }
  CHECK(var_smoothed < var_before * 0.5);

  // 2. Gaussian filtering
  curves.set_zoom_curve(noisy);
  REQUIRE(curves.filter_zoom(/*strength=*/0.6));
  double var_filtered = 0.0;
  for (std::size_t i = 1; i < curves.zoom_curve().focal.size(); ++i) {
    var_filtered += std::abs(curves.zoom_curve().focal[i] - curves.zoom_curve().focal[i - 1]);
  }
  CHECK(var_filtered < var_before * 0.5);

  // 3. Outlier filtering
  curves.set_zoom_focal(15, 3500.0);  // Large outlier spike
  CHECK_THAT(curves.focal_at(15), WithinAbs(3500.0, 1e-4));
  REQUIRE(curves.filter_zoom_outliers(/*threshold_ratio=*/1.5));
  CHECK(curves.focal_at(15) < 2000.0);

  // 4. Distortion filtering and smoothing
  DistortionCurve dc{.param_index = 0, .name = "k1"};
  for (int f = 0; f < 25; ++f) {
    dc.frames.push_back(f);
    dc.values.push_back(-0.05 + 0.002 * f + ((f % 2 == 0) ? 0.01 : -0.01));
  }
  curves.add_distortion_curve(std::move(dc));

  REQUIRE(curves.smooth_distortion(0, /*window_size=*/5, /*strength=*/1.0));
  REQUIRE(curves.filter_distortion(0, /*strength=*/0.5));
}

TEST_CASE("lens_curves: Focus breathing recovery", "[lens_curves]") {
  LensCurves curves;
  ZoomCurve zc;
  const std::vector<double> distances = {1.0, 1.5, 2.5, 4.0, 8.0, 20.0};
  const double f_ref = 1500.0;
  const double c_true = 0.05;  // 5cm breathing

  for (std::size_t i = 0; i < distances.size(); ++i) {
    zc.frames.push_back(static_cast<int>(i));
    const double f = f_ref * (1.0 + c_true * (1.0 / distances[i] - 1.0 / 20.0));
    zc.focal.push_back(f);
  }
  curves.set_zoom_curve(zc);

  const FocusBreathing breathing = curves.fit_breathing(distances);
  CHECK_THAT(breathing.reference_focal, WithinAbs(f_ref, 1e-3));
  CHECK_THAT(breathing.coefficient, WithinAbs(c_true, 1e-3));
  CHECK(breathing.rms_px < 1e-6);
}

TEST_CASE("lens_curves: CurveEditor integration and selection sync", "[lens_curves]") {
  Project project = make_test_zoom_project(10);
  SelectionModel selection;
  LensCurves curves(&project, nullptr, &selection);

  // Check that CurveEditor channels are synced
  const auto& editor = curves.curve_editor();
  const auto focal_opt = editor.find_channel_by_kind_and_source(CurveKind::kFocal, -1);
  REQUIRE(focal_opt.has_value());
  const auto* ch_focal = editor.find_channel(focal_opt.value_or(-1));
  REQUIRE(ch_focal != nullptr);
  CHECK(ch_focal->size() == 10);
  CHECK_THAT(ch_focal->point_at_frame(0)->value, WithinAbs(1200.0, 1e-4));

  // Lock zoom and verify channel locked status in CurveEditor
  curves.lock_zoom();
  const auto* ch_locked = editor.find_channel(focal_opt.value_or(-1));
  REQUIRE(ch_locked != nullptr);
  CHECK(ch_locked->locked);

  // Scrubbing & selection sync
  curves.scrub_to_frame(4);
  CHECK(curves.current_frame() == 4);
  CHECK(editor.current_frame() == 4);
}

TEST_CASE("lens_curves: Interactive 5,000-frame performance", "[lens_curves]") {
  constexpr int kFrames = 5000;
  ZoomCurve zc;
  zc.frames.reserve(kFrames);
  zc.focal.reserve(kFrames);
  for (int f = 0; f < kFrames; ++f) {
    zc.frames.push_back(f);
    zc.focal.push_back(1200.0 + 300.0 * std::sin(f * 0.005));
  }

  LensCurves curves;
  const auto t0 = std::chrono::steady_clock::now();
  curves.set_zoom_curve(std::move(zc));
  const auto t1 = std::chrono::steady_clock::now();
  const auto set_us = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
  CHECK(set_us < 15000);  // < 15ms

  // Fast smoothing over 5,000 frames
  const auto t2 = std::chrono::steady_clock::now();
  REQUIRE(curves.smooth_zoom(5, 0.8));
  const auto t3 = std::chrono::steady_clock::now();
  const auto smooth_us = std::chrono::duration_cast<std::chrono::microseconds>(t3 - t2).count();
  CHECK(smooth_us < 15000);

  // Fast filtering over 5,000 frames
  const auto t4 = std::chrono::steady_clock::now();
  REQUIRE(curves.filter_zoom(0.5));
  const auto t5 = std::chrono::steady_clock::now();
  const auto filter_us = std::chrono::duration_cast<std::chrono::microseconds>(t5 - t4).count();
  CHECK(filter_us < 20000);

  // Fast relation computation over 5,000 frames
  const auto t6 = std::chrono::steady_clock::now();
  const auto rel = curves.compute_relation();
  const auto t7 = std::chrono::steady_clock::now();
  const auto rel_us = std::chrono::duration_cast<std::chrono::microseconds>(t7 - t6).count();
  CHECK(rel_us < 20000);
  CHECK(rel.is_zoom_shot);
  CHECK(rel.frame_samples.size() == kFrames);
}
