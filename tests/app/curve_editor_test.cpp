#include "curves/curve_editor.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <chrono>
#include <cmath>
#include <memory>
#include <numbers>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

Project make_test_project(int num_frames = 10) {
  Project project;
  project.camera.image_width = 1920;
  project.camera.image_height = 1080;
  project.camera.fx = 1200.0;
  project.camera.fy = 1200.0;
  project.camera.cx = 960.0;
  project.camera.cy = 540.0;

  for (int f = 0; f < num_frames; ++f) {
    const Vec3 pos(static_cast<double>(f) * 0.1, 0.5, 2.0);
    const Sophus::SO3d rot = Sophus::SO3d::exp(Vec3(0.0, 0.05 * f, 0.0));
    project.poses.push_back(
        FramePose{.frame = f, .camera_from_world = Sophus::SE3d(rot, -(rot * pos))});
  }

  Tracker tracker;
  tracker.id = 1;
  tracker.name = "Feature_1";
  tracker.set_start(0, Vec2(900.0, 500.0));
  for (int f = 1; f < num_frames - 1; ++f) {
    REQUIRE(tracker.set_tracked(f, Vec2(900.0 + f * 5.0, 500.0 + f * 2.0)));
  }
  tracker.set_end(num_frames - 1,
                  Vec2(900.0 + (num_frames - 1) * 5.0, 500.0 + (num_frames - 1) * 2.0));
  project.trackers.push_back(std::move(tracker));

  // Add corresponding 3D point and observation track
  project.points.push_back(PointEntry{.track_id = 1, .position = Vec3(0.0, 0.0, 5.0)});
  Track track;
  track.id = 1;
  for (int f = 0; f < num_frames; ++f) {
    track.observations.push_back(
        Observation{.frame = f, .uv = Vec2(900.0 + f * 5.0, 500.0 + f * 2.0)});
  }
  project.tracks.push_back(std::move(track));

  return project;
}

}  // namespace

TEST_CASE("curve_editor: Panel registry descriptor", "[curve_editor]") {
  const auto desc = CurveEditor::descriptor();
  CHECK(desc.id == "curveEditor");
  CHECK(desc.name == "Curve Editor");

  LibreCam::PanelRegistry registry;
  registry.registerPanel(desc);
  CHECK(registry.isRegistered("curveEditor"));
  CHECK(registry.titleOf("curveEditor") == "Curve Editor");
}

TEST_CASE("curve_editor: Camera path, focal, distortion, tracker curves loading and syncing",
          "[curve_editor]") {
  Project project = make_test_project(10);
  EditStack edit_stack;
  SelectionModel selection;

  CurveEditor editor(&project, &edit_stack, &selection);

  // Check camera path channels exist
  const auto pos_x = editor.find_channel_by_kind_and_source(CurveKind::kCameraPosX, -1);
  const auto pos_y = editor.find_channel_by_kind_and_source(CurveKind::kCameraPosY, -1);
  const auto pos_z = editor.find_channel_by_kind_and_source(CurveKind::kCameraPosZ, -1);
  const auto rot_x = editor.find_channel_by_kind_and_source(CurveKind::kCameraRotX, -1);
  const auto rot_y = editor.find_channel_by_kind_and_source(CurveKind::kCameraRotY, -1);
  const auto rot_z = editor.find_channel_by_kind_and_source(CurveKind::kCameraRotZ, -1);

  REQUIRE(pos_x.has_value());
  REQUIRE(pos_y.has_value());
  REQUIRE(pos_z.has_value());
  REQUIRE(rot_x.has_value());
  REQUIRE(rot_y.has_value());
  REQUIRE(rot_z.has_value());

  const auto* ch_x = editor.find_channel(pos_x.value_or(-1));
  REQUIRE(ch_x != nullptr);
  CHECK(ch_x->size() == 10);
  CHECK_THAT(ch_x->point_at_frame(0)->value, WithinAbs(0.0, 1e-4));
  CHECK_THAT(ch_x->point_at_frame(5)->value, WithinAbs(0.5, 1e-4));

  // Check focal channel
  const auto focal = editor.find_channel_by_kind_and_source(CurveKind::kFocal, -1);
  REQUIRE(focal.has_value());
  const auto* ch_focal = editor.find_channel(focal.value_or(-1));
  CHECK(ch_focal->size() == 10);
  CHECK_THAT(ch_focal->point_at_frame(0)->value, WithinAbs(1200.0, 1e-4));

  // Check tracker channels
  const auto track_u = editor.find_channel_by_kind_and_source(CurveKind::kTrackerX, 1);
  const auto track_v = editor.find_channel_by_kind_and_source(CurveKind::kTrackerY, 1);
  REQUIRE(track_u.has_value());
  REQUIRE(track_v.has_value());
  const auto* ch_u = editor.find_channel(track_u.value_or(-1));
  CHECK(ch_u->size() == 10);
  CHECK_THAT(ch_u->point_at_frame(2)->value, WithinAbs(910.0, 1e-4));

  // Distortion curve addition
  CurveChannel dist{
      .name = "Distortion k1", .kind = CurveKind::kDistortionK1, .unit = "", .color = "#ff8800"};
  for (int f = 0; f < 10; ++f) {
    dist.points.push_back(CurvePoint{.frame = f, .value = -0.05 + 0.001 * f});
  }
  const int dist_id = editor.add_channel(std::move(dist));
  CHECK(editor.has_channel(dist_id));
  CHECK_THAT(editor.find_channel(dist_id)->point_at_frame(0)->value, WithinAbs(-0.05, 1e-4));

  // Modify camera pos X and sync back to project
  editor.set_point_value(pos_x.value_or(-1), 5, 1.25);
  editor.sync_to_project(project);
  const Vec3 synced_pos = project.poses[5].camera_from_world.inverse().translation();
  CHECK_THAT(synced_pos.x(), WithinAbs(1.25, 1e-4));
}

TEST_CASE("curve_editor: Selection operations and selection model integration", "[curve_editor]") {
  CurveEditor editor;

  CurveChannel ch{.name = "Test Curve", .kind = CurveKind::kCustom};
  for (int f = 0; f < 20; ++f) {
    ch.points.push_back(CurvePoint{.frame = f, .value = std::sin(f * 0.2)});
  }
  const int id = editor.add_channel(std::move(ch));

  // Select point
  editor.select_point(id, 5);
  CHECK(editor.is_point_selected(id, 5));
  CHECK_FALSE(editor.is_point_selected(id, 6));
  CHECK(editor.selected_point_count() == 1);

  // Extend selection
  editor.select_point(id, 7, /*extend=*/true);
  CHECK(editor.is_point_selected(id, 5));
  CHECK(editor.is_point_selected(id, 7));
  CHECK(editor.selected_point_count() == 2);

  // Deselect
  editor.deselect_point(id, 5);
  CHECK_FALSE(editor.is_point_selected(id, 5));
  CHECK(editor.is_point_selected(id, 7));
  CHECK(editor.selected_point_count() == 1);

  // Range select
  editor.select_range(10, 15, id);
  CHECK(editor.selected_point_count() == 6);
  CHECK(editor.is_point_selected(id, 10));
  CHECK(editor.is_point_selected(id, 15));

  // Box select
  editor.box_select(0.0, -0.5, 4.0, 0.5, id);
  CHECK(editor.has_selection());

  // Invert and clear
  editor.clear_selection();
  CHECK_FALSE(editor.has_selection());
  editor.invert_selection(id);
  CHECK(editor.selected_point_count() == 20);

  // Test SelectionModel integration
  SelectionModel selection;
  editor.set_selection_model(&selection);
  editor.scrub_to_frame(12);
  CHECK(selection.selected_frame() == 12);

  selection.select_frame(8);
  CHECK(editor.current_frame() == 8);
}

TEST_CASE("curve_editor: Dragging with falloff and interactive drag sessions", "[curve_editor]") {
  Project project = make_test_project(10);
  EditStack edit_stack;
  CurveEditor editor(&project, &edit_stack);

  const auto pos_x_opt = editor.find_channel_by_kind_and_source(CurveKind::kCameraPosX, -1);
  REQUIRE(pos_x_opt.has_value());
  const int pos_x = pos_x_opt.value_or(-1);
  const auto* ch = editor.find_channel(pos_x);
  const double orig_val = ch->point_at_frame(5)->value;

  // 1. Drag single point with falloff frames
  editor.drag_point(pos_x, 5, orig_val + 2.0, /*falloff_frames=*/2);
  CHECK_THAT(ch->point_at_frame(5)->value, WithinAbs(orig_val + 2.0, 1e-4));
  // Neighbors within falloff of 2 frames should also have moved partially
  CHECK(ch->point_at_frame(4)->value > orig_val);
  CHECK(ch->point_at_frame(6)->value > orig_val);
  // Neighbors beyond falloff must remain untouched
  CHECK_THAT(ch->point_at_frame(2)->value, WithinAbs(0.2, 1e-4));

  // 2. Drag selected points
  editor.clear_selection();
  editor.select_point(pos_x, 2);
  editor.select_point(pos_x, 3, /*extend=*/true);
  const double val2 = ch->point_at_frame(2)->value;
  const double val3 = ch->point_at_frame(3)->value;

  editor.drag_selected(0, 1.5);
  CHECK_THAT(ch->point_at_frame(2)->value, WithinAbs(val2 + 1.5, 1e-4));
  CHECK_THAT(ch->point_at_frame(3)->value, WithinAbs(val3 + 1.5, 1e-4));

  // 3. Interactive drag session folding into a single undo step
  const std::size_t undo_len_before = edit_stack.length();
  editor.begin_drag();
  for (int step = 0; step < 10; ++step) {
    editor.drag_to(0, 0.1);
  }
  editor.end_drag();

  // All 10 drag_to calls must have collapsed into exactly 1 additional undo command
  CHECK(edit_stack.length() == undo_len_before + 1);

  // Undoing that single step reverts the full drag
  REQUIRE(edit_stack.undo(project));
  CHECK_THAT(ch->point_at_frame(2)->value, WithinAbs(val2 + 1.5, 1e-4));
  CHECK_THAT(ch->point_at_frame(3)->value, WithinAbs(val3 + 1.5, 1e-4));
}

TEST_CASE("curve_editor: Smoothing and filtering operations", "[curve_editor]") {
  CurveEditor editor;

  CurveChannel noisy{.name = "Noisy Curve", .kind = CurveKind::kCustom};
  for (int f = 0; f < 30; ++f) {
    const double signal = 10.0 + 2.0 * std::sin(f * 0.3);
    const double noise = (f % 2 == 0) ? 1.0 : -1.0;
    noisy.points.push_back(CurvePoint{.frame = f, .value = signal + noise});
  }
  const int id = editor.add_channel(std::move(noisy));

  // Compute variance before smoothing
  const auto* ch = editor.find_channel(id);
  double sum_diff = 0.0;
  for (std::size_t i = 1; i < ch->size(); ++i) {
    sum_diff += std::abs(ch->points[i].value - ch->points[i - 1].value);
  }

  // Smooth
  REQUIRE(editor.smooth_curve(id, /*window_size=*/5, /*strength=*/1.0));

  double sum_diff_smoothed = 0.0;
  for (std::size_t i = 1; i < ch->size(); ++i) {
    sum_diff_smoothed += std::abs(ch->points[i].value - ch->points[i - 1].value);
  }
  // Smoothed curve must have significantly lower total variation
  CHECK(sum_diff_smoothed < sum_diff * 0.6);

  // Filter with Gaussian low-pass
  REQUIRE(editor.filter_curve(id, /*strength=*/0.8));
  double sum_diff_filtered = 0.0;
  for (std::size_t i = 1; i < ch->size(); ++i) {
    sum_diff_filtered += std::abs(ch->points[i].value - ch->points[i - 1].value);
  }
  CHECK(sum_diff_filtered < sum_diff_smoothed);

  // Outlier filter
  editor.set_point_value(id, 15, 100.0);  // Inject huge outlier spike
  CHECK_THAT(ch->point_at_frame(15)->value, WithinAbs(100.0, 1e-4));
  REQUIRE(editor.filter_outliers(id, /*threshold=*/5.0, OutlierMode::kInterpolate));
  CHECK(ch->point_at_frame(15)->value < 20.0);
}

TEST_CASE("curve_editor: Overlay deviation and flagged region smoothing", "[curve_editor]") {
  Project project = make_test_project(10);
  CurveEditor editor(&project);

  DeviationOverlay dev;
  dev.name = "Test Deviation";
  dev.threshold_px = 3.0;
  for (int f = 0; f < 10; ++f) {
    // Frames 4 and 5 are outliers with high reprojection error
    const double err = (f == 4 || f == 5) ? 8.5 : 0.8;
    dev.points.push_back(DeviationPoint{.frame = f, .deviation_px = err});
  }
  editor.set_deviation_overlay(std::move(dev));

  CHECK(editor.is_deviation_overlay_visible());
  CHECK(editor.is_frame_deviation_flagged(4));
  CHECK(editor.is_frame_deviation_flagged(5));
  CHECK_FALSE(editor.is_frame_deviation_flagged(3));
  CHECK_THAT(editor.deviation_at_frame(4), WithinAbs(8.5, 1e-4));
  CHECK(editor.deviation_overlay().worst_frame == 4);

  // Smooth only flagged regions
  const auto pos_x_opt = editor.find_channel_by_kind_and_source(CurveKind::kCameraPosX, -1);
  REQUIRE(pos_x_opt.has_value());
  const int pos_x = pos_x_opt.value_or(-1);
  const auto* ch = editor.find_channel(pos_x);
  const double unflagged_val = ch->point_at_frame(0)->value;

  REQUIRE(editor.smooth_flagged_regions(pos_x, /*window_size=*/5, /*strength=*/1.0));
  // Frame 0 was unflagged and far from flagged region; must remain unchanged
  CHECK_THAT(ch->point_at_frame(0)->value, WithinAbs(unflagged_val, 1e-4));
}

TEST_CASE("curve_editor: Requirement 1 - Handles 5,000-frame curves interactively",
          "[curve_editor]") {
  CurveEditor editor;

  constexpr int kNumFrames = 5000;
  CurveChannel ch{.id = 1, .name = "Long 5000-frame Shot", .kind = CurveKind::kCameraPosZ};
  ch.points.reserve(kNumFrames);
  for (int f = 0; f < kNumFrames; ++f) {
    const double val = 2.0 + 0.5 * std::sin(f * 0.01) + ((f % 100 == 0) ? 0.3 : 0.0);
    ch.points.push_back(CurvePoint{.frame = f, .value = val, .is_keyframe = (f % 10 == 0)});
  }

  const auto t0 = std::chrono::steady_clock::now();
  const int id = editor.add_channel(std::move(ch));
  const auto t_add = std::chrono::steady_clock::now();
  const auto add_us = std::chrono::duration_cast<std::chrono::microseconds>(t_add - t0).count();
  CHECK(add_us < 10000);  // Adding 5,000 frames must take < 10ms

  // Viewport decimation / envelope sampling across 5,000 frames for display
  const CurveViewport viewport{.min_frame = 0.0,
                               .max_frame = 5000.0,
                               .min_value = 0.0,
                               .max_value = 5.0,
                               .pixel_width = 1200,
                               .pixel_height = 600};

  const auto t1 = std::chrono::steady_clock::now();
  const auto samples = editor.sample_for_viewport(id, viewport);
  const auto t2 = std::chrono::steady_clock::now();
  const auto sample_us = std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1).count();

  CHECK(!samples.empty());
  CHECK(samples.size() <= 1200);
  CHECK(sample_us < 5000);  // Display decimation on 5,000 frames must be < 5ms (interactive 60fps)

  // Fast box selection across 5,000 frames
  const auto t3 = std::chrono::steady_clock::now();
  editor.box_select(1000.0, 1.0, 3000.0, 3.0, id);
  const auto t4 = std::chrono::steady_clock::now();
  const auto sel_us = std::chrono::duration_cast<std::chrono::microseconds>(t4 - t3).count();
  CHECK(editor.has_selection());
  CHECK(sel_us < 5000);

  // Fast dragging across selected subset of 5,000 frames
  const auto t5 = std::chrono::steady_clock::now();
  REQUIRE(editor.drag_selected(0, 0.25));
  const auto t6 = std::chrono::steady_clock::now();
  const auto drag_us = std::chrono::duration_cast<std::chrono::microseconds>(t6 - t5).count();
  CHECK(drag_us < 5000);

  // Fast smoothing over 5,000 frames
  const auto t7 = std::chrono::steady_clock::now();
  REQUIRE(editor.smooth_curve(id, /*window_size=*/7, /*strength=*/0.8));
  const auto t8 = std::chrono::steady_clock::now();
  const auto smooth_us = std::chrono::duration_cast<std::chrono::microseconds>(t8 - t7).count();
  CHECK(smooth_us < 10000);  // Smoothing 5,000 frames must take < 10ms

  // Fast filtering over 5,000 frames
  const auto t9 = std::chrono::steady_clock::now();
  REQUIRE(editor.filter_curve(id, /*strength=*/0.5));
  const auto t10 = std::chrono::steady_clock::now();
  const auto filter_us = std::chrono::duration_cast<std::chrono::microseconds>(t10 - t9).count();
  CHECK(filter_us < 15000);  // Filtering 5,000 frames must be fast and interactive
}

TEST_CASE("curve_editor: Requirement 2 - Edits are commands (undoable)", "[curve_editor]") {
  Project project = make_test_project(10);
  EditStack edit_stack;
  CurveEditor editor(&project, &edit_stack);

  const auto pos_x_opt = editor.find_channel_by_kind_and_source(CurveKind::kCameraPosX, -1);
  REQUIRE(pos_x_opt.has_value());
  const int pos_x = pos_x_opt.value_or(-1);
  const auto* ch = editor.find_channel(pos_x);
  const double orig_f3 = ch->point_at_frame(3)->value;

  // 1. Direct point edit command
  REQUIRE(editor.set_point_value(pos_x, 3, 5.0));
  CHECK_THAT(ch->point_at_frame(3)->value, WithinAbs(5.0, 1e-4));
  CHECK(edit_stack.can_undo());

  REQUIRE(edit_stack.undo(project));
  CHECK_THAT(ch->point_at_frame(3)->value, WithinAbs(orig_f3, 1e-4));

  REQUIRE(edit_stack.redo(project));
  CHECK_THAT(ch->point_at_frame(3)->value, WithinAbs(5.0, 1e-4));

  // 2. Smooth command undo/redo
  const double pre_smooth_f3 = ch->point_at_frame(3)->value;
  REQUIRE(editor.smooth_curve(pos_x, 5, 1.0));
  CHECK(ch->point_at_frame(3)->value != pre_smooth_f3);

  REQUIRE(edit_stack.undo(project));
  CHECK_THAT(ch->point_at_frame(3)->value, WithinAbs(pre_smooth_f3, 1e-4));

  // 3. Filter command undo/redo
  const double pre_filter_f3 = ch->point_at_frame(3)->value;
  REQUIRE(editor.filter_curve(pos_x, 0.5));
  CHECK(edit_stack.can_undo());

  REQUIRE(edit_stack.undo(project));
  CHECK_THAT(ch->point_at_frame(3)->value, WithinAbs(pre_filter_f3, 1e-4));

  // 4. Outlier filter command undo/redo
  editor.set_point_value(pos_x, 5, 99.0);
  REQUIRE(editor.filter_outliers(pos_x, 2.0));
  CHECK(ch->point_at_frame(5)->value < 10.0);

  REQUIRE(edit_stack.undo(project));
  CHECK_THAT(ch->point_at_frame(5)->value, WithinAbs(99.0, 1e-4));

  // 5. Insert and remove point commands
  const std::size_t count_before = ch->size();
  REQUIRE(editor.insert_point(pos_x, 999, 42.0));
  CHECK(ch->size() == count_before + 1);
  CHECK(ch->point_at_frame(999) != nullptr);

  REQUIRE(edit_stack.undo(project));
  CHECK(ch->size() == count_before);
  CHECK(ch->point_at_frame(999) == nullptr);
}
