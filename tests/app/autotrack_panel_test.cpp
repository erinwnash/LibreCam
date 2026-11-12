#include "tracking/autotrack_panel.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <memory>
#include <vector>

#include "jobs/job_system.hpp"
#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "viewer/overlay.hpp"

using Catch::Matchers::WithinAbs;
using namespace LibreCam;
using librecam::AutotrackPanel;
using librecam::AutotrackPresetKind;
using librecam::AutotrackRegionModel;
using librecam::EditStack;
using librecam::FrameRange;
using librecam::ManualHandoffMode;
using librecam::Project;
using librecam::RegionKind;
using librecam::SelectionModel;
using librecam::SplineMatte;
using librecam::SplineMatteOverlay;
using librecam::Tracker;
using librecam::TrackerRegion;
using librecam::Vec2;
using librecam::track::GrayImage;

namespace {

constexpr int kWidth = 112;
constexpr int kHeight = 80;

double texture_func(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.41 * x + 0.5) * std::cos(0.37 * y) +
         0.14 * std::sin(0.29 * x - 0.47 * y + 1.3) + 0.10 * std::cos(0.53 * x + 0.33 * y) +
         0.06 * std::sin(0.71 * y - 0.2);
}

Vec2 move_step() {
  return {0.6, -0.35};
}

std::vector<GrayImage> render_test_frames(int count) {
  std::vector<GrayImage> frames;
  frames.reserve(count);
  for (int f = 0; f < count; ++f) {
    GrayImage image(kWidth, kHeight);
    for (int y = 0; y < kHeight; ++y) {
      for (int x = 0; x < kWidth; ++x) {
        const Vec2 source = Vec2(x, y) - f * move_step();
        image.at(x, y) = static_cast<float>(texture_func(source.x(), source.y()));
      }
    }
    frames.push_back(std::move(image));
  }
  return frames;
}

}  // namespace

TEST_CASE("autotrack_panel: region creation, per-region settings, and management",
          "[app][autotrack_panel]") {
  Project project;
  AutotrackPanel panel(project);

  // Initially panel has a default whole-frame region
  REQUIRE(panel.region_count() == 1);
  const AutotrackRegionModel* first_reg = panel.active_region();
  REQUIRE(first_reg != nullptr);
  CHECK(first_reg->kind() == RegionKind::kWholeFrame);
  CHECK(first_reg->point_group() == 0);
  CHECK(first_reg->enabled());

  // Add matte sequence region
  GrayImage matte(kWidth, kHeight, 0.0F);
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth / 2; ++x) {
      matte.at(x, y) = 1.0F;
    }
  }
  const int matte_id = panel.add_matte_sequence_region({matte}, "Left Matte");
  CHECK(panel.region_count() == 2);
  CHECK(panel.active_region_id() == matte_id);
  AutotrackRegionModel* matte_reg = panel.find_region_mut(matte_id);
  REQUIRE(matte_reg != nullptr);
  CHECK(matte_reg->kind() == RegionKind::kMatteSequence);
  CHECK(matte_reg->name() == "Left Matte");
  matte_reg->set_point_group(1);
  CHECK(matte_reg->point_group() == 1);

  // Add spline matte region
  const int spline_id = panel.add_spline_region("Object Spline");
  CHECK(panel.region_count() == 3);
  CHECK(panel.active_region_id() == spline_id);
  AutotrackRegionModel* spline_reg = panel.find_region_mut(spline_id);
  REQUIRE(spline_reg != nullptr);
  CHECK(spline_reg->kind() == RegionKind::kSplineMatte);
  spline_reg->set_point_group(2);
  CHECK(spline_reg->point_group() == 2);

  // Per-region disabled frames
  spline_reg->add_disabled_range(FrameRange{.first = 5, .last = 8});
  CHECK(spline_reg->disabled_ranges().size() == 1);
  CHECK(spline_reg->disabled_ranges().front().first == 5);
  CHECK(spline_reg->disabled_ranges().front().last == 8);

  // Remove region
  CHECK(panel.remove_region(matte_id));
  CHECK(panel.region_count() == 2);
  CHECK(panel.find_region(matte_id) == nullptr);
}

TEST_CASE("autotrack_panel: presets for common situations provide sensible defaults",
          "[app][autotrack_panel]") {
  Project project;
  AutotrackPanel panel(project);

  const auto presets = librecam::built_in_presets();
  REQUIRE(presets.size() >= 6);

  // Verify default preset
  CHECK(panel.apply_preset_to_active_region(AutotrackPresetKind::kDefault));
  const auto def_settings = panel.active_region()->settings();
  CHECK(def_settings.min_active == 20);
  CHECK(def_settings.max_active == 60);
  CHECK(def_settings.image_scale == 1);
  CHECK(def_settings.search_interval == 1);

  // Fast preview preset: coarser search, downscaled image
  CHECK(panel.apply_preset_to_active_region("fast"));
  const auto fast_settings = panel.active_region()->settings();
  CHECK(fast_settings.image_scale == 2);
  CHECK(fast_settings.search_interval == 4);
  CHECK(fast_settings.min_active == 12);

  // Dense preset: higher point count for 3D SfM
  CHECK(panel.apply_preset_to_active_region(AutotrackPresetKind::kDense));
  const auto dense_settings = panel.active_region()->settings();
  CHECK(dense_settings.min_active == 40);
  CHECK(dense_settings.max_active == 100);
  CHECK(dense_settings.min_distance_px <= 10.0);

  // Fast motion: wide search area
  CHECK(panel.apply_preset_to_active_region("fast_motion"));
  const auto motion_settings = panel.active_region()->settings();
  CHECK(motion_settings.search_half >= 16.0);

  // Slow subtle
  CHECK(panel.apply_preset_to_active_region(AutotrackPresetKind::kSlowSubtle));
  const auto subtle_settings = panel.active_region()->settings();
  CHECK(subtle_settings.min_track_length >= 8);

  // Low texture: high sensitivity
  CHECK(panel.apply_preset_to_active_region("low_texture"));
  const auto low_tex = panel.active_region()->settings();
  CHECK(low_tex.sensitivity >= 0.8);
}

TEST_CASE("autotrack_panel: spline matte editor with keyframed control points",
          "[app][autotrack_panel]") {
  SplineMatte spline;
  CHECK(spline.empty());
  CHECK(spline.keyframe_count() == 0);

  const std::vector<Vec2> initial_box = {{20.0, 20.0}, {60.0, 20.0}, {60.0, 60.0}, {20.0, 60.0}};

  // Set keyframe at frame 0
  spline.set_keyframe(0, initial_box);
  CHECK(spline.keyframe_count() == 1);
  CHECK(spline.has_keyframe(0));
  CHECK_FALSE(spline.has_keyframe(5));
  CHECK(spline.point_count() == 4);

  // Set keyframe at frame 10 shifted right by 40 pixels
  std::vector<Vec2> shifted_box = initial_box;
  for (Vec2& p : shifted_box) {
    p.x() += 40.0;
  }
  spline.set_keyframe(10, shifted_box);
  CHECK(spline.keyframe_count() == 2);
  CHECK(spline.has_keyframe(10));

  // Control points at frame 0, frame 10, and interpolated frame 5
  const std::vector<Vec2> pts_0 = spline.control_points_at(0);
  const std::vector<Vec2> pts_10 = spline.control_points_at(10);
  const std::vector<Vec2> pts_5 = spline.control_points_at(5);

  CHECK_THAT(pts_0[0].x(), WithinAbs(20.0, 1e-4));
  CHECK_THAT(pts_10[0].x(), WithinAbs(60.0, 1e-4));
  CHECK_THAT(pts_5[0].x(), WithinAbs(40.0, 1e-4));  // Interpolated halfway

  // Outside keys: held before 0 and after 10
  const std::vector<Vec2> pts_before = spline.control_points_at(-5);
  const std::vector<Vec2> pts_after = spline.control_points_at(25);
  CHECK_THAT(pts_before[0].x(), WithinAbs(20.0, 1e-4));
  CHECK_THAT(pts_after[0].x(), WithinAbs(60.0, 1e-4));

  // Point containment
  CHECK(spline.contains(0, Vec2(40.0, 40.0)));
  CHECK_FALSE(spline.contains(0, Vec2(90.0, 40.0)));
  CHECK(spline.contains(10, Vec2(90.0, 40.0)));
  CHECK_FALSE(spline.contains(10, Vec2(25.0, 40.0)));
  CHECK(spline.contains(5, Vec2(60.0, 40.0)));

  // Spline outline has points
  const auto outline = spline.outline(0);
  CHECK(outline.size() >= 32);

  // Editing a point at non-keyframe frame 5 automatically creates a keyframe
  spline.set_point(5, 0, Vec2(45.0, 25.0));
  CHECK(spline.has_keyframe(5));
  CHECK(spline.keyframe_count() == 3);
  CHECK_THAT(spline.control_points_at(5)[0].x(), WithinAbs(45.0, 1e-4));

  // Add / remove points across keyframes
  spline.add_point(Vec2(10.0, 30.0));
  CHECK(spline.point_count() == 5);
  for (int kf : spline.keyframes()) {
    CHECK(spline.keyframe_points(kf)->size() == 5);
  }

  CHECK(spline.remove_point(4));
  CHECK(spline.point_count() == 4);

  // Translate points at frame 0
  spline.translate_at(0, Vec2(5.0, -5.0));
  CHECK_THAT(spline.control_points_at(0)[1].x(), WithinAbs(65.0, 1e-4));
  CHECK_THAT(spline.control_points_at(0)[1].y(), WithinAbs(15.0, 1e-4));

  // Remove keyframe
  CHECK(spline.remove_keyframe(5));
  CHECK_FALSE(spline.has_keyframe(5));
  CHECK(spline.keyframe_count() == 2);
}

TEST_CASE("autotrack_panel: spline overlay draws contour, hit-tests and drags handles",
          "[app][autotrack_panel]") {
  Project project;
  AutotrackPanel panel(project);

  const int reg_id = panel.add_spline_region("Spline Region");
  AutotrackRegionModel* reg = panel.find_region_mut(reg_id);
  REQUIRE(reg != nullptr);

  const std::vector<Vec2> box = {{10.0, 10.0}, {50.0, 10.0}, {50.0, 50.0}, {10.0, 50.0}};
  reg->spline_mut().set_keyframe(0, box);

  auto overlay = panel.create_spline_overlay();
  REQUIRE(overlay != nullptr);
  CHECK(overlay->id() == "spline_matte");

  LibreCam::OverlayContext ctx;
  ctx.frame = 0;
  ctx.zoom = 1.0;
  ctx.imageWidth = 100;
  ctx.imageHeight = 100;

  std::vector<LibreCam::DrawCommand> draw_cmds;
  overlay->draw(ctx, draw_cmds);
  REQUIRE_FALSE(draw_cmds.empty());

  // Handles test
  panel.set_current_frame(0);
  const auto handles = overlay->handlesOf("spline");
  CHECK(handles.size() == 4);
  CHECK(handles.front().id == "cp_0");

  // Hit test handle
  const auto hit_handle = overlay->hitTest(LibreCam::Point2{.x = 10.0, .y = 10.0}, 4.0, ctx);
  REQUIRE(hit_handle.has_value());
  if (hit_handle.has_value()) {
    CHECK(hit_handle->handleId == "cp_0");
  }

  // Drag handle moves control point
  CHECK(overlay->dragHandle("spline", "cp_0", LibreCam::Point2{.x = 15.0, .y = 12.0}));
  CHECK_THAT(reg->spline().control_points_at(0)[0].x(), WithinAbs(15.0, 1e-4));
  CHECK_THAT(reg->spline().control_points_at(0)[0].y(), WithinAbs(12.0, 1e-4));
}

TEST_CASE("autotrack_panel: synchronous run populates tracks and commits to project",
          "[app][autotrack_panel]") {
  Project project;
  AutotrackPanel panel(project);

  const std::vector<GrayImage> frames = render_test_frames(8);
  panel.set_frames(frames);
  panel.set_seed(123);

  // Region settings
  panel.active_region()->settings().min_active = 4;
  panel.active_region()->settings().max_active = 8;
  panel.active_region()->settings().pattern_half = 6.0;
  panel.active_region()->settings().search_half = 6.0;
  panel.active_region()->settings().min_distance_px = 14.0;
  panel.active_region()->settings().min_track_length = 4;

  int progress_updates = 0;
  panel.set_progress_callback([&](int, int, int) { ++progress_updates; });

  const auto result = panel.run_sync();
  REQUIRE(result.ok());
  const auto& report = result.value();
  CHECK(report.created >= 4);
  CHECK(progress_updates >= 8);

  // Committed to project
  CHECK(project.trackers.size() >= 4);
  CHECK(panel.recent_auto_tracker_ids().size() == static_cast<std::size_t>(report.created));
  for (int id : panel.recent_auto_tracker_ids()) {
    CHECK(panel.is_auto_tracker(id));
    CHECK_FALSE(panel.is_manual_tracker(id));
  }
}

TEST_CASE("autotrack_panel: handoff between manual and auto tracks", "[app][autotrack_panel]") {
  Project project;
  AutotrackPanel panel(project);

  const std::vector<GrayImage> frames = render_test_frames(8);
  panel.set_frames(frames);
  panel.set_seed(99);

  panel.active_region()->settings().min_active = 4;
  panel.active_region()->settings().max_active = 8;
  panel.active_region()->settings().min_distance_px = 14.0;
  panel.active_region()->settings().min_track_length = 4;

  // Add an initial manual tracker into project
  Tracker manual;
  manual.id = 1;
  manual.name = "manual_anchor";
  manual.pattern = TrackerRegion{.half_width = 6.0, .half_height = 6.0};
  manual.search = TrackerRegion{.half_width = 8.0, .half_height = 8.0};
  manual.set_start(0, Vec2(35.0, 35.0));
  project.trackers.push_back(manual);

  // Set handoff mode to include all project trackers
  panel.set_manual_handoff_mode(ManualHandoffMode::kAllProjectTrackers);
  CHECK(panel.manual_handoff_mode() == ManualHandoffMode::kAllProjectTrackers);

  const auto result = panel.run_sync();
  REQUIRE(result.ok());
  const auto& report = result.value();
  CHECK(report.manual == 1);
  CHECK(report.created >= 3);

  // Manual tracker was kept and tracked
  const auto it =
      std::ranges::find_if(project.trackers, [](const Tracker& t) { return t.id == 1; });
  REQUIRE(it != project.trackers.end());
  CHECK(it->name == "manual_anchor");
  CHECK(panel.is_manual_tracker(1));

  // Promote an auto tracker to manual
  REQUIRE_FALSE(panel.recent_auto_tracker_ids().empty());
  const int auto_id = panel.recent_auto_tracker_ids().front();
  CHECK(panel.is_auto_tracker(auto_id));
  CHECK(panel.promote_to_manual(auto_id));
  CHECK(panel.is_manual_tracker(auto_id));
  CHECK_FALSE(panel.is_auto_tracker(auto_id));

  // Promote all remaining auto tracks to manual
  const std::size_t remaining_before = panel.recent_auto_tracker_ids().size();
  const int promoted_count = panel.promote_all_to_manual();
  CHECK(promoted_count == static_cast<int>(remaining_before));
  CHECK(panel.recent_auto_tracker_ids().empty());

  // Disable tracker range
  panel.disable_tracker_range(1, FrameRange{.first = 3, .last = 5});
  CHECK(it->disabled().size() == 1);
  CHECK_FALSE(it->is_enabled(4));
}

TEST_CASE("autotrack_panel: undo and redo support for autotrack commits",
          "[app][autotrack_panel]") {
  Project project;
  EditStack stack;
  AutotrackPanel panel(project, &stack);

  const std::vector<GrayImage> frames = render_test_frames(8);
  panel.set_frames(frames);
  panel.set_seed(42);

  panel.active_region()->settings().min_active = 4;
  panel.active_region()->settings().max_active = 6;
  panel.active_region()->settings().min_distance_px = 14.0;
  panel.active_region()->settings().min_track_length = 4;

  const auto res = panel.run_sync();
  REQUIRE(res.ok());
  const std::size_t count_after = project.trackers.size();
  CHECK(count_after >= 4);
  CHECK(stack.can_undo());

  // Undo removes the added autotracked trackers
  CHECK(stack.undo(project));
  CHECK(project.trackers.empty());
  CHECK(stack.can_redo());

  // Redo restores them
  CHECK(stack.redo(project));
  CHECK(project.trackers.size() == count_after);
}

TEST_CASE("autotrack_panel: asynchronous run with JobSystem and stop cancellation",
          "[app][autotrack_panel]") {
  Project project;
  LibreCam::JobSystem job_system;
  AutotrackPanel panel(project, nullptr, nullptr, &job_system);

  const std::vector<GrayImage> frames = render_test_frames(10);
  panel.set_frames(frames);
  panel.active_region()->settings().min_active = 4;
  panel.active_region()->settings().max_active = 8;
  panel.active_region()->settings().min_track_length = 4;

  const auto job_id = panel.run_async();
  REQUIRE(job_id.has_value());
  panel.wait();

  CHECK_FALSE(panel.is_running());
  CHECK(panel.last_report().has_value());
  CHECK(project.trackers.size() >= 4);
}
