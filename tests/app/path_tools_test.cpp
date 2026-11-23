#include "curves/path_tools.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <memory>
#include <random>
#include <vector>

#include "curves/curve_editor.hpp"
#include "librecam/geometry.hpp"
#include "librecam/path_filter.hpp"
#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "librecam/zoom.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"
#include "support/synth_scene.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;  // NOLINT(google-build-using-namespace)
using namespace librecam::synth;

namespace {

Project make_test_solved_project(int num_frames = 15, int num_points = 40,
                                 double noise_level = 0.05) {
  SceneSpec spec;
  spec.frames = num_frames;
  spec.points = num_points;
  spec.noise_px = noise_level;
  const Scene scene = make_scene(spec);
  Project p = scene.project;

  ZoomCurve zc;
  for (int f = 0; f < num_frames; ++f) {
    zc.frames.push_back(f);
    zc.focal.push_back(1200.0 + 10.0 * f);
  }

  p.extra["zoom_curve"] = {
      {"frames", zc.frames},
      {"focal", zc.focal},
  };

  std::mt19937 rng = scene_rng(42);
  std::normal_distribution<double> g(0.0, 0.02);

  for (const auto& [frame, pose] : scene.truth.poses) {
    // Add tiny jitter to truth poses to simulate solved path
    const Vec3 jitter = noise_level * Vec3(g(rng), g(rng), g(rng));
    const Sophus::SO3d rot_noisy = pose.so3() * Sophus::SO3d::exp(0.1 * jitter);
    const Vec3 pos = pose.inverse().translation() + jitter;
    p.poses.push_back(FramePose{.frame = frame,
                                .camera_from_world = Sophus::SE3d(rot_noisy, -(rot_noisy * pos))});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{.track_id = id, .position = x});
  }

  return p;
}

}  // namespace

TEST_CASE("path_tools: Panel registry descriptor", "[path_tools]") {
  const auto desc = PathTools::descriptor();
  CHECK(desc.id == "pathTools");
  CHECK(desc.name == "Path Tools");

  LibreCam::PanelRegistry registry;
  registry.registerPanel(desc);
  CHECK(registry.isRegistered("pathTools"));
  CHECK(registry.titleOf("pathTools") == "Path Tools");
}

TEST_CASE("path_tools: Postfilter strengths and zero-strength idempotency", "[path_tools]") {
  Project project = make_test_solved_project(20);
  PathTools tools(&project);

  // Default strengths are 0.0
  CHECK(tools.position_strength() == 0.0);
  CHECK(tools.orientation_strength() == 0.0);
  CHECK(tools.zoom_strength() == 0.0);

  // Zero strength produces zero deviation from unfiltered path
  CHECK(tools.max_position_deviation() == 0.0);
  CHECK(tools.rms_position_deviation() == 0.0);
  // A rotation compared with itself is zero only up to rounding (R^-1 * R is not exactly the identity in
  // floating point; GCC leaves about 1e-15 degrees), so the rotation checks allow a tolerance.
  CHECK(tools.max_rotation_deviation_degrees() < 1e-9);
  CHECK(tools.rms_rotation_deviation_degrees() < 1e-9);
  CHECK(tools.max_zoom_deviation() == 0.0);
  CHECK_FALSE(tools.has_warning());
  CHECK_FALSE(tools.is_oversmoothed());

  // Individual strength setters and clamping
  tools.set_position_strength(0.5);
  CHECK_THAT(tools.position_strength(), WithinAbs(0.5, 1e-6));
  tools.set_position_strength(1.5);  // clamped
  CHECK_THAT(tools.position_strength(), WithinAbs(1.0, 1e-6));

  tools.set_orientation_strength(0.7);
  CHECK_THAT(tools.orientation_strength(), WithinAbs(0.7, 1e-6));

  tools.set_zoom_strength(0.3);
  CHECK_THAT(tools.zoom_strength(), WithinAbs(0.3, 1e-6));

  PathFilterStrengths s;
  s.position = 0.4;
  s.orientation = 0.6;
  s.zoom = 0.2;
  tools.set_strengths(s);
  CHECK_THAT(tools.position_strength(), WithinAbs(0.4, 1e-6));
  CHECK_THAT(tools.orientation_strength(), WithinAbs(0.6, 1e-6));
  CHECK_THAT(tools.zoom_strength(), WithinAbs(0.2, 1e-6));
}

TEST_CASE("path_tools: Deviation readout metrics and formatted summary", "[path_tools]") {
  Project project = make_test_solved_project(25);
  PathTools tools(&project);

  PathFilterStrengths s;
  s.position = 0.6;
  s.orientation = 0.5;
  s.zoom = 0.4;
  tools.set_strengths(s);

  // Deviations are strictly positive when strengths > 0 on noisy path
  CHECK(tools.max_position_deviation() > 0.0);
  CHECK(tools.rms_position_deviation() > 0.0);
  CHECK(tools.max_rotation_deviation_degrees() > 0.0);
  CHECK(tools.rms_rotation_deviation_degrees() > 0.0);

  const std::string readout = tools.deviation_readout();
  CHECK(readout.find("Pos max:") != std::string::npos);
  CHECK(readout.find("Rot max:") != std::string::npos);
  CHECK(readout.find("RMS:") != std::string::npos);

  // Per-frame evaluation
  const auto frame_dev = tools.deviation_at_frame(5);
  REQUIRE(frame_dev.has_value());
  if (frame_dev.has_value()) {
    CHECK(frame_dev->frame == 5);
    CHECK(frame_dev->position_deviation >= 0.0);
    CHECK(frame_dev->rotation_deviation_degrees >= 0.0);
  }

  const auto all_devs = tools.all_frame_deviations();
  CHECK(all_devs.size() == 25);
  CHECK(tools.deviation_at_frame(999) == std::nullopt);
}

TEST_CASE(
    "path_tools: Requirement 1 - Warn when filtering deviates from unfiltered path by more "
    "than a threshold",
    "[path_tools]") {
  Project project = make_test_solved_project(30);
  PathTools tools(&project);

  bool callback_fired = false;
  bool callback_warned = false;
  std::string callback_msg;
  tools.set_on_warning_changed([&](bool warned, const std::string& msg) {
    callback_fired = true;
    callback_warned = warned;
    callback_msg = msg;
  });

  // 1. Gentle filtering with default budget: no warning
  tools.set_position_strength(0.1);
  tools.set_orientation_strength(0.1);
  CHECK_FALSE(tools.has_warning());
  CHECK_FALSE(tools.is_oversmoothed());
  CHECK(tools.warning_message().empty());
  CHECK(tools.warned_frames().empty());

  // 2. Heavy filtering (cut-off flattened): triggers over-smoothing warning
  tools.set_position_strength(1.0);
  tools.set_orientation_strength(1.0);

  CHECK(tools.has_warning());
  CHECK(tools.is_oversmoothed());
  CHECK_FALSE(tools.warning_message().empty());
  CHECK(tools.warning_message().find("over-smoothing") != std::string::npos);
  CHECK_FALSE(tools.warned_frames().empty());
  CHECK(tools.is_frame_warned(tools.warned_frames().front()));
  CHECK(callback_fired);
  CHECK(callback_warned);
  CHECK_FALSE(callback_msg.empty());

  // 3. Custom absolute threshold: tightening threshold triggers warning even for light filter
  tools.set_position_strength(0.2);
  tools.set_orientation_strength(0.0);
  tools.set_deviation_budget(
      DeviationBudget{.position_fraction_of_extent = 1.0, .rotation_degrees = 45.0});
  // Initially under generous budget
  CHECK_FALSE(tools.has_warning());

  // Set tight absolute threshold smaller than current position deviation
  const double current_dev = tools.max_position_deviation();
  REQUIRE(current_dev > 0.0);
  tools.set_absolute_position_threshold(current_dev * 0.5);

  CHECK(tools.has_warning());
  CHECK(tools.warning_message().find("threshold") != std::string::npos);
  CHECK(tools.warning().position_threshold < current_dev);

  // Clearing absolute threshold returns to budget
  tools.set_absolute_position_threshold(std::nullopt);
  CHECK_FALSE(tools.has_warning());
}

TEST_CASE("path_tools: Edit-then-restore-consistency actions lower deviation", "[path_tools]") {
  Project project = make_test_solved_project(12, 50, 0.02);
  EditStack edit_stack;
  SelectionModel selection;
  PathTools tools(&project, &edit_stack, &selection);

  constexpr int kTestFrame = 4;
  const double untouched_error = tools.reprojection_error(kTestFrame);
  CHECK(untouched_error < 1.0);

  // 1. Edit position: move camera centre
  const auto orig_opt = tools.unfiltered_pose(kTestFrame);
  REQUIRE(orig_opt.has_value());
  Sophus::SE3d original_pose;
  if (orig_opt.has_value()) {
    original_pose = *orig_opt;
  }
  const Vec3 original_centre = original_pose.inverse().translation();
  const Vec3 moved_centre = original_centre + Vec3(0.2, -0.1, 0.05);

  REQUIRE(tools.edit_position(kTestFrame, moved_centre));
  const double error_after_edit = tools.reprojection_error(kTestFrame);
  CHECK(error_after_edit > 5.0 * untouched_error);  // Error spikes after hand edit

  // 2. Restore rotation consistency: solves orientation to minimise deviation
  REQUIRE(tools.restore_rotation(kTestFrame));
  const double error_after_restore = tools.reprojection_error(kTestFrame);

  // Consistency restoration reduces deviation below the post-edit spike
  CHECK(error_after_restore < error_after_edit);
  CHECK(error_after_restore < 0.7 * error_after_edit);

  const ConsistencyDeviationReadout readout = tools.consistency_readout(kTestFrame);
  CHECK(readout.frame == kTestFrame);
  CHECK(readout.restored_lower_than_edit);
  CHECK_THAT(readout.deviation_before_edit, WithinAbs(untouched_error, 1e-4));
  CHECK_THAT(readout.deviation_after_edit, WithinAbs(error_after_edit, 1e-4));
  CHECK_THAT(readout.deviation_after_restore, WithinAbs(error_after_restore, 1e-4));

  const std::string readout_str = tools.format_consistency_readout(kTestFrame);
  CHECK(readout_str.find("reduction") != std::string::npos);

  // 3. Edit rotation then restore position
  constexpr int kRotFrame = 6;
  const double initial_rot_error = tools.reprojection_error(kRotFrame);
  const auto orig_rot_opt = tools.unfiltered_pose(kRotFrame);
  REQUIRE(orig_rot_opt.has_value());
  Sophus::SO3d original_rot;
  if (orig_rot_opt.has_value()) {
    original_rot = orig_rot_opt->so3();
  }
  const Sophus::SO3d jittered_rot = original_rot * Sophus::SO3d::exp(Vec3(0.0, 0.03, 0.0));

  REQUIRE(tools.edit_rotation(kRotFrame, jittered_rot));
  const double rot_edit_error = tools.reprojection_error(kRotFrame);
  CHECK(rot_edit_error > initial_rot_error);

  REQUIRE(tools.restore_position(kRotFrame));
  const double rot_restored_error = tools.reprojection_error(kRotFrame);
  CHECK(rot_restored_error < rot_edit_error);

  // 4. Automatic restore_consistency chooses corresponding restoration
  REQUIRE(tools.edit_position(kTestFrame, original_centre + Vec3(-0.15, 0.1, 0.0)));
  const double dev_edit2 = tools.reprojection_error(kTestFrame);
  REQUIRE(tools.restore_consistency(kTestFrame));
  CHECK(tools.reprojection_error(kTestFrame) < dev_edit2);

  // 5. Selection-driven restoration
  selection.select_frame(kRotFrame);
  REQUIRE(tools.edit_rotation(kRotFrame, original_rot * Sophus::SO3d::exp(Vec3(0.02, 0.0, 0.0))));
  const double dev_sel_edit = tools.reprojection_error(kRotFrame);
  REQUIRE(tools.restore_selected_frames());
  CHECK(tools.reprojection_error(kRotFrame) < dev_sel_edit);
}

TEST_CASE("path_tools: Edit-then-restore actions are exactly reversible via undo/redo",
          "[path_tools]") {
  Project project = make_test_solved_project(10, 40, 0.02);
  EditStack edit_stack;
  PathTools tools(&project, &edit_stack);

  constexpr int kFrame = 3;
  const auto orig_p_opt = tools.unfiltered_pose(kFrame);
  REQUIRE(orig_p_opt.has_value());
  Sophus::SE3d orig_pose;
  if (orig_p_opt.has_value()) {
    orig_pose = *orig_p_opt;
  }
  const Vec3 orig_centre = orig_pose.inverse().translation();

  // Perform position edit
  REQUIRE(tools.edit_position(kFrame, orig_centre + Vec3(0.1, 0.0, 0.0)));
  const auto edit_p_opt = tools.unfiltered_pose(kFrame);
  REQUIRE(edit_p_opt.has_value());
  Sophus::SE3d edited_pose;
  if (edit_p_opt.has_value()) {
    edited_pose = *edit_p_opt;
  }

  // Perform rotation consistency restore
  REQUIRE(tools.restore_rotation(kFrame));
  const auto rest_p_opt = tools.unfiltered_pose(kFrame);
  REQUIRE(rest_p_opt.has_value());
  Sophus::SE3d restored_pose;
  if (rest_p_opt.has_value()) {
    restored_pose = *rest_p_opt;
  }

  CHECK(tools.can_undo());

  // 1. Undo restore
  REQUIRE(tools.undo());
  {
    const auto p = tools.unfiltered_pose(kFrame);
    REQUIRE(p.has_value());
    if (p.has_value()) {
      CHECK(p->matrix() == edited_pose.matrix());
    }
  }

  // 2. Undo edit
  REQUIRE(tools.undo());
  {
    const auto p = tools.unfiltered_pose(kFrame);
    REQUIRE(p.has_value());
    if (p.has_value()) {
      CHECK(p->matrix() == orig_pose.matrix());
    }
  }

  // 3. Redo edit
  REQUIRE(tools.redo());
  {
    const auto p = tools.unfiltered_pose(kFrame);
    REQUIRE(p.has_value());
    if (p.has_value()) {
      CHECK(p->matrix() == edited_pose.matrix());
    }
  }

  // 4. Redo restore
  REQUIRE(tools.redo());
  {
    const auto p = tools.unfiltered_pose(kFrame);
    REQUIRE(p.has_value());
    if (p.has_value()) {
      CHECK(p->matrix() == restored_pose.matrix());
    }
  }
  CHECK_FALSE(tools.can_redo());
}

TEST_CASE("path_tools: Stabilising points selection and management", "[path_tools]") {
  Project project = make_test_solved_project(10, 30, 0.05);
  SelectionModel selection;
  PathTools tools(&project, nullptr, &selection);

  // 1. Selection picks the requested number of points
  const auto points = tools.select_stabilising_points(5);
  REQUIRE(points.size() == 5);
  CHECK(tools.stabilising_point_count() == 5);

  for (int pid : points) {
    CHECK(tools.is_stabilising_point(pid));
  }

  // 2. Manual addition, removal, and clearing
  tools.remove_stabilising_point(points[0]);
  CHECK_FALSE(tools.is_stabilising_point(points[0]));
  CHECK(tools.stabilising_point_ids().size() == 4);

  tools.add_stabilising_point(points[0]);
  CHECK(tools.is_stabilising_point(points[0]));
  CHECK(tools.stabilising_point_ids().size() == 5);

  // 3. Detailed metadata readout
  const auto info_list = tools.stabilising_points_info();
  REQUIRE(info_list.size() == 5);
  for (const auto& info : info_list) {
    CHECK(info.track_id > 0);
    CHECK(info.observation_count >= 3);
    CHECK(info.reprojection_rms >= 0.0);
    CHECK(info.score > 0.0);
  }

  // 4. Syncing to SelectionModel
  tools.sync_stabilising_points_to_selection();
  const auto sel_track = selection.selected_track();
  REQUIRE(sel_track.has_value());
  if (sel_track.has_value()) {
    CHECK(*sel_track == tools.stabilising_point_ids().front());
  }

  tools.clear_stabilising_points();
  CHECK(tools.stabilising_point_ids().empty());
}

TEST_CASE("path_tools: Apply filter to project commits poses and is undoable", "[path_tools]") {
  Project project = make_test_solved_project(15, 30, 0.05);
  EditStack edit_stack;
  PathTools tools(&project, &edit_stack);

  tools.set_position_strength(0.5);
  tools.set_orientation_strength(0.5);

  const Sophus::SE3d orig_f0 = project.poses[0].camera_from_world;
  const auto filt_opt = tools.filtered_pose(0);
  REQUIRE(filt_opt.has_value());
  Sophus::SE3d filt_f0;
  if (filt_opt.has_value()) {
    filt_f0 = *filt_opt;
  }
  CHECK(orig_f0.matrix() != filt_f0.matrix());

  // Apply filter
  REQUIRE(tools.apply_filter_to_project());
  CHECK(project.poses[0].camera_from_world.matrix() == filt_f0.matrix());

  // Undo reverts to original poses
  REQUIRE(tools.undo());
  CHECK(project.poses[0].camera_from_world.matrix() == orig_f0.matrix());

  // Redo re-applies filtered poses
  REQUIRE(tools.redo());
  CHECK(project.poses[0].camera_from_world.matrix() == filt_f0.matrix());
}
