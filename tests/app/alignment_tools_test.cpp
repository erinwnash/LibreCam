#include "view3d/alignment_tools.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <memory>
#include <numbers>
#include <vector>

#include "librecam/alignment.hpp"
#include "librecam/geometry.hpp"
#include "librecam/metrics.hpp"
#include "librecam/project.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"
#include "support/synth_scene.hpp"
#include "view3d/view3d.hpp"
#include "viewer/overlay.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

Project solved_planar_project() {
  synth::SceneSpec spec;
  spec.frames = 8;
  spec.points = 30;
  spec.planar = true;
  spec.noise_px = 0.0;
  const synth::Scene scene = synth::make_scene(spec);
  Project p = scene.project;
  for (const auto& [frame, pose] : scene.truth.poses) {
    p.poses.push_back(FramePose{.frame = frame, .camera_from_world = pose});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{.track_id = id, .position = x});
  }
  return p;
}

Vec3 get_point(const Project& p, int id) {
  for (const PointEntry& e : p.points) {
    if (e.track_id == id) {
      return e.position;
    }
  }
  return Vec3::Constant(std::nan(""));
}

}  // namespace

TEST_CASE("alignment_tools: ground plane, origin, x-axis, and scale specification",
          "[alignment_tools]") {
  Project project = solved_planar_project();
  EditStack edit_stack;
  AlignmentTools tools(project, &edit_stack);

  SECTION("Spec setters and getters") {
    tools.set_ground_tracks({1, 2, 3, 4, 5});
    CHECK(tools.spec().ground_tracks.size() == 5);
    tools.add_ground_track(6);
    CHECK(tools.spec().ground_tracks.size() == 6);
    tools.remove_ground_track(1);
    CHECK(tools.spec().ground_tracks.size() == 5);

    tools.set_origin_track(3);
    const auto origin_opt = tools.spec().origin_track;
    REQUIRE(origin_opt.has_value());
    if (origin_opt) {
      CHECK(*origin_opt == 3);
    }

    tools.set_x_axis_tracks(3, 7);
    const auto axis_opt = tools.spec().x_axis_tracks;
    REQUIRE(axis_opt.has_value());
    if (axis_opt) {
      CHECK(axis_opt->first == 3);
      CHECK(axis_opt->second == 7);
    }

    tools.set_scale(3, 7, 2.5);
    const auto scale_opt = tools.spec().scale;
    REQUIRE(scale_opt.has_value());
    if (scale_opt) {
      CHECK(scale_opt->track_a == 3);
      CHECK(scale_opt->track_b == 7);
      CHECK_THAT(scale_opt->distance, WithinAbs(2.5, 1e-9));
    }

    CHECK(tools.can_align());
    const auto sim = tools.compute_alignment();
    REQUIRE(sim.ok());
    CHECK(sim.value().scale > 0.0);

    tools.clear_spec();
    CHECK(tools.spec().ground_tracks.empty());
    CHECK_FALSE(tools.spec().origin_track.has_value());
    CHECK_FALSE(tools.spec().x_axis_tracks.has_value());
    CHECK_FALSE(tools.spec().scale.has_value());
    CHECK_FALSE(tools.can_align());
  }

  SECTION("Selection model integration") {
    SelectionModel sel;
    tools.set_selection_model(&sel);

    sel.select_track(4);
    CHECK(tools.set_origin_from_selection());
    const auto sel_origin = tools.spec().origin_track;
    REQUIRE(sel_origin.has_value());
    if (sel_origin) {
      CHECK(*sel_origin == 4);
    }

    View3D view3d(&project, &sel);
    tools.set_view_3d(&view3d);
    view3d.select_point(1);
    view3d.select_point(2, true);
    view3d.select_point(3, true);
    view3d.select_point(4, true);

    CHECK(tools.set_ground_from_selection());
    CHECK(tools.spec().ground_tracks.size() == 4);

    view3d.clear_selection();
    view3d.select_point(3);
    view3d.select_point(5, true);
    CHECK(tools.set_x_axis_from_selection());
    const auto sel_axis = tools.spec().x_axis_tracks;
    REQUIRE(sel_axis.has_value());
    if (sel_axis) {
      CHECK(sel_axis->first == 3);
      CHECK(sel_axis->second == 5);
    }

    CHECK(tools.set_scale_from_selection(4.0));
    const auto sel_scale = tools.spec().scale;
    REQUIRE(sel_scale.has_value());
    if (sel_scale) {
      CHECK_THAT(sel_scale->distance, WithinAbs(4.0, 1e-9));
    }
  }

  SECTION("Validation rejects degenerate specs") {
    tools.set_ground_tracks({1, 2});  // Fewer than 3
    CHECK_FALSE(tools.can_align());

    tools.set_ground_tracks({1, 2, 9999});  // Non-existent track
    CHECK_FALSE(tools.can_align());

    tools.set_ground_tracks({1, 2, 3});
    tools.set_scale(3, 3, 1.0);  // Same points
    CHECK_FALSE(tools.can_align());

    tools.set_scale(3, 7, -1.0);  // Negative distance
    CHECK_FALSE(tools.can_align());
  }

  SECTION("Preview enabled and similarity") {
    tools.set_ground_tracks({1, 2, 3, 4, 5});
    tools.set_origin_track(3);
    tools.set_preview_enabled(true);
    CHECK(tools.is_preview_enabled());
    const auto prev = tools.preview_similarity();
    REQUIRE(prev.has_value());

    tools.set_preview_enabled(false);
    CHECK_FALSE(tools.is_preview_enabled());
    CHECK_FALSE(tools.preview_similarity().has_value());
  }
}

TEST_CASE("alignment_tools: apply alignment is undoable and redoable with live feedback",
          "[alignment_tools]") {
  Project project = solved_planar_project();
  EditStack edit_stack;
  View3D view3d(&project);
  AlignmentTools tools(project, &edit_stack, &view3d);

  for (int id = 1; id <= 10; ++id) {
    tools.add_ground_track(id);
  }
  tools.set_origin_track(3);
  tools.set_x_axis_tracks(3, 7);
  tools.set_scale(3, 7, 2.5);

  const double before_rms = reprojection_rms(project).value();
  const Vec3 orig_pt3 = get_point(project, 3);
  const Vec3 orig_pt7 = get_point(project, 7);

  bool notified = false;
  tools.add_observer([&]() { notified = true; });

  // Apply alignment
  const Status st = tools.apply_alignment();
  REQUIRE(st.ok());
  CHECK(notified);
  CHECK(tools.is_aligned());
  CHECK(tools.history().size() == 1);

  // Requirement 2: Reprojection error is preserved
  const double after_rms = reprojection_rms(project).value();
  CHECK_THAT(after_rms, WithinAbs(before_rms, 1e-8));

  // Origin is at (0, 0, 0)
  CHECK_THAT(get_point(project, 3).norm(), WithinAbs(0.0, 1e-8));

  // Scale is 2.5 and along +X
  const Vec3 along = get_point(project, 7) - get_point(project, 3);
  CHECK_THAT(along.norm(), WithinAbs(2.5, 1e-8));
  CHECK_THAT(along.x(), WithinAbs(2.5, 1e-8));
  CHECK_THAT(along.y(), WithinAbs(0.0, 1e-8));
  CHECK_THAT(along.z(), WithinAbs(0.0, 1e-8));

  // Ground plane points lie on z = 0 (Z is up)
  for (int id = 1; id <= 10; ++id) {
    CHECK_THAT(get_point(project, id).z(), WithinAbs(0.0, 1e-8));
  }

  // Requirement 1: Undoable!
  REQUIRE(edit_stack.can_undo());
  CHECK(edit_stack.undo(project));
  CHECK_FALSE(tools.is_aligned());
  CHECK_THAT((get_point(project, 3) - orig_pt3).norm(), WithinAbs(0.0, 1e-8));
  CHECK_THAT((get_point(project, 7) - orig_pt7).norm(), WithinAbs(0.0, 1e-8));

  // Redoable!
  REQUIRE(edit_stack.can_redo());
  CHECK(edit_stack.redo(project));
  CHECK(tools.is_aligned());
  CHECK_THAT(get_point(project, 3).norm(), WithinAbs(0.0, 1e-8));
  CHECK_THAT((get_point(project, 7) - get_point(project, 3)).norm(), WithinAbs(2.5, 1e-8));

  // Reset alignment
  const Status reset_st = tools.reset_alignment();
  REQUIRE(reset_st.ok());
  CHECK_FALSE(tools.is_aligned());
  CHECK_THAT((get_point(project, 3) - orig_pt3).norm(), WithinAbs(0.0, 1e-8));
}

TEST_CASE("alignment_tools: survey point entry, weights, and procrustes survey alignment",
          "[alignment_tools]") {
  Project project = solved_planar_project();
  EditStack edit_stack;
  AlignmentTools tools(project, &edit_stack);

  SECTION("Survey point entry, sigma, weight conversions") {
    REQUIRE(tools.survey_points().empty());

    // Add survey point with sigma
    Status st = tools.add_survey_point(3, Vec3(0.0, 0.0, 0.0), 0.02, "BenchMark_A");
    REQUIRE(st.ok());
    REQUIRE(tools.survey_points().size() == 1);
    const auto* sp3 = tools.find_survey_point(3);
    REQUIRE(sp3 != nullptr);
    CHECK(sp3->track_id == 3);
    CHECK_THAT(sp3->position.norm(), WithinAbs(0.0, 1e-9));
    CHECK_THAT(sp3->sigma, WithinAbs(0.02, 1e-9));
    CHECK_THAT(sp3->weight(), WithinAbs(50.0, 1e-6));  // w = 1 / sigma
    CHECK(sp3->label == "BenchMark_A");

    // Add survey point with weight
    st = tools.add_survey_point_with_weight(7, Vec3(5.0, 0.0, 0.0), 100.0, "BenchMark_B");
    REQUIRE(st.ok());
    const auto* sp7 = tools.find_survey_point(7);
    REQUIRE(sp7 != nullptr);
    CHECK_THAT(sp7->sigma, WithinAbs(0.01, 1e-9));  // sigma = 1 / weight
    CHECK_THAT(sp7->weight(), WithinAbs(100.0, 1e-6));

    // Update position and weight
    st = tools.update_survey_point_position(7, Vec3(6.0, 0.0, 0.0));
    REQUIRE(st.ok());
    CHECK_THAT(tools.find_survey_point(7)->position.x(), WithinAbs(6.0, 1e-9));

    st = tools.update_survey_point_weight(7, 200.0);
    REQUIRE(st.ok());
    CHECK_THAT(tools.find_survey_point(7)->weight(), WithinAbs(200.0, 1e-6));
    CHECK_THAT(tools.find_survey_point(7)->sigma, WithinAbs(0.005, 1e-9));

    // Remove survey point
    st = tools.remove_survey_point(3);
    REQUIRE(st.ok());
    CHECK(tools.survey_points().size() == 1);
    CHECK(tools.find_survey_point(3) == nullptr);

    // Add initialized from track
    st = tools.add_survey_point_from_track(1, 0.05);
    REQUIRE(st.ok());
    const auto* sp1 = tools.find_survey_point(1);
    REQUIRE(sp1 != nullptr);
    CHECK_THAT((sp1->position - get_point(project, 1)).norm(), WithinAbs(0.0, 1e-9));
  }

  SECTION("Survey points survive project serialization") {
    tools.add_survey_point(1, Vec3(1.0, 2.0, 3.0), 0.01, "S1");
    tools.add_survey_point(2, Vec3(4.0, 5.0, 6.0), 0.02, "S2");

    const std::string serialized = serialize_project(project);
    const auto loaded = parse_project(serialized);
    REQUIRE(loaded.ok());

    Project loaded_proj = loaded.value();
    AlignmentTools loaded_tools(loaded_proj);
    REQUIRE(loaded_tools.survey_points().size() == 2);
    const auto* s1 = loaded_tools.find_survey_point(1);
    REQUIRE(s1 != nullptr);
    CHECK_THAT((s1->position - Vec3(1.0, 2.0, 3.0)).norm(), WithinAbs(0.0, 1e-9));
    CHECK_THAT(s1->sigma, WithinAbs(0.01, 1e-9));
    CHECK(s1->label == "S1");
  }

  SECTION("Undo and redo of survey point mutations") {
    tools.add_survey_point(1, Vec3(1, 0, 0), 0.01);
    CHECK(tools.survey_points().size() == 1);

    tools.add_survey_point(2, Vec3(2, 0, 0), 0.01);
    CHECK(tools.survey_points().size() == 2);

    REQUIRE(edit_stack.can_undo());
    edit_stack.undo(project);
    CHECK(tools.survey_points().size() == 1);

    edit_stack.undo(project);
    CHECK(tools.survey_points().empty());

    REQUIRE(edit_stack.can_redo());
    edit_stack.redo(project);
    CHECK(tools.survey_points().size() == 1);

    edit_stack.redo(project);
    CHECK(tools.survey_points().size() == 2);
  }

  SECTION("Procrustes / Horn alignment from survey points") {
    // Generate synthetic target world: scale 2.0, 90 deg rotation around Y, translation (10, 0, 5)
    const double true_scale = 2.0;
    const Eigen::Matrix3d true_rot =
        Eigen::AngleAxisd(std::numbers::pi / 2.0, Vec3::UnitY()).toRotationMatrix();
    const Vec3 true_trans(10.0, 0.0, 5.0);

    for (int id = 1; id <= 6; ++id) {
      const Vec3 solved_x = get_point(project, id);
      const Vec3 surveyed_pos = true_scale * (true_rot * solved_x) + true_trans;
      tools.add_survey_point(id, surveyed_pos, 0.005);
    }

    const auto sim_res = tools.compute_alignment_from_survey();
    REQUIRE(sim_res.ok());
    const Similarity s = sim_res.value();
    CHECK_THAT(s.scale, WithinAbs(true_scale, 1e-7));
    CHECK_THAT((s.rotation - true_rot).norm(), WithinAbs(0.0, 1e-7));
    CHECK_THAT((s.translation - true_trans).norm(), WithinAbs(0.0, 1e-7));

    // Apply alignment from survey
    const Status apply_st = tools.apply_alignment_from_survey();
    REQUIRE(apply_st.ok());
    CHECK(tools.is_aligned());

    for (int id = 1; id <= 6; ++id) {
      const auto* sp = tools.find_survey_point(id);
      REQUIRE(sp != nullptr);
      CHECK_THAT((get_point(project, id) - sp->position).norm(), WithinAbs(0.0, 1e-7));
    }

    // Undo survey alignment
    REQUIRE(edit_stack.can_undo());
    edit_stack.undo(project);
    CHECK_FALSE(tools.is_aligned());
  }
}

TEST_CASE("alignment_tools: dummy placement, presets, updates, and persistence",
          "[alignment_tools]") {
  Project project = solved_planar_project();
  EditStack edit_stack;
  View3D view3d(&project);
  AlignmentTools tools(project, &edit_stack, &view3d);

  SECTION("Dummy creation, placement, and modification") {
    REQUIRE(tools.dummies().empty());

    // Place locator at origin
    Status st = tools.place_dummy("marker1", "locator", Vec3(0, 0, 0));
    REQUIRE(st.ok());
    REQUIRE(tools.dummies().size() == 1);
    const Dummy* d1 = tools.find_dummy("marker1");
    REQUIRE(d1 != nullptr);
    CHECK(d1->kind == "locator");
    CHECK_THAT(d1->world_from_dummy.translation().norm(), WithinAbs(0.0, 1e-9));

    // Place plane on ground
    st = tools.place_dummy_on_ground("floor", "plane", 2.0, 3.0, Vec3(4.0, 0.0, 4.0));
    REQUIRE(st.ok());
    const Dummy* d2 = tools.find_dummy("floor");
    REQUIRE(d2 != nullptr);
    CHECK(d2->kind == "plane");
    CHECK_THAT(d2->world_from_dummy.translation().x(), WithinAbs(2.0, 1e-9));
    CHECK_THAT(d2->world_from_dummy.translation().y(), WithinAbs(0.0, 1e-9));
    CHECK_THAT(d2->world_from_dummy.translation().z(), WithinAbs(3.0, 1e-9));

    // Place box at track position
    st = tools.place_dummy_at_track("target_box", "box", 3, Vec3(1.0, 1.0, 1.0));
    REQUIRE(st.ok());
    const Dummy* d3 = tools.find_dummy("target_box");
    REQUIRE(d3 != nullptr);
    CHECK(d3->kind == "box");
    CHECK_THAT((d3->world_from_dummy.translation() - get_point(project, 3)).norm(),
               WithinAbs(0.0, 1e-9));

    // Update pose and size
    Sophus::SE3d new_pose(Sophus::SO3d(), Vec3(10, 0, 10));
    st = tools.update_dummy_pose("marker1", new_pose);
    REQUIRE(st.ok());
    CHECK_THAT(
        (tools.find_dummy("marker1")->world_from_dummy.translation() - Vec3(10, 0, 10)).norm(),
        WithinAbs(0.0, 1e-9));

    st = tools.update_dummy_size("floor", Vec3(8, 0, 8));
    REQUIRE(st.ok());
    CHECK_THAT(tools.find_dummy("floor")->size.x(), WithinAbs(8.0, 1e-9));

    // Live sync to View3D
    CHECK(view3d.dummies().size() == 3);
    CHECK(view3d.find_dummy("floor") != nullptr);

    // Remove dummy
    st = tools.remove_dummy("marker1");
    REQUIRE(st.ok());
    CHECK(tools.dummies().size() == 2);
    CHECK(tools.find_dummy("marker1") == nullptr);
  }

  SECTION("Dummies survive project serialization") {
    tools.place_dummy("loc", "locator", Vec3(1, 2, 3));
    tools.place_dummy_on_ground("stage", "plane", 0, 0, Vec3(10, 0, 10));

    const std::string serialized = serialize_project(project);
    const auto loaded = parse_project(serialized);
    REQUIRE(loaded.ok());

    const auto loaded_dummies = dummies_of(loaded.value());
    REQUIRE(loaded_dummies.size() == 2);
    CHECK(loaded_dummies[0].name == "loc");
    CHECK(loaded_dummies[1].name == "stage");
  }

  SECTION("Undo and redo of dummy placement") {
    tools.place_dummy("d1", "locator", Vec3(0, 0, 0));
    CHECK(tools.dummies().size() == 1);

    tools.place_dummy("d2", "locator", Vec3(1, 0, 0));
    CHECK(tools.dummies().size() == 2);

    REQUIRE(edit_stack.can_undo());
    edit_stack.undo(project);
    CHECK(tools.dummies().size() == 1);
    CHECK(tools.find_dummy("d2") == nullptr);

    edit_stack.undo(project);
    CHECK(tools.dummies().empty());

    REQUIRE(edit_stack.can_redo());
    edit_stack.redo(project);
    CHECK(tools.dummies().size() == 1);
    CHECK(tools.find_dummy("d1") != nullptr);
  }
}

TEST_CASE("alignment_tools: live feedback in 3D viewport and 2D viewer overlays",
          "[alignment_tools]") {
  Project project = solved_planar_project();
  View3D view3d(&project);
  LibreCam::OverlayRegistry registry;
  AlignmentTools tools(project, nullptr, &view3d, &registry);

  tools.set_ground_tracks({1, 2, 3, 4, 5});
  tools.set_origin_track(3);
  tools.set_x_axis_tracks(3, 7);
  tools.set_scale(3, 7, 2.5);
  tools.add_survey_point(3, Vec3(0, 0, 0), 0.01, "S3");

  SECTION("3D Live line generation") {
    tools.place_dummy("test_loc", "locator", Vec3(1, 0, 1));
    const auto preview_lines = tools.generate_preview_3d_lines();
    CHECK_FALSE(preview_lines.empty());

    const auto survey_lines = tools.generate_survey_3d_lines();
    CHECK_FALSE(survey_lines.empty());

    const auto all_lines = tools.generate_all_3d_lines();
    CHECK(all_lines.size() == preview_lines.size() + survey_lines.size());
  }

  SECTION("2D Horizon line calculation") {
    Project tilted_proj = project;
    const double pitch = 15.0 * std::numbers::pi / 180.0;
    const Eigen::Matrix3d r = (Eigen::AngleAxisd(pitch, Vec3::UnitX())).toRotationMatrix();
    tilted_proj.poses.push_back(FramePose{
        .frame = 100,
        .camera_from_world = Sophus::SE3d(Sophus::SO3d(r), Vec3(0.0, -1.5, 0.0)),
    });
    AlignmentTools tilted_tools(tilted_proj);
    double y = 0.0;
    double roll = 0.0;
    const bool ok = tilted_tools.compute_horizon_parameters(100, y, roll);
    REQUIRE(ok);
    CHECK(std::isfinite(y));
    CHECK(std::isfinite(roll));
  }

  SECTION("2D Overlay drawing and hit testing") {
    tools.place_dummy_at_track("test_loc", "locator", 3);
    tools.register_with_overlay_registry(registry);
    REQUIRE(registry.size() >= 2);
    CHECK(registry.find("alignment") != nullptr);
    CHECK(registry.find("survey") != nullptr);

    const int test_frame = project.poses.front().frame;
    LibreCam::OverlayContext ctx{
        .imageWidth = 1920,
        .imageHeight = 1080,
        .frame = test_frame,
        .zoom = 1.0,
    };
    std::vector<LibreCam::DrawCommand> cmds = registry.drawAll(ctx);
    CHECK_FALSE(cmds.empty());

    const auto* dummy = tools.find_dummy("test_loc");
    REQUIRE(dummy != nullptr);
    const auto uv =
        ::librecam::project(Pose{.camera_from_world = project.poses.front().camera_from_world},
                            Intrinsics{.fx = project.camera.fx,
                                       .fy = project.camera.fy,
                                       .cx = project.camera.cx,
                                       .cy = project.camera.cy},
                            dummy->world_from_dummy.translation());
    REQUIRE(uv.has_value());
    if (uv) {
      const auto hit = registry.hitTestAll(LibreCam::Point2{.x = uv->x(), .y = uv->y()}, 15.0, ctx);
      REQUIRE(hit.has_value());
      if (hit) {
        CHECK(hit->overlayId == "alignment");
        CHECK(hit->itemId == "test_loc");
      }

      // Drag dummy center handle in 2D viewer
      LibreCam::Overlay* alignment_overlay = registry.find("alignment");
      REQUIRE(alignment_overlay != nullptr);
      const auto handles = alignment_overlay->handlesOf("test_loc");
      REQUIRE_FALSE(handles.empty());
      CHECK(handles[0].id == "center");

      const bool drag_ok = alignment_overlay->dragHandle(
          "test_loc", "center", LibreCam::Point2{.x = uv->x() + 20.0, .y = uv->y() + 20.0});
      CHECK(drag_ok);
    }
  }

  SECTION("Panel descriptor") {
    const auto desc = AlignmentTools::descriptor();
    CHECK(desc.id == "alignment");
    CHECK_FALSE(desc.name.empty());
  }
}
