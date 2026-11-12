// Path editing with consistency restoration (chunk 07M).

#include "librecam/path_edit.hpp"

#include <catch2/catch_test_macros.hpp>

#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

Project solved_project() {
  SceneSpec spec;
  spec.frames = 10;
  spec.points = 50;
  spec.noise_px = 0.1;
  const Scene scene = make_scene(spec);
  Project p = scene.project;
  for (const auto& [frame, pose] : scene.truth.poses) {
    p.poses.push_back(FramePose{frame, pose});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{id, x});
  }
  return p;
}

}  // namespace

TEST_CASE("path_edit: restoring rotation after a position edit lowers the deviation",
          "[path_edit]") {
  PathEditor editor(solved_project());
  const double untouched = editor.deviation(4);
  CHECK(untouched < 0.3);
  const Vec3 centre = editor.pose(4).value_or(Sophus::SE3d()).inverse().translation();
  REQUIRE(editor.edit_position(4, centre + Vec3(0.15, -0.05, 0.0)));
  const double after_edit = editor.deviation(4);
  CHECK(after_edit > 10.0 * untouched);  // The tracks no longer agree with the pose.
  REQUIRE(editor.restore_rotation(4));
  const double restored = editor.deviation(4);
  CHECK(restored < after_edit);  // Rotation absorbs part of the move.
  CHECK(restored < 0.6 * after_edit);
}

TEST_CASE("path_edit: restoring position after a rotation edit lowers the deviation",
          "[path_edit]") {
  PathEditor editor(solved_project());
  const Sophus::SO3d original = editor.pose(5).value_or(Sophus::SE3d()).so3();
  REQUIRE(editor.edit_rotation(5, original * Sophus::SO3d::exp(Vec3(0.0, 0.01, 0.0))));
  const double after_edit = editor.deviation(5);
  CHECK(after_edit > 5.0);
  REQUIRE(editor.restore_position(5));
  CHECK(editor.deviation(5) < 0.6 * after_edit);
}

TEST_CASE("path_edit: every edit and restore is reversible exactly", "[path_edit]") {
  PathEditor editor(solved_project());
  const Sophus::SE3d original = editor.pose(3).value_or(Sophus::SE3d());
  CHECK_FALSE(editor.can_undo());
  REQUIRE(editor.edit_position(3, original.inverse().translation() + Vec3(0.1, 0.0, 0.0)));
  const Sophus::SE3d edited = editor.pose(3).value_or(Sophus::SE3d());
  REQUIRE(editor.restore_rotation(3));
  const Sophus::SE3d restored = editor.pose(3).value_or(Sophus::SE3d());
  CHECK(editor.can_undo());

  REQUIRE(editor.undo());  // Back before the restore.
  CHECK(editor.pose(3).value_or(Sophus::SE3d()).matrix() == edited.matrix());
  REQUIRE(editor.undo());  // Back before the edit.
  CHECK(editor.pose(3).value_or(Sophus::SE3d()).matrix() == original.matrix());
  CHECK_FALSE(editor.undo());

  REQUIRE(editor.redo());
  REQUIRE(editor.redo());
  CHECK(editor.pose(3).value_or(Sophus::SE3d()).matrix() == restored.matrix());
  CHECK_FALSE(editor.can_redo());

  // A new edit after an undo discards the redo history.
  REQUIRE(editor.undo());
  REQUIRE(editor.edit_position(3, original.inverse().translation()));
  CHECK_FALSE(editor.can_redo());
  // The project written back carries the current poses.
  const Project out = editor.project();
  for (const FramePose& p : out.poses) {
    CHECK(p.camera_from_world.matrix() == editor.pose(p.frame).value_or(Sophus::SE3d()).matrix());
  }
}

TEST_CASE("path_edit: unknown frames and frames without points are refused", "[path_edit]") {
  PathEditor editor(solved_project());
  CHECK_FALSE(editor.edit_position(999, Vec3::Zero()));
  CHECK_FALSE(editor.restore_rotation(999));
  CHECK(editor.deviation(999) == 0.0);
  CHECK_FALSE(editor.pose(999).has_value());
}
