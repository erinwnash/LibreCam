// Shared selection and command stack of chunk S08 08I.

#include "model/undo.hpp"

#include <catch2/catch_test_macros.hpp>

#include "model/selection.hpp"
#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

constexpr int kBudgetBytes = 160;

// Fresh project carrying the solver's frames and points, the way the editor receives it.
Project solved_project() {
  SceneSpec spec;
  spec.frames = 12;
  spec.points = 40;
  spec.noise_px = 0.1;
  const Scene scene = make_scene(spec);
  Project p = scene.project;
  for (const auto& [frame, pose] : scene.truth.poses) {
    p.poses.push_back(FramePose{frame, pose});
  }
  for (const auto& [id, point] : scene.truth.points) {
    p.points.push_back(PointEntry{id, point});
  }
  return p;
}

Sophus::SE3d shifted(const Sophus::SE3d& original, double dx, double dy, double dz) {
  return original * Sophus::SE3d(Sophus::SO3d(), Vec3(dx, dy, dz));
}

Sophus::SE3d pose_of(const Project& project, int frame) {
  for (const FramePose& entry : project.poses) {
    if (entry.frame == frame) {
      return entry.camera_from_world;
    }
  }
  return Sophus::SE3d();
}

Vec3 point_of(const Project& project, int id) {
  for (const PointEntry& entry : project.points) {
    if (entry.track_id == id) {
      return entry.position;
    }
  }
  return Vec3::Zero();
}

}  // namespace

TEST_CASE("undo: a stack with nothing in it refuses both branches", "[undo]") {
  EditStack stack;
  Project project = solved_project();

  CHECK_FALSE(stack.can_undo());
  CHECK_FALSE(stack.can_redo());
  CHECK(stack.length() == 0);
  CHECK(stack.head_of_history() == nullptr);

  REQUIRE_FALSE(stack.undo(project));
  REQUIRE_FALSE(stack.redo(project));
  CHECK_FALSE(stack.can_undo());
  CHECK_FALSE(stack.can_redo());
}

TEST_CASE("undo: one recorded change appears on record and vanishes on undo", "[undo]") {
  EditStack stack;
  Project project = solved_project();
  const int frame = 4;
  const Sophus::SE3d baseline = pose_of(project, frame);
  const Sophus::SE3d moved = shifted(baseline, 0.25, -0.15, 0.5);

  auto command = make_frame_pose_command(project, frame, moved);
  stack.record(project, std::move(command));

  CHECK(stack.can_undo());
  CHECK(pose_of(project, frame).matrix() == moved.matrix());

  REQUIRE(stack.undo(project));
  CHECK(stack.can_redo());
  CHECK(pose_of(project, frame).matrix() == baseline.matrix());

  REQUIRE(stack.redo(project));
  CHECK(stack.length() == 1);
  CHECK(pose_of(project, frame).matrix() == moved.matrix());
  REQUIRE_FALSE(stack.redo(project));
}

TEST_CASE("undo: recording a new edit wipes the redo branch", "[undo]") {
  EditStack stack;
  Project project = solved_project();

  auto first = make_frame_pose_command(project, 0, shifted(pose_of(project, 0), 1.0, 0.0, 0.0));
  stack.record(project, std::move(first));
  REQUIRE(stack.undo(project));

  auto second = make_frame_pose_command(project, 7, shifted(pose_of(project, 7), 1.0, 0.0, 0.0));
  CHECK(stack.can_redo());  // The undone edit is waiting to be redone...
  stack.record(project, std::move(second));
  CHECK_FALSE(stack.can_redo());  // ...until a new edit lands.
}

TEST_CASE("undo: a hundred edits stay fully revocable under the default budget", "[undo][memory]") {
  EditStack generous;
  Project project = solved_project();
  const int frame = 6;

  for (int i = 1; i <= 100; ++i) {
    const auto next = shifted(pose_of(project, frame), double(i) * 1e-4, 0.0, 0.0);
    auto command = make_frame_pose_command(project, frame, next);
    generous.record(project, std::move(command));
  }

  CHECK(generous.length() == 100);
  int undone = 0;
  while (generous.can_undo()) {
    REQUIRE(generous.undo(project));
    ++undone;
  }
  CHECK(undone == 100);
  CHECK_FALSE(generous.can_undo());
  for (int i = 0; i < 100; ++i) {
    REQUIRE(generous.redo(project));
  }
  CHECK_FALSE(generous.can_redo());
}

TEST_CASE("undo: drag edits on the same item fold down to one command", "[undo][merge]") {
  EditStack stack;
  Project project = solved_project();
  const int frame = 4;
  const Sophus::SE3d start = pose_of(project, frame);

  constexpr int kMoves = 64;
  stack.begin_drag();
  for (int i = 1; i <= kMoves; ++i) {
    const auto candidate = shifted(start, double(i) * 0.005, 0.0, 0.0);
    auto command = make_frame_pose_command(project, frame, candidate);
    stack.record(project, std::move(command));
  }
  stack.end_drag();

  // All the tiny moves of the dragged keyframe collapsed into a single history entry.
  CHECK(stack.length() == 1);
  CHECK(stack.head_of_history()->target() == frame);
  CHECK(pose_of(project, frame).matrix() == shifted(start, kMoves * 0.005, 0.0, 0.0).matrix());

  // Undoing restores the exact state before the first nudge of the drag.
  REQUIRE(stack.undo(project));
  CHECK(pose_of(project, frame).matrix() == start.matrix());
  CHECK(stack.can_redo());
  CHECK(stack.redo_length() == 1);
}

TEST_CASE("undo: edits outside a drag session never fold", "[undo][merge]") {
  EditStack stack;
  Project project = solved_project();
  const Sophus::SE3d start = pose_of(project, 4);
  for (int i = 1; i <= 5; ++i) {
    stack.record(project, make_frame_pose_command(project, 4, shifted(start, i * 0.005, 0.0, 0.0)));
  }
  CHECK(stack.length() == 5);
  // A new drag after a finished one does not fold into the earlier steps either.
  stack.begin_drag();
  stack.record(project, make_frame_pose_command(project, 4, shifted(start, 0.1, 0.0, 0.0)));
  stack.record(project, make_frame_pose_command(project, 4, shifted(start, 0.11, 0.0, 0.0)));
  stack.end_drag();
  CHECK(stack.length() == 6);
}

TEST_CASE("undo: items with different keys never collapse into each other", "[undo][merge]") {
  EditStack stack;
  Project project = solved_project();
  stack.begin_drag();  // Even inside one drag, different items stay separate steps.
  for (const int frame : {0, 1, 7}) {
    auto command =
        make_frame_pose_command(project, frame, shifted(pose_of(project, frame), 0.1, 0.0, 0.0));
    stack.record(project, std::move(command));
  }
  stack.end_drag();
  CHECK(stack.length() == 3);
  for (int i = 0; i < 2; ++i) {
    REQUIRE(stack.undo(project));
  }
  CHECK(stack.length() == 1);
  CHECK(stack.redo_length() == 2);
}

TEST_CASE("undo: a point move keeps its own undo identity", "[undo]") {
  EditStack stack;
  Project project = solved_project();
  const int id = 13;
  const Vec3 before = point_of(project, id);
  auto command = make_point_move_command(project, id, before + Vec3(0.5, -0.5, 0.0));
  stack.record(project, std::move(command));

  CHECK(point_of(project, id) == before + Vec3(0.5, -0.5, 0.0));

  REQUIRE(stack.undo(project));
  CHECK(point_of(project, id) == before);
}

TEST_CASE("undo: the byte budget trims the oldest entries and keeps an undoable tail",
          "[undo][memory]") {
  EditStack tight(kBudgetBytes);
  Project project = solved_project();

  std::size_t attempted = 0;
  for (int id = 0; id < 60; ++id) {
    auto command = make_point_move_command(project, id + 5000, Vec3(double(id), 0.0, 0.0));
    attempted += 1;
    tight.record(project, std::move(command));
  }

  CHECK(attempted > tight.length());
  CHECK(tight.used_bytes() <= kBudgetBytes + 128);
  CHECK(tight.can_undo());
  while (tight.can_undo()) {
    (void)tight.undo(project);
  }
  CHECK(!tight.can_undo());
}

TEST_CASE("selection: every panel reads and writes through the same pick", "[undo][selection]") {
  SelectionModel selection;
  CHECK_FALSE(selection.has_selection());
  CHECK_FALSE(selection.selected_frame().has_value());
  CHECK_FALSE(selection.selected_track().has_value());
  CHECK_FALSE(selection.selected_point().has_value());

  selection.select_frame(21);
  CHECK(selection.selected_frame() == 21);
  CHECK_FALSE(selection.selected_track().has_value());

  selection.select_track(8);
  CHECK(selection.selected_track() == 8);
  CHECK_FALSE(selection.selected_frame().has_value());

  selection.select_point(14);
  CHECK(selection.selected_point() == 14);

  selection.clear();
  CHECK_FALSE(selection.has_selection());

  int notifications = 0;
  selection.observe([&notifications] { ++notifications; });
  selection.select_frame(1);   // Changed -> notifies
  selection.select_frame(1);   // Identical -> stays quiet
  selection.select_track(99);  // Switched kind -> notifies
  selection.clear();           // Cleared -> notifies
  CHECK(notifications == 3);
}
