#include "tracking/tracker_tool.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>

#include "model/selection.hpp"
#include "model/undo.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;

namespace {

Project make_empty_project() {
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  return p;
}

Vec2 position_at(const Tracker& t, int frame) {
  const auto s = t.sample(frame);
  return s.value_or(TrackerSample{}).position;
}

TrackerState state_at(const Tracker& t, int frame) {
  const auto s = t.sample(frame);
  return s.value_or(TrackerSample{}).state;
}

LibreCam::Hit hit_at(const TrackerTool& tool, const LibreCam::Point2& pos, double tol = 6.0) {
  return tool.hit_test(pos, tol).value_or(LibreCam::Hit{});
}

}  // namespace

TEST_CASE("tracker_tool: click to create a tracker sets start key, records undo, and selects",
          "[tracker_tool][create]") {
  Project project = make_empty_project();
  EditStack stack;
  SelectionModel selection;
  TrackerTool tool(project, stack, selection);

  tool.set_current_frame(12);

  // Clicking on empty space creates a tracker
  const bool clicked = tool.click(LibreCam::Point2{.x = 320.0, .y = 240.0});
  CHECK(clicked);
  REQUIRE(project.trackers.size() == 1);

  const Tracker& t = project.trackers.front();
  CHECK(t.id == 1);
  CHECK(selection.selected_track().value_or(-1) == 1);

  CHECK_THAT(position_at(t, 12).x(), WithinAbs(320.0, 1e-6));
  CHECK_THAT(position_at(t, 12).y(), WithinAbs(240.0, 1e-6));
  CHECK(state_at(t, 12) == TrackerState::kStart);

  // Requirement 1: Creation is an undoable command
  REQUIRE(stack.can_undo());
  CHECK(stack.length() == 1);

  REQUIRE(stack.undo(project));
  CHECK(project.trackers.empty());
  CHECK_FALSE(selection.has_selection());

  REQUIRE(stack.redo(project));
  REQUIRE(project.trackers.size() == 1);
  CHECK(project.trackers.front().id == 1);
  CHECK(selection.selected_track().value_or(-1) == 1);
}

TEST_CASE("tracker_tool: clicking multiple times creates sequential trackers with unique IDs",
          "[tracker_tool][create]") {
  Project project = make_empty_project();
  EditStack stack;
  SelectionModel selection;
  TrackerTool tool(project, stack, selection);

  const int id1 = tool.create_tracker(100.0, 100.0);
  const int id2 = tool.create_tracker(200.0, 200.0);
  const int id3 = tool.create_tracker(300.0, 300.0);

  CHECK(id1 == 1);
  CHECK(id2 == 2);
  CHECK(id3 == 3);
  CHECK(project.trackers.size() == 3);
  CHECK(selection.selected_track().value_or(-1) == 3);

  // Undo in reverse order
  REQUIRE(stack.undo(project));
  CHECK(project.trackers.size() == 2);
  CHECK(selection.selected_track().value_or(-1) == 2);
  REQUIRE(stack.undo(project));
  CHECK(project.trackers.size() == 1);
  CHECK(selection.selected_track().value_or(-1) == 1);
  REQUIRE(stack.undo(project));
  CHECK(project.trackers.empty());
  CHECK_FALSE(selection.has_selection());

  // Redo back up
  REQUIRE(stack.redo(project));
  CHECK(project.trackers.size() == 1);
  CHECK(selection.selected_track().value_or(-1) == 1);
  REQUIRE(stack.redo(project));
  CHECK(project.trackers.size() == 2);
  CHECK(selection.selected_track().value_or(-1) == 2);
  REQUIRE(stack.redo(project));
  CHECK(project.trackers.size() == 3);
  CHECK(selection.selected_track().value_or(-1) == 3);
}

TEST_CASE("tracker_tool: dragging pattern and search handles resizes boxes and folds undo",
          "[tracker_tool][drag]") {
  Project project = make_empty_project();
  EditStack stack;
  SelectionModel selection;
  TrackerTool tool(project, stack, selection);

  tool.set_current_frame(0);
  const int id = tool.create_tracker(100.0, 100.0);
  REQUIRE(stack.length() == 1);

  Tracker* t = tool.find_tracker(id);
  REQUIRE(t != nullptr);
  CHECK_THAT(t->pattern.half_width, WithinAbs(8.0, 1e-6));
  CHECK_THAT(t->search.half_width, WithinAbs(16.0, 1e-6));

  // Drag the pattern handle over several intermediate steps
  tool.start_drag(id, "pattern");
  CHECK(tool.is_dragging());
  CHECK(tool.active_drag_tracker_id() == id);
  CHECK(tool.active_drag_handle() == "pattern");

  for (int step = 1; step <= 10; ++step) {
    const double offset = 8.0 + static_cast<double>(step) * 0.5;
    CHECK(tool.drag_to(LibreCam::Point2{.x = 100.0 + offset, .y = 100.0 + offset}));
  }
  tool.end_drag();
  CHECK_FALSE(tool.is_dragging());

  // Intermediate moves fold into 1 undo step for the drag session
  CHECK_THAT(t->pattern.half_width, WithinAbs(13.0, 1e-6));
  CHECK_THAT(t->pattern.half_height, WithinAbs(13.0, 1e-6));
  CHECK(stack.length() == 2);  // 1 for create + 1 for drag

  // Undo restores initial pattern size
  REQUIRE(stack.undo(project));
  CHECK_THAT(t->pattern.half_width, WithinAbs(8.0, 1e-6));

  // Redo restores dragged pattern size
  REQUIRE(stack.redo(project));
  CHECK_THAT(t->pattern.half_width, WithinAbs(13.0, 1e-6));

  // Drag search handle to expand search region
  tool.start_drag(id, "search");
  CHECK(tool.drag_to(LibreCam::Point2{.x = 100.0 + 35.0, .y = 100.0 + 35.0}));
  tool.end_drag();

  CHECK_THAT(t->search.half_width, WithinAbs(35.0, 1e-6));
  REQUIRE(stack.undo(project));
  CHECK_THAT(t->search.half_width, WithinAbs(16.0, 1e-6));
}

TEST_CASE("tracker_tool: dragging center handle moves tracker position with single undo step",
          "[tracker_tool][drag]") {
  Project project = make_empty_project();
  EditStack stack;
  SelectionModel selection;
  TrackerTool tool(project, stack, selection);

  tool.set_current_frame(0);
  const int id = tool.create_tracker(100.0, 50.0);

  tool.start_drag(id, "centre");
  for (int i = 1; i <= 20; ++i) {
    CHECK(tool.drag_to(LibreCam::Point2{.x = 100.0 + static_cast<double>(i),
                                        .y = 50.0 + static_cast<double>(i) * 0.5}));
  }
  tool.end_drag();

  Tracker* t = tool.find_tracker(id);
  REQUIRE(t != nullptr);
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(120.0, 1e-6));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(60.0, 1e-6));

  // Drag folded to a single command
  CHECK(stack.length() == 2);

  REQUIRE(stack.undo(project));
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(100.0, 1e-6));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(50.0, 1e-6));

  REQUIRE(stack.redo(project));
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(120.0, 1e-6));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(60.0, 1e-6));
}

TEST_CASE("tracker_tool: nudge by pixel moves tracker by exact integers and is undoable",
          "[tracker_tool][nudge]") {
  Project project = make_empty_project();
  EditStack stack;
  SelectionModel selection;
  TrackerTool tool(project, stack, selection);

  tool.set_current_frame(0);
  const int id = tool.create_tracker(200.0, 150.0);
  Tracker* t = tool.find_tracker(id);
  REQUIRE(t != nullptr);

  // Pixel nudges in all four directions
  REQUIRE(tool.nudge(NudgeDirection::kRight, NudgeStep::kPixel));
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(201.0, 1e-6));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(150.0, 1e-6));

  REQUIRE(tool.nudge(NudgeDirection::kDown, NudgeStep::kPixel));
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(201.0, 1e-6));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(151.0, 1e-6));

  REQUIRE(tool.nudge(NudgeDirection::kLeft, NudgeStep::kPixel));
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(200.0, 1e-6));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(151.0, 1e-6));

  REQUIRE(tool.nudge(NudgeDirection::kUp, NudgeStep::kPixel));
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(200.0, 1e-6));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(150.0, 1e-6));

  // Each separate nudge outside a drag session is an independent undo step
  CHECK(stack.length() == 5);  // 1 create + 4 nudges

  REQUIRE(stack.undo(project));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(151.0, 1e-6));

  REQUIRE(stack.undo(project));
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(201.0, 1e-6));
}

TEST_CASE("tracker_tool: sub-pixel nudging works at any zoom", "[tracker_tool][nudge][zoom]") {
  Project project = make_empty_project();
  EditStack stack;
  SelectionModel selection;
  TrackerTool tool(project, stack, selection);

  tool.set_current_frame(0);
  const int id = tool.create_tracker(100.0, 100.0);
  Tracker* t = tool.find_tracker(id);
  REQUIRE(t != nullptr);

  SECTION("sub-pixel nudge at 100% zoom (1.0)") {
    tool.set_zoom(1.0);
    REQUIRE(tool.nudge(NudgeDirection::kRight, NudgeStep::kSubPixel));
    const Vec2 pos = position_at(*t, 0);
    CHECK_THAT(pos.x(), WithinAbs(100.1, 1e-6));
    CHECK_THAT(pos.y(), WithinAbs(100.0, 1e-6));
    // Verify it is strictly sub-pixel (fractional)
    CHECK(pos.x() - std::floor(pos.x()) > 0.05);

    REQUIRE(stack.undo(project));
    CHECK_THAT(position_at(*t, 0).x(), WithinAbs(100.0, 1e-6));
  }

  SECTION("sub-pixel nudge at zoomed-out zoom (0.5 and 0.25)") {
    tool.set_zoom(0.5);
    REQUIRE(tool.nudge(NudgeDirection::kRight, NudgeStep::kSubPixel));
    CHECK_THAT(position_at(*t, 0).x(), WithinAbs(100.1, 1e-6));

    tool.set_zoom(0.25);
    REQUIRE(tool.nudge(NudgeDirection::kUp, NudgeStep::kSubPixel));
    CHECK_THAT(position_at(*t, 0).y(), WithinAbs(99.9, 1e-6));
    CHECK(std::abs(position_at(*t, 0).y() - 100.0) < 1.0);
  }

  SECTION("sub-pixel nudge at zoomed-in zoom (2.0, 4.0, 8.0, 16.0)") {
    tool.set_zoom(2.0);
    REQUIRE(tool.nudge(NudgeDirection::kDown, NudgeStep::kSubPixel));
    CHECK_THAT(position_at(*t, 0).y(), WithinAbs(100.1, 1e-6));

    tool.set_zoom(4.0);
    REQUIRE(tool.nudge(NudgeDirection::kLeft, NudgeStep::kSubPixel));
    CHECK_THAT(position_at(*t, 0).x(), WithinAbs(99.9, 1e-6));

    tool.set_zoom(16.0);
    REQUIRE(tool.nudge(NudgeDirection::kRight, NudgeStep::kSubPixel));
    CHECK_THAT(position_at(*t, 0).x(), WithinAbs(100.0, 1e-6));
  }

  SECTION("custom sub-pixel step size") {
    tool.set_subpixel_step(0.025);
    REQUIRE(tool.nudge(NudgeDirection::kRight, NudgeStep::kSubPixel));
    CHECK_THAT(position_at(*t, 0).x(), WithinAbs(100.025, 1e-6));
  }

  SECTION("arbitrary float nudging") {
    REQUIRE(tool.nudge(0.125, -0.375));
    CHECK_THAT(position_at(*t, 0).x(), WithinAbs(100.125, 1e-6));
    CHECK_THAT(position_at(*t, 0).y(), WithinAbs(99.625, 1e-6));
    REQUIRE(stack.undo(project));
    CHECK_THAT(position_at(*t, 0).x(), WithinAbs(100.0, 1e-6));
  }
}

TEST_CASE("tracker_tool: keyboard navigation keys and modifiers trigger pixel and sub-pixel nudge",
          "[tracker_tool][keyboard]") {
  Project project = make_empty_project();
  EditStack stack;
  SelectionModel selection;
  TrackerTool tool(project, stack, selection);

  tool.set_current_frame(0);
  const int id = tool.create_tracker(50.0, 50.0);
  Tracker* t = tool.find_tracker(id);
  REQUIRE(t != nullptr);

  // Arrow keys alone: 1 pixel nudge
  REQUIRE(tool.key_press(Key::kRight, modifier::kNone));
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(51.0, 1e-6));

  REQUIRE(tool.key_press(Key::kDown, modifier::kNone));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(51.0, 1e-6));

  // Shift + Arrow: 0.1 sub-pixel nudge
  REQUIRE(tool.key_press(Key::kLeft, modifier::kShift));
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(50.9, 1e-6));

  // Alt + Arrow: 0.1 sub-pixel nudge
  REQUIRE(tool.key_press(Key::kUp, modifier::kAlt));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(50.9, 1e-6));

  // Without selection, key press returns false
  selection.clear();
  CHECK_FALSE(tool.key_press(Key::kRight, modifier::kNone));
}

TEST_CASE("tracker_tool: hit testing finds handles and tracker body with zoom scaling",
          "[tracker_tool][hit_test]") {
  Project project = make_empty_project();
  EditStack stack;
  SelectionModel selection;
  TrackerTool tool(project, stack, selection);

  tool.set_current_frame(0);
  const int id = tool.create_tracker(200.0, 200.0);
  Tracker* t = tool.find_tracker(id);
  REQUIRE(t != nullptr);
  t->pattern = TrackerRegion{.half_width = 8.0, .half_height = 8.0};
  t->search = TrackerRegion{.half_width = 24.0, .half_height = 24.0};

  // Center handle
  const auto hit_centre = hit_at(tool, LibreCam::Point2{.x = 201.0, .y = 199.0}, 6.0);
  CHECK(hit_centre.itemId == "1");
  CHECK(hit_centre.handleId == "centre");

  // Pattern handle (at 208, 208)
  const auto hit_pattern = hit_at(tool, LibreCam::Point2{.x = 207.0, .y = 209.0}, 6.0);
  CHECK(hit_pattern.handleId == "pattern");

  // Search handle (at 224, 224)
  const auto hit_search = hit_at(tool, LibreCam::Point2{.x = 223.0, .y = 224.0}, 6.0);
  CHECK(hit_search.handleId == "search");

  // Inside search body (not on a handle)
  const auto hit_body = hit_at(tool, LibreCam::Point2{.x = 210.0, .y = 210.0}, 2.0);
  CHECK(hit_body.itemId == "1");
  CHECK(hit_body.handleId.empty());

  // Far away is a miss
  const auto hit_miss = tool.hit_test(LibreCam::Point2{.x = 500.0, .y = 500.0}, 6.0);
  CHECK_FALSE(hit_miss.has_value());

  // Zoomed in 4x: tolerance is scaled, near miss on handle is not a handle hit
  tool.set_zoom(4.0);
  const auto near_centre = tool.hit_test(LibreCam::Point2{.x = 205.0, .y = 200.0}, 6.0);
  const bool on_centre = near_centre.has_value() && near_centre->handleId == "centre";
  CHECK_FALSE(on_centre);

  // At zoom 1x, tolerance 6.0 px hits point at 227.0 (search half 24 + 6 = 30)
  tool.set_zoom(1.0);
  CHECK(tool.hit_test(LibreCam::Point2{.x = 227.0, .y = 200.0}, 6.0).has_value());

  // At zoom 4x, tolerance is 1.5 px (24 + 1.5 = 25.5 < 27), so 227.0 is a miss
  tool.set_zoom(4.0);
  CHECK_FALSE(tool.hit_test(LibreCam::Point2{.x = 227.0, .y = 200.0}, 6.0).has_value());

  // Pointer press on existing tracker selects it rather than creating a new one
  selection.clear();
  tool.set_zoom(1.0);
  CHECK(tool.pointer_press(LibreCam::Point2{.x = 201.0, .y = 199.0}, 6.0));
  CHECK(project.trackers.size() == 1);
  CHECK(selection.selected_track().value_or(-1) == 1);
}

TEST_CASE("tracker_tool: overlay integration builds marks and handles external drag events",
          "[tracker_tool][overlay]") {
  Project project = make_empty_project();
  EditStack stack;
  SelectionModel selection;
  TrackerTool tool(project, stack, selection);

  tool.set_current_frame(0);
  tool.create_tracker(150.0, 150.0);

  const auto marks = tool.marks();
  REQUIRE(marks.size() == 1);
  CHECK(marks.front().id == "1");
  CHECK_THAT(marks.front().position.x, WithinAbs(150.0, 1e-6));
  CHECK_THAT(marks.front().patternHalf, WithinAbs(8.0, 1e-6));

  auto overlay = tool.create_overlay();
  REQUIRE(overlay != nullptr);
  CHECK(overlay->id() == "trackers");

  // Dragging handle via overlay interface
  REQUIRE(
      overlay->dragHandle("1", "pattern", LibreCam::Point2{.x = 150.0 + 12.0, .y = 150.0 + 12.0}));
  Tracker* t = tool.find_tracker(1);
  REQUIRE(t != nullptr);
  CHECK_THAT(t->pattern.half_width, WithinAbs(12.0, 1e-6));
}

TEST_CASE("tracker_tool: pointer interaction cycle drags and applies release position",
          "[tracker_tool][pointer]") {
  Project project = make_empty_project();
  EditStack stack;
  SelectionModel selection;
  TrackerTool tool(project, stack, selection);

  tool.set_current_frame(0);
  const int id = tool.create_tracker(50.0, 50.0);
  Tracker* t = tool.find_tracker(id);
  REQUIRE(t != nullptr);

  // Press on centre handle
  CHECK(tool.pointer_press(LibreCam::Point2{.x = 50.0, .y = 50.0}));
  CHECK(tool.is_dragging());

  // Move
  CHECK(tool.pointer_move(LibreCam::Point2{.x = 60.0, .y = 70.0}));
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(60.0, 1e-6));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(70.0, 1e-6));

  // Release at final position
  CHECK(tool.pointer_release(LibreCam::Point2{.x = 65.0, .y = 75.0}));
  CHECK_FALSE(tool.is_dragging());
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(65.0, 1e-6));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(75.0, 1e-6));

  // Undoes the drag as a single step back to (50, 50)
  REQUIRE(stack.undo(project));
  CHECK_THAT(position_at(*t, 0).x(), WithinAbs(50.0, 1e-6));
  CHECK_THAT(position_at(*t, 0).y(), WithinAbs(50.0, 1e-6));
}
