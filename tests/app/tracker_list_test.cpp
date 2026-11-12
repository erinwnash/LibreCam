#include "tracking/tracker_list.hpp"

#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"

using namespace LibreCam;
using librecam::AssignGroupCommand;
using librecam::EditStack;
using librecam::Project;
using librecam::RenameTrackerCommand;
using librecam::SelectionModel;
using librecam::SortColumn;
using librecam::SortOrder;
using librecam::Tracker;
using librecam::TrackerFilter;
using librecam::TrackerList;
using librecam::TrackerRow;
using librecam::TrackerState;
using librecam::Vec2;

namespace {

Tracker make_tracker(int id, const std::string& name, int first, int last, int group = 0,
                     double quality_val = 1.0) {
  Tracker t;
  t.id = id;
  t.name = name;
  t.point_group = group;
  t.set_start(first, Vec2(100.0, 100.0));
  t.set_end(last, Vec2(200.0, 100.0));
  for (int f = first + 1; f < last; ++f) {
    t.set_tracked(f, Vec2(100.0 + f, 100.0));
  }
  for (int f = first; f <= last; ++f) {
    t.quality[f] = quality_val;
  }
  return t;
}

}  // namespace

TEST_CASE("tracker_list: sorting by length, quality, state, group, name, and id",
          "[tracker_list]") {
  SelectionModel selection;
  TrackerList panel(selection);

  Tracker t1 = make_tracker(1, "beta", 10, 30, 1, 0.5);  // len = 21, group = 1, quality = 0.5
  Tracker t2 = make_tracker(2, "alpha", 0, 10, 2, 0.9);  // len = 11, group = 2, quality = 0.9
  Tracker t3 = make_tracker(3, "gamma", 0, 50, 0, 0.2);  // len = 51, group = 0, quality = 0.2

  panel.set_trackers({t1, t2, t3});
  REQUIRE(panel.row_count() == 3);

  SECTION("sort by length ascending and descending") {
    panel.sort_by(SortColumn::kLength, true);
    CHECK(panel.tracker_id_of_row(0) == 2);  // len 11
    CHECK(panel.tracker_id_of_row(1) == 1);  // len 21
    CHECK(panel.tracker_id_of_row(2) == 3);  // len 51

    panel.sort_by(SortColumn::kLength, false);
    CHECK(panel.tracker_id_of_row(0) == 3);  // len 51
    CHECK(panel.tracker_id_of_row(1) == 1);  // len 21
    CHECK(panel.tracker_id_of_row(2) == 2);  // len 11
  }

  SECTION("sort by quality ascending and descending") {
    panel.sort_by(SortColumn::kQuality, true);
    CHECK(panel.tracker_id_of_row(0) == 3);  // 0.2
    CHECK(panel.tracker_id_of_row(1) == 1);  // 0.5
    CHECK(panel.tracker_id_of_row(2) == 2);  // 0.9

    panel.sort_by(SortColumn::kQuality, false);
    CHECK(panel.tracker_id_of_row(0) == 2);  // 0.9
    CHECK(panel.tracker_id_of_row(1) == 1);  // 0.5
    CHECK(panel.tracker_id_of_row(2) == 3);  // 0.2
  }

  SECTION("sort by group ascending and descending") {
    panel.sort_by(SortColumn::kGroup, true);
    CHECK(panel.tracker_id_of_row(0) == 3);  // group 0
    CHECK(panel.tracker_id_of_row(1) == 1);  // group 1
    CHECK(panel.tracker_id_of_row(2) == 2);  // group 2

    panel.sort_by(SortColumn::kGroup, false);
    CHECK(panel.tracker_id_of_row(0) == 2);  // group 2
    CHECK(panel.tracker_id_of_row(1) == 1);  // group 1
    CHECK(panel.tracker_id_of_row(2) == 3);  // group 0
  }

  SECTION("sort by name ascending and descending") {
    panel.sort_by(SortColumn::kName, true);
    CHECK(panel.tracker_id_of_row(0) == 2);  // alpha
    CHECK(panel.tracker_id_of_row(1) == 1);  // beta
    CHECK(panel.tracker_id_of_row(2) == 3);  // gamma

    panel.sort_by(SortColumn::kName, false);
    CHECK(panel.tracker_id_of_row(0) == 3);  // gamma
    CHECK(panel.tracker_id_of_row(1) == 1);  // beta
    CHECK(panel.tracker_id_of_row(2) == 2);  // alpha
  }

  SECTION("sort by state") {
    panel.set_current_frame(0);
    // At frame 0: t1 has no sample (kInvalid), t2 is kStart, t3 is kStart
    panel.sort_by(SortColumn::kState, true);
    CHECK(panel.tracker_id_of_row(2) == 1);  // kInvalid has higher enum value than kStart
  }
}

TEST_CASE("tracker_list: filtering by length, quality, state, group, and name", "[tracker_list]") {
  SelectionModel selection;
  TrackerList panel(selection);

  Tracker t1 = make_tracker(1, "feature_door", 10, 30, 0, 0.4);
  Tracker t2 = make_tracker(2, "corner_window", 0, 50, 1, 0.8);
  Tracker t3 = make_tracker(3, "spot_ground", 20, 25, 0, 0.95);
  t3.set_key(22, Vec2(120.0, 100.0));

  panel.set_trackers({t1, t2, t3});
  CHECK(panel.row_count() == 3);

  SECTION("filter by length") {
    panel.set_min_length(10);
    CHECK(panel.row_count() == 2);  // t1 (21) and t2 (51), t3 is len 6

    panel.set_length_filter(5, 10);
    CHECK(panel.row_count() == 1);
    CHECK(panel.tracker_id_of_row(0) == 3);

    panel.clear_filters();
    CHECK(panel.row_count() == 3);
  }

  SECTION("filter by quality") {
    panel.set_min_quality(0.7);
    CHECK(panel.row_count() == 2);  // t2 (0.8) and t3 (0.95)

    panel.set_quality_filter(0.3, 0.5);
    CHECK(panel.row_count() == 1);
    CHECK(panel.tracker_id_of_row(0) == 1);
  }

  SECTION("filter by group") {
    panel.set_group_filter(1);
    CHECK(panel.row_count() == 1);
    CHECK(panel.tracker_id_of_row(0) == 2);

    panel.set_group_filter(0);
    CHECK(panel.row_count() == 2);
  }

  SECTION("filter by name query") {
    panel.set_name_filter("window");
    CHECK(panel.row_count() == 1);
    CHECK(panel.tracker_id_of_row(0) == 2);

    panel.set_name_filter("DOOR");  // Case-insensitive
    CHECK(panel.row_count() == 1);
    CHECK(panel.tracker_id_of_row(0) == 1);
  }

  SECTION("filter by state at current frame") {
    panel.set_current_frame(22);
    // At frame 22: t1 is tracked, t2 is tracked, t3 is kUserKey
    panel.set_state_filter(TrackerState::kUserKey);
    CHECK(panel.row_count() == 1);
    CHECK(panel.tracker_id_of_row(0) == 3);
  }
}

TEST_CASE("tracker_list: multi-select operations", "[tracker_list]") {
  SelectionModel selection;
  TrackerList panel(selection);

  std::vector<Tracker> trackers;
  for (int i = 1; i <= 5; ++i) {
    trackers.push_back(make_tracker(i, "trk_" + std::to_string(i), 0, 10));
  }
  panel.set_trackers(trackers);

  SECTION("single selection and extend") {
    CHECK(panel.select_track(2));
    CHECK(panel.selected_count() == 1);
    CHECK(panel.is_selected(2));
    CHECK(panel.selected_tracks() == std::vector<int>{2});

    // Extend selection
    CHECK(panel.select_track(4, true));
    CHECK(panel.selected_count() == 2);
    CHECK(panel.is_selected(2));
    CHECK(panel.is_selected(4));
    CHECK(panel.selected_tracks() == std::vector<int>{2, 4});

    // Non-extend replaces selection
    CHECK(panel.select_track(1, false));
    CHECK(panel.selected_count() == 1);
    CHECK(panel.is_selected(1));
    CHECK_FALSE(panel.is_selected(2));
  }

  SECTION("set_selected_tracks and range selection") {
    panel.set_selected_tracks({1, 3, 5});
    CHECK(panel.selected_tracks() == std::vector<int>{1, 3, 5});
    CHECK(panel.selected_count() == 3);

    panel.select_range(1, 3);  // rows 1 to 3 -> trackers 2, 3, 4
    CHECK(panel.is_selected(2));
    CHECK(panel.is_selected(3));
    CHECK(panel.is_selected(4));
  }

  SECTION("toggle, add, remove, and select all") {
    panel.toggle_selection(3);
    CHECK(panel.is_selected(3));
    panel.toggle_selection(3);
    CHECK_FALSE(panel.is_selected(3));

    panel.select_all();
    CHECK(panel.selected_count() == 5);

    panel.remove_from_selection(3);
    CHECK(panel.selected_count() == 4);
    CHECK_FALSE(panel.is_selected(3));

    panel.clear_selection();
    CHECK(panel.selected_count() == 0);
  }
}

TEST_CASE("tracker_list: rename and group assignment with undo/redo", "[tracker_list]") {
  SelectionModel selection;
  Project project;
  EditStack edit_stack;

  Tracker t1 = make_tracker(10, "old_name", 0, 20, 0);
  Tracker t2 = make_tracker(20, "other", 0, 20, 0);
  project.trackers = {t1, t2};

  TrackerList panel(selection, &project, &edit_stack);
  panel.set_trackers(project.trackers);

  SECTION("rename tracker records undo and renames correctly") {
    CHECK(panel.rename_tracker(10, "new_name"));
    CHECK(panel.find_tracker(10)->name == "new_name");
    CHECK(project.trackers[0].name == "new_name");
    CHECK(edit_stack.can_undo());

    // Undo rename
    CHECK(edit_stack.undo(project));
    CHECK(project.trackers[0].name == "old_name");

    // Redo rename
    CHECK(edit_stack.redo(project));
    CHECK(project.trackers[0].name == "new_name");
  }

  SECTION("group assignment records undo and assigns group") {
    CHECK(panel.assign_group(10, 5));
    CHECK(panel.find_tracker(10)->point_group == 5);
    CHECK(project.trackers[0].point_group == 5);
    CHECK(edit_stack.can_undo());

    CHECK(edit_stack.undo(project));
    CHECK(project.trackers[0].point_group == 0);

    CHECK(edit_stack.redo(project));
    CHECK(project.trackers[0].point_group == 5);
  }

  SECTION("batch and selected group assignment") {
    panel.set_selected_tracks({10, 20});
    CHECK(panel.assign_selected_to_group(7));
    CHECK(panel.find_tracker(10)->point_group == 7);
    CHECK(panel.find_tracker(20)->point_group == 7);
  }
}

TEST_CASE("tracker_list: handles 10,000 rows smoothly (virtualised)", "[tracker_list]") {
  SelectionModel selection;
  TrackerList panel(selection);

  std::vector<Tracker> trackers;
  trackers.reserve(10000);
  for (int i = 0; i < 10000; ++i) {
    Tracker t;
    t.id = i + 1;
    t.name = "track_" + std::to_string(i + 1);
    t.point_group = i % 5;
    const int first = (i * 7) % 300;
    t.set_start(first, Vec2(0.0, 0.0));
    t.set_end(first + 100, Vec2(1.0, 1.0));
    t.quality[first] = static_cast<double>(i % 100) / 100.0;
    trackers.push_back(std::move(t));
  }

  panel.set_trackers(trackers);
  CHECK(panel.total_count() == 10000);
  CHECK(panel.row_count() == 10000);

  // Measure virtualised access time for 200 draw calls of 40 visible rows
  const auto start = std::chrono::steady_clock::now();
  TrackerListDrawList list;
  for (int repeat = 0; repeat < 200; ++repeat) {
    list = panel.draw_list(5000, 40);
  }
  const double elapsed_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();

  CHECK(list.rows.size() == 40);
  CHECK(list.visible_rows.size() == 40);
  CHECK(list.visible_rows.front() == 5000);
  CHECK(list.total_count == 10000);
  CHECK(elapsed_ms < 10.0);  // 200 virtualised draw calls in < 10 ms even in debug build

  // Out of range and tail tests
  CHECK(panel.draw_list(9990, 40).rows.size() == 10);
  CHECK(panel.draw_list(20000, 40).rows.empty());
}

TEST_CASE("tracker_list: selection syncs to viewer and timeline in both directions",
          "[tracker_list]") {
  SelectionModel selection;
  TrackerList panel(selection);

  Tracker t1 = make_tracker(11, "trk_11", 0, 50);
  Tracker t2 = make_tracker(22, "trk_22", 0, 50);
  Tracker t3 = make_tracker(33, "trk_33", 0, 50);
  panel.set_trackers({t1, t2, t3});

  int notification_count = 0;
  selection.observe([&notification_count] { ++notification_count; });

  SECTION("selection in tracker list updates SelectionModel and notifies other panels") {
    REQUIRE(panel.select_row(1));  // Row 1 is tracker 22
    CHECK(selection.selected_track().value_or(-1) == 22);
    CHECK(notification_count == 1);
    CHECK(panel.selected_row() == 1);
    CHECK(panel.selected_track().value_or(-1) == 22);
    CHECK_FALSE(panel.select_row(99));  // Out of bounds
  }

  SECTION("selection changed in another panel syncs to tracker list") {
    selection.select_track(33);
    CHECK(panel.selected_track().value_or(-1) == 33);
    CHECK(panel.selected_row() == 2);
    CHECK(panel.is_selected(33));

    // Highlight in draw_list
    const TrackerListDrawList list_in_view = panel.draw_list(0, 10);
    CHECK(list_in_view.highlighted_row == 2);

    // Highlight when row is out of view
    const TrackerListDrawList list_out_of_view = panel.draw_list(0, 2);
    CHECK(list_out_of_view.highlighted_row == -1);

    // Non-existent track
    selection.select_track(999);
    CHECK(panel.selected_row() == -1);
  }
}
