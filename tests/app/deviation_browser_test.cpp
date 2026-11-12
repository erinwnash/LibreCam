#include "qa/deviation_browser.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <memory>
#include <nlohmann/json.hpp>
#include <set>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"
#include "solve/solve_actions.hpp"
#include "support/synth_scene.hpp"
#include "tracking/range_gating.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

constexpr int kFirstFrame = 1;
constexpr int kLastFrame = 10;

Tracker make_test_tracker(int id, int first = kFirstFrame, int last = kLastFrame) {
  Tracker t;
  t.id = id;
  t.name = "Tracker_" + std::to_string(id);
  t.set_start(first, Vec2(100.0, 50.0));
  t.set_key((first + last) / 2, Vec2(110.0, 55.0));
  t.set_end(last, Vec2(120.0, 60.0));
  for (int f = first; f < last; ++f) {
    if (f != first && f != (first + last) / 2) {
      REQUIRE(t.set_tracked(f, Vec2(100.0 + f, 50.0 + 0.5 * f)));
    }
  }
  return t;
}

/// Creates a project with solved camera poses, 3D points, and tracks with known deviations.
/// Track 1: Has a massive outlier at frame 7 (+25 px).
/// Track 2: Has moderate noise (+4 px at frame 4).
/// Track 3: Clean track with 0 residual.
/// Track 4: Outlier at frame 5 (+15 px).
/// When include_bad_track is true, adds Track 5 with 500 px error on all frames.
Project make_synthetic_deviation_project(bool include_bad_track = false) {
  Project project;
  project.camera.image_width = 640;
  project.camera.image_height = 480;
  project.camera.fx = 500.0;
  project.camera.fy = 500.0;
  project.camera.cx = 320.0;
  project.camera.cy = 240.0;

  for (int f = kFirstFrame; f <= kLastFrame; ++f) {
    project.poses.push_back(FramePose{.frame = f, .camera_from_world = Sophus::SE3d()});
  }

  auto add_track = [&](int id, const Vec3& pt3d, const std::map<int, double>& error_offsets) {
    const double pred_x = project.camera.fx * pt3d.x() / pt3d.z() + project.camera.cx;
    const double pred_y = project.camera.fy * pt3d.y() / pt3d.z() + project.camera.cy;

    std::vector<Observation> obs;
    for (int f = kFirstFrame; f <= kLastFrame; ++f) {
      double off_x = 0.0;
      const auto it = error_offsets.find(f);
      if (it != error_offsets.end()) {
        off_x = it->second;
      }
      obs.push_back(Observation{.frame = f, .uv = Vec2(pred_x + off_x, pred_y)});
    }

    project.points.push_back(PointEntry{.track_id = id, .position = pt3d});
    project.tracks.push_back(Track{.id = id, .observations = std::move(obs)});
    project.trackers.push_back(make_test_tracker(id));
  };

  // Track 1: outlier at frame 7 with +25 px offset
  add_track(1, Vec3(100.0, 50.0, 5.0), {{7, 25.0}});

  // Track 2: moderate noise at frame 4 with +4 px offset
  add_track(2, Vec3(-80.0, 40.0, 4.0), {{4, 4.0}});

  // Track 3: clean track
  add_track(3, Vec3(50.0, -60.0, 6.0), {});

  // Track 4: outlier at frame 5 with +15 px offset
  add_track(4, Vec3(-120.0, -70.0, 5.0), {{5, 15.0}});

  if (include_bad_track) {
    // Track 5: completely bad track with 500 px error everywhere
    std::map<int, double> huge_errs;
    for (int f = kFirstFrame; f <= kLastFrame; ++f) {
      huge_errs[f] = 500.0;
    }
    add_track(5, Vec3(200.0, -100.0, 4.0), huge_errs);
  }

  return project;
}

}  // namespace

TEST_CASE("deviation_browser: worst-first list orders trackers by descending deviation",
          "[deviation_browser]") {
  Project project = make_synthetic_deviation_project();
  DeviationBrowser browser(project);

  REQUIRE(browser.row_count() == 4);

  // Default sort is worst-first (kMaxDeviation, kDescending)
  CHECK(browser.sort_column() == DeviationSortColumn::kMaxDeviation);
  CHECK(browser.sort_direction() == DeviationSortDirection::kDescending);

  // Track 1 has max deviation 25 px (worst)
  const DeviationRow& row0 = browser.row_at(0);
  CHECK(row0.track_id == 1);
  CHECK_THAT(row0.max_deviation_px, WithinAbs(25.0, 1e-4));
  CHECK(row0.worst_frame == 7);
  CHECK(row0.is_bad);

  // Track 4 has max deviation 15 px (second worst)
  const DeviationRow& row1 = browser.row_at(1);
  CHECK(row1.track_id == 4);
  CHECK_THAT(row1.max_deviation_px, WithinAbs(15.0, 1e-4));
  CHECK(row1.worst_frame == 5);
  CHECK(row1.is_bad);

  // Track 2 has max deviation 4 px (third)
  const DeviationRow& row2 = browser.row_at(2);
  CHECK(row2.track_id == 2);
  CHECK_THAT(row2.max_deviation_px, WithinAbs(4.0, 1e-4));
  CHECK(row2.worst_frame == 4);
  CHECK(row2.is_bad);  // 4 px > default 3.0 threshold

  // Track 3 is clean (0 px deviation)
  const DeviationRow& row3 = browser.row_at(3);
  CHECK(row3.track_id == 3);
  CHECK_THAT(row3.max_deviation_px, WithinAbs(0.0, 1e-4));
  CHECK_FALSE(row3.is_bad);

  // Sorting by Track ID ascending
  browser.set_sort(DeviationSortColumn::kTrackId, DeviationSortDirection::kAscending);
  CHECK(browser.row_at(0).track_id == 1);
  CHECK(browser.row_at(1).track_id == 2);
  CHECK(browser.row_at(2).track_id == 3);
  CHECK(browser.row_at(3).track_id == 4);

  // Sorting by RMS descending
  browser.set_sort(DeviationSortColumn::kRmsDeviation, DeviationSortDirection::kDescending);
  CHECK(browser.row_at(0).track_id == 1);
  CHECK(browser.row_at(1).track_id == 4);

  // Visible rows slicing for virtualised view
  const auto slice = browser.visible_rows(1, 2);
  REQUIRE(slice.size() == 2);
  CHECK(slice[0].track_id == browser.row_at(1).track_id);
  CHECK(slice[1].track_id == browser.row_at(2).track_id);
}

TEST_CASE("deviation_browser: Requirement 2 - average and per-point curves shown together",
          "[deviation_browser]") {
  Project project = make_synthetic_deviation_project();
  DeviationBrowser browser(project);

  // Check per-tracker curves
  REQUIRE(browser.tracker_curves().size() == 4);

  const auto* curve1 = browser.curve_for_track(1);
  REQUIRE(curve1 != nullptr);
  CHECK(curve1->size() == 10);
  CHECK_THAT(curve1->deviation_at_frame(7), WithinAbs(25.0, 1e-4));
  CHECK_THAT(curve1->deviation_at_frame(1), WithinAbs(0.0, 1e-4));
  CHECK(curve1->is_flagged_at_frame(7));
  CHECK_FALSE(curve1->is_flagged_at_frame(1));

  const auto* curve4 = browser.curve_for_track(4);
  REQUIRE(curve4 != nullptr);
  CHECK_THAT(curve4->deviation_at_frame(5), WithinAbs(15.0, 1e-4));

  // Check AverageDeviationCurve
  const auto& avg_curve = browser.average_curve();
  REQUIRE_FALSE(avg_curve.empty());
  CHECK(avg_curve.size() == 10);

  // At frame 7: Track 1 has 25.0, others have 0.0 -> average = 25.0 / 4 = 6.25 px
  CHECK_THAT(browser.average_deviation_at_frame(7), WithinAbs(6.25, 1e-4));
  CHECK_THAT(browser.max_deviation_at_frame(7), WithinAbs(25.0, 1e-4));
  CHECK(browser.active_track_count_at_frame(7) == 4);
  CHECK(browser.is_frame_flagged(7));

  // At frame 5: Track 4 has 15.0, others have 0.0 -> average = 15.0 / 4 = 3.75 px
  CHECK_THAT(browser.average_deviation_at_frame(5), WithinAbs(3.75, 1e-4));

  // At frame 1: all have 0.0 -> average = 0.0
  CHECK_THAT(browser.average_deviation_at_frame(1), WithinAbs(0.0, 1e-4));
  CHECK_FALSE(browser.is_frame_flagged(1));

  // Check CombinedDeviationPlot
  const CombinedDeviationPlot plot = browser.combined_plot_data();
  CHECK(plot.tracker_curves.size() == 4);
  CHECK(plot.average_curve.size() == 10);
  CHECK_THAT(plot.max_deviation_px, WithinAbs(25.0, 1e-4));
  CHECK(plot.min_frame == 1);
  CHECK(plot.max_frame == 10);
  CHECK(plot.total_points == 40);

  // Overall readouts
  CHECK(browser.overall_average_deviation() > 0.0);
  CHECK(browser.overall_rms_deviation() > 0.0);
  CHECK_THAT(browser.overall_max_deviation(), WithinAbs(25.0, 1e-4));
  CHECK(browser.worst_overall_frame() == 7);
}

TEST_CASE("deviation_browser: rubber-band selects outliers in frame/deviation space",
          "[deviation_browser]") {
  Project project = make_synthetic_deviation_project();
  SelectionModel selection;
  DeviationBrowser browser(project, nullptr, &selection);

  // Initial selection is empty
  CHECK(browser.selected_count() == 0);
  CHECK_FALSE(selection.has_selection());

  // Rubber-band box covering frames [6..8] and deviations [10..30] px -> catches Track 1 (at frame
  // 7, 25 px)
  const auto hits = browser.rubber_band_select(6.0, 10.0, 8.0, 30.0);
  REQUIRE(hits.size() == 1);
  CHECK(hits[0] == 1);
  CHECK(browser.is_track_selected(1));
  CHECK_FALSE(browser.is_track_selected(4));
  CHECK(browser.selected_count() == 1);

  // Outlier hits detail recorded
  const auto& outlier_hits = browser.last_rubber_band_hits();
  REQUIRE(outlier_hits.size() == 1);
  CHECK(outlier_hits[0].track_id == 1);
  CHECK(outlier_hits[0].frame == 7);
  CHECK_THAT(outlier_hits[0].deviation_px, WithinAbs(25.0, 1e-4));

  // Selection model synced
  CHECK(selection.selected_track() == 1);

  // Extend selection with rubber-band covering frame [4..6] and deviations [10..20] px -> catches
  // Track 4
  const auto hits2 = browser.rubber_band_select(4.0, 10.0, 6.0, 20.0, /*extend=*/true);
  REQUIRE(hits2.size() == 1);
  CHECK(hits2[0] == 4);
  CHECK(browser.selected_count() == 2);
  CHECK(browser.is_track_selected(1));
  CHECK(browser.is_track_selected(4));

  // select_outliers_above helper: select all tracks exceeding 10 px
  browser.clear_selection();
  CHECK(browser.selected_count() == 0);
  const auto outliers = browser.select_outliers_above(10.0);
  REQUIRE(outliers.size() == 2);
  CHECK(browser.is_track_selected(1));
  CHECK(browser.is_track_selected(4));
}

TEST_CASE("deviation_browser: clicking jumps viewer to offending frame", "[deviation_browser]") {
  Project project = make_synthetic_deviation_project();
  SelectionModel selection;
  DeviationBrowser browser(project, nullptr, &selection);

  int last_jumped_frame = -1;
  browser.set_jump_callback([&](int frame) { last_jumped_frame = frame; });

  // 1. Click Track 1 in worst-first list: offending frame is frame 7 (where error is 25 px)
  browser.click_track(1);
  CHECK(browser.current_frame() == 7);
  CHECK(last_jumped_frame == 7);
  CHECK(selection.selected_frame() == 7);
  CHECK(browser.is_track_selected(1));

  // 2. Click row index 1 (Track 4): offending frame is frame 5 (where error is 15 px)
  browser.click_row(1);
  CHECK(browser.current_frame() == 5);
  CHECK(last_jumped_frame == 5);
  CHECK(selection.selected_frame() == 5);
  CHECK(browser.is_track_selected(4));

  // 3. Click specific curve point (Track 2 at frame 4)
  browser.click_point(2, 4);
  CHECK(browser.current_frame() == 4);
  CHECK(last_jumped_frame == 4);
  CHECK(selection.selected_frame() == 4);
  CHECK(browser.is_track_selected(2));

  // 4. Click plot near (7.1, 24.8) -> hits Track 1 at frame 7
  const bool plot_hit = browser.click_plot(7.1, 24.8, 0.5, 1.0);
  CHECK(plot_hit);
  CHECK(browser.current_frame() == 7);
  CHECK(last_jumped_frame == 7);
  CHECK(browser.is_track_selected(1));

  // 5. Click plot in empty space (e.g. frame 9, 20 px) -> jumps viewer to frame 9 directly
  const bool empty_hit = browser.click_plot(9.0, 20.0, 0.5, 1.0);
  CHECK_FALSE(empty_hit);
  CHECK(browser.current_frame() == 9);
  CHECK(last_jumped_frame == 9);
}

TEST_CASE("deviation_browser: Requirement 1 - removal is user choice, delete and re-solve via key",
          "[deviation_browser]") {
  synth::SceneSpec spec;
  spec.frames = 8;
  spec.points = 30;
  spec.noise_px = 0.1;
  const synth::Scene scene = synth::make_scene(spec);

  Project project = scene.project;
  for (const auto& tr : project.tracks) {
    project.trackers.push_back(make_test_tracker(tr.id, 0, spec.frames - 1));
  }
  EditStack edit_stack;
  SelectionModel selection;

  // Run initial solve so we have solved state and residuals
  SolveActions initial_solver(project, &edit_stack, nullptr, &selection);
  const SolveResult init_res = initial_solver.solve_sync();
  REQUIRE(init_res.status == SolveResultStatus::kConverged);
  const std::size_t initial_tracker_count = project.trackers.size();
  REQUIRE(initial_tracker_count > 0);

  DeviationBrowser browser(project, &edit_stack, &selection);

  // Requirement 1: "Neither happens automatically"
  // Constructing, refreshing or opening the browser never deletes any tracks!
  CHECK(project.trackers.size() == initial_tracker_count);

  // Select the worst tracker
  REQUIRE(browser.row_count() > 0);
  const int worst_track_id = browser.row_at(0).track_id;
  browser.select_track(worst_track_id);
  REQUIRE(browser.selected_count() == 1);

  // Key handler triggers delete selected and re-solves (Requirement 1)
  const bool handled = browser.handle_key("Delete");
  REQUIRE(handled);

  // The selected tracker is deleted from the project
  CHECK(project.trackers.size() == initial_tracker_count - 1);
  CHECK(browser.find_row(worst_track_id) == nullptr);

  // Re-solve occurred and project has updated poses and points
  CHECK_FALSE(project.poses.empty());
  CHECK_FALSE(project.points.empty());

  // Undo restores the deleted tracker!
  edit_stack.undo(project);  // Undoes solve
  edit_stack.undo(project);  // Undoes tracker deletion
  CHECK(project.trackers.size() == initial_tracker_count);

  // Calling refresh restores the row in browser
  browser.refresh();
  CHECK(browser.find_row(worst_track_id) != nullptr);
}

TEST_CASE("deviation_browser: Requirement 1 - confirmed command clears all bad tracks",
          "[deviation_browser]") {
  Project project = make_synthetic_deviation_project(/*include_bad_track=*/true);
  EditStack edit_stack;
  SelectionModel selection;
  DeviationBrowser browser(project, &edit_stack, &selection);

  // Requirement 1: "Neither happens automatically"
  CHECK(project.trackers.size() == 5);

  // Prepare clear bad tracks returns confirmation prompt
  const ClearConfirmation conf = browser.prepare_clear_bad_tracks(3.0);
  CHECK_FALSE(conf.confirmed);
  CHECK(conf.doomed_count >= 1);
  CHECK_FALSE(conf.message.empty());

  // 1. Unconfirmed attempt: refuses to delete anything!
  const auto unconfirmed_res = browser.clear_bad_tracks(false, 3.0);
  CHECK_FALSE(unconfirmed_res.ok());
  CHECK(project.trackers.size() == 5);  // Untouched!

  // 2. Confirmed attempt: clears bad tracks and records on edit stack
  const auto confirmed_res = browser.clear_bad_tracks(true, 3.0);
  REQUIRE(confirmed_res.ok());
  CHECK(confirmed_res.value() == conf.doomed_count);
  CHECK(project.trackers.size() == 5 - conf.doomed_count);

  // Browser updated
  CHECK(browser.row_count() == 5 - conf.doomed_count);

  // Undoable
  edit_stack.undo(project);
  CHECK(project.trackers.size() == 5);
  browser.refresh();
  CHECK(browser.row_count() == 5);
}

TEST_CASE("deviation_browser: Requirement 1 - partial-range gating comes from 09M",
          "[deviation_browser]") {
  Project project = make_synthetic_deviation_project();
  DeviationBrowser browser(project);

  // Range gating manager access
  RangeGatingManager& rgm = browser.range_gating();
  CHECK(&rgm == &browser.range_gating());

  // Gate range on Track 1 over offending frame 7 (frame 7 disabled)
  // This allows partial-range gating instead of removing the entire track
  const bool gated = browser.gate_track_range(1, FrameRange{.first = 7, .last = 7});
  CHECK(gated);

  const auto it =
      std::ranges::find_if(project.trackers, [](const Tracker& t) { return t.id == 1; });
  REQUIRE(it != project.trackers.end());
  const auto* t1 = &(*it);
  REQUIRE(t1 != nullptr);
  CHECK_FALSE(t1->is_enabled(7));
  CHECK(t1->is_enabled(6));
  CHECK(t1->is_enabled(8));

  // Gating proposals check
  const auto props = browser.gating_proposals_for_track(1);
  // Can inspect proposals
  CHECK(props.size() <= 10);
}

TEST_CASE("deviation_browser: JSON serialization and script actions", "[deviation_browser]") {
  Project project = make_synthetic_deviation_project();
  DeviationBrowser browser(project);

  // to_json includes summary, rows, and average curve
  const std::string json_str = browser.to_json();
  const auto parsed = nlohmann::json::parse(json_str);
  CHECK(parsed.contains("threshold_px"));
  CHECK(parsed.contains("rows"));
  CHECK(parsed.contains("average_curve"));
  CHECK(parsed["rows"].size() == 4);

  // Script action: select
  const std::string sel_out =
      browser.execute_script_action("select", R"({"track_id": 2, "extend": false})");
  const auto sel_json = nlohmann::json::parse(sel_out);
  CHECK(sel_json["success"] == true);
  CHECK(browser.is_track_selected(2));

  // Script action: jump_to_frame
  const std::string jump_out = browser.execute_script_action("jump_to_frame", R"({"frame": 8})");
  const auto jump_json = nlohmann::json::parse(jump_out);
  CHECK(jump_json["success"] == true);
  CHECK(browser.current_frame() == 8);

  // Script action: rubber_band_select
  const std::string rb_out = browser.execute_script_action(
      "rubber_band_select",
      R"({"min_frame": 6.0, "max_frame": 8.0, "min_dev": 10.0, "max_dev": 30.0})");
  const auto rb_json = nlohmann::json::parse(rb_out);
  CHECK(rb_json["success"] == true);
  CHECK(browser.is_track_selected(1));

  // Script action: clear_bad_tracks unconfirmed fails
  const std::string clear_unconf =
      browser.execute_script_action("clear_bad_tracks", R"({"confirmed": false})");
  const auto clear_unconf_json = nlohmann::json::parse(clear_unconf);
  CHECK(clear_unconf_json["success"] == false);
}

TEST_CASE("deviation_browser: panel registry descriptor", "[deviation_browser]") {
  const auto desc = DeviationBrowser::descriptor();
  CHECK(desc.id == "deviationBrowser");
  CHECK(desc.name == "Deviation Browser");
}
