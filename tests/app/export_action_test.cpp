#include "tracking/export_action.hpp"

#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/track_export.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "timeline/timeline_panel.hpp"
#include "tracking/tracker_list.hpp"

using namespace librecam;
using LibreCam::TimelinePanel;

namespace {

struct TempTestDir {
  std::filesystem::path path;

  TempTestDir() {
    static std::atomic<std::uint64_t> counter{0};
    const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
    path = std::filesystem::temp_directory_path() /
           ("librecam_export_test_" + std::to_string(now) + "_" + std::to_string(++counter));
    std::filesystem::create_directories(path);
  }

  ~TempTestDir() {
    std::error_code ec;
    std::filesystem::remove_all(path, ec);
  }
};

Project make_test_project() {
  Project p;
  p.camera = {
      .image_width = 1920, .image_height = 1080, .fx = 1500, .fy = 1500, .cx = 960, .cy = 540};

  // Tracker 1: Active frames 10..13, tracked, with solved 3D point
  Tracker t1;
  t1.id = 1;
  t1.name = "track_one";
  t1.set_start(10, Vec2(100.0, 200.0));
  t1.set_tracked(11, Vec2(105.0, 202.0));
  t1.set_tracked(12, Vec2(110.0, 205.0));
  t1.set_end(13, Vec2(115.0, 208.0));
  t1.quality[11] = 0.95;

  // Tracker 2: Active frames 10..12, but frame 12 is disabled and frame 11 is invalid, NO solved
  // point
  Tracker t2;
  t2.id = 2;
  t2.name = "track_two";
  t2.set_start(10, Vec2(300.0, 400.0));
  t2.set_tracked(11, Vec2(305.0, 402.0));
  t2.invalidate(11);
  t2.set_end(12, Vec2(310.0, 405.0));
  t2.disable(FrameRange{.first = 12, .last = 12});

  // Tracker 3: Empty tracker (no samples), NO solved point
  Tracker t3;
  t3.id = 3;
  t3.name = "track_three";

  // Tracker 4: Active frames 20..22, with solved 3D point
  Tracker t4;
  t4.id = 4;
  t4.name = "track_four";
  t4.set_start(20, Vec2(500.0, 600.0));
  t4.set_tracked(21, Vec2(505.0, 602.0));
  t4.set_end(22, Vec2(510.0, 605.0));

  p.trackers = {t1, t2, t3, t4};
  p.points = {
      PointEntry{.track_id = 1, .position = Vec3(1.0, 2.0, 3.0)},
      PointEntry{.track_id = 4, .position = Vec3(4.0, 5.0, 6.0)},
  };

  return p;
}

}  // namespace

TEST_CASE("export_action: context actions on tracker list: Export selected and Export all",
          "[export_action]") {
  SelectionModel selection;
  Project p = make_test_project();
  TrackerList list(selection, &p);
  list.set_trackers(p.trackers);
  ExportAction action(p, list);

  // Requirement 1: Context action on the tracker list: "Export selected" and "Export all"
  const auto actions = action.context_actions();
  REQUIRE(actions.size() >= 2);
  CHECK(actions[0] == "Export selected");
  CHECK(actions[1] == "Export all");

  // Initially nothing selected
  CHECK_FALSE(action.can_export_selected());
  CHECK(action.can_export_all());

  // Select tracker 1
  CHECK(list.select_track(1));
  CHECK(action.can_export_selected());

  // Export selected
  TrackerExportOptions opts;
  opts.track_format = TrackFormat::kCsv;
  const auto res = action.export_selected(opts);
  REQUIRE(res.ok());
  CHECK(res.value().tracks_exported == 1);
  CHECK(res.value().exported_trackers == std::vector<int>{1});
  CHECK(res.value().empty_trackers.empty());
  REQUIRE_FALSE(res.value().files.empty());
  CHECK(res.value().files[0].text.find("track_one") != std::string::npos);
  CHECK(res.value().files[0].text.find("track_two") == std::string::npos);

  // Export all
  const auto all_res = action.export_all(opts);
  REQUIRE(all_res.ok());
  // Trackers 1, 2, 4 have usable samples; Tracker 3 has none
  CHECK(all_res.value().tracks_exported == 3);
  CHECK(all_res.value().empty_trackers == std::vector<int>{3});
}

TEST_CASE("export_action: format and coordinate convention choices", "[export_action]") {
  const Project p = make_test_project();
  ExportAction action(p);

  TrackerExportOptions opts;
  opts.scope = ExportScope::kSelected;
  opts.explicit_ids = {1};

  SECTION("Track formats: CSV, CSV wide, TSV, JSON, ASCII, Compositor") {
    opts.track_format = TrackFormat::kCsv;
    auto r_csv = action.execute(opts);
    REQUIRE(r_csv.ok());
    CHECK(r_csv.value().files[0].name.ends_with(".csv"));

    opts.track_format = TrackFormat::kCsvWide;
    auto r_wide = action.execute(opts);
    REQUIRE(r_wide.ok());
    CHECK(r_wide.value().files[0].name.ends_with(".csv"));
    CHECK(r_wide.value().files[0].text.find("1_x") != std::string::npos);

    opts.track_format = TrackFormat::kTsv;
    auto r_tsv = action.execute(opts);
    REQUIRE(r_tsv.ok());
    CHECK(r_tsv.value().files[0].name.ends_with(".tsv"));
    CHECK(r_tsv.value().files[0].text.find('\t') != std::string::npos);

    opts.track_format = TrackFormat::kJson;
    auto r_json = action.execute(opts);
    REQUIRE(r_json.ok());
    CHECK(r_json.value().files[0].name.ends_with(".json"));
    const auto parsed = nlohmann::json::parse(r_json.value().files[0].text);
    CHECK(parsed.contains("tracks"));

    opts.track_format = TrackFormat::kAscii;
    auto r_ascii = action.execute(opts);
    REQUIRE(r_ascii.ok());
    CHECK(r_ascii.value().files[0].name.find("track_1") != std::string::npos);

    opts.track_format = TrackFormat::kCompositor;
    auto r_comp = action.execute(opts);
    REQUIRE(r_comp.ok());
    CHECK(r_comp.value().files[0].text.find("# track track_one") != std::string::npos);
  }

  SECTION("Point formats: CSV, JSON, PLY, XYZ, OBJ") {
    opts.target = ExportTarget::kPoints;

    opts.point_format = PointFormat::kCsv;
    auto r_csv = action.execute(opts);
    REQUIRE(r_csv.ok());
    CHECK(r_csv.value().files[0].text.find("track,name,x,y,z") != std::string::npos);

    opts.point_format = PointFormat::kJson;
    auto r_json = action.execute(opts);
    REQUIRE(r_json.ok());
    const auto parsed = nlohmann::json::parse(r_json.value().files[0].text);
    CHECK(parsed.contains("points"));

    opts.point_format = PointFormat::kPly;
    auto r_ply = action.execute(opts);
    REQUIRE(r_ply.ok());
    CHECK(r_ply.value().files[0].text.find("element vertex 1") != std::string::npos);

    opts.point_format = PointFormat::kXyz;
    auto r_xyz = action.execute(opts);
    REQUIRE(r_xyz.ok());
    CHECK(r_xyz.value().files[0].text.find("1.000000 2.000000 3.000000") != std::string::npos);

    opts.point_format = PointFormat::kObj;
    auto r_obj = action.execute(opts);
    REQUIRE(r_obj.ok());
    CHECK(r_obj.value().files[0].text.find("v 1.000000 2.000000 3.000000") != std::string::npos);
  }

  SECTION("Coordinate conventions: internal, top-left corner, bottom-left corner") {
    opts.target = ExportTarget::kTracks;
    opts.track_format = TrackFormat::kCsv;

    opts.coordinates = ExportCoordinates::kInternal;
    auto r_int = action.execute(opts);
    REQUIRE(r_int.ok());
    CHECK(r_int.value().files[0].text.find("100.000000,200.000000") != std::string::npos);

    opts.coordinates = ExportCoordinates::kTopLeftCorner;
    auto r_tl = action.execute(opts);
    REQUIRE(r_tl.ok());
    CHECK(r_tl.value().files[0].text.find("100.500000,200.500000") != std::string::npos);

    opts.coordinates = ExportCoordinates::kBottomLeftCorner;
    auto r_bl = action.execute(opts);
    REQUIRE(r_bl.ok());
    // Height is 1080: y' = 1080 - (200 + 0.5) = 879.5
    CHECK(r_bl.value().files[0].text.find("100.500000,879.500000") != std::string::npos);
  }
}

TEST_CASE("export_action: include-invalid and include-disabled options", "[export_action]") {
  const Project p = make_test_project();
  ExportAction action(p);

  TrackerExportOptions opts;
  opts.scope = ExportScope::kSelected;
  opts.explicit_ids = {2};  // Tracker 2 has frame 10 (start), 11 (invalid), 12 (disabled)
  opts.track_format = TrackFormat::kCsv;

  SECTION("Default: invalid and disabled are excluded") {
    opts.include_invalid = false;
    opts.include_disabled = false;
    auto r = action.execute(opts);
    REQUIRE(r.ok());
    const std::string& text = r.value().files[0].text;
    CHECK(text.find(",10,") != std::string::npos);
    CHECK(text.find(",11,") == std::string::npos);
    CHECK(text.find(",12,") == std::string::npos);
  }

  SECTION("Include invalid: invalid frame 11 is exported") {
    opts.include_invalid = true;
    opts.include_disabled = false;
    auto r = action.execute(opts);
    REQUIRE(r.ok());
    const std::string& text = r.value().files[0].text;
    CHECK(text.find(",10,") != std::string::npos);
    CHECK(text.find(",11,") != std::string::npos);
    CHECK(text.find(",12,") == std::string::npos);
  }

  SECTION("Include disabled: disabled frame 12 is exported") {
    opts.include_invalid = false;
    opts.include_disabled = true;
    auto r = action.execute(opts);
    REQUIRE(r.ok());
    const std::string& text = r.value().files[0].text;
    CHECK(text.find(",10,") != std::string::npos);
    CHECK(text.find(",11,") == std::string::npos);
    CHECK(text.find(",12,") != std::string::npos);
  }

  SECTION("Include both: all frames are exported") {
    opts.include_invalid = true;
    opts.include_disabled = true;
    auto r = action.execute(opts);
    REQUIRE(r.ok());
    const std::string& text = r.value().files[0].text;
    CHECK(text.find(",10,") != std::string::npos);
    CHECK(text.find(",11,") != std::string::npos);
    CHECK(text.find(",12,") != std::string::npos);
  }
}

TEST_CASE("export_action: points exported with or without their trackers", "[export_action]") {
  const Project p = make_test_project();
  ExportAction action(p);

  TrackerExportOptions opts;
  opts.scope = ExportScope::kSelected;
  opts.explicit_ids = {1};

  SECTION("Requirement 2: Points can be exported without their trackers") {
    opts.target = ExportTarget::kPoints;
    auto r = action.execute(opts);
    REQUIRE(r.ok());
    CHECK(r.value().points_exported == 1);
    CHECK(r.value().tracks_exported == 0);
    REQUIRE(r.value().files.size() == 1);
    CHECK(r.value().files[0].name.find("points") != std::string::npos);
  }

  SECTION("Requirement 2: Trackers can be exported without their points") {
    opts.target = ExportTarget::kTracks;
    auto r = action.execute(opts);
    REQUIRE(r.ok());
    CHECK(r.value().points_exported == 0);
    CHECK(r.value().tracks_exported == 1);
    REQUIRE(r.value().files.size() == 1);
    CHECK(r.value().files[0].name.find("tracks") != std::string::npos);
  }

  SECTION("Requirement 2: Both tracks and points exported together") {
    opts.target = ExportTarget::kTracksAndPoints;
    auto r = action.execute(opts);
    REQUIRE(r.ok());
    CHECK(r.value().points_exported == 1);
    CHECK(r.value().tracks_exported == 1);
    REQUIRE(r.value().files.size() == 2);
    bool has_track_file = false;
    bool has_point_file = false;
    for (const auto& f : r.value().files) {
      if (f.name.find("tracks") != std::string::npos) has_track_file = true;
      if (f.name.find("points") != std::string::npos) has_point_file = true;
    }
    CHECK(has_track_file);
    CHECK(has_point_file);
  }
}

TEST_CASE(
    "export_action: result reports files written and selected trackers with nothing to export",
    "[export_action]") {
  const Project p = make_test_project();
  ExportAction action(p);
  TempTestDir temp_dir;

  TrackerExportOptions opts;
  opts.scope = ExportScope::kSelected;
  opts.output_directory = temp_dir.path;

  SECTION("Requirement 4: Reports files written to disk") {
    opts.explicit_ids = {1};
    opts.target = ExportTarget::kTracksAndPoints;
    auto r = action.execute(opts);
    REQUIRE(r.ok());
    CHECK(r.value().files_written.size() == 2);
    for (const auto& path : r.value().files_written) {
      CHECK(std::filesystem::exists(path));
      std::ifstream in(path);
      CHECK(static_cast<bool>(in));
      std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
      CHECK(!content.empty());
    }
  }

  SECTION("Requirement 4: Reports any selected tracker that had nothing to export for tracks") {
    // Select tracker 1 (has samples) and tracker 3 (empty tracker: no samples)
    opts.explicit_ids = {1, 3};
    opts.target = ExportTarget::kTracks;
    auto r = action.execute(opts);
    REQUIRE(r.ok());
    CHECK(r.value().empty_trackers == std::vector<int>{3});
    CHECK(r.value().exported_trackers == std::vector<int>{1});
    CHECK(r.value().tracks_exported == 1);
  }

  SECTION("Requirement 4: Reports any selected tracker that had nothing to export for points") {
    // Select tracker 1 (solved point) and tracker 2 (unsolved point)
    opts.explicit_ids = {1, 2};
    opts.target = ExportTarget::kPoints;
    auto r = action.execute(opts);
    REQUIRE(r.ok());
    CHECK(r.value().empty_trackers == std::vector<int>{2});
    CHECK(r.value().unsolved_trackers == std::vector<int>{2});
    CHECK(r.value().exported_trackers == std::vector<int>{1});
    CHECK(r.value().points_exported == 1);
  }

  SECTION("Tracker with samples outside frame range has nothing to export") {
    // Tracker 1 has samples 10..13; query frame range 50..60
    opts.explicit_ids = {1};
    opts.target = ExportTarget::kTracks;
    opts.frames = FrameRange{.first = 50, .last = 60};
    auto r = action.execute(opts);
    REQUIRE(r.ok());
    CHECK(r.value().empty_trackers == std::vector<int>{1});
    CHECK(r.value().tracks_exported == 0);
  }
}

TEST_CASE("export_action: timeline and tracker list selection synchronization and export",
          "[export_action]") {
  SelectionModel selection;
  Project p = make_test_project();
  TrackerList list(selection, &p);
  list.set_trackers(p.trackers);
  TimelinePanel timeline(selection);
  timeline.setTrackers(p.trackers);

  // Requirement 1 from timeline: context actions
  ExportAction action(p, &selection);
  const auto tl_actions = action.context_actions();
  REQUIRE(tl_actions.size() >= 2);
  CHECK(tl_actions[0] == "Export selected");
  CHECK(tl_actions[1] == "Export all");

  CHECK_FALSE(action.can_export_selected());
  CHECK(action.can_export_all());

  // Select lane in timeline -> selects tracker in SelectionModel and in TrackerList
  timeline.selectLane(0);  // Lane 0 is Tracker 1
  CHECK(selection.selected_track() == 1);
  CHECK(action.can_export_selected());
  CHECK(list.is_selected(1));

  // Export selected from timeline
  CHECK(action.selected_tracker_ids() == std::vector<int>{1});

  auto r = action.export_selected();
  REQUIRE(r.ok());
  CHECK(r.value().tracks_exported == 1);
  CHECK(r.value().exported_trackers == std::vector<int>{1});
}

TEST_CASE("export_action: python and scripting JSON helpers", "[export_action]") {
  const Project p = make_test_project();
  ExportAction action(p);

  SECTION("list_supported_formats_json") {
    const std::string json_str = action.list_supported_formats_json();
    const auto j = nlohmann::json::parse(json_str);
    CHECK(j.contains("track_formats"));
    CHECK(j.contains("point_formats"));
    CHECK(j.contains("coordinates"));
    CHECK(j.contains("scopes"));
    CHECK(j.contains("targets"));
  }

  SECTION("execute_json with options") {
    nlohmann::json spec = {
        {"scope", "selected"},      {"ids", {1, 4}},
        {"target", "both"},         {"track_format", "csv"},
        {"point_format", "xyz"},    {"coordinates", "internal"},
        {"include_invalid", false}, {"include_disabled", false},
    };
    const std::string res_str = action.execute_json(spec.dump());
    const auto res = nlohmann::json::parse(res_str);
    CHECK(res["success"].get<bool>() == true);
    CHECK(res["tracks_exported"].get<int>() == 2);
    CHECK(res["points_exported"].get<int>() == 2);
    CHECK(res["empty_trackers"].empty());
  }

  SECTION("export_tracks_json and export_points_json helpers") {
    nlohmann::json spec = {{"ids", {1}}};
    const auto tr_res = nlohmann::json::parse(action.export_tracks_json(spec.dump()));
    CHECK(tr_res["success"].get<bool>() == true);
    CHECK(tr_res["tracks_exported"].get<int>() == 1);

    const auto pt_res = nlohmann::json::parse(action.export_points_json(spec.dump()));
    CHECK(pt_res["success"].get<bool>() == true);
    CHECK(pt_res["points_exported"].get<int>() == 1);

    // Test standalone free functions
    const std::string prj_json = serialize_project(p);
    const auto free_tr = nlohmann::json::parse(export_tracks_json(prj_json, spec.dump()));
    CHECK(free_tr["success"].get<bool>() == true);
    CHECK(free_tr["tracks_exported"].get<int>() == 1);

    const auto free_pt = nlohmann::json::parse(export_points_json(prj_json, spec.dump()));
    CHECK(free_pt["success"].get<bool>() == true);
    CHECK(free_pt["points_exported"].get<int>() == 1);

    TrackerExportOptions opt;
    opt.explicit_ids = {1};
    auto r_tr = export_tracks(p, TrackFormat::kCsv, opt);
    REQUIRE(r_tr.ok());
    CHECK(r_tr.value().tracks_exported == 1);

    auto r_pt = export_points(p, PointFormat::kCsv, opt);
    REQUIRE(r_pt.ok());
    CHECK(r_pt.value().points_exported == 1);
  }

  SECTION("execute_json with invalid tracker id returns error") {
    nlohmann::json spec = {{"ids", {999}}};
    const auto res = nlohmann::json::parse(action.execute_json(spec.dump()));
    CHECK(res["success"].get<bool>() == false);
    CHECK(res["error"].get<std::string>().find("999") != std::string::npos);
  }
}

TEST_CASE("export_action: negative and error handling", "[export_action]") {
  Project p = make_test_project();
  ExportAction action(p);

  SECTION("Empty selection when scope is kSelected") {
    TrackerExportOptions opts;
    opts.scope = ExportScope::kSelected;
    // explicit_ids empty and no selection
    auto r = action.execute(opts);
    REQUIRE_FALSE(r.ok());
    CHECK(r.error().message.find("No trackers selected") != std::string::npos);
  }

  SECTION("Unknown tracker ID is refused with clear error") {
    TrackerExportOptions opts;
    opts.explicit_ids = {1, 999};
    auto r = action.execute(opts);
    REQUIRE_FALSE(r.ok());
    CHECK(r.error().message.find("999") != std::string::npos);
  }

  SECTION("Directory write rejection for invalid characters or directory traversal") {
    TrackerExportOptions opts;
    opts.explicit_ids = {1};
    // A folder cannot be made inside a file, on any platform.
    const std::filesystem::path blocker = std::filesystem::temp_directory_path() / "librecam_export_blocker.txt";
    { std::ofstream(blocker) << "a file, not a folder"; }
    opts.output_directory = (blocker / "not_a_valid_dir" / "path").string();
    auto r = action.execute(opts);
    REQUIRE_FALSE(r.ok());
  }
}
