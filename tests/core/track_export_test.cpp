#include "librecam/track_export.hpp"

#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <fstream>
#include <sstream>

using namespace librecam;

namespace {

Project sample_project() {
  Project p;
  p.camera = {.image_width = 100, .image_height = 50, .fx = 80, .fy = 80, .cx = 50, .cy = 25};
  Tracker a;
  a.id = 1;
  a.name = "rock, left";
  a.set_start(10, Vec2(10.0, 5.0));
  a.set_end(13, Vec2(13.0, 8.0));  // Anchors first: editing one invalidates results between.
  a.set_tracked(11, Vec2(11.0, 6.0));
  a.set_interpolated(12, Vec2(12.0, 7.0));
  a.quality[11] = 0.9;
  a.disable({12, 12});
  Tracker b;
  b.id = 2;
  b.set_start(11, Vec2(40.0, 20.0));
  b.set_tracked(12, Vec2(41.0, 20.5));
  b.set_tracked(13, Vec2(42.0, 21.0));
  b.invalidate(13);
  p.trackers = {a, b};
  p.points = {PointEntry{1, Vec3(1.0, 2.0, 3.0)}, PointEntry{2, Vec3(-1.0, 0.5, 4.0)}};
  return p;
}

std::vector<std::string> lines_of(const std::string& text) {
  std::vector<std::string> lines;
  std::istringstream in(text);
  for (std::string line; std::getline(in, line);) {
    lines.push_back(line);
  }
  return lines;
}

std::vector<std::string> data_lines(const std::string& text) {
  std::vector<std::string> out;
  for (const std::string& l : lines_of(text)) {
    if (!l.empty() && l[0] != '#') {
      out.push_back(l);
    }
  }
  return out;
}

}  // namespace

TEST_CASE("track_export: csv holds every usable sample with its state and quality",
          "[track_export]") {
  const auto files = export_tracks(sample_project(), TrackFormat::kCsv);
  REQUIRE(files.ok());
  REQUIRE(files.value().size() == 1);
  const std::vector<std::string> rows = data_lines(files.value()[0].text);
  // Header, then track 1 frames 10, 11, 13 (12 is disabled), track 2 frames 11, 12 (13 invalid).
  REQUIRE(rows.size() == 1 + 3 + 2);
  CHECK(rows[0] == "track,name,frame,x,y,state,quality");
  CHECK(rows[1] == "1,\"rock, left\",10,10.000000,5.000000,start,");
  CHECK(rows[2] == "1,\"rock, left\",11,11.000000,6.000000,tracked,0.900000");
  CHECK(rows[5] == "2,track2,12,41.000000,20.500000,tracked,");
  CHECK(files.value()[0].text.find(
            "# coordinates: origin top-left, centre of the top-left pixel") != std::string::npos);
}

TEST_CASE("track_export: selection, frame range and the include flags", "[track_export]") {
  ExportOptions only_two;
  only_two.ids = {2};
  const auto two = export_tracks(sample_project(), TrackFormat::kCsv, only_two);
  REQUIRE(two.ok());
  CHECK(data_lines(two.value()[0].text).size() == 1 + 2);

  ExportOptions everything;
  everything.include_invalid = true;
  everything.include_disabled = true;
  CHECK(data_lines(export_tracks(sample_project(), TrackFormat::kCsv, everything).value()[0].text)
            .size() == 1 + 4 + 3);

  ExportOptions window;
  window.frames = FrameRange{11, 11};
  CHECK(data_lines(export_tracks(sample_project(), TrackFormat::kCsv, window).value()[0].text)
            .size() == 1 + 2);

  ExportOptions missing;
  missing.ids = {1, 99};
  const auto bad = export_tracks(sample_project(), TrackFormat::kCsv, missing);
  REQUIRE_FALSE(bad.ok());
  CHECK(bad.error().message.find("99") != std::string::npos);
}

TEST_CASE("track_export: coordinate conventions", "[track_export]") {
  ExportOptions corner;
  corner.ids = {2};
  corner.coordinates = ExportCoordinates::kTopLeftCorner;
  CHECK(data_lines(export_tracks(sample_project(), TrackFormat::kCsv, corner).value()[0].text)[1] ==
        "2,track2,11,40.500000,20.500000,start,");
  corner.coordinates = ExportCoordinates::kBottomLeftCorner;  // Height 50: y' = 50 - (20 + 0.5).
  CHECK(data_lines(export_tracks(sample_project(), TrackFormat::kCsv, corner).value()[0].text)[1] ==
        "2,track2,11,40.500000,29.500000,start,");
}

TEST_CASE("track_export: wide csv, tsv, json and per-track ascii", "[track_export]") {
  const std::vector<std::string> wide =
      data_lines(export_tracks(sample_project(), TrackFormat::kCsvWide).value()[0].text);
  CHECK(wide[0] == "frame,1_x,1_y,2_x,2_y");
  CHECK(wide[1] == "10,10.000000,5.000000,,");  // Track 2 has no sample on frame 10.
  CHECK(wide[2] == "11,11.000000,6.000000,40.000000,20.000000");

  const std::string tsv = export_tracks(sample_project(), TrackFormat::kTsv).value()[0].text;
  CHECK(data_lines(tsv)[1].find('\t') != std::string::npos);
  CHECK(data_lines(tsv)[1].find("rock, left") != std::string::npos);  // The name keeps its comma.

  const auto json_file = export_tracks(sample_project(), TrackFormat::kJson);
  const nlohmann::json j = nlohmann::json::parse(json_file.value()[0].text);
  CHECK(j["tracks"].size() == 2);
  CHECK(j["tracks"][0]["samples"].size() == 3);
  CHECK(j["coordinates"] == "internal");

  const auto ascii = export_tracks(sample_project(), TrackFormat::kAscii);
  REQUIRE(ascii.value().size() == 2);
  CHECK(ascii.value()[0].name == "track_1_rock__left.txt");
  CHECK(data_lines(ascii.value()[0].text)[0] == "10 10.000000 5.000000");
}

TEST_CASE("track_export: the compositor file is always bottom-left", "[track_export]") {
  const auto files = export_tracks(sample_project(), TrackFormat::kCompositor);
  REQUIRE(files.ok());
  REQUIRE(files.value().size() == 1);
  const std::string& text = files.value()[0].text;
  CHECK(text.find("# track track2\n# frame x y\n11 40.500000 29.500000\n") != std::string::npos);
  CHECK(text.find("origin bottom-left corner") != std::string::npos);
}

TEST_CASE("track_export: plain tracks export when the project has no trackers", "[track_export]") {
  Project p;
  p.camera = {.image_width = 10, .image_height = 10};
  p.tracks.push_back(Track{.id = 4, .observations = {{3, Vec2(1.0, 2.0)}, {5, Vec2(2.0, 3.0)}}});
  const auto files = export_tracks(p, TrackFormat::kCsv);
  REQUIRE(files.ok());
  CHECK(data_lines(files.value()[0].text).size() == 3);
}

TEST_CASE("track_export: points in every format, all or selected", "[track_export]") {
  const Project p = sample_project();
  CHECK(data_lines(export_points(p, PointFormat::kCsv).value().text).size() == 3);
  ExportOptions one;
  one.ids = {2};
  const auto csv = export_points(p, PointFormat::kCsv, one);
  REQUIRE(csv.ok());
  CHECK(data_lines(csv.value().text)[1] == "2,track2,-1.000000,0.500000,4.000000");
  CHECK(export_points(p, PointFormat::kXyz).value().text ==
        "1.000000 2.000000 3.000000\n-1.000000 0.500000 4.000000\n");
  CHECK(export_points(p, PointFormat::kObj).value().text.find("v 1.000000 2.000000 3.000000") !=
        std::string::npos);
  const std::string ply = export_points(p, PointFormat::kPly).value().text;
  CHECK(ply.find("element vertex 2") != std::string::npos);
  CHECK(ply.find("end_header") != std::string::npos);
  CHECK(nlohmann::json::parse(export_points(p, PointFormat::kJson).value().text)["points"].size() ==
        2);

  Project unsolved = p;
  unsolved.points.pop_back();
  ExportOptions asked;
  asked.ids = {2};
  const auto none = export_points(unsolved, PointFormat::kCsv, asked);
  REQUIRE_FALSE(none.ok());
  CHECK(none.error().message.find("not been solved") != std::string::npos);
}

TEST_CASE("track_export: files are written inside the directory only", "[track_export]") {
  const std::filesystem::path dir = std::filesystem::temp_directory_path() / "librecam_export_test";
  std::filesystem::remove_all(dir);
  const auto files = export_tracks(sample_project(), TrackFormat::kAscii);
  REQUIRE(write_exported(dir, files.value()).ok());
  std::ifstream in(dir / "track_2_track2.txt");
  CHECK(static_cast<bool>(in));
  CHECK_FALSE(write_exported(dir, {{"../escape.txt", "x"}}).ok());
  CHECK_FALSE(write_exported(dir, {{"a/b.txt", "x"}}).ok());
}

TEST_CASE("track_export: JSON tracks go where the user points them", "[track_export]") {
  const std::filesystem::path dir = std::filesystem::temp_directory_path() / "librecam_export_data_test";
  std::filesystem::remove_all(dir);
  REQUIRE(write_exported(dir, {{"tracks.json", "{}"}, {"tracks.csv", "a"}}).ok());
  CHECK(std::filesystem::exists(dir / "tracks.json"));
  CHECK_FALSE(std::filesystem::exists(dir / ".data"));
  CHECK(std::filesystem::exists(dir / "tracks.csv"));
  std::filesystem::remove_all(dir);
}
