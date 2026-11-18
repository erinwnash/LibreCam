#include "librecam/track_import.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "librecam/track_export.hpp"

using Catch::Approx;
using librecam::ExportCoordinates;
using librecam::TrackFormat;
using librecam::Vec2;

namespace {

librecam::Project two_trackers() {
  librecam::Project p;
  p.camera.image_width = 200;
  p.camera.image_height = 100;
  for (int id : {3, 8}) {
    librecam::Tracker t;
    t.id = id;
    t.name = id == 3 ? "left eye" : "right";
    t.set_key(1, Vec2(10.0 * id, 20.0));
    for (int f = 2; f <= 5; ++f) {
      REQUIRE(t.set_tracked(f, Vec2(10.0 * id + f, 20.0 + 0.5 * f)));
    }
    p.trackers.push_back(t);
  }
  return p;
}

// Each format the exporter writes reads back to the same positions, in the project's convention,
// whatever convention the file was written in (the file says which).
void round_trip(TrackFormat format, ExportCoordinates coordinates) {
  const librecam::Project p = two_trackers();
  librecam::ExportOptions options;
  options.coordinates = coordinates;
  const auto files = librecam::export_tracks(p, format, options);
  REQUIRE(files.ok());
  std::vector<librecam::ImportedTrack> all;
  for (const auto& file : files.value()) {
    const auto read = librecam::import_tracks(file.text, ExportCoordinates::kInternal, p.camera.image_height);
    REQUIRE(read.ok());
    all.insert(all.end(), read.value().begin(), read.value().end());
  }
  REQUIRE(all.size() == 2);
  for (const auto& t : all) {
    REQUIRE(t.positions.size() == 5);
    CHECK(t.positions.front().first == 1);
    const bool first = t.positions.front().second.x() < 50.0;
    const double base = first ? 30.0 : 80.0;
    CHECK(t.positions.back().second.x() == Approx(base + 5.0));
    CHECK(t.positions.back().second.y() == Approx(22.5));
  }
}

}  // namespace

TEST_CASE("track import: every 2D export format reads back", "[core][track_import]") {
  round_trip(TrackFormat::kCsv, ExportCoordinates::kInternal);
  round_trip(TrackFormat::kTsv, ExportCoordinates::kTopLeftCorner);
  round_trip(TrackFormat::kCsvWide, ExportCoordinates::kInternal);
  round_trip(TrackFormat::kJson, ExportCoordinates::kBottomLeftCorner);
  round_trip(TrackFormat::kAscii, ExportCoordinates::kTopLeftCorner);
  round_trip(TrackFormat::kCompositor, ExportCoordinates::kInternal);
}

TEST_CASE("track import: a file without a convention uses the one asked for", "[core][track_import]") {
  const auto read = librecam::import_tracks("1 10.5 90.5\n2 11.5 89.5\n", ExportCoordinates::kBottomLeftCorner, 100);
  REQUIRE(read.ok());
  REQUIRE(read.value().size() == 1);
  CHECK(read.value().front().positions.front().second.x() == Approx(10.0));
  CHECK(read.value().front().positions.front().second.y() == Approx(9.0));
}

TEST_CASE("track import: names come from the file", "[core][track_import]") {
  const auto read = librecam::import_tracks("track,name,frame,x,y\n1,\"a, b\",4,1.5,2.5\n1,\"a, b\",5,2,3\n",
                                            ExportCoordinates::kInternal, 100);
  REQUIRE(read.ok());
  REQUIRE(read.value().size() == 1);
  CHECK(read.value().front().name == "a, b");
  CHECK(read.value().front().positions.size() == 2);
}

TEST_CASE("track import: text that is not a track file is refused", "[core][track_import]") {
  CHECK_FALSE(librecam::import_tracks("hello world\n", ExportCoordinates::kInternal, 100).ok());
  CHECK_FALSE(librecam::import_tracks("", ExportCoordinates::kInternal, 100).ok());
}
