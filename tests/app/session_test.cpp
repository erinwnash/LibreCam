// Headless test of the plate session: open an image sequence, track it, solve it from nothing and
// read the markers back per frame. This is the path the desktop window drives.
#include "session/session.hpp"

#include <OpenImageIO/imageio.h>

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <vector>

namespace {

namespace fs = std::filesystem;

constexpr int kW = 200;
constexpr int kH = 150;
constexpr double kFocal = 260.0;
constexpr int kFrames = 8;
constexpr double kSlope = 0.3;
constexpr double kDepth = 6.0;
constexpr double kTexels = 50.0;

double texture(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.41 * x + 0.5) * std::cos(0.37 * y) +
         0.14 * std::sin(0.29 * x - 0.47 * y + 1.3) + 0.10 * std::cos(0.53 * x + 0.33 * y) +
         0.06 * std::sin(0.71 * y - 0.2);
}

// Sideways move with a little push in, no rotation, looking at a tilted plane.
void write_plate(const fs::path& dir) {
  fs::create_directories(dir);
  const double cx = 0.5 * (kW - 1);
  const double cy = 0.5 * (kH - 1);
  for (int f = 0; f < kFrames; ++f) {
    const double c0 = 0.05 * f;
    const double c1 = 0.01 * f;
    const double c2 = 0.02 * f;
    std::vector<unsigned short> px(static_cast<std::size_t>(kW) * kH * 3);
    for (int v = 0; v < kH; ++v) {
      for (int u = 0; u < kW; ++u) {
        const double dx = (u - cx) / kFocal;
        const double dy = (v - cy) / kFocal;
        const double s = (kDepth + kSlope * c0 - c2) / (1.0 - kSlope * dx);
        const double x = c0 + s * dx;
        const double y = c1 + s * dy;
        const auto g = static_cast<unsigned short>(
            std::lround(std::clamp(texture(kTexels * x, kTexels * y), 0.0, 1.0) * 65535.0));
        for (int c = 0; c < 3; ++c) {
          px[(static_cast<std::size_t>(v) * kW + u) * 3 + c] = g;
        }
      }
    }
    char name[64];
    std::snprintf(name, sizeof(name), "shot.%04d.png", f + 1);
    auto out = OIIO::ImageOutput::create((dir / name).string());
    OIIO::ImageSpec spec(kW, kH, 3, OIIO::TypeDesc::UINT16);
    REQUIRE(out->open((dir / name).string(), spec));
    REQUIRE(out->write_image(OIIO::TypeDesc::UINT16, px.data()));
    out->close();
  }
}

struct Scratch {
  fs::path path = fs::temp_directory_path() / "librecam_session_test";
  Scratch() {
    fs::remove_all(path);
  }
  ~Scratch() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
  Scratch(const Scratch&) = delete;
  Scratch& operator=(const Scratch&) = delete;
};

}  // namespace

TEST_CASE("session: a missing sequence is an error and leaves the session empty", "[session]") {
  librecam::Session session;
  CHECK_FALSE(session.open_sequence("/nonexistent/shot.%04d.png").ok());
  CHECK_FALSE(session.has_sequence());
  CHECK(session.markers_at(0).empty());
  CHECK_FALSE(session.track({}, 0, nullptr).ok());
  CHECK_FALSE(session.solve().ok());
}

TEST_CASE("session: track then solve a plate from nothing", "[session]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.has_sequence());
  CHECK(session.first_frame() == 1);
  CHECK(session.last_frame() == kFrames);
  CHECK(session.project().camera.image_width == kW);
  CHECK(session.project().camera.source == librecam::ParamSource::kEstimated);

  std::vector<double> fractions;
  const auto tracked = session.track({}, 0, [&](const std::string&, double f) {
    fractions.push_back(f);
  });
  REQUIRE(tracked.ok());
  CHECK(tracked.value().tracks >= 15);
  REQUIRE_FALSE(fractions.empty());
  CHECK(fractions.back() <= 1.0);

  const auto markers = session.markers_at(kFrames);
  CHECK(markers.size() >= 10);
  for (const auto& m : markers) {
    CHECK(m.x >= 0.0);
    CHECK(m.x < kW);
    CHECK(m.y >= 0.0);
    CHECK(m.y < kH);
    CHECK_FALSE(m.solved);  // nothing solved yet
  }

  const auto solved = session.solve();
  REQUIRE(solved.ok());
  CHECK(solved.value().registered_frames == kFrames);
  CHECK(solved.value().rms_px < 1.5);
  CHECK(session.project().poses.size() == static_cast<std::size_t>(kFrames));
  CHECK(session.health().has_value());
  CHECK(session.health().value_or(librecam::HealthReport{}).registered_frames == kFrames);
  const auto rows = session.track_rows();
  CHECK(rows.size() == session.project().tracks.size());
  int solved_rows = 0;
  for (const auto& r : rows) {
    solved_rows += r.solved ? 1 : 0;
    CHECK(r.length >= 2);
  }
  CHECK(solved_rows >= 10);
  int solved_markers = 0;
  for (const auto& m : session.markers_at(kFrames)) {
    solved_markers += m.solved ? 1 : 0;
  }
  CHECK(solved_markers >= 10);
}

TEST_CASE("session: save and reload keeps the tracks", "[session]") {
  Scratch scratch;
  write_plate(scratch.path / "plate");
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path / "plate").ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  const auto before = session.project().tracks.size();
  REQUIRE(session.save(scratch.path / "p.json").ok());
  librecam::Session other;
  REQUIRE(other.load(scratch.path / "p.json").ok());
  CHECK(other.project().tracks.size() == before);
}

TEST_CASE("session: a manual tracker is followed by the next track", "[session]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  CHECK_FALSE(session.add_tracker(1, 10, 10).ok());  // no sequence yet
  REQUIRE(session.open_sequence(scratch.path).ok());
  CHECK_FALSE(session.add_tracker(99, 10, 10).ok());
  CHECK_FALSE(session.add_tracker(1, -1, 10).ok());
  CHECK_FALSE(session.add_tracker(1, 10, kH).ok());
  const auto first = session.add_tracker(1, 100, 75);
  const auto second = session.add_tracker(1, 60, 50);
  REQUIRE(first.ok());
  REQUIRE(second.ok());
  CHECK(first.value() != second.value());
  CHECK(session.markers_at(1).size() == 2);  // visible before any tracking
  REQUIRE(session.track({}, 0, nullptr).ok());
  bool followed = false;
  for (const auto& t : session.project().tracks) {
    if (t.id == first.value()) {
      followed = t.observations.size() >= 4;
    }
  }
  CHECK(followed);
}

TEST_CASE("session: removing a tracker drops its track and point, and an unknown id is an error",
          "[session]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  const auto rows = session.track_rows();
  REQUIRE_FALSE(rows.empty());
  const int id = rows.front().id;
  CHECK(session.remove_tracker(id).ok());
  CHECK(session.track_rows().size() == rows.size() - 1);
  for (const auto& r : session.track_rows()) {
    CHECK(r.id != id);
  }
  for (const auto& p : session.project().points) {
    CHECK(p.track_id != id);
  }
  CHECK_FALSE(session.remove_tracker(id).ok());
  CHECK_FALSE(session.remove_tracker(987654).ok());
  // A new track set makes the old health report stale.
  REQUIRE(session.track({}, 0, nullptr).ok());
  CHECK_FALSE(session.health().has_value());
}
