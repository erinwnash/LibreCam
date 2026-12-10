// Headless test of the plate session: open an image sequence, track it, solve it from nothing and
// read the markers back per frame. This is the path the desktop window drives.
#include "session/session.hpp"

#include "librecam/image_source.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/export/alembic.hpp"
#include "librecam/export/usd.hpp"

#include <OpenImageIO/imageio.h>

#include <atomic>
#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>
#include <numbers>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <chrono>
#include <sstream>
#include <string>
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

// A folder of its own per test case, so cases may run side by side (ctest -j).
struct Scratch {
  fs::path path;
  Scratch() {
    static std::atomic<int> counter{0};
    path = fs::temp_directory_path() /
           ("librecam_session_test_" +
            std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "_" +
            std::to_string(counter++));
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

TEST_CASE("session: cancelling a track or a solve stops it and leaves the session as it was",
          "[session][cancel]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());

  // Cancel part-way through tracking: it stops where it is and keeps what was already tracked.
  std::atomic<bool> stop{false};
  const auto stopped = session.track({}, 0, [&](const std::string& stage, double f) {
    if (stage == "tracking" && f > 0.5) {
      stop = true;
    }
  }, &stop);
  REQUIRE(stopped.ok());
  CHECK(stopped.value().cancelled);
  CHECK(session.project().tracks.size() == static_cast<std::size_t>(stopped.value().tracks));

  // The same session tracks fine afterwards, and a solve cancelled before it starts changes nothing.
  REQUIRE(session.track({}, 0, nullptr).ok());
  const std::size_t tracks = session.project().tracks.size();
  std::atomic<bool> already{true};
  librecam::PipelineOptions options;
  options.cancel = &already;
  const auto solve_stopped = session.solve(options);
  REQUIRE_FALSE(solve_stopped.ok());
  CHECK(librecam::is_cancelled(solve_stopped.error()));
  CHECK(session.project().poses.empty());
  CHECK_FALSE(session.health().has_value());
  CHECK(session.project().tracks.size() == tracks);

  // And a solve that is not cancelled still works on the same session.
  CHECK(session.solve().ok());
}

namespace {

// The longest track of a tracked session, so an edit has frames on both sides of it.
int longest_track(const librecam::Session& session) {
  int best = -1;
  int length = 0;
  for (const auto& r : session.track_rows()) {
    if (r.length > length) {
      length = r.length;
      best = r.id;
    }
  }
  return best;
}

librecam::Vec2 marker_of(const librecam::Session& session, int frame, int id) {
  for (const auto& m : session.markers_at(frame)) {
    if (m.track_id == id) {
      return {m.x, m.y};
    }
  }
  return {-1.0, -1.0};
}

}  // namespace

TEST_CASE("session: a tracker moves by whole and fractional pixels, undoes, and tracks again",
          "[session][edit]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  const int id = longest_track(session);
  REQUIRE(id > 0);
  const int frame = (session.first_frame() + session.last_frame()) / 2;
  const librecam::Vec2 original = marker_of(session, frame, id);
  REQUIRE(original.x() >= 0.0);
  const std::size_t tracks = session.project().tracks.size();
  const auto row = [&] {
    for (const auto& r : session.track_rows()) {
      if (r.id == id) {
        return r;
      }
    }
    return librecam::TrackRow{};
  };
  const int invalid_before = row().invalid;
  const int length_before = row().length;
  const librecam::Vec2 next_old = marker_of(session, frame + 1, id);

  // A whole pixel, then a tenth of one: the position is exactly what was asked for, and it is a key.
  REQUIRE(session.set_tracker_position(id, frame, original + librecam::Vec2(1.0, 0.0)).ok());
  CHECK(marker_of(session, frame, id).x() == Catch::Approx(original.x() + 1.0).margin(1e-12));
  REQUIRE(session.set_tracker_position(id, frame, original + librecam::Vec2(1.1, -0.1)).ok());
  CHECK(marker_of(session, frame, id).x() == Catch::Approx(original.x() + 1.1).margin(1e-12));
  CHECK(marker_of(session, frame, id).y() == Catch::Approx(original.y() - 0.1).margin(1e-12));
  CHECK(session.edited_since_solve());
  CHECK(session.project().tracks.size() == tracks);
  const librecam::TrackRow edited = row();
  CHECK(std::count(edited.key_frames.begin(), edited.key_frames.end(), frame) == 1);
  // Nothing vanishes: the frames around the key are shifted with it and kept as filled in, until
  // they are tracked again.
  CHECK(edited.invalid == invalid_before);
  CHECK(edited.interpolated > 0);
  CHECK(edited.length == length_before);
  const int next_frame = frame + 1;
  const librecam::Vec2 next_before_edit = next_old;
  const librecam::Vec2 next_after_edit = marker_of(session, next_frame, id);
  const double shifted = (next_after_edit - next_before_edit).norm();
  CHECK(shifted > 0.0);  // it moved with the key
  CHECK(shifted < 1.1 * (librecam::Vec2(1.1, -0.1)).norm());  // by no more than the key did

  // Undo twice returns to the start; the marker is where it was.
  CHECK(session.undo_edit());
  CHECK(session.undo_edit());
  CHECK(marker_of(session, frame, id).x() == Catch::Approx(original.x()).margin(1e-12));
  CHECK_FALSE(session.undo_edit());

  // Edit again, then track that one tracker: the key is kept exactly and frames come back. A whole
  // pixel off is the same pattern, so every frame is found again.
  REQUIRE(session.set_tracker_position(id, frame, original + librecam::Vec2(1.0, 0.0)).ok());
  const auto tracked = session.retrack(id);
  REQUIRE(tracked.ok());
  CHECK(tracked.value() > 0);
  CHECK(row().invalid <= invalid_before);  // nothing is left waiting that was not already lost
  CHECK(marker_of(session, frame, id).x() == Catch::Approx(original.x() + 1.0).margin(1e-12));

  // A key a fraction of a pixel off may be refused by the matcher's own forward-backward check on
  // this repetitive texture; the key itself is still held and what it refused is shown as lost,
  // where it was last expected, not hidden and not guessed.
  REQUIRE(session.set_tracker_position(id, frame, original + librecam::Vec2(0.3, 0.2)).ok());
  REQUIRE(session.retrack(id).ok());
  CHECK(marker_of(session, frame, id).x() == Catch::Approx(original.x() + 0.3).margin(1e-12));
  int lost_frame = -1;
  for (const auto& [f, smp] : session.tracker(id)->samples()) {
    if (smp.state == librecam::TrackerState::kInvalid) {
      lost_frame = f;
    }
  }
  if (lost_frame >= 0) {
    bool lost_shown = false;
    for (const auto& m : session.markers_at(lost_frame)) {
      lost_shown = lost_shown || (m.track_id == id && m.lost);
    }
    CHECK(lost_shown);
  }
  for (const auto& m : session.markers_at(frame)) {
    CHECK_FALSE((m.track_id == id && m.lost));  // the key itself is never lost
  }

  // A key can be taken back; outside the image or an unknown tracker is an error.
  CHECK(session.clear_tracker_key(id, frame).ok());
  CHECK_FALSE(session.clear_tracker_key(id, frame).ok());
  CHECK_FALSE(session.set_tracker_position(id, frame, librecam::Vec2(-3.0, 4.0)).ok());
  CHECK_FALSE(session.set_tracker_position(9999, frame, librecam::Vec2(10.0, 10.0)).ok());
  CHECK_FALSE(session.set_tracker_position(id, 999, librecam::Vec2(10.0, 10.0)).ok());
}

TEST_CASE("session: tracking again cancels cleanly and keeps the tracker as it was", "[session][edit][cancel]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  const int id = longest_track(session);
  const int frame = session.first_frame() + 2;
  const librecam::Vec2 original = marker_of(session, frame, id);
  REQUIRE(session.set_tracker_position(id, frame, original + librecam::Vec2(2.0, 0.0)).ok());
  const auto before = session.project().trackers;
  std::atomic<bool> stop{true};
  const auto stopped = session.retrack(id, nullptr, &stop);
  REQUIRE_FALSE(stopped.ok());
  CHECK(librecam::is_cancelled(stopped.error()));
  const auto* after = session.tracker(id);
  REQUIRE(after != nullptr);
  const auto same = std::find_if(before.begin(), before.end(), [id](const auto& t) { return t.id == id; });
  REQUIRE(same != before.end());
  CHECK(after->samples().size() == same->samples().size());
}

TEST_CASE("session: a track weight is kept, saved, and 0 leaves the track out of the solve",
          "[session][weights]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  const int id = longest_track(session);
  CHECK_FALSE(session.set_track_weight(id, -1.0).ok());
  CHECK_FALSE(session.set_track_weight(424242, 1.0).ok());
  REQUIRE(session.set_track_weight(id, 0.0).ok());
  const std::size_t tracks = session.project().tracks.size();
  const auto solved = session.solve();
  REQUIRE(solved.ok());
  CHECK(session.project().tracks.size() == tracks);  // switched off, not deleted
  bool found = false;
  for (const auto& r : session.track_rows()) {
    if (r.id == id) {
      found = true;
      CHECK(r.weight == 0.0);
      // It took no part in the solve (the solve's own point count leaves it out); it may still be placed in
      // the scene afterwards as a passive point, which is what "solved" means in the row.
    }
  }
  CHECK(found);
  REQUIRE(session.health().has_value());
  CHECK(session.health()->points < static_cast<int>(tracks));

  // The weight survives a save and a load.
  const fs::path file = scratch.path / "project.json";
  REQUIRE(session.save(file).ok());
  librecam::Session again;
  REQUIRE(again.load(file).ok());
  for (const auto& r : again.track_rows()) {
    if (r.id == id) {
      CHECK(r.weight == 0.0);
    }
  }

  // Half a weight still solves, and one track at weight 0 among all of them is not required.
  REQUIRE(session.set_track_weight(id, 0.5).ok());
  CHECK(session.solve().ok());
}

TEST_CASE("session: each track reports its own fit error after a solve", "[session][rows]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  for (const auto& r : session.track_rows()) {
    CHECK(r.rms_px < 0.0);  // nothing solved: no fit to report
    CHECK(r.has_tracker);
    CHECK(r.first_frame >= session.first_frame());
    CHECK_FALSE(r.ranges.empty());
    CHECK(r.tracked + static_cast<int>(r.key_frames.size()) + r.interpolated == r.length);
  }
  const auto solved = session.solve();
  REQUIRE(solved.ok());
  double sum_sq = 0.0;
  int n = 0;
  for (const auto& r : session.track_rows()) {
    if (r.solved) {
      CHECK(r.rms_px >= 0.0);
      CHECK(r.max_px >= r.rms_px - 1e-12);
      sum_sq += r.rms_px * r.rms_px * r.length;
      n += r.length;
    }
  }
  REQUIRE(n > 0);
  // A track's error is the distance between where it was seen and where the solve puts it; the
  // solve's own RMS is per image axis, so the two differ by the square root of two.
  CHECK(std::sqrt(sum_sq / n / 2.0) == Catch::Approx(solved.value().rms_px).epsilon(0.1).margin(0.02));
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

TEST_CASE("session: a tracker's pattern and search boxes take any rectangle and undo", "[session][edit]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const auto added = session.add_tracker(1, 100, 75);
  REQUIRE(added.ok());
  const int id = added.value();
  const librecam::TrackerRegion before_pattern = session.tracker(id)->pattern;
  const librecam::TrackerRegion before_search = session.tracker(id)->search;

  REQUIRE(session.set_tracker_regions(id, {6.0, 10.0}, {20.0, 30.0}).ok());
  CHECK(session.tracker(id)->pattern.half_width == 6.0);
  CHECK(session.tracker(id)->pattern.half_height == 10.0);
  CHECK(session.tracker(id)->search.half_width == 20.0);
  CHECK(session.tracker(id)->search.half_height == 30.0);

  // A pattern that does not fit inside the search box, or is tiny, is refused and changes nothing.
  CHECK_FALSE(session.set_tracker_regions(id, {25.0, 10.0}, {20.0, 30.0}).ok());
  CHECK_FALSE(session.set_tracker_regions(id, {6.0, 31.0}, {20.0, 30.0}).ok());
  CHECK_FALSE(session.set_tracker_regions(id, {1.0, 10.0}, {20.0, 30.0}).ok());
  CHECK_FALSE(session.set_tracker_regions(999, {6.0, 10.0}, {20.0, 30.0}).ok());
  CHECK(session.tracker(id)->pattern.half_width == 6.0);

  CHECK(session.undo_edit());
  CHECK(session.tracker(id)->pattern.half_width == before_pattern.half_width);
  CHECK(session.tracker(id)->pattern.half_height == before_pattern.half_height);
  CHECK(session.tracker(id)->search.half_width == before_search.half_width);
  CHECK(session.tracker(id)->search.half_height == before_search.half_height);
}

// A few frames of one soft bright spot at a known centre on a flat grey plate.
static void write_blob_plate(const std::filesystem::path& dir, double bx, double by) {
  std::filesystem::create_directories(dir);
  for (int f = 0; f < 3; ++f) {
    std::vector<unsigned short> px(static_cast<std::size_t>(kW) * kH * 3);
    for (int v = 0; v < kH; ++v) {
      for (int u = 0; u < kW; ++u) {
        const double r2 = (u - bx) * (u - bx) + (v - by) * (v - by);
        const double g = 0.15 + 0.7 * std::exp(-r2 / (2.0 * 4.0 * 4.0));
        const auto s = static_cast<unsigned short>(std::lround(std::clamp(g, 0.0, 1.0) * 65535.0));
        for (int c = 0; c < 3; ++c) {
          px[(static_cast<std::size_t>(v) * kW + u) * 3 + c] = s;
        }
      }
    }
    char name[64];
    std::snprintf(name, sizeof(name), "blob.%04d.png", f + 1);
    auto out = OIIO::ImageOutput::create((dir / name).string());
    OIIO::ImageSpec spec(kW, kH, 3, OIIO::TypeDesc::UINT16);
    REQUIRE(out->open((dir / name).string(), spec));
    REQUIRE(out->write_image(OIIO::TypeDesc::UINT16, px.data()));
    out->close();
  }
}

TEST_CASE("session: a tracker switches mode keeping its boxes, and grab re-locks it onto the spot",
          "[session][edit]") {
  Scratch scratch;
  constexpr double kBx = 100.3;
  constexpr double kBy = 70.6;
  write_blob_plate(scratch.path, kBx, kBy);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const auto added = session.add_tracker(1, 103.0, 68.0);  // a few pixels off the spot
  REQUIRE(added.ok());
  const int id = added.value();
  REQUIRE(session.set_tracker_regions(id, {12.0, 10.0}, {22.0, 24.0}).ok());
  CHECK(session.tracker(id)->mode == librecam::TrackerMode::kPattern);

  // Switching mode changes the mode only, and undoes.
  REQUIRE(session.set_tracker_mode(id, librecam::TrackerMode::kMarker).ok());
  CHECK(session.tracker(id)->mode == librecam::TrackerMode::kMarker);
  CHECK(session.tracker(id)->pattern.half_width == 12.0);
  CHECK(session.tracker(id)->pattern.half_height == 10.0);
  CHECK(session.tracker(id)->search.half_width == 22.0);
  CHECK(session.tracker(id)->search.half_height == 24.0);
  CHECK_FALSE(session.set_tracker_mode(999, librecam::TrackerMode::kCorner).ok());
  CHECK(session.undo_edit());
  CHECK(session.tracker(id)->mode == librecam::TrackerMode::kPattern);
  REQUIRE(session.set_tracker_mode(id, librecam::TrackerMode::kMarker).ok());

  // Grab: a marker tracker snaps onto the spot and the frame becomes a key there.
  const auto grabbed = session.grab(id, 1);
  REQUIRE(grabbed.ok());
  CHECK(grabbed.value().snapped);
  CHECK(grabbed.value().position.x() == Catch::Approx(kBx).margin(0.3));
  CHECK(grabbed.value().position.y() == Catch::Approx(kBy).margin(0.3));
  const auto key = session.tracker(id)->sample(1);
  REQUIRE(key.has_value());
  // Frame 1 is where the tracker starts, so the anchor keeps its start role; elsewhere it is a key.
  CHECK((key->state == librecam::TrackerState::kStart || key->state == librecam::TrackerState::kUserKey));
  CHECK(key->position.x() == Catch::Approx(kBx).margin(0.3));

  // A pattern tracker has no per-frame detector: grab keeps the position and still places the key.
  REQUIRE(session.set_tracker_mode(id, librecam::TrackerMode::kPattern).ok());
  const auto kept = session.grab(id, 1);
  REQUIRE(kept.ok());
  CHECK_FALSE(kept.value().snapped);
  CHECK(kept.value().position.x() == Catch::Approx(grabbed.value().position.x()).margin(1e-9));

  CHECK_FALSE(session.grab(999, 1).ok());
}

TEST_CASE("session: the auto-track preview shows the features a run would start from", "[session]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  CHECK_FALSE(session.preview_features(1, {}).ok());  // no sequence yet
  REQUIRE(session.open_sequence(scratch.path).ok());
  CHECK_FALSE(session.preview_features(99, {}).ok());

  const librecam::track::AutotrackSettings few =
      librecam::track::autotrack_settings_for(kW, kH, 12);
  const auto small = session.preview_features(1, few);
  REQUIRE(small.ok());
  CHECK(!small.value().empty());
  CHECK(small.value().size() <= 12);
  const librecam::track::AutotrackSettings many =
      librecam::track::autotrack_settings_for(kW, kH, 40);
  const auto large = session.preview_features(1, many);
  REQUIRE(large.ok());
  CHECK(large.value().size() >= small.value().size());  // a bigger target never shows fewer
  CHECK(large.value().size() <= 40);
  for (const auto& p : large.value()) {
    CHECK(p.x() >= many.pattern_half);
    CHECK(p.y() >= many.pattern_half);
    CHECK(p.x() <= kW - 1 - many.pattern_half);
    CHECK(p.y() <= kH - 1 - many.pattern_half);
  }
  // No two are closer than the spacing, and asking again gives the same picture.
  for (std::size_t i = 0; i < large.value().size(); ++i) {
    for (std::size_t j = i + 1; j < large.value().size(); ++j) {
      CHECK((large.value()[i] - large.value()[j]).norm() >= many.min_distance_px - 1e-9);
    }
  }
  const auto again = session.preview_features(1, many);
  REQUIRE(again.ok());
  REQUIRE(again.value().size() == large.value().size());
  CHECK(again.value().front().x() == large.value().front().x());
}

TEST_CASE("session: tracking can be limited to a frame range", "[session]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::track::AutotrackSettings settings = librecam::track::autotrack_settings_for(kW, kH, 20);
  settings.min_track_length = 2;
  const auto extent = [&](std::optional<librecam::FrameRange> range) {
    librecam::Session session;
    REQUIRE(session.open_sequence(scratch.path).ok());
    session.set_track_range(range);
    REQUIRE(session.track(settings, 0, nullptr).ok());
    int lo = 1 << 30;
    int hi = -(1 << 30);
    for (const librecam::Tracker& t : session.project().trackers) {
      if (!t.samples().empty()) {
        lo = std::min(lo, t.samples().begin()->first);
        hi = std::max(hi, t.samples().rbegin()->first);
      }
    }
    return std::make_pair(lo, hi);
  };
  const auto whole = extent(std::nullopt);
  CHECK(whole.first <= 2);
  CHECK(whole.second >= 7);
  const auto part = extent(librecam::FrameRange{3, 6});
  CHECK(part.first >= 3);   // nothing starts before the range ...
  CHECK(part.second <= 6);  // ... and nothing runs past it

  librecam::Session session;
  CHECK_FALSE(session.track_range().has_value());
  session.set_track_range(librecam::FrameRange{5, 2});  // backwards is no range
  CHECK_FALSE(session.track_range().has_value());
}

TEST_CASE("session: widening the frame range extends the tracks into the new frames", "[session]") {
  Scratch scratch;
  write_plate(scratch.path);
  const auto whole = librecam::Session::probe_range(scratch.path);
  REQUIRE(whole.ok());
  const int lo = whole.value().first;
  const int hi = whole.value().second;
  REQUIRE(hi - lo >= 6);

  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path, std::make_pair(lo + 2, hi - 2)).ok());
  REQUIRE(session.first_frame() == lo + 2);
  const auto id = session.add_tracker(lo + 3, 100.0, 75.0);
  REQUIRE(id.ok());
  REQUIRE(session.retrack(id.value()).ok());
  const auto span_of = [&] {
    const librecam::Tracker* t = session.tracker(id.value());
    REQUIRE(t != nullptr);
    return std::make_pair(t->samples().begin()->first, t->samples().rbegin()->first);
  };
  const auto before = span_of();
  CHECK(before.first <= lo + 3);  // a hand-placed point is tracked both ways, to the range start

  REQUIRE(session.set_frame_range(lo, hi).ok());  // the project survives the new range
  CHECK(session.first_frame() == lo);
  CHECK(session.last_frame() == hi);
  REQUIRE(session.tracker(id.value()) != nullptr);
  const auto added = session.extend_trackers();
  REQUIRE(added.ok());
  const auto after = span_of();
  CHECK(after.first <= before.first);
  CHECK(after.second >= before.second);
  CHECK(added.value() == (before.first - after.first) + (after.second - before.second));

  CHECK_FALSE(session.set_frame_range(hi + 50, hi + 60).ok());  // nothing there: an error, no change
  CHECK(session.first_frame() == lo);
}

TEST_CASE("session: a tracker's key on a frame can be deleted, and undone", "[session][edit]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const auto added = session.add_tracker(1, 100, 75);
  REQUIRE(added.ok());
  const int id = added.value();
  REQUIRE(session.track({}, 0, nullptr).ok());
  // Key it on frame 4 (a move there makes a key), then take the key away again.
  REQUIRE(session.set_tracker_position(id, 4, librecam::Vec2(105.0, 76.0)).ok());
  REQUIRE(session.tracker(id)->sample(4).has_value());
  CHECK(session.tracker(id)->sample(4)->state == librecam::TrackerState::kUserKey);
  REQUIRE(session.remove_tracker_key(id, 4).ok());
  const auto after = session.tracker(id)->sample(4);
  CHECK((!after.has_value() || after->state != librecam::TrackerState::kUserKey));
  CHECK(session.undo_edit());
  CHECK(session.tracker(id)->sample(4)->state == librecam::TrackerState::kUserKey);
  // A start is not a key; a frame with no key says so.
  REQUIRE(session.set_tracker_start(id, 1, true).ok());
  CHECK_FALSE(session.remove_tracker_key(id, 1).ok());
  CHECK_FALSE(session.remove_tracker_key(id, 6).ok());
  CHECK_FALSE(session.remove_tracker_key(999, 4).ok());
}

TEST_CASE("session: keys can be cleared forward and backward, ends set and cleared, then tracked on",
          "[session][edit]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const int lo = session.first_frame();
  const int hi = session.last_frame();
  REQUIRE(hi - lo >= 6);
  const auto added = session.add_tracker(lo + 3, 100, 75);
  REQUIRE(added.ok());
  const int id = added.value();
  REQUIRE(session.retrack(id).ok());  // a placed point is tracked both ways
  const auto span = [&] {
    const auto& s = session.tracker(id)->samples();
    return std::make_pair(s.begin()->first, s.rbegin()->first);
  };
  CHECK(span().first < lo + 3);
  CHECK(span().second > lo + 3);

  // Clear everything after the middle frame; it becomes the last sample and a key.
  REQUIRE(session.clear_tracker_range(id, lo + 3, true).ok());
  CHECK(span().second == lo + 3);
  // Tracking forward carries on from there.
  REQUIRE(session.retrack(id, {}, nullptr, librecam::track::TrackDirection::kForward).ok());
  CHECK(span().second > lo + 3);
  // Clear before it.
  REQUIRE(session.clear_tracker_range(id, lo + 3, false).ok());
  CHECK(span().first == lo + 3);
  CHECK_FALSE(session.clear_tracker_range(id, lo - 5, true).ok());  // no position there

  // An end stops the tracker; clearing it lets it run on.
  REQUIRE(session.set_tracker_end(id, lo + 5, true).ok());
  CHECK(span().second == lo + 5);
  CHECK(session.tracker(id)->sample(lo + 5)->state == librecam::TrackerState::kEnd);
  REQUIRE(session.set_tracker_end(id, lo + 5, false).ok());
  CHECK(session.tracker(id)->sample(lo + 5)->state == librecam::TrackerState::kUserKey);
  CHECK_FALSE(session.set_tracker_end(id, lo + 5, false).ok());  // no end left to remove
}

TEST_CASE("session: a tracked point can be edited, switched off and on by keys, rejected and accepted",
          "[session][edit]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const int lo = session.first_frame();
  const int hi = session.last_frame();
  REQUIRE(hi - lo >= 6);
  const auto added = session.add_tracker(lo, 100, 75);
  REQUIRE(added.ok());
  const int id = added.value();
  REQUIRE(session.track({}, 0, nullptr).ok());  // follows it, and starts what auto-track finds
  REQUIRE(session.tracker(id) != nullptr);

  const auto row = [&] {
    for (const librecam::TrackRow& r : session.track_rows()) {
      if (r.id == id) {
        return r;
      }
    }
    FAIL("the point has no row");
    return librecam::TrackRow{};
  };
  const auto off_at = [&](int frame) {
    for (const librecam::Marker& m : session.markers_at(frame)) {
      if (m.track_id == id) {
        return m.off;
      }
    }
    return false;
  };

  // Editing: a key in the middle, tracked on again, everything after it cleared and followed afresh.
  const int mid = lo + (hi - lo) / 2;
  const auto here = session.tracker(id)->sample(mid);
  REQUIRE(here.has_value());
  REQUIRE(session.set_tracker_position(id, mid, here->position + librecam::Vec2(1.0, 0.5)).ok());
  CHECK(session.tracker(id)->sample(mid)->state == librecam::TrackerState::kUserKey);
  REQUIRE(session.retrack(id).ok());
  REQUIRE(session.clear_tracker_range(id, mid, true).ok());
  CHECK(session.tracker(id)->samples().rbegin()->first == mid);
  REQUIRE(session.retrack(id, {}, nullptr, librecam::track::TrackDirection::kForward).ok());

  // A deactivation key and a later reactivation key switch it off in between, and only there.
  const int f1 = lo + 2;
  const int f2 = lo + 4;
  REQUIRE(session.set_active_from(id, f1, false).ok());
  REQUIRE(session.set_active_from(id, f2, true).ok());
  CHECK(session.tracker(id)->is_enabled(f1 - 1));
  CHECK_FALSE(session.tracker(id)->is_enabled(f1));
  CHECK_FALSE(session.tracker(id)->is_enabled(f2 - 1));
  CHECK(session.tracker(id)->is_enabled(f2));
  CHECK(off_at(f1));  // still drawn, dimmed
  CHECK_FALSE(off_at(f2));
  CHECK(row().disabled == f2 - f1);
  CHECK(librecam::matches_filter(row(), librecam::PointFilter::kSwitchedOff));
  CHECK_FALSE(session.set_active_from(id, hi + 50, false).ok());  // not a frame of the sequence

  // Rejecting it, and the reason; the filter finds it; the reason survives a save and a load.
  REQUIRE(session.set_track_weight(id, 0.0).ok());
  CHECK(session.off_reason(id) == "user");
  CHECK(librecam::matches_filter(row(), librecam::PointFilter::kSwitchedOff));
  CHECK_FALSE(librecam::matches_filter(row(), librecam::PointFilter::kActive));
  CHECK(off_at(lo));
  const auto saved = std::filesystem::temp_directory_path() / "librecam_session_edit.json";
  REQUIRE(session.save(saved).ok());
  librecam::Session again;
  REQUIRE(again.open_sequence(scratch.path).ok());
  REQUIRE(again.load(saved).ok());
  CHECK(again.off_reason(id) == "user");
  CHECK(again.tracker(id) != nullptr);  // an auto-tracked or hand-placed point stays editable after a reload
  std::filesystem::remove(saved);

  // Accepting it undoes all of that: on, every frame on, no reason, and active in the filter.
  REQUIRE(session.accept_track(id).ok());
  CHECK(session.off_reason(id).empty());
  CHECK(row().weight == 1.0);
  CHECK(row().disabled == 0);
  CHECK_FALSE(off_at(f1));
  CHECK(librecam::matches_filter(row(), librecam::PointFilter::kActive));
  CHECK_FALSE(librecam::matches_filter(row(), librecam::PointFilter::kSwitchedOff));
  CHECK(librecam::matches_filter(row(), librecam::PointFilter::kByHand));
}

TEST_CASE("session: the point filters pick rows by why they are off", "[session]") {
  librecam::TrackRow on;
  librecam::TrackRow vetted;
  vetted.weight = 0.0;
  vetted.off_reason = "vetting";
  librecam::TrackRow moving;
  moving.weight = 0.0;
  moving.off_reason = "moving";
  librecam::TrackRow stretch;  // on, but a stretch of frames is off
  stretch.disabled = 8;
  stretch.off_reason = "moving";
  librecam::TrackRow bad;
  bad.bad = true;
  using librecam::PointFilter;
  using librecam::matches_filter;
  for (const librecam::TrackRow& r : {on, vetted, moving, stretch, bad}) {
    CHECK(matches_filter(r, PointFilter::kAll));
  }
  CHECK(matches_filter(on, PointFilter::kActive));
  CHECK_FALSE(matches_filter(vetted, PointFilter::kActive));
  CHECK_FALSE(matches_filter(bad, PointFilter::kActive));
  CHECK(matches_filter(vetted, PointFilter::kRejected));
  CHECK_FALSE(matches_filter(moving, PointFilter::kRejected));
  CHECK(matches_filter(moving, PointFilter::kMoving));
  CHECK(matches_filter(stretch, PointFilter::kMoving));
  CHECK(matches_filter(stretch, PointFilter::kSwitchedOff));
  CHECK(matches_filter(bad, PointFilter::kBad));
  CHECK_FALSE(matches_filter(on, PointFilter::kBad));
}

TEST_CASE("session: the image the tracker sees can be switched, and switched back", "[session]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const librecam::track::AutotrackSettings settings = librecam::track::autotrack_settings_for(kW, kH, 20);

  const auto normal = session.preview_features(1, settings);
  REQUIRE(normal.ok());
  REQUIRE(!normal.value().empty());

  // A band-pass of the picture shows different features than the picture does.
  librecam::ProxySpec band;
  band.filter = librecam::FilterKind::kBandPass;
  band.low_sigma_px = 1.0;
  band.high_sigma_px = 3.0;
  REQUIRE(session.set_tracking_image(band).ok());
  const auto filtered = session.preview_features(1, settings);
  REQUIRE(filtered.ok());
  bool same = filtered.value().size() == normal.value().size();
  for (std::size_t i = 0; same && i < normal.value().size(); ++i) {
    same = (filtered.value()[i] - normal.value()[i]).norm() < 1e-9;
  }
  CHECK_FALSE(same);

  // One colour channel is another picture again.
  librecam::ProxySpec red;
  red.mix = librecam::MixKind::kRed;
  REQUIRE(session.set_tracking_image(red).ok());
  CHECK(session.tracking_image().mix == librecam::MixKind::kRed);

  // A spec the maker refuses is an error and leaves the one in use alone.
  librecam::ProxySpec bad;
  bad.filter = librecam::FilterKind::kBandPass;
  bad.low_sigma_px = 4.0;
  bad.high_sigma_px = 1.0;  // not above the low one
  CHECK_FALSE(session.set_tracking_image(bad).ok());
  CHECK(session.tracking_image().mix == librecam::MixKind::kRed);

  // Back to the plain picture: exactly what it showed at the start.
  REQUIRE(session.set_tracking_image(librecam::ProxySpec{}).ok());
  const auto back = session.preview_features(1, settings);
  REQUIRE(back.ok());
  REQUIRE(back.value().size() == normal.value().size());
  for (std::size_t i = 0; i < normal.value().size(); ++i) {
    CHECK((back.value()[i] - normal.value()[i]).norm() < 1e-9);
  }
}

TEST_CASE("session: auto-track can be limited to a drawn region", "[session]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::track::AutotrackSettings settings = librecam::track::autotrack_settings_for(kW, kH, 30);
  settings.min_track_length = 3;
  // Where every tracker the run made starts, across a fresh session each time (a second run on the
  // same session would follow the first run's trackers as well).
  const auto starts = [&](const std::vector<librecam::Vec2>& region) {
    librecam::Session session;
    REQUIRE(session.open_sequence(scratch.path).ok());
    session.set_autotrack_region(region);
    REQUIRE(session.track(settings, 0, nullptr).ok());
    std::vector<double> xs;
    for (const librecam::Tracker& t : session.project().trackers) {
      if (!t.samples().empty()) {
        xs.push_back(t.samples().begin()->second.position.x());
      }
    }
    return xs;
  };

  const std::vector<double> everywhere = starts({});
  REQUIRE(!everywhere.empty());
  CHECK(std::any_of(everywhere.begin(), everywhere.end(), [](double x) { return x > 120.0; }));

  // The left half of the plate, as a lasso would draw it: many points along the outline.
  std::vector<librecam::Vec2> left_half;
  for (double x = 0.0; x <= 100.0; x += 10.0) left_half.emplace_back(x, 0.0);
  for (double y = 10.0; y <= 150.0; y += 10.0) left_half.emplace_back(100.0, y);
  for (double x = 90.0; x >= 0.0; x -= 10.0) left_half.emplace_back(x, 150.0);
  for (double y = 140.0; y >= 10.0; y -= 10.0) left_half.emplace_back(0.0, y);
  const std::vector<double> limited = starts(left_half);
  REQUIRE(!limited.empty());
  for (const double x : limited) {
    CHECK(x <= 108.0);  // inside the outline (the smoothed outline may bow a few pixels past an edge)
  }

  // Fewer than three points is no region: it clears it.
  librecam::Session session;
  session.set_autotrack_region(left_half);
  CHECK(session.autotrack_region().size() == left_half.size());
  session.set_autotrack_region({{0.0, 0.0}, {10.0, 10.0}});
  CHECK(session.autotrack_region().empty());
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

TEST_CASE("session: a lens profile is a starting point; scene, undistorted view and export follow",
          "[session][profile]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());

  auto model = librecam::make_lens_model("brown_conrady");
  REQUIRE(model.ok());
  librecam::ProjectLens profile{"brown_conrady", model.value()->version(),
                                model.value()->default_parameters(), librecam::ParamSource::kKnown};
  profile.params.at(0) = -0.04;  // k1: a measured lens, a little off for this plate
  session.set_lens_profile(profile);

  const auto solved = session.solve();
  REQUIRE(solved.ok());
  CHECK(solved.value().lens == "profile");
  CHECK(std::isfinite(solved.value().lens_profile_deviation));
  CHECK(solved.value().rms_px < 3.0);
  const auto stored = session.project().lens;
  REQUIRE(stored.has_value());
  CHECK(stored.value_or(librecam::ProjectLens{}).source == librecam::ParamSource::kSolved);

  const librecam::SceneData scene = session.scene();
  CHECK(scene.cameras.size() == static_cast<std::size_t>(kFrames));
  CHECK(scene.points.size() == scene.point_bad.size());
  CHECK(scene.points.size() >= 10);
  for (std::size_t i = 1; i < scene.cameras.size(); ++i) {
    CHECK(scene.cameras[i - 1].frame < scene.cameras[i].frame);
  }

  const auto plain = session.frame_view(1, false);
  const auto flat = session.frame_view(1, true);
  REQUIRE(plain.ok());
  REQUIRE(flat.ok());
  CHECK(flat.value()->width == plain.value()->width);
  CHECK(flat.value()->height == plain.value()->height);
  // The undistorted position of a point is a different place when the lens is not the identity,
  // and the same place at the centre.
  const librecam::Vec2 edge(5.0, 5.0);
  CHECK((session.undistort_point(edge) - edge).norm() > 0.0);
  const librecam::Vec2 mid(0.5 * (kW - 1), 0.5 * (kH - 1));
  CHECK((session.undistort_point(mid) - mid).norm() < 0.5);

  const fs::path out = scratch.path / "out";
  const auto written = session.export_to("json", out);
  REQUIRE(written.ok());
  CHECK_FALSE(written.value().empty());
  CHECK(fs::exists(out / ".data" / "export_report.json"));  // sidecars (every .json) go in the .data folder

  // With a lens solved, a 3D package gets two cameras: the plate camera (for the overscan in the EXR data window) and
  // the _overscan camera (the same focal length, the film back grown by the margins), and a setup sheet with the
  // values filled in.
  {
    const auto read_file = [](const fs::path& path) {
      std::ifstream in(path, std::ios::binary);
      return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    };
    const fs::path flat_usd = scratch.path / "usd_flat";
    const fs::path wide_usd = scratch.path / "usd_wide";
    REQUIRE(session.export_to("usd", flat_usd, {{"overscan", 0}}).ok());
    CHECK_FALSE(fs::exists(flat_usd / "camera_overscan.usda"));  // no overscan: one camera
    const auto both = session.export_to("usd", wide_usd, {{"overscan", {{"mode", "pixels"}, {"amount", 6}}}});
    REQUIRE(both.ok());
    REQUIRE(fs::exists(wide_usd / "camera_overscan.usda"));
    const auto a = librecam::read_usda(read_file(flat_usd / "camera.usda"));
    const auto plate = librecam::read_usda(read_file(wide_usd / "camera.usda"));
    const auto b = librecam::read_usda(read_file(wide_usd / "camera_overscan.usda"));
    REQUIRE(a.ok());
    REQUIRE(plate.ok());
    REQUIRE(b.ok());
    CHECK(plate.value().horizontal_aperture_mm == Catch::Approx(a.value().horizontal_aperture_mm));
    CHECK(b.value().focal_length_mm == Catch::Approx(a.value().focal_length_mm));
    CHECK(b.value().horizontal_aperture_mm == Catch::Approx(a.value().horizontal_aperture_mm * (kW + 12) / kW));
    CHECK(b.value().vertical_aperture_mm == Catch::Approx(a.value().vertical_aperture_mm * (kH + 12) / kH));
    // Even margins: the lens centre stays the same distance from the middle of the frame, in millimetres.
    CHECK(b.value().horizontal_offset_mm == Catch::Approx(a.value().horizontal_offset_mm).margin(1e-9));
    CHECK(b.value().vertical_offset_mm == Catch::Approx(a.value().vertical_offset_mm).margin(1e-9));
    CHECK(read_file(wide_usd / ".data" / "export_report.json").find("PLATE CAMERA") != std::string::npos);
    CHECK(read_file(wide_usd / ".data" / "camera_overscan_usd_report.json").find("OVERSCAN CAMERA") != std::string::npos);
    const std::string sheet = read_file(wide_usd / "setup_usd.md");
    CHECK(sheet.find("{{") == std::string::npos);  // every value filled in
    CHECK(sheet.find(std::to_string(kW) + " x " + std::to_string(kH)) != std::string::npos);
    CHECK(sheet.find(std::to_string(kW + 12) + " x " + std::to_string(kH + 12)) != std::string::npos);
    CHECK(sheet.find("camera_overscan.usda") != std::string::npos);
    CHECK(sheet.find("dataWindowNDC") != std::string::npos);
    const std::string flat_sheet = read_file(flat_usd / "setup_usd.md");
    CHECK(flat_sheet.find("{{") == std::string::npos);
    CHECK(flat_sheet.find("_overscan") == std::string::npos);
  }

  // Take the lens off the whole plate, then put it back: the result lies over the original.
  const fs::path flat_dir = scratch.path / "flat";
  const auto undistorted = session.write_undistorted_plate(flat_dir);
  REQUIRE(undistorted.ok());
  CHECK(undistorted.value() == kFrames);
  REQUIRE(fs::exists(flat_dir / "shot.0001.exr"));
  const fs::path back_dir = scratch.path / "back";
  const auto redistorted = session.write_redistorted(flat_dir / "shot.0001.exr", back_dir);
  REQUIRE(redistorted.ok());
  CHECK(redistorted.value() == kFrames);
  CHECK_FALSE(session.write_redistorted(flat_dir / "shot.0001.exr", flat_dir).ok());  // never over itself
  CHECK_FALSE(session.write_undistorted_plate(scratch.path).ok());                     // nor over the plate
  CHECK_FALSE(session.write_redistorted(flat_dir / "shot.0001.exr", scratch.path).ok());

  // With overscan the undistorted plate is bigger; a render that size goes back at the plate's own size.
  const librecam::Overscan over(6, 4, 6, 4);
  const fs::path wide_dir = scratch.path / "wide";
  REQUIRE(session.write_undistorted_plate(wide_dir, {}, nullptr, over).ok());
  auto wide = librecam::open_image_source(wide_dir / "shot.0001.exr");
  REQUIRE(wide.ok());
  const auto wide_frame = wide.value()->frame(wide.value()->first_frame());
  REQUIRE(wide_frame.ok());
  CHECK(wide_frame.value()->width == kW + 12);
  CHECK(wide_frame.value()->height == kH + 8);
  const fs::path narrow_dir = scratch.path / "narrow";
  REQUIRE(session.write_redistorted(wide_dir / "shot.0001.exr", narrow_dir, {}, nullptr, over).ok());
  auto narrow = librecam::open_image_source(narrow_dir / "shot.0001.exr");
  REQUIRE(narrow.ok());
  const auto narrow_frame = narrow.value()->frame(narrow.value()->first_frame());
  REQUIRE(narrow_frame.ok());
  CHECK(narrow_frame.value()->width == kW);  // never overscanned
  CHECK(narrow_frame.value()->height == kH);
  CHECK_FALSE(session.write_redistorted(wide_dir / "shot.0001.exr", scratch.path / "bad", {}, nullptr,
                                        librecam::Overscan(2)).ok());  // a render of another size is refused

  auto round_trip = librecam::open_image_source(back_dir / "shot.0001.exr");
  REQUIRE(round_trip.ok());
  const auto round = round_trip.value()->frame(round_trip.value()->first_frame());
  const auto plate = session.frame(1);
  REQUIRE(round.ok());
  REQUIRE(plate.ok());
  double sum = 0.0;
  int n = 0;
  for (int y = kH / 5; y < kH - kH / 5; ++y) {
    for (int x = kW / 5; x < kW - kW / 5; ++x) {
      sum += std::abs(round.value()->pixel(x, y)[1] - plate.value()->pixel(x, y)[1]);
      ++n;
    }
  }
  CHECK(sum / n < 0.06);  // two resamplings blur a little; the geometry agrees

  std::atomic<bool> stop{true};
  CHECK(librecam::is_cancelled(session.write_undistorted_plate(scratch.path / "never", nullptr, &stop).error()));
}

TEST_CASE("session: undistorting or redistorting needs a lens, and a render of the plate's size",
          "[session][profile]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  CHECK_FALSE(session.write_undistorted_plate(scratch.path / "a").ok());  // no sequence
  REQUIRE(session.open_sequence(scratch.path).ok());
  CHECK_FALSE(session.write_undistorted_plate(scratch.path / "a").ok());  // no lens
  CHECK_FALSE(session.write_redistorted(scratch.path / "shot.0001.png", scratch.path / "b").ok());
}

TEST_CASE("session: a profile file that is not a profile is an error", "[session][profile]") {
  Scratch scratch;
  fs::create_directories(scratch.path);
  const fs::path file = scratch.path / "x.json";
  std::FILE* f = std::fopen(file.string().c_str(), "w");
  REQUIRE(f != nullptr);
  std::fputs("{\"hello\": 1}", f);
  std::fclose(f);
  CHECK_FALSE(librecam::load_lens_profile_file(file).ok());
  CHECK_FALSE(librecam::load_lens_profile_file(scratch.path / "missing.json").ok());
}

TEST_CASE("session: a tracking run publishes the positions it finds, to be watched live",
          "[session][live]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  CHECK(session.live_marks().empty());
  REQUIRE(session.track({}, 0, nullptr).ok());
  const auto marks = session.live_marks();
  REQUIRE_FALSE(marks.empty());
  for (const auto& mark : marks) {
    CHECK(mark.frame >= session.first_frame());
    CHECK(mark.frame <= session.last_frame());
  }
  session.clear_live_marks();
  CHECK(session.live_marks().empty());
  // A manual run on one tracker reports that tracker.
  const int id = longest_track(session);
  REQUIRE(session.retrack(id, nullptr, nullptr).ok());
  const auto again = session.live_marks();
  REQUIRE(again.size() >= 1);
  CHECK(std::any_of(again.begin(), again.end(), [id](const auto& m) { return m.id == id; }));
}

TEST_CASE("session: a point can be stepped one frame at a time, forward and back, and undone",
          "[session][edit][step]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  const int id = longest_track(session);
  REQUIRE(id > 0);
  const int frame = (session.first_frame() + session.last_frame()) / 2;
  const librecam::Vec2 here = marker_of(session, frame, id);
  const librecam::Vec2 next = marker_of(session, frame + 1, id);
  const librecam::Vec2 before = marker_of(session, frame - 1, id);

  // Forget what is after the frame, then step: the next frame is found again, only that one.
  REQUIRE(session.clear_tracker_range(id, frame, true).ok());
  const auto forward = session.step_tracker(id, frame, true);
  REQUIRE(forward.ok());
  CHECK((forward.value() - next).norm() < 0.5);
  CHECK((marker_of(session, frame + 1, id) - next).norm() < 0.5);
  CHECK(marker_of(session, frame + 2, id).x() < 0.0);  // nothing beyond the step

  // And back from where it started.
  const auto back = session.step_tracker(id, frame, false);
  REQUIRE(back.ok());
  CHECK((back.value() - before).norm() < 0.5);
  CHECK((marker_of(session, frame, id) - here).norm() < 0.5);

  // A step from a frame the point is not on, or off the end of the shot, is refused.
  CHECK_FALSE(session.step_tracker(id, frame + 5, true).ok());
  CHECK_FALSE(session.step_tracker(id, session.last_frame(), true).ok());

  CHECK(session.undo_edit());  // the last step is undone
}

namespace {

// A solved plate for the world and error tests.
void solved_plate(librecam::Session& session, const fs::path& dir) {
  write_plate(dir);
  REQUIRE(session.open_sequence(dir).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
}

const librecam::PointEntry* point_of(const librecam::Session& session, int track) {
  for (const auto& p : session.project().points) {
    if (p.track_id == track) {
      return &p;
    }
  }
  return nullptr;
}

}  // namespace

TEST_CASE("session: every point has an error on every frame it is seen on, and trim switches off frames over a curve",
          "[session][errors]") {
  Scratch scratch;
  librecam::Session session;
  solved_plate(session, scratch.path);
  const int id = longest_track(session);
  REQUIRE(id > 0);
  const int frame = (session.first_frame() + session.last_frame()) / 2;

  const auto clean = session.track_errors();
  REQUIRE_FALSE(clean.empty());
  double worst_clean = 0.0;
  for (const auto& t : clean) {
    for (const auto& [f, px] : t.by_frame) {
      worst_clean = std::max(worst_clean, px);
    }
  }
  CHECK(worst_clean < 3.0);

  // One position knocked 8 px off on one frame is seen as an error there, and only there.
  const librecam::Vec2 at = marker_of(session, frame, id);
  REQUIRE(session.set_tracker_position(id, frame, at + librecam::Vec2(8.0, 0.0)).ok());
  double bad = 0.0;
  for (const auto& t : session.track_errors()) {
    if (t.id == id) {
      for (const auto& [f, px] : t.by_frame) {
        if (f == frame) {
          bad = px;
        }
      }
    }
  }
  CHECK(bad > 4.0);

  // Which points go over a flat limit of 4 px, and what a trim there removes.
  const std::vector<std::pair<double, double>> limit = {{session.first_frame(), 4.0}, {session.last_frame(), 4.0}};
  const auto over = session.tracks_over_error(limit);
  CHECK(std::find(over.begin(), over.end(), id) != over.end());
  const auto before = session.track_rows();
  const auto report = session.trim_by_error(limit);
  CHECK(report.tracks >= 1);
  CHECK(report.frames >= 1);
  int length_before = 0;
  int length_after = 0;
  for (const auto& r : before) {
    if (r.id == id) {
      length_before = r.length;
    }
  }
  for (const auto& r : session.track_rows()) {
    if (r.id == id) {
      length_after = r.length;
    }
  }
  CHECK(length_after < length_before);
  CHECK(session.trim_by_error(limit).frames == 0);  // nothing left over it
}

TEST_CASE("session: the world can be moved, turned and scaled with camera and points together, and put back",
          "[session][world]") {
  Scratch scratch;
  librecam::Session session;
  solved_plate(session, scratch.path);
  const auto& project = session.project();
  const int id = project.points.front().track_id;
  const librecam::Vec3 before = point_of(session, id)->position;
  const librecam::Vec3 camera_before = session.scene().cameras.front().centre;
  double rms_before = 0.0;
  for (const auto& t : session.track_errors()) {
    for (const auto& [f, px] : t.by_frame) {
      rms_before = std::max(rms_before, px);
    }
  }

  const librecam::Similarity move = librecam::Session::world_transform({1.0, 2.0, 3.0}, {0.0, 30.0, 0.0}, 2.0);
  REQUIRE(session.transform_world(move).ok());
  const librecam::Vec3 expected = move.scale * (move.rotation * before) + move.translation;
  CHECK((point_of(session, id)->position - expected).norm() < 1e-9);
  const librecam::Vec3 camera_expected = move.scale * (move.rotation * camera_before) + move.translation;
  CHECK((session.scene().cameras.front().centre - camera_expected).norm() < 1e-6);
  // Nothing about the picture changes: the points still land where they were seen.
  double rms_after = 0.0;
  for (const auto& t : session.track_errors()) {
    for (const auto& [f, px] : t.by_frame) {
      rms_after = std::max(rms_after, px);
    }
  }
  CHECK(rms_after == Catch::Approx(rms_before).margin(1e-6));

  CHECK(session.can_undo_world());
  CHECK(session.undo_world());
  CHECK((point_of(session, id)->position - before).norm() < 1e-9);
  CHECK_FALSE(session.can_undo_world());
}

TEST_CASE("session: one point sets the origin, three points set the ground", "[session][world]") {
  Scratch scratch;
  librecam::Session session;
  solved_plate(session, scratch.path);
  std::vector<int> ids;
  for (const auto& p : session.project().points) {
    ids.push_back(p.track_id);
  }
  REQUIRE(ids.size() >= 3);

  REQUIRE(session.set_origin_at_point(ids[0]).ok());
  CHECK(point_of(session, ids[0])->position.norm() < 1e-9);
  CHECK_FALSE(session.set_origin_at_point(987654).ok());

  // Up was chosen some other way first (here: the world turned over, then tilted), as on a shot whose cameras look
  // straight down.
  REQUIRE(session.make_up(-session.up_direction()).ok());
  REQUIRE(session.transform_world(librecam::Session::world_transform({0, 0, 0}, {20.0, -35.0, 10.0}, 1.0)).ok());

  // Three points spread over the plate: they lie on z = 0 afterwards, and +Z (the side the cameras are on) is up,
  // whatever up was before, so the grid, proxies and the export follow the ground just set.
  librecam::AlignmentSpec spec;
  spec.ground_tracks = {ids[0], ids[ids.size() / 2], ids.back()};
  REQUIRE(session.align_world(spec).ok());
  for (const int id : spec.ground_tracks) {
    CHECK(std::abs(point_of(session, id)->position.z()) < 1e-6);
  }
  CHECK((session.up_direction() - librecam::Vec3::UnitZ()).norm() < 1e-9);
  CHECK(session.scene().cameras.front().centre.z() > 0.0);
  librecam::AlignmentSpec few;
  few.ground_tracks = {ids[0]};
  CHECK_FALSE(session.align_world(few).ok());
}

TEST_CASE("session: proxy geometry is dropped on a point, kept in the project, and removed", "[session][world]") {
  Scratch scratch;
  librecam::Session session;
  solved_plate(session, scratch.path);
  const int id = session.project().points.front().track_id;
  const librecam::Vec3 at = point_of(session, id)->position;

  REQUIRE(session.add_dummy_at_point("box", id, librecam::Vec3(1.0, 2.0, 3.0)).ok());
  REQUIRE(session.add_dummy_at_point("locator", id, librecam::Vec3::Ones()).ok());
  const auto dummies = session.dummies();
  REQUIRE(dummies.size() == 2);
  CHECK(dummies[0].kind == "box");
  // The box stands on the point (its middle is half its height, 1.0, up from it); the locator is the point.
  const librecam::Vec3 standing = at + session.up_direction() * 1.0;
  CHECK((dummies[0].world_from_dummy.translation() - standing).norm() < 1e-9);
  CHECK((dummies[1].world_from_dummy.translation() - at).norm() < 1e-9);
  CHECK(dummies[0].name != dummies[1].name);
  CHECK(session.scene().dummies.size() == 2);

  // A world move carries the proxy with the points.
  const librecam::Similarity move = librecam::Session::world_transform({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 1.0);
  REQUIRE(session.transform_world(move).ok());
  CHECK((session.dummies()[0].world_from_dummy.translation() - (standing + librecam::Vec3(1.0, 0.0, 0.0))).norm() < 1e-9);

  CHECK_FALSE(session.add_dummy_at_point("box", 987654, librecam::Vec3::Ones()).ok());
  CHECK_FALSE(session.add_dummy_at_point("teapot", id, librecam::Vec3::Ones()).ok());
  REQUIRE(session.remove_dummy(dummies[0].name).ok());
  CHECK(session.dummies().size() == 1);
  CHECK_FALSE(session.remove_dummy("nothing").ok());
}

TEST_CASE("session: everything the session holds comes back when the project is saved and opened again",
          "[session][save]") {
  Scratch scratch;
  librecam::Session session;
  solved_plate(session, scratch.path);
  const int id = session.project().points.front().track_id;
  REQUIRE(session.add_dummy_at_point("box", id, librecam::Vec3::Ones()).ok());
  librecam::TrackingOptions options;
  options.vet = true;
  options.robust = true;
  options.moving_check = false;
  session.set_tracking_options(options);
  session.set_track_range(librecam::FrameRange{2, 5});
  session.set_autotrack_region({{10, 10}, {60, 10}, {60, 40}}, 3);
  const std::size_t versions = session.solve_versions().size();
  REQUIRE(versions >= 1);
  const std::size_t fingerprint = session.save_fingerprint();

  const fs::path file = scratch.path / "all.json";
  REQUIRE(session.save(file).ok());
  CHECK(session.save_fingerprint() == fingerprint);  // saving changes nothing

  librecam::Session again;
  REQUIRE(again.load(file).ok());
  REQUIRE(again.attach_sequence(scratch.path).ok());
  CHECK(again.project().poses.size() == session.project().poses.size());
  CHECK(again.project().points.size() == session.project().points.size());
  CHECK(again.dummies().size() == 1);
  REQUIRE(again.health().has_value());
  CHECK(again.health()->rms_px == Catch::Approx(session.health()->rms_px));
  CHECK_FALSE(again.health()->track_stats.empty());
  CHECK(again.edited_since_solve() == session.edited_since_solve());
  CHECK(again.tracking_options().vet);
  CHECK(again.tracking_options().robust);
  CHECK_FALSE(again.tracking_options().moving_check);
  REQUIRE(again.track_range().has_value());
  CHECK(again.track_range()->first == 2);
  CHECK(again.track_range()->last == 5);
  CHECK(again.autotrack_region().size() == 3);
  CHECK(again.autotrack_region_frame() == 3);
  CHECK(again.solve_versions().size() == versions);
  CHECK(again.solve_versions().front().poses.size() == session.solve_versions().front().poses.size());
    CHECK(again.save_fingerprint() == again.save_fingerprint());  // opened, not yet changed: stable
  const std::size_t opened = again.save_fingerprint();

  // Any change shows up as a different fingerprint.
  REQUIRE(again.transform_world(librecam::Session::world_transform({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 1.0)).ok());
  CHECK(again.save_fingerprint() != opened);
}

TEST_CASE("session: many keys of many trackers can be deleted, or their frames switched off, in one undo step each",
          "[session][edit][keys]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const int a = session.add_tracker(1, 100, 75).value();
  const int b = session.add_tracker(1, 60, 50).value();
  REQUIRE(session.track({}, 0, nullptr).ok());
  for (const int id : {a, b}) {
    for (const int f : {3, 4, 5}) {
      REQUIRE(session.set_tracker_position(id, f, librecam::Vec2(100.0 + f, 75.0)).ok());
    }
  }
  // Delete the keys on frames 3 and 4 of both: frame 5 keeps its key; frames with none are skipped.
  const auto gone = session.remove_tracker_keys(a, {3, 4, 6});
  REQUIRE(gone.ok());
  CHECK(gone.value() == 2);
  CHECK(session.tracker(a)->sample(5)->state == librecam::TrackerState::kUserKey);
  CHECK((!session.tracker(a)->sample(3).has_value() ||
         session.tracker(a)->sample(3)->state != librecam::TrackerState::kUserKey));
  CHECK(session.tracker(b)->sample(3)->state == librecam::TrackerState::kUserKey);  // another tracker: untouched
  CHECK(session.undo_edit());  // the whole batch is one step
  CHECK(session.tracker(a)->sample(3)->state == librecam::TrackerState::kUserKey);
  CHECK(session.tracker(a)->sample(4)->state == librecam::TrackerState::kUserKey);
  CHECK_FALSE(session.remove_tracker_keys(999, {3}).ok());
  CHECK(session.remove_tracker_keys(a, {6, 7}).value() == 0);  // nothing to delete is not an error

  // Switching frames off (and on again) takes any set of frames, not one run.
  REQUIRE(session.set_frames_enabled_at(b, {3, 4, 8}, false).ok());
  CHECK_FALSE(session.tracker(b)->is_enabled(3));
  CHECK_FALSE(session.tracker(b)->is_enabled(4));
  CHECK_FALSE(session.tracker(b)->is_enabled(8));
  CHECK(session.tracker(b)->is_enabled(5));
  REQUIRE(session.set_frames_enabled_at(b, {3, 4, 8}, true).ok());
  CHECK(session.tracker(b)->is_enabled(3));
}

TEST_CASE("session: merge, split, swap, shift and fill are single undoable steps that redo",
          "[session][edit][curves]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const int a = session.add_tracker(1, 100, 75).value();
  const int b = session.add_tracker(1, 60, 50).value();
  REQUIRE(session.track({}, 0, nullptr).ok());
  const std::size_t trackers = session.project().trackers.size();
  const int first = session.first_frame();
  const int last = session.last_frame();

  // Split a stretch of a off, then undo and redo it.
  const auto split = session.split_track(a, librecam::FrameRange{first + 2, first + 4});
  REQUIRE(split.ok());
  const int c = split.value();
  CHECK(session.project().trackers.size() == trackers + 1);
  CHECK_FALSE(session.tracker(a)->sample(first + 3).has_value());
  CHECK(session.tracker(c)->sample(first + 3).has_value());
  REQUIRE(session.undo_edit());
  CHECK(session.tracker(c) == nullptr);
  CHECK(session.tracker(a)->sample(first + 3).has_value());
  REQUIRE(session.can_redo());
  REQUIRE(session.redo_edit());
  CHECK(session.tracker(c) != nullptr);
  CHECK_FALSE(session.tracker(a)->sample(first + 3).has_value());

  // Merge the stretch back: one point again, the gap filled.
  REQUIRE(session.merge_tracks({a, c}).ok());
  CHECK(session.tracker(c) == nullptr);
  CHECK(session.tracker(a)->sample(first + 3).has_value());
  REQUIRE(session.undo_edit());  // both points come back in one step
  CHECK(session.tracker(c) != nullptr);

  // Swap exchanges the curves.
  const librecam::Vec2 a_pos = session.tracker(a)->sample(first)->position;
  const librecam::Vec2 b_pos = session.tracker(b)->sample(first)->position;
  REQUIRE(session.swap_tracks(a, b).ok());
  CHECK((session.tracker(a)->sample(first)->position - b_pos).norm() < 1e-12);
  CHECK((session.tracker(b)->sample(first)->position - a_pos).norm() < 1e-12);
  REQUIRE(session.undo_edit());
  CHECK((session.tracker(a)->sample(first)->position - a_pos).norm() < 1e-12);

  // Shift by one frame: what lands past the end is dropped.
  REQUIRE(session.shift_tracks({b}, 1).ok());
  // (Tracking leaves a lost frame just before the footage; it shifts onto `first` as a lost one.)
  CHECK((!session.tracker(b)->sample(first).has_value() ||
         session.tracker(b)->sample(first)->state == librecam::TrackerState::kInvalid));
  CHECK(session.tracker(b)->sample(last).has_value());
  REQUIRE(session.undo_edit());
  CHECK(session.tracker(b)->sample(first).has_value());

  // Fill between two keys.
  REQUIRE(session.set_tracker_position(b, first + 1, b_pos).ok());
  REQUIRE(session.set_tracker_position(b, first + 5, b_pos + librecam::Vec2(4.0, 0.0)).ok());
  const auto filled = session.fill_tracks({b}, librecam::FrameRange{first, last});
  REQUIRE(filled.ok());
  CHECK(filled.value() >= 3);
  CHECK(session.tracker(b)->sample(first + 3)->state == librecam::TrackerState::kInterpolated);

  // Deleting is undoable too, and a new edit forgets the redo list.
  REQUIRE(session.remove_tracker(b).ok());
  CHECK(session.tracker(b) == nullptr);
  REQUIRE(session.undo_edit());
  CHECK(session.tracker(b) != nullptr);
  REQUIRE(session.clear_track_curve(b).ok());
  CHECK(session.tracker(b)->samples().empty());
  CHECK_FALSE(session.can_redo());
}

TEST_CASE("session: 2D tracks read from a file become points, in one undo step", "[session][edit][import]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const int first = session.first_frame();
  const std::filesystem::path file = scratch.path / "tracks.csv";
  {
    std::ofstream out(file);
    out << "track,name,frame,x,y\n";
    for (int f = first; f < first + 3; ++f) {
      out << "1,corner," << f << "," << 20 + f << ",30\n";
      out << "2,edge," << f << ",40,50\n";
    }
    out << "3,outside," << first << ",-50,-50\n";  // off the picture: dropped
  }
  const auto ids = session.import_tracks(file, librecam::ExportCoordinates::kInternal);
  REQUIRE(ids.ok());
  REQUIRE(ids.value().size() == 2);
  const librecam::Tracker* t = session.tracker(ids.value().front());
  REQUIRE(t != nullptr);
  CHECK(t->name == "corner");
  CHECK(t->sample(first)->state == librecam::TrackerState::kStart);
  CHECK(t->sample(first + 2)->state == librecam::TrackerState::kEnd);
  CHECK(t->sample(first + 1)->position.x() == Catch::Approx(21.0 + first));
  REQUIRE(session.undo_edit());
  CHECK(session.tracker(ids.value().front()) == nullptr);
  CHECK(session.tracker(ids.value().back()) == nullptr);
  CHECK_FALSE(session.import_tracks(scratch.path / "missing.csv", librecam::ExportCoordinates::kInternal).ok());
}

TEST_CASE("session: viewing a frame also keeps it ready for the tracker, up to the memory budget",
          "[session][cache]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  CHECK(session.tracking_cache_frames() == 0);
  const int first = session.first_frame();
  const int last = session.last_frame();
  for (int f = first; f <= last; ++f) {
    REQUIRE(session.frame(f).ok());
  }
  CHECK(session.tracking_cache_frames() == last - first + 1);  // every frame viewed is held

  // A budget of two frames holds two and stops there; nothing already held is thrown away.
  librecam::Session small;
  REQUIRE(small.open_sequence(scratch.path).ok());
  const auto& camera = small.project().camera;
  small.set_tracking_cache_budget(2ull * static_cast<unsigned long long>(camera.image_width) *
                                  static_cast<unsigned long long>(camera.image_height) * sizeof(float));
  for (int f = first; f <= last; ++f) {
    REQUIRE(small.frame(f).ok());
  }
  CHECK(small.tracking_cache_frames() == 2);

  // Tracking from the kept frames gives the same answer as from fresh ones.
  const int id = session.add_tracker(first, 100, 75).value();
  REQUIRE(session.track({}, 0, nullptr).ok());
  CHECK(session.tracker(id)->sample(last).has_value());
}

TEST_CASE("session: the picture the tracker sees comes back with the project, and a project on the normal picture resets it",
          "[session][save][picture]") {
  using librecam::Session;
  Scratch scratch;
  write_plate(scratch.path);

  // Every picture of the selector is told apart, and only a changed one counts as switched on.
  bool adjusted = true;
  CHECK(Session::picture_kind(librecam::ProxySpec{}, &adjusted) == 0);
  CHECK_FALSE(adjusted);
  librecam::ProxySpec red;
  red.mix = librecam::MixKind::kRed;
  CHECK(Session::picture_kind(red, &adjusted) == 1);
  CHECK(adjusted);
  librecam::ProxySpec band;
  band.filter = librecam::FilterKind::kBandPass;
  band.low_sigma_px = 1.0;
  band.high_sigma_px = 6.0;
  CHECK(Session::picture_kind(band) == 4);
  librecam::ProxySpec edge;
  edge.filter = librecam::FilterKind::kEdge;
  edge.low_sigma_px = 1.5;
  CHECK(Session::picture_kind(edge) == 5);
  librecam::ProxySpec levels;
  levels.gamma = 2.0;  // the normal picture with its levels moved
  CHECK(Session::picture_kind(levels, &adjusted) == 0);
  CHECK(adjusted);

  Session on_band;
  REQUIRE(on_band.open_sequence(scratch.path).ok());
  REQUIRE(on_band.set_tracking_image(band).ok());
  const fs::path file = scratch.path / "picture.json";
  REQUIRE(on_band.save(file).ok());

  Session other;  // was on red; opening the project puts it on the band-pass
  REQUIRE(other.open_sequence(scratch.path).ok());
  REQUIRE(other.set_tracking_image(red).ok());
  REQUIRE(other.load(file).ok());
  CHECK(Session::picture_kind(other.tracking_image()) == 4);
  CHECK(other.tracking_image().high_sigma_px == Catch::Approx(6.0));

  Session plain;  // a project saved on the normal picture
  REQUIRE(plain.open_sequence(scratch.path).ok());
  const fs::path normal = scratch.path / "normal.json";
  REQUIRE(plain.save(normal).ok());
  REQUIRE(other.load(normal).ok());
  bool still = true;
  CHECK(Session::picture_kind(other.tracking_image(), &still) == 0);
  CHECK_FALSE(still);
}

TEST_CASE("session: deleting every tracker in one step is undone in one step", "[session][edit][delete]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  const std::size_t trackers = session.project().trackers.size();
  const std::size_t tracks = session.project().tracks.size();
  REQUIRE(trackers > 5);
  for (const bool solved : {false, true}) {
    CAPTURE(solved);
    if (solved) {
      REQUIRE(session.solve().ok());
    }
    std::vector<int> ids;
    for (const auto& t : session.project().trackers) {
      ids.push_back(t.id);
    }
    session.begin_edit_group();
    for (const int id : ids) {
      CHECK(session.remove_tracker(id).ok());
    }
    session.end_edit_group();
    CHECK(session.project().trackers.empty());
    CHECK(session.undo_edit());
    CHECK(session.project().trackers.size() == trackers);
    CHECK(session.project().tracks.size() == tracks);
    CHECK(session.redo_edit());
    CHECK(session.project().trackers.empty());
    CHECK(session.undo_edit());
    CHECK(session.project().trackers.size() == trackers);
  }
}

TEST_CASE("session: the pattern can be offset from its point, followed, and put back", "[session][edit][offset]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const auto added = session.add_tracker(1, 100, 75);
  REQUIRE(added.ok());
  const int id = added.value();
  CHECK_FALSE(session.set_pattern_offset(999, 1, 5, 5).ok());
  REQUIRE(session.set_pattern_offset(id, 1, 8.0, -4.0).ok());
  CHECK(session.tracker(id)->pattern_at(1).offset_x == 8.0);
  CHECK(session.tracker(id)->pattern_at(5).offset_y == -4.0);  // in force until the next key with boxes
  CHECK(session.tracker(id)->sample(1)->position.x() == 100.0);  // the point stays where it was
  CHECK(session.tracker(id)->sample(1)->position.y() == 75.0);
  REQUIRE(session.track({}, 0, nullptr).ok());
  CHECK(session.tracker(id)->sample(2).has_value());
  REQUIRE(session.clear_pattern_offset(id, 1).ok());
  CHECK(session.tracker(id)->pattern_at(1).offset_is_zero());
  CHECK(session.undo_edit());
  CHECK(session.tracker(id)->pattern_at(1).offset_x == 8.0);
}

TEST_CASE("session: tracking from the playhead stops at the next key and changes nothing else", "[session][edit][repair]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const auto added = session.add_tracker(1, 100, 75);
  REQUIRE(added.ok());
  const int id = added.value();
  REQUIRE(session.retrack(id).ok());  // the whole thing once: frames 2..8
  const auto settled = session.tracker(id)->sample(6);
  REQUIRE(settled.has_value());
  // A key on frame 5, placed by hand, a little off.
  const librecam::Vec2 key_at = session.tracker(id)->sample(5)->position + librecam::Vec2(0.5, -0.3);
  REQUIRE(session.set_tracker_position(id, 5, key_at).ok());
  const auto beyond = session.tracker(id)->sample(7);
  // Track from frame 1 forward: frames 2..4 are done again, the key on 5 is as it was, 6 onwards untouched.
  const auto span = session.track_from(id, 1, true);
  REQUIRE(span.ok());
  CHECK(span.value().next_key == 5);
  CHECK(span.value().reached_key);
  CHECK(span.value().tracked <= 3);
  CHECK(session.tracker(id)->sample(5)->position == key_at);
  CHECK(session.tracker(id)->sample(5)->state == librecam::TrackerState::kUserKey);
  if (beyond.has_value() && session.tracker(id)->sample(7).has_value()) {
    CHECK(session.tracker(id)->sample(7)->position == beyond->position);
  }
  // A frame with no position cannot be tracked from.
  CHECK_FALSE(session.track_from(id, 99, true).ok());
  CHECK_FALSE(session.track_from(999, 1, true).ok());
  // And it undoes as one step.
  CHECK(session.undo_edit());
}

TEST_CASE("session: tracking from the playhead runs as the window's job", "[session][edit][repair]") {
  // The window marks the session as working before its job starts, and the job is what calls track_from:
  // it must not refuse itself ("tracking is running"), or Track forward/backward does nothing.
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const auto added = session.add_tracker(1, 100, 75);
  REQUIRE(added.ok());
  session.set_working(true);
  const auto span = session.track_from(added.value(), 1, true);
  session.set_working(false);
  REQUIRE(span.ok());
  CHECK(span.value().tracked > 0);
}

TEST_CASE("session: up can be set to any direction, turning the world so exports follow", "[session][up]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  CHECK_FALSE(session.make_up(librecam::Vec3::UnitX()).ok());  // nothing solved
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  REQUIRE(session.up_from_cameras().ok());
  const librecam::Vec3 p = session.project().points.front().position;
  // The solve came out upside down: what is now -Z is really up. The world turns over, so the camera and
  // the points go out the right way up, not just the label.
  REQUIRE(session.make_up(-librecam::Vec3::UnitZ()).ok());
  CHECK((session.up_direction() - librecam::Vec3::UnitZ()).norm() < 1e-9);
  const librecam::Vec3 q = session.project().points.front().position;
  CHECK(std::abs(q.z() + p.z()) < 1e-6);
  CHECK(std::abs(q.x() - p.x()) < 1e-6);  // half a turn about X
  // What was +X is up after this one.
  const librecam::Vec3 before = session.project().points.front().position;
  REQUIRE(session.make_up(librecam::Vec3::UnitX()).ok());
  CHECK(std::abs(session.project().points.front().position.z() - before.x()) < 1e-6);
  CHECK_FALSE(session.make_up(librecam::Vec3::Zero()).ok());
  CHECK(session.undo_world());  // a world move like any other
}

TEST_CASE("session: scene units default to metres and converting keeps real sizes", "[session][units]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  CHECK(session.units() == "m");
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  const librecam::Vec3 p = session.project().points.front().position;
  REQUIRE(session.add_proxy("box", -1, librecam::Vec3(1.0, 2.0, 1.0)).ok());
  REQUIRE(session.set_units("cm").ok());
  CHECK(session.units() == "cm");
  CHECK((session.project().points.front().position - 100.0 * p).norm() < 1e-6 * std::max(1.0, p.norm()));
  CHECK(std::abs(session.dummies().front().size.y() - 200.0) < 1e-6);  // 2 m is 200 cm
  CHECK(librecam::meters_per_unit("cm") == 0.01);
  CHECK(librecam::meters_per_unit("ft") == 0.3048);
  CHECK_FALSE(session.set_units("furlong").ok());
  // A label only, when asked not to convert.
  REQUIRE(session.set_units("m", false).ok());
  CHECK(session.units() == "m");
  CHECK((session.project().points.front().position - 100.0 * p).norm() < 1e-6 * std::max(1.0, p.norm()));
}

TEST_CASE("session: a proxy can be sized on each axis and keeps standing on its base", "[session][proxy]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  REQUIRE(session.add_proxy("box", -1, librecam::Vec3(1.0, 2.0, 1.0)).ok());
  const auto base = session.proxy_base("box 1");
  REQUIRE(base.has_value());
  REQUIRE(session.set_proxy_size("box 1", librecam::Vec3(3.0, 0.5, 2.0)).ok());
  CHECK((session.dummies().front().size - librecam::Vec3(3.0, 0.5, 2.0)).norm() < 1e-12);
  CHECK((*session.proxy_base("box 1") - *base).norm() < 1e-9);
  CHECK_FALSE(session.set_proxy_size("box 1", librecam::Vec3(1.0, 0.0, 1.0)).ok());
  CHECK_FALSE(session.set_proxy_size("nothing", librecam::Vec3::Ones()).ok());
}

TEST_CASE("session: proxies stand on their point, scale about their base, and up can be flipped and set", "[session][proxy]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  REQUIRE_FALSE(session.project().points.empty());
  const int id = session.project().points.front().track_id;
  const librecam::Vec3 p = session.project().points.front().position;
  const auto find = [&](const std::string& name) {
    for (const librecam::Dummy& d : session.dummies()) {
      if (d.name == name) {
        return d;
      }
    }
    FAIL("no proxy " << name);
    return librecam::Dummy{};
  };

  // A box has its lowest face on the point, not its middle; up is the world's own (here, how the cameras are held).
  const librecam::Vec3 up = session.up_direction();
  CHECK(session.scene().up.dot(up) > 0.999);
  REQUIRE(session.add_proxy("box", id, librecam::Vec3(1.0, 2.0, 1.0)).ok());
  const librecam::Dummy box = find("box 1");
  CHECK((box.world_from_dummy.translation() - (p + up * 1.0)).norm() < 1e-9);
  CHECK((box.world_from_dummy.so3() * librecam::Vec3::UnitY()).dot(up) > 0.999);  // its own +Y is up
  // A cone is centred too, so it stands with its point (the bottom) on the point and its circle up.
  REQUIRE(session.add_proxy("cone", id, librecam::Vec3(1.0, 3.0, 1.0)).ok());
  CHECK((find("cone 1").world_from_dummy.translation() - (p + up * 1.5)).norm() < 1e-9);
  // A locator is the point itself.
  REQUIRE(session.add_proxy("locator", id, librecam::Vec3::Ones()).ok());
  CHECK((find("locator 1").world_from_dummy.translation() - p).norm() < 1e-9);
  // Without a point they stand on the origin; a mesh needs its file; unknown kinds are refused.
  REQUIRE(session.add_proxy("box", -1, librecam::Vec3(2.0, 2.0, 2.0)).ok());
  CHECK((find("box 2").world_from_dummy.translation() - up * 1.0).norm() < 1e-9);
  CHECK_FALSE(session.add_proxy("mesh", id, librecam::Vec3::Ones()).ok());
  CHECK_FALSE(session.add_proxy("teapot", id, librecam::Vec3::Ones()).ok());
  CHECK_FALSE(session.add_proxy("box", 999999, librecam::Vec3::Ones()).ok());

  // Scaling keeps the base where it was.
  REQUIRE(session.scale_proxy("cone 1", 2.0).ok());
  const librecam::Dummy cone = find("cone 1");
  CHECK(cone.size.y() == Catch::Approx(6.0));
  CHECK((cone.world_from_dummy.translation() - (p + up * 3.0)).norm() < 1e-9);
  CHECK_FALSE(session.scale_proxy("cone 1", 0.0).ok());
  CHECK_FALSE(session.scale_proxy("nope", 2.0).ok());

  // Up: set from the cameras, flip, and back. The proxies stood along the cameras' up, so they keep standing when
  // the world is turned to put that up on +Z, and hang below their points when it is flipped.
  const auto height_over_point = [&] {  // along +Z, the aligned world's up
    return find("box 1").world_from_dummy.translation().z() - session.project().points.front().position.z();
  };
  const auto camera_up = [&] {
    librecam::Vec3 sum = librecam::Vec3::Zero();
    for (const auto& cam : session.scene().cameras) {
      sum += cam.up;
    }
    return librecam::Vec3(sum.normalized());
  };
  REQUIRE(session.up_from_cameras().ok());
  CHECK(camera_up().z() > 0.99);
  CHECK(session.scene().up.z() == Catch::Approx(1.0));  // aligned now: +Z is up
  CHECK(height_over_point() == Catch::Approx(1.0));  // it was stood along the cameras' up, which is now +Z
  const librecam::Vec3 point_before = session.project().points.front().position;
  REQUIRE(session.flip_up().ok());
  // Flipped: up is reversed and sticks, the solve has not moved, the proxies stand the other way on their points.
  CHECK(session.scene().up.z() == Catch::Approx(-1.0));
  CHECK(camera_up().z() > 0.99);
  CHECK((session.project().points.front().position - point_before).norm() < 1e-12);
  CHECK(height_over_point() == Catch::Approx(-1.0));
  const librecam::Dummy hanging = find("cone 1");  // a cone still has its point on its point
  CHECK((hanging.world_from_dummy.translation() - point_before).norm() == Catch::Approx(0.5 * hanging.size.y()));
  CHECK((hanging.world_from_dummy.so3() * librecam::Vec3::UnitY()).z() < -0.99);
  // A world move carries up with it: turning the world half over about X puts the flipped up back on +Z.
  REQUIRE(session.rotate_world(librecam::Vec3(180.0, 0.0, 0.0)).ok());
  CHECK(session.scene().up.z() == Catch::Approx(1.0));
  REQUIRE(session.undo_world());
  CHECK(session.scene().up.z() == Catch::Approx(-1.0));
  REQUIRE(session.flip_up().ok());
  CHECK(session.scene().up.z() == Catch::Approx(1.0));
  CHECK(height_over_point() == Catch::Approx(1.0));
  // A proxy added once up is right stands up from its point.
  REQUIRE(session.add_proxy("box", id, librecam::Vec3(1.0, 2.0, 1.0)).ok());
  CHECK((find("box 3").world_from_dummy.translation().z() - session.project().points.front().position.z()) == Catch::Approx(1.0));
  REQUIRE(session.rotate_world(librecam::Vec3(0.0, 0.0, 90.0)).ok());
  CHECK(std::abs(camera_up().z()) > 0.99);  // turning about Z does not change which way is up
  CHECK(session.undo_world());
  CHECK(session.undo_world());
  CHECK(session.undo_world());
  CHECK(session.undo_world());
}

TEST_CASE("session: reset world undoes every world change; new points take the chosen boxes; export can keep Z up",
          "[session][world][proxy]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  const librecam::Vec3 start = session.project().points.front().position;
  CHECK(session.reset_world() == 0);  // nothing since the solve
  REQUIRE(session.rotate_world(librecam::Vec3(0.0, 0.0, 30.0)).ok());
  REQUIRE(session.flip_up().ok());
  CHECK(session.reset_world() == 2);
  CHECK((session.project().points.front().position - start).norm() < 1e-9);
  CHECK(session.up_direction().z() > 0.99);

  // Boxes for new points.
  const int id = session.add_tracker(1, 100, 75).value();
  REQUIRE(session.set_tracker_settings(id, [] {
                librecam::TrackerSettings s;
                s.pattern_half = 12.0;
                s.search_half = 40.0;
                return s;
              }()).ok());
  REQUIRE(session.use_boxes_for_new_points(id, 1).ok());
  const int next = session.add_tracker(1, 120, 80).value();
  CHECK(session.tracker(next)->pattern.half_width == Catch::Approx(12.0));
  CHECK(session.tracker(next)->search.half_width == Catch::Approx(40.0));
  CHECK_FALSE(session.use_boxes_for_new_points(987654, 1).ok());

  // A point set not to be tracked is left exactly as it is, and the flag is kept.
  const auto before = session.tracker(next)->samples();
  REQUIRE(session.set_track_frozen(next, true).ok());
  CHECK(session.track_frozen(next));
  CHECK_FALSE(session.retrack(next).ok());
  CHECK(session.tracker(next)->samples().size() == before.size());
  CHECK_FALSE(session.set_track_frozen(987654, true).ok());
  REQUIRE(session.set_track_frozen(next, false).ok());
  CHECK_FALSE(session.track_frozen(next));

  CHECK(session.fps() == Catch::Approx(24.0));
  REQUIRE(session.set_fps(25.0).ok());
  CHECK(session.fps() == Catch::Approx(25.0));
  CHECK_FALSE(session.set_fps(0.0).ok());

  // A point can have a colour of its own; a bad colour is refused.
  REQUIRE(session.set_track_colour(next, "#ff8800").ok());
  CHECK(session.track_colours().at(next) == "#ff8800");
  CHECK_FALSE(session.set_track_colour(next, "orange").ok());
  CHECK_FALSE(session.set_track_colour(987654, "#ffffff").ok());
  REQUIRE(session.set_track_colour(next, "").ok());
  CHECK(session.track_colours().count(next) == 0);

  // Both up axes export.
  const auto y_up = session.export_to("json", scratch.path / "y", {{"up_axis", "y"}});
  const auto z_up = session.export_to("json", scratch.path / "z", {{"up_axis", "z"}});
  CHECK(y_up.ok());
  CHECK(z_up.ok());
  const auto shifted = session.export_to("chan", scratch.path / "shift", {{"frame_offset", 1000}});
  REQUIRE(shifted.ok());
  std::ifstream chan(shifted.value().front());
  int first_frame = -1;
  chan >> first_frame;
  CHECK(first_frame >= 1000);
}

TEST_CASE("session: the sensor and lens the user entered are kept, held by the solve and used by the export",
          "[session][camera][export]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const double width_px = session.project().camera.image_width;

  CHECK(session.camera_entry().sensor_width_mm == 0.0);  // nothing entered: nothing claimed
  librecam::Session::CameraEntry entry;
  entry.sensor_width_mm = 54.12;
  entry.sensor_height_mm = 25.58;
  entry.focal_mm = 50.0;
  session.set_camera_entry(entry);
  session.set_known_focal(entry.focal_mm * width_px / entry.sensor_width_mm);

  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  // The solve, lens fit included, left the typed focal length alone.
  CHECK(session.project().camera.fx == Catch::Approx(entry.focal_mm * width_px / entry.sensor_width_mm));
  CHECK(session.project().camera.source == librecam::ParamSource::kKnown);

  const auto written = session.export_to("nuke", scratch.path / "nk");
  REQUIRE(written.ok());
  std::string script;
  for (const auto& file : written.value()) {
    if (file.extension() == ".nk") {
      std::ifstream in(file);
      script.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    }
  }
  REQUIRE_FALSE(script.empty());
  const auto number_after = [&script](const std::string& key) {
    const auto at = script.find(" " + key + " ");
    return at == std::string::npos ? -1.0 : std::stod(script.substr(at + key.size() + 2));
  };
  CHECK(number_after("focal") == Catch::Approx(50.0).margin(0.01));
  CHECK(number_after("haperture") == Catch::Approx(54.12).margin(0.001));

  // Kept with the project.
  const fs::path saved = scratch.path / "entry.json";
  REQUIRE(session.save(saved).ok());
  librecam::Session reopened;
  REQUIRE(reopened.load(saved).ok());
  CHECK(reopened.camera_entry().sensor_width_mm == Catch::Approx(54.12));
  CHECK(reopened.camera_entry().focal_mm == Catch::Approx(50.0));

  // An approximate focal length is a starting value: the solve is free to move it.
  session.set_approximate_focal(1234.0);
  CHECK(session.project().camera.fx == Catch::Approx(1234.0));
  CHECK(session.project().camera.source != librecam::ParamSource::kKnown);
}

TEST_CASE("session: the distortion setup is kept, fits from the tracks, and feeds back into the solve",
          "[session][distortion]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  CHECK(session.distortion_setup().model == "auto");  // nothing set: the plate decides (spherical or anamorphic)
  CHECK(session.distortion_setup().states.empty());
  CHECK_FALSE(session.fit_distortion({}, nullptr).ok());  // nothing solved yet

  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  const std::size_t versions = session.solve_versions().size();

  // The adjustment from the tracks, with progress, kept as the current solution and as a version.
  int attempts = 0;
  const auto fitted = session.fit_distortion([&attempts](const librecam::DistortionAttempt&) { ++attempts; }, nullptr);
  REQUIRE(fitted.ok());
  CHECK(attempts > 5);
  REQUIRE(session.project().lens.has_value());
  CHECK(session.solve_versions().size() == versions + 1);
  CHECK(session.last_distortion().has_value());
  const auto check = session.distortion_check();
  REQUIRE(check.ok());
  CHECK(check.value().observations > 0);

  // A fixed term in the setup is applied as given by the next solve: the fix feeds back.
  librecam::Session::DistortionSetup setup;
  setup.start = {0.03, 0.0, 0.0, 0.0};
  setup.states = {0, 0, 0, 0};
  session.set_distortion_setup(setup);
  REQUIRE(session.solve().ok());
  REQUIRE(session.project().lens.has_value());
  CHECK(session.project().lens->params.at(0) == Catch::Approx(0.03));

  // Kept with the project.
  const fs::path saved = scratch.path / "distortion.json";
  REQUIRE(session.save(saved).ok());
  librecam::Session reopened;
  REQUIRE(reopened.load(saved).ok());
  CHECK(reopened.distortion_setup().start.at(0) == Catch::Approx(0.03));
  // Four entries were saved, the layout of the two-term lens: they come back moved onto today's lens by name.
  CHECK(reopened.distortion_setup().states == std::vector<int>({0, 0, 0, 0, 0}));
}

TEST_CASE("session: a track switched off after the solve keeps its point and stays out of the lens fit and refine",
          "[session][distortion][refine]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  REQUIRE_FALSE(session.project().points.empty());
  // Switched off once it has a solved point: the point stays, the track drops out of the fits.
  const int off = session.project().points.front().track_id;
  REQUIRE(session.set_track_weight(off, 0.0).ok());
  const auto has_point = [&] {
    return std::any_of(session.project().points.begin(), session.project().points.end(),
                       [&](const librecam::PointEntry& p) { return p.track_id == off; });
  };
  REQUIRE(session.fit_distortion({}, nullptr).ok());  // was: "point refers to unknown track id"
  CHECK(has_point());
  REQUIRE(session.fit_distortion({}, nullptr, /*thorough=*/true).ok());
  CHECK(has_point());
  REQUIRE(session.distortion_check().ok());
  REQUIRE(session.refine().ok());
  CHECK(has_point());
}

TEST_CASE("session: an anamorphic plate says so at ingest and the squeeze is part of the camera",
          "[session][anamorphic]") {
  Scratch scratch;
  fs::create_directories(scratch.path);
  for (int f = 1; f <= 2; ++f) {
    char name[64];
    std::snprintf(name, sizeof(name), "squeezed.%04d.exr", f);
    const std::vector<float> px(static_cast<std::size_t>(64) * 32 * 4, 0.5F);
    auto out = OIIO::ImageOutput::create((scratch.path / name).string());
    REQUIRE(out);
    OIIO::ImageSpec spec(64, 32, 4, OIIO::TypeDesc::FLOAT);
    spec.attribute("PixelAspectRatio", 2.0F);  // what a camera or scanner writes for a 2x squeezed plate
    REQUIRE(out->open((scratch.path / name).string(), spec));
    REQUIRE(out->write_image(OIIO::TypeDesc::FLOAT, px.data()));
    REQUIRE(out->close());
  }
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const auto squeeze = session.squeeze();
  CHECK(squeeze.value == Catch::Approx(2.0));
  CHECK(squeeze.source == "metadata");
  const librecam::CameraDef& camera = session.project().camera;
  CHECK(camera.fy / camera.fx == Catch::Approx(2.0));  // fx = f / squeeze, fy = f

  // Kept with the project.
  const fs::path saved = scratch.path.parent_path() / (scratch.path.filename().string() + "_squeeze.json");
  REQUIRE(session.save(saved).ok());
  librecam::Session reopened;
  REQUIRE(reopened.load(saved).ok());
  CHECK(reopened.squeeze().value == Catch::Approx(2.0));
  CHECK(reopened.squeeze().source == "metadata");
  std::error_code ec;
  fs::remove(saved, ec);

  // The user can overrule it, and the vertical focal length stays.
  const double fy = camera.fy;
  session.set_squeeze(1.0, "user");
  CHECK(session.squeeze().value == 1.0);
  CHECK(session.squeeze().source == "user");
  CHECK(session.project().camera.fx == Catch::Approx(fy));
  CHECK(session.project().camera.fy == Catch::Approx(fy));
}

TEST_CASE("session: a squeezed plate is exported desqueezed, and the report says so", "[session][anamorphic][export]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  CHECK(session.squeeze().value == 1.0);  // a plate with no pixel aspect in it is square
  CHECK(session.squeeze().source == "default");
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  session.set_squeeze(2.0, "user");  // declared afterwards: only the way it is exported changes

  const auto written = session.export_to("nuke", scratch.path / "nk");
  REQUIRE(written.ok());
  std::string script;
  std::string report;
  for (const auto& file : written.value()) {
    std::ifstream in(file);
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (file.extension() == ".nk") {
      script = text;
    } else if (file.filename() == "export_report.json") {
      report = text;
    }
  }
  REQUIRE_FALSE(script.empty());
  CHECK(script.find("format \"" + std::to_string(2 * kW) + " " + std::to_string(kH)) != std::string::npos);
  CHECK(report.find("desqueezed") != std::string::npos);

  // Asked not to, it exports the plate as recorded.
  const auto raw = session.export_to("nuke", scratch.path / "nk_raw", {{"desqueeze", false}});
  REQUIRE(raw.ok());
  std::string raw_script;
  for (const auto& file : raw.value()) {
    if (file.extension() == ".nk") {
      std::ifstream in(file);
      raw_script.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    }
  }
  CHECK(raw_script.find("format \"" + std::to_string(kW) + " " + std::to_string(kH)) != std::string::npos);
}

TEST_CASE("session: object groups keep their points out of the camera solve", "[session][groups]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  CHECK(session.point_groups().empty());
  const auto made = session.add_point_group("car");
  REQUIRE(made.ok());
  CHECK_FALSE(session.add_point_group("car").ok());
  CHECK_FALSE(session.add_point_group("").ok());
  CHECK_FALSE(session.assign_point_group({1}, 99).ok());

  std::vector<int> ids;
  for (const auto& t : session.project().trackers) {
    ids.push_back(t.id);
  }
  REQUIRE(ids.size() > 6);
  const std::vector<int> moved{ids[0], ids[1], ids[2]};
  REQUIRE(session.assign_point_group(moved, made.value()).ok());
  CHECK(session.tracker(ids[0])->point_group == made.value());
  REQUIRE(session.set_region_group(0, made.value()).ok());
  CHECK(session.region_group(0) == made.value());
  CHECK(session.region_group(3) == 0);
  CHECK_FALSE(session.set_group_scale(made.value(), ids[0], ids[0], 2.0).ok());
  REQUIRE(session.set_group_scale(made.value(), ids[0], ids[1], 2.0).ok());
  CHECK(session.point_groups().front().scale_distance == Catch::Approx(2.0));

  const auto solved = session.solve();
  REQUIRE(solved.ok());
  for (const auto& p : session.project().points) {
    CHECK(p.track_id != ids[0]);  // not part of the camera's scene
    CHECK(p.track_id != ids[1]);
    CHECK(p.track_id != ids[2]);
  }
  (void)session.scene();  // the objects are drawn from this; a group that could not be placed says why

  REQUIRE(session.remove_point_group(made.value()).ok());
  CHECK(session.tracker(ids[0])->point_group == 0);
  CHECK(session.region_group(0) == 0);
  CHECK(session.point_groups().empty());
}

TEST_CASE("session: a solve always leaves the project a lens, an estimate when nothing was measured",
          "[session][solve][lens]") {
  Scratch scratch;
  write_plate(scratch.path);  // an undistorted plate: the fit has nothing to keep
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  REQUIRE(session.project().lens.has_value());
  CHECK(session.project().lens->model == "brown_conrady");
  CHECK(session.project().lens->source != librecam::ParamSource::kKnown);
  CHECK_FALSE(session.project().lens->params.empty());
}

TEST_CASE("session: coplanar groups can be edited, and points taken out of them", "[session][coplanar]") {
  librecam::Session session;
  REQUIRE(session.add_coplanar_group({1, 2, 3, 4, 5}).ok());
  REQUIRE(session.add_coplanar_group({10, 11, 12, 13}).ok());
  // Points added to and taken out of a group; under four is refused.
  REQUIRE(session.set_coplanar_group(0, {1, 2, 3, 4, 5, 6}).ok());
  CHECK(session.coplanar_groups()[0].size() == 6);
  CHECK_FALSE(session.set_coplanar_group(0, {1, 2, 3}).ok());
  CHECK_FALSE(session.set_coplanar_group(5, {1, 2, 3, 4}).ok());  // no such group
  // Taking a point out of every group: the second group drops under four and goes.
  int removed = 0;
  CHECK(session.remove_from_coplanar_groups({6, 13}, &removed) == 2);
  CHECK(removed == 1);
  REQUIRE(session.coplanar_groups().size() == 1);
  CHECK(session.coplanar_groups()[0] == std::vector<int>({1, 2, 3, 4, 5}));
  CHECK(session.remove_from_coplanar_groups({99}) == 0);  // in no group
}

TEST_CASE("session: an untrackable section is left out of the solve and the camera filled in across it",
          "[session][solve][untrackable]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  const int first = session.first_frame();
  const int last = session.last_frame();
  REQUIRE(last - first >= 7);
  // Two sections in one shot: one in the middle (marked end first, which works either way round), one at the end.
  const int a = first + 3;
  REQUIRE(session.add_untrackable_section(a + 1, a).ok());
  REQUIRE(session.add_untrackable_section(last, last).ok());
  CHECK_FALSE(session.add_untrackable_section(first, last).ok());  // not the whole shot
  REQUIRE(session.untrackable_sections().size() == 2);
  CHECK(session.untrackable_sections()[0].first == a);
  CHECK(session.untrackable_sections()[0].last == a + 1);
  std::size_t observations = 0;
  for (const librecam::Track& t : session.project().tracks) {
    observations += t.observations.size();
  }

  const auto solved = session.solve();
  REQUIRE(solved.ok());
  // Every frame of each section has a camera, filled in, and the solve says so.
  for (const librecam::FrameSpan& s : session.untrackable_sections()) {
    for (int f = s.first; f <= s.last; ++f) {
      CHECK(session.camera_interpolated(f));
    }
  }
  CHECK_FALSE(session.camera_interpolated(first));
  bool noted = false;
  for (const std::string& n : solved.value().notes) {
    noted = noted || n.find("untrackable") != std::string::npos;
  }
  CHECK(noted);
  // The tracks are kept as tracked, sections included.
  std::size_t after = 0;
  for (const librecam::Track& t : session.project().tracks) {
    after += t.observations.size();
  }
  CHECK(after == observations);
  // Refine keeps the sections filled; kept with the project; removed again.
  REQUIRE(session.refine().ok());
  CHECK(session.camera_interpolated(a));
  const std::filesystem::path saved = scratch.path / "untrackable.json";
  REQUIRE(session.save(saved).ok());
  librecam::Session again;
  REQUIRE(again.open_sequence(scratch.path).ok());
  REQUIRE(again.load(saved).ok());
  CHECK(again.untrackable_sections().size() == 2);
  CHECK(again.remove_untrackable_section_at(a + 1));
  CHECK(again.untrackable_sections().size() == 1);
  CHECK(again.clear_untrackable_sections() == 1);
  CHECK(again.untrackable_sections().empty());
}

TEST_CASE("session: refine starts from the solution and keeps the world", "[session][solve][refine]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  CHECK_FALSE(session.refine().ok());  // nothing solved yet
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  const librecam::Vec3 up = session.up_direction();
  const librecam::Vec3 first = session.project().points.front().position;
  const auto refined = session.refine();
  REQUIRE(refined.ok());
  CHECK(refined.value().rms_px < 2.0);
  const auto quick = session.reestimate();
  REQUIRE(quick.ok());
  CHECK(session.health()->rms_px < 2.0);
  CHECK((session.up_direction() - up).norm() < 1e-9);
  CHECK((session.project().points.front().position - first).norm() < 0.5 * std::max(1.0, first.norm()));
}

TEST_CASE("session: refine holds the lens centre unless it is left to the solver", "[session][solve][refine]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  const double cx = session.project().camera.cx;
  const double cy = session.project().camera.cy;
  for (int i = 0; i < 3; ++i) {  // repeated refines once walked the centre off by a hundred pixels
    REQUIRE(session.refine().ok());
  }
  CHECK(session.project().camera.cx == cx);
  CHECK(session.project().camera.cy == cy);
  // A centre walked off by an older Refine (saved that way) is put back in the middle.
  const std::filesystem::path file = scratch.path / "walked.json";
  REQUIRE(session.save(file).ok());
  nlohmann::json doc;
  {
    std::ifstream in(file);
    in >> doc;
  }
  nlohmann::json& camera = doc.contains("camera") ? doc["camera"] : doc["project"]["camera"];
  camera["cx"] = camera["cx"].get<double>() + 100.0;
  {
    std::ofstream out(file);
    out << doc.dump();
  }
  librecam::Session again;
  REQUIRE(again.load(file).ok());
  REQUIRE(again.project().camera.cx == cx + 100.0);
  CHECK(again.reset_lens_centre());
  CHECK(again.project().camera.cx == 0.5 * (again.project().camera.image_width - 1.0));
  CHECK(again.project().camera.cy == 0.5 * (again.project().camera.image_height - 1.0));
  CHECK(again.edited_since_solve());
  CHECK_FALSE(again.reset_lens_centre());
}

TEST_CASE("session: after a trim with a cusped limit, refine is guided by the first solve", "[session][solve][refine]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  const auto solved = session.solve();
  REQUIRE(solved.ok());
  std::map<int, librecam::Vec3> centre;
  librecam::Vec3 low = librecam::Vec3::Constant(1e300);
  librecam::Vec3 high = -low;
  for (const auto& pose : session.project().poses) {
    const librecam::Vec3 c = pose.camera_from_world.inverse().translation();
    centre[pose.frame] = c;
    low = low.cwiseMin(c);
    high = high.cwiseMax(c);
  }
  const double extent = std::max(1e-6, (high - low).norm());

  // A limit that is tight over the first half of the shot and loose over the second: a cusp in the middle.
  std::vector<double> errors;
  for (const auto& t : session.track_errors()) {
    for (const auto& [f, px] : t.by_frame) {
      errors.push_back(px);
    }
  }
  REQUIRE_FALSE(errors.empty());
  std::nth_element(errors.begin(), errors.begin() + static_cast<std::ptrdiff_t>(errors.size() / 2), errors.end());
  const double tight = errors[errors.size() / 2];  // half of the first half goes
  const double mid = 0.5 * (session.first_frame() + session.last_frame());
  const librecam::Session::ErrorCurve cusp = {
      {session.first_frame(), tight}, {mid, tight}, {mid + 1.0, 1000.0}, {session.last_frame(), 1000.0}};
  CHECK(librecam::Session::error_limit(cusp, session.first_frame()) == tight);
  CHECK(librecam::Session::error_limit(cusp, mid + 1.0) == 1000.0);
  const auto trimmed = session.trim_by_error(cusp);
  REQUIRE(trimmed.frames > 0);
  REQUIRE_FALSE(session.project().poses.empty());  // a trim keeps the solve: refine starts from it
  const auto usable = [&session] {
    int frames = 0;
    for (const auto& r : session.track_rows()) {
      frames += r.length;
    }
    return frames;
  };
  const int after_trim = usable();

  const auto refined = session.refine();
  REQUIRE(refined.ok());
  CHECK(refined.value().rms_px <= solved.value().rms_px + 1e-6);  // the noisier observations are gone
  CHECK(usable() == after_trim);                                   // the trimmed frames stay off
  double moved = 0.0;
  for (const auto& pose : session.project().poses) {
    if (const auto it = centre.find(pose.frame); it != centre.end()) {
      moved = std::max(moved, (pose.camera_from_world.inverse().translation() - it->second).norm());
    }
  }
  CHECK(moved < 0.05 * extent);  // guided: the camera path stays where the first solve put it
}

TEST_CASE("session: a measured distance saved with the project is used by the next solve", "[session][world][constraints]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  const auto& points = session.project().points;
  REQUIRE(points.size() >= 2);
  const int a = points[0].track_id;
  const int b = points[1].track_id;
  const double before = (points[0].position - points[1].position).norm();
  REQUIRE(before > 1e-6);
  session.set_constraints({{"distances", {{{"a", a}, {"b", b}, {"distance", 3.0 * before}, {"sigma", 0.001 * before}}}}});
  CHECK(session.constraints().at("distances").size() == 1);
  // A plane without three survey points is left out, with a note.
  session.set_constraints({{"distances", {{{"a", a}, {"b", b}, {"distance", 3.0 * before}, {"sigma", 0.001 * before}}}},
                           {"planes", {{{"tracks", {a, b}}, {"normal", {0, 0, 1}}, {"offset", 0.0}}}}});
  const auto report = session.solve();
  REQUIRE(report.ok());
  double after = 0.0;
  librecam::Vec3 pa;
  librecam::Vec3 pb;
  for (const auto& p : session.project().points) {
    if (p.track_id == a) {
      pa = p.position;
    }
    if (p.track_id == b) {
      pb = p.position;
    }
  }
  after = (pa - pb).norm();
  CHECK(after == Catch::Approx(3.0 * before).epsilon(0.1));
  bool noted = false;
  for (const std::string& n : report.value().notes) {
    noted = noted || n.find("planes and directions are not used") != std::string::npos;
  }
  CHECK(noted);
  session.set_constraints(nlohmann::json::object());
  CHECK(session.constraints().empty());
}

TEST_CASE("session: auto-track can have several regions; the first set replaces them all", "[session][region]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const auto square = [](double x, double y, double s) {
    return std::vector<librecam::Vec2>{{x, y}, {x + s, y}, {x + s, y + s}, {x, y + s}};
  };
  session.add_autotrack_region(square(10, 10, 20));  // no region yet: nothing to add to
  CHECK(session.autotrack_more_regions().empty());
  session.set_autotrack_region(square(10, 10, 60), 1);
  session.add_autotrack_region(square(100, 40, 50));
  CHECK(session.autotrack_more_regions().size() == 1);
  // The state saved with the project keeps both.
  const auto saved = scratch.path / "regions.librecam.json";
  REQUIRE(session.save(saved).ok());
  librecam::Session again;
  REQUIRE(again.load(saved).ok());
  CHECK(again.autotrack_region().size() == 4);
  CHECK(again.autotrack_more_regions().size() == 1);
  // Features start in either.
  const auto summary = session.track({}, 0, nullptr);
  CHECK((summary.ok() || summary.error().message.find("no features") != std::string::npos));
  session.set_autotrack_region({});
  CHECK(session.autotrack_more_regions().empty());
}

// ---- Side-loaded depth pass ----

namespace {

void write_depth_run(const fs::path& dir, int first, int last, float base) {
  for (int f = first; f <= last; ++f) {
    librecam::ImageFrame img;
    img.width = 4;
    img.height = 3;
    img.rgba.assign(4U * 3U * 4U, 1.0F);
    for (std::size_t i = 0; i < 12; ++i) {
      img.rgba[i * 4] = base + static_cast<float>(f);
    }
    char name[64];
    std::snprintf(name, sizeof(name), "d.%04d.exr", f);
    REQUIRE(librecam::write_image(dir / name, img).ok());
  }
}

}  // namespace

TEST_CASE("session: a depth pass is loaded beside the plate, saved with the project and read-only",
          "[session][depth]") {
  Scratch scratch;
  write_plate(scratch.path / "plate");
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path / "plate").ok());
  CHECK(session.depth_pass() == nullptr);
  CHECK_FALSE(session.depth_frame(session.first_frame()).ok());

  write_depth_run(scratch.path / "depth", session.first_frame(), session.last_frame(), 10.0F);
  librecam::DepthPassSpec spec;
  spec.path = (scratch.path / "depth").string();
  REQUIRE(session.set_depth_pass(spec).ok());
  REQUIRE(session.depth_pass() != nullptr);
  const auto map = session.depth_frame(session.first_frame());
  REQUIRE(map.ok());
  CHECK(map.value()->value[0] == Catch::Approx(10.0F + static_cast<float>(session.first_frame())));
  CHECK(session.depth_pass_spec().has_value());

  // The files are the user's: nothing may be written over them while the pass is open.
  librecam::ImageFrame other;
  other.width = 1;
  other.height = 1;
  other.rgba = {0.0F, 0.0F, 0.0F, 1.0F};
  char name[64];
  std::snprintf(name, sizeof(name), "d.%04d.exr", session.first_frame());
  CHECK_FALSE(librecam::write_image(scratch.path / "depth" / name, other).ok());

  REQUIRE(session.save(scratch.path / "p.json").ok());
  librecam::Session again;
  REQUIRE(again.load(scratch.path / "p.json").ok());
  REQUIRE(again.depth_pass() != nullptr);  // reopened from the saved setup
  CHECK(again.depth_pass_spec()->path == spec.path);

  session.clear_depth_pass();
  CHECK(session.depth_pass() == nullptr);
  CHECK_FALSE(session.depth_pass_spec().has_value());
}

TEST_CASE("session: a saved depth pass whose files are gone keeps its setup and says so", "[session][depth]") {
  Scratch scratch;
  write_plate(scratch.path / "plate");
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path / "plate").ok());
  write_depth_run(scratch.path / "depth", session.first_frame(), session.last_frame(), 1.0F);
  librecam::DepthPassSpec spec;
  spec.path = (scratch.path / "depth").string();
  REQUIRE(session.set_depth_pass(spec).ok());
  REQUIRE(session.save(scratch.path / "p.json").ok());
  session.clear_depth_pass();
  fs::remove_all(scratch.path / "depth");
  librecam::Session again;
  REQUIRE(again.load(scratch.path / "p.json").ok());  // the project still opens
  CHECK(again.depth_pass() == nullptr);
  CHECK(again.depth_pass_spec().has_value());  // and the setup is kept for when the files are back
  CHECK_FALSE(again.depth_pass_problem().empty());
}

TEST_CASE("session: a bad depth pass leaves the session as it was", "[session][depth]") {
  Scratch scratch;
  write_plate(scratch.path / "plate");
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path / "plate").ok());
  librecam::DepthPassSpec spec;
  spec.path = (scratch.path / "nothing").string();
  CHECK_FALSE(session.set_depth_pass(spec).ok());
  CHECK(session.depth_pass() == nullptr);
  CHECK_FALSE(session.depth_pass_spec().has_value());
}

TEST_CASE("session: checking a depth pass against the solve says why when it cannot", "[session][depth]") {
  Scratch scratch;
  write_plate(scratch.path / "plate");
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path / "plate").ok());
  const auto none = session.align_depth_pass();
  REQUIRE_FALSE(none.ok());
  CHECK(none.error().message.find("no depth pass") != std::string::npos);
}

TEST_CASE("session: the focus distance is kept with the project, and an unsolved shot reports no scale source", "[session][scale]") {
  Scratch scratch;
  write_plate(scratch.path / "plate");
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path / "plate").ok());
  CHECK_FALSE(session.focal_plane().has_value());
  librecam::FocalPlaneInput in;
  in.frame = 2;
  in.x0 = 10;
  in.y0 = 20;
  in.x1 = 30;
  in.y1 = 40;
  in.focus_distance_m = 3.5;
  in.tolerance = 0.08;
  session.set_focal_plane(in);
  const auto back = session.focal_plane();
  REQUIRE(back.has_value());
  CHECK(back->frame == 2);
  CHECK(back->focus_distance_m == 3.5);
  CHECK(back->tolerance == 0.08);
  const librecam::ScaleReport report = session.scale_report();
  CHECK(report.best == -1);
  CHECK(report.sources.size() == 4);
  CHECK_FALSE(report.findings.empty());
  session.clear_focal_plane();
  CHECK_FALSE(session.focal_plane().has_value());
}

TEST_CASE("session: the depth cue in the solve is off until asked for, and is kept with the project", "[session][depth]") {
  Scratch scratch;
  write_plate(scratch.path / "plate");
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path / "plate").ok());
  CHECK_FALSE(session.depth_cue_in_solve());
  session.set_depth_cue_in_solve(true);
  CHECK(session.depth_cue_in_solve());
  session.set_depth_cue_in_solve(false);
  CHECK_FALSE(session.depth_cue_in_solve());
}

namespace {
// The camera positions a JSON export wrote, frame by frame.
std::vector<librecam::Vec3> exported_positions(const std::vector<fs::path>& files) {
  std::vector<librecam::Vec3> out;
  for (const fs::path& f : files) {
    if (f.extension() != ".json") {
      continue;
    }
    std::ifstream in(f);
    const nlohmann::json j = nlohmann::json::parse(in, nullptr, false);
    if (!j.is_object() || !j.contains("frames")) {
      continue;
    }
    for (const auto& frame : j["frames"]) {
      const auto p = frame["position"].get<std::vector<double>>();
      out.emplace_back(p[0], p[1], p[2]);
    }
  }
  return out;
}
}  // namespace

TEST_CASE("session: exports follow the scene's own up, whatever way the world happens to be turned",
          "[session][export][up]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  REQUIRE(session.up_from_cameras().ok());
  const auto before = session.export_to("json", scratch.path / "a", {{"up_axis", "y"}});
  REQUIRE(before.ok());
  // Tilt the world: the chosen up tilts with it (it is the same scene), so the export must not change.
  librecam::Similarity tilt;
  tilt.rotation = Eigen::AngleAxisd(30.0 * std::numbers::pi / 180.0, librecam::Vec3::UnitX()).toRotationMatrix();
  REQUIRE(session.transform_world(tilt).ok());
  CHECK(std::abs(session.up_direction().z() - std::cos(30.0 * std::numbers::pi / 180.0)) < 1e-9);
  const auto after = session.export_to("json", scratch.path / "b", {{"up_axis", "y"}});
  REQUIRE(after.ok());
  const auto a = exported_positions(before.value());
  const auto b = exported_positions(after.value());
  REQUIRE_FALSE(a.empty());
  REQUIRE(a.size() == b.size());
  double worst = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    worst = std::max(worst, (a[i] - b[i]).norm());
  }
  CHECK(worst < 1e-6);
}

TEST_CASE("session: auto-tracking a region after a solve keeps the solve for a refine", "[session][solve][refine]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  const std::size_t poses = session.project().poses.size();
  const std::size_t trackers = session.project().trackers.size();
  session.set_autotrack_region({{5.0, 5.0}, {40.0, 5.0}, {40.0, 30.0}, {5.0, 30.0}}, session.first_frame());
  const auto added = session.track({}, 0, nullptr);
  REQUIRE(added.ok());
  CHECK(session.project().trackers.size() >= trackers);  // new points beside the old ones
  CHECK(session.project().poses.size() == poses);        // and the solve is still there
  CHECK_FALSE(session.project().points.empty());
  CHECK(session.refine().ok());                          // so Refine can start from it
}

TEST_CASE("session: auto-tracking again keeps every existing track's results and the solve", "[session][solve][refine]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  // What every tracker holds now, frame by frame.
  std::map<int, std::map<int, std::pair<librecam::Vec2, librecam::TrackerState>>> before;
  for (const librecam::Tracker& t : session.project().trackers) {
    for (const auto& [frame, sample] : t.samples()) {
      before[t.id][frame] = {sample.position, sample.state};
    }
  }
  const std::size_t poses = session.project().poses.size();
  REQUIRE(session.track({}, 1, nullptr).ok());  // T again, to add features
  int changed = 0;
  for (const librecam::Tracker& t : session.project().trackers) {
    const auto it = before.find(t.id);
    if (it == before.end()) {
      continue;  // a new feature
    }
    for (const auto& [frame, sample] : t.samples()) {
      const auto was = it->second.find(frame);
      if (was == it->second.end() || was->second.second != sample.state ||
          (was->second.first - sample.position).norm() > 1e-12) {
        ++changed;
      }
    }
  }
  CHECK(changed == 0);  // the work already done is not redone, nor lost
  CHECK(session.project().poses.size() == poses);
  CHECK(session.refine().ok());
}

TEST_CASE("session: an up that points against the cameras is reported, and the export says so", "[session][export][up]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  CHECK_FALSE(session.up_against_cameras_degrees().has_value());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  REQUIRE(session.up_from_cameras().ok());
  REQUIRE(session.up_against_cameras_degrees().has_value());
  CHECK(*session.up_against_cameras_degrees() < 1.0);
  const auto upright = session.export_to("json", scratch.path / "upright");
  REQUIRE(upright.ok());
  const auto report_text = [](const std::vector<fs::path>& files) {
    for (const fs::path& f : files) {
      if (f.filename() == "export_report.json") {
        std::ifstream in(f);
        return std::string(std::istreambuf_iterator<char>(in), {});
      }
    }
    return std::string();
  };
  CHECK(report_text(upright.value()).find("upside down") == std::string::npos);
  REQUIRE(session.make_up(-session.up_direction()).ok());  // turned over by mistake
  CHECK(*session.up_against_cameras_degrees() > 179.0);
  const auto over = session.export_to("json", scratch.path / "over");
  REQUIRE(over.ok());
  CHECK(report_text(over.value()).find("upside down") != std::string::npos);
}

TEST_CASE("session: the project file is backed up, rotating, before it is written over", "[session][save][backup]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const fs::path file = scratch.path / "shot.json";
  using std::chrono::minutes;
  const auto t0 = std::chrono::sys_days{std::chrono::year{2026} / 11 / 24} + std::chrono::hours{9};
  const auto backup = [&](auto when) {
    const auto made = librecam::Session::back_up_project_file(file, when, 20, minutes(5));
    REQUIRE(made.ok());
    return made.value();
  };
  CHECK_FALSE(backup(t0).has_value());  // nothing saved yet
  REQUIRE(session.save(file).ok());
  const std::string first = [&] {
    std::ifstream in(file);
    return std::string(std::istreambuf_iterator<char>(in), {});
  }();
  const auto copy = backup(t0);
  REQUIRE(copy.has_value());
  CHECK(copy->parent_path() == scratch.path / "shot.json.backups");
  CHECK(copy->filename() == "shot.20261124-090000.json");
  {
    std::ifstream in(*copy);
    CHECK(std::string(std::istreambuf_iterator<char>(in), {}) == first);  // the file as it was
  }
  CHECK_FALSE(backup(t0 + minutes(2)).has_value());  // a recent copy is there
  CHECK(backup(t0 + minutes(6)).has_value());
  for (int i = 2; i < 30; ++i) {
    REQUIRE(backup(t0 + minutes(6 * i)).has_value());
  }
  int kept = 0;
  for (const auto& entry : fs::directory_iterator(scratch.path / "shot.json.backups")) {
    kept += entry.path().extension() == ".json" ? 1 : 0;
  }
  CHECK(kept == 20);  // the newest twenty
  CHECK_FALSE(fs::exists(*copy));  // the oldest went
  // Something that is not a project is never copied over or treated as one.
  const fs::path other = scratch.path / "notes.json";
  std::FILE* f = std::fopen(other.string().c_str(), "w");
  REQUIRE(f != nullptr);
  std::fputs("{\"hello\": 1}", f);
  std::fclose(f);
  const auto none = librecam::Session::back_up_project_file(other, t0, 20, minutes(5));
  REQUIRE(none.ok());
  CHECK_FALSE(none.value().has_value());
}

TEST_CASE("session: the frame rate a file carries is read, in any of its spellings", "[session][fps]") {
  using librecam::frame_rate_from_metadata;
  CHECK(frame_rate_from_metadata({{"FramesPerSecond", "24000/1001"}}).value_or(0.0) == Catch::Approx(23.976).epsilon(1e-4));
  CHECK(frame_rate_from_metadata({{"framesPerSecond", 25.0}}).value_or(0.0) == 25.0);
  CHECK(frame_rate_from_metadata({{"dpx:FramesPerSecond", "29.97"}}).value_or(0.0) == Catch::Approx(29.97));
  CHECK_FALSE(frame_rate_from_metadata({{"FramesPerSecond", "0/0"}}).has_value());
  CHECK_FALSE(frame_rate_from_metadata({{"FramesPerSecond", "fast"}}).has_value());
  CHECK_FALSE(frame_rate_from_metadata({{"other", 24.0}}).has_value());
  CHECK_FALSE(frame_rate_from_metadata(nlohmann::json::array()).has_value());
}

TEST_CASE("session: USD and Alembic exports carry the ground and the proxies, where the camera and points are",
          "[session][world][export]") {
  Scratch scratch;
  librecam::Session session;
  solved_plate(session, scratch.path);
  std::vector<int> ids;
  for (const auto& p : session.project().points) {
    ids.push_back(p.track_id);
  }
  REQUIRE(ids.size() >= 4);
  librecam::AlignmentSpec spec;
  spec.ground_tracks = {ids[0], ids[ids.size() / 2], ids.back()};
  REQUIRE(session.align_world(spec).ok());
  const int boxed = ids[1];
  REQUIRE(session.add_proxy("box", boxed, librecam::Vec3(0.3, 0.5, 0.2)).ok());
  REQUIRE(session.add_proxy("locator", ids[2], librecam::Vec3::Constant(0.2)).ok());

  const auto slurp = [](const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  };
  const auto exported_point = [](const std::vector<Eigen::Vector3d>& points, const auto& point_ids, int id) {
    for (std::size_t i = 0; i < points.size(); ++i) {
      if (static_cast<int>(point_ids[i]) == id) {
        return points[i];
      }
    }
    FAIL("point " << id << " was not exported");
    return Eigen::Vector3d();
  };
  const auto at = [](const Eigen::Matrix4d& m, const Eigen::Vector3d& v) {
    return Eigen::Vector3d(m.topLeftCorner<3, 3>() * v + m.topRightCorner<3, 1>());
  };

  // USD (Y up): three objects, the ground first.
  {
    const fs::path out = scratch.path / "usd";
    REQUIRE(session.export_to("usd", out).ok());
    const auto scene = librecam::read_usda(slurp(out / "camera.usda"));
    REQUIRE(scene.ok());
    const auto& g = scene.value().geometry;
    REQUIRE(g.size() == 3);
    CHECK(g[0].name == "ground");
    CHECK(g[0].kind == "ground");
    CHECK(g[1].kind == "box");
    CHECK(g[2].kind == "locator");
    CHECK(g[2].points.empty());
    // The camera is above the ground in the file, as it is in the scene (the cameras' side of the ground is up).
    REQUIRE(session.scene().cameras.front().centre.z() > 0.0);
    for (const auto& frame : scene.value().frames) {
      CHECK(frame.world_from_camera(1, 3) > 0.0);
    }
    // The ground is y = 0 in the file, and faces up (+Y, anticlockwise as USD wants it).
    for (const auto& v : g[0].points) {
      CHECK(std::abs(at(g[0].world_from_local, v).y()) < 1e-9);
    }
    const auto& f = g[0].face_vertex_indices;
    REQUIRE(f.size() >= 3);
    const Eigen::Vector3d a = at(g[0].world_from_local, g[0].points[static_cast<std::size_t>(f[0])]);
    const Eigen::Vector3d b = at(g[0].world_from_local, g[0].points[static_cast<std::size_t>(f[1])]);
    const Eigen::Vector3d c = at(g[0].world_from_local, g[0].points[static_cast<std::size_t>(f[2])]);
    CHECK((b - a).cross(c - a).y() > 0.0);
    // The points the ground went through lie on it.
    for (const int id : spec.ground_tracks) {
      CHECK(std::abs(exported_point(scene.value().points, scene.value().track_ids, id).y()) < 1e-6);
    }
    // A locator for each point, on the point, on a layer of its own.
    REQUIRE(scene.value().locators.size() == scene.value().points.size());
    for (const auto& l : scene.value().locators) {
      CHECK(l.name == "track_" + std::to_string(l.track_id));
      CHECK((l.position - exported_point(scene.value().points, scene.value().track_ids, l.track_id)).norm() < 1e-9);
    }
    // The box's lowest face is on its point, as exported.
    const Eigen::Vector3d base = at(g[1].world_from_local, Eigen::Vector3d(0.0, -0.5 * 0.5, 0.0));
    CHECK((base - exported_point(scene.value().points, scene.value().track_ids, boxed)).norm() < 1e-6);
    CHECK(at(g[1].world_from_local, Eigen::Vector3d(0.0, 1.0, 0.0)).y() > base.y());  // it stands up
  }
  // Alembic: the same objects, the faces wound the other way (Alembic's front is clockwise).
  {
    const fs::path out = scratch.path / "abc";
    REQUIRE(session.export_to("alembic", out).ok());
    const auto scene = librecam::read_alembic(slurp(out / "camera.abc"));
    REQUIRE(scene.ok());
    const auto& g = scene.value().geometry;
    REQUIRE(g.size() == 3);
    CHECK(g[0].kind == "ground");
    CHECK(g[1].kind == "box");
    CHECK(g[2].kind == "locator");
    const auto& f = g[0].face_vertex_indices;
    REQUIRE(f.size() >= 3);
    const Eigen::Vector3d a = at(g[0].world_from_local, g[0].points[static_cast<std::size_t>(f[0])]);
    const Eigen::Vector3d b = at(g[0].world_from_local, g[0].points[static_cast<std::size_t>(f[1])]);
    const Eigen::Vector3d c = at(g[0].world_from_local, g[0].points[static_cast<std::size_t>(f[2])]);
    CHECK((b - a).cross(c - a).y() < 0.0);
    for (const auto& frame : scene.value().frames) {
      CHECK(frame.world_from_camera(1, 3) > 0.0);  // above the ground
    }
    const Eigen::Vector3d base = at(g[1].world_from_local, Eigen::Vector3d(0.0, -0.25, 0.0));
    CHECK((base - exported_point(scene.value().points, scene.value().point_ids, boxed)).norm() < 1e-5);    REQUIRE(scene.value().locators.size() == scene.value().points.size());
    for (const auto& [name, at_point] : scene.value().locators) {
      const int id = std::stoi(name.substr(6));
      CHECK((at_point - exported_point(scene.value().points, scene.value().point_ids, id)).norm() < 1e-5);
    }
  }
  // Nuke, classic 3D: one shape moved to every point (and to the locator proxy) in the LibreCam_locators group, the
  // ground and the box as OBJs read by full path in the LibreCam_geometry group.
  {
    const fs::path out = scratch.path / "nuke";
    REQUIRE(session.export_to("nuke", out).ok());
    const std::string nk = slurp(out / "scene.nk");
    CHECK(nk.find("name LibreCam_locators") != std::string::npos);
    CHECK(nk.find("name LibreCam_geometry") != std::string::npos);
    CHECK(nk.find("Scene {\n  inputs " + std::to_string(ids.size() + 1) + "\n  name locators") != std::string::npos);
    CHECK(nk.find("Scene {\n  inputs 2\n  name geometry") != std::string::npos);
    REQUIRE(fs::exists(out / "geo_ground.obj"));
    REQUIRE(fs::exists(out / "geo_box_1.obj"));
    std::istringstream obj(slurp(out / "geo_ground.obj"));
    int vertices = 0;
    for (std::string line; std::getline(obj, line);) {
      if (line.starts_with("v ")) {
        double x = 0.0;
        double y = 1.0;
        double z = 0.0;
        std::istringstream(line.substr(2)) >> x >> y >> z;
        CHECK(std::abs(y) < 1e-9);  // the ground is y = 0 in Nuke's axes
        ++vertices;
      }
    }
    CHECK(vertices > 4);
  }
  // Nuke 15+, the USD-based 3D system: the USD stage and a script that imports it.
  {
    const fs::path out = scratch.path / "nuke15";
    REQUIRE(session.export_to("nuke15", out).ok());
    CHECK(slurp(out / "scene.nk").find("GeoImport {") != std::string::npos);
    const auto scene = librecam::read_usda(slurp(out / "camera.usda"));
    REQUIRE(scene.ok());
    CHECK(scene.value().geometry.size() == 3);
    CHECK(scene.value().locators.size() == scene.value().points.size());
  }
  // A Z-up world handed to a Y-up file is turned: still above the ground, the ground still faces up.
  {
    const fs::path out = scratch.path / "usd_z";
    REQUIRE(session.export_to("usd", out, {{"up_axis", "z"}}).ok());
    const auto scene = librecam::read_usda(slurp(out / "camera.usda"));
    REQUIRE(scene.ok());
    CHECK(scene.value().frames.front().world_from_camera(1, 3) > 0.0);
    const auto& g = scene.value().geometry;
    REQUIRE_FALSE(g.empty());
    CHECK(at(g[0].world_from_local, Eigen::Vector3d(0.0, 1.0, 0.0)).y() > 0.999);
  }
  // Left out on request.
  {
    const fs::path out = scratch.path / "bare";
    REQUIRE(session.export_to("usd", out, {{"geometry", false}}).ok());
    const auto scene = librecam::read_usda(slurp(out / "camera.usda"));
    REQUIRE(scene.ok());
    CHECK(scene.value().geometry.empty());
  }
}

TEST_CASE("session: coplanar groups are kept with the project and used by refine", "[session][coplanar]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  REQUIRE(session.solve().ok());
  std::vector<int> ids;
  for (const auto& p : session.project().points) {
    ids.push_back(p.track_id);
  }
  REQUIRE(ids.size() >= 6);
  CHECK_FALSE(session.add_coplanar_group({ids[0], ids[1], ids[2]}).ok());  // three always lie on a plane
  CHECK_FALSE(session.add_coplanar_group({ids[0], ids[0], ids[1], ids[2]}).ok());  // the same point twice
  REQUIRE(session.add_coplanar_group({ids[0], ids[1], ids[2], ids[3], ids[4]}).ok());
  REQUIRE(session.coplanar_groups().size() == 1);
  CHECK(session.coplanar_groups().front().size() == 5);
  REQUIRE(session.refine().ok());

  const std::filesystem::path file = scratch.path / "coplanar.json";
  REQUIRE(session.save(file).ok());
  librecam::Session again;
  REQUIRE(again.load(file).ok());
  REQUIRE(again.coplanar_groups().size() == 1);
  CHECK(again.remove_coplanar_group(0));
  CHECK(again.coplanar_groups().empty());
  CHECK_FALSE(again.remove_coplanar_group(0));
}

TEST_CASE("session: a dense matcher's tracks join the project, cut to the plate and the work range", "[session][dense]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  session.set_track_range(librecam::FrameRange{2, 7});

  int seen_first = -1;
  int seen_last = -1;
  bool frames_read = true;
  const librecam::Session::DenseMatcher matcher =
      [&](std::span<const librecam::track::GrayImage> frames, int first, int last,
          const librecam::Session::Progress& progress,
          const std::atomic<bool>*) -> librecam::Result<std::vector<librecam::track::DenseTrack>> {
    seen_first = first;
    seen_last = last;
    for (int f = first; f <= last; ++f) {
      frames_read = frames_read && frames[static_cast<std::size_t>(f)].width == kW;
    }
    progress("tracking", 0.5);
    std::vector<librecam::track::DenseTrack> out(3);
    for (int f = 1; f <= 8; ++f) {  // starts before the range and runs past it
      out[0].points.push_back({f, librecam::Vec2(50.0 + f, 60.0), 0.9});
      out[2].points.push_back({f, librecam::Vec2(100.0, 40.0 + 0.5 * f), 0.8});
    }
    for (int f = 2; f <= 7; ++f) {  // leaves the plate on frame 5
      out[1].points.push_back({f, librecam::Vec2(kW - 4.0 + f, 30.0), 0.9});
    }
    return out;
  };
  std::vector<double> fractions;
  const auto done = session.track_dense(matcher, 3, [&](const std::string&, double f) { fractions.push_back(f); });
  REQUIRE(done.ok());
  CHECK(seen_first == 2);
  CHECK(seen_last == 7);
  CHECK(frames_read);
  CHECK(std::any_of(fractions.begin(), fractions.end(), [](double f) { return std::abs(f - 0.6) < 1e-9; }));  // 0.2 + 0.8 * 0.5
  REQUIRE(session.project().trackers.size() == 2);  // the one leaving the plate is too short once cut
  CHECK(done.value().discarded_short == 1);
  for (const librecam::Tracker& t : session.project().trackers) {
    CHECK(t.samples().begin()->first == 2);
    CHECK(t.samples().rbegin()->first == 7);
  }
  const int first_ids = session.project().trackers.front().id;

  // A second run keeps what is there and numbers the new ones after it.
  REQUIRE(session.track_dense(matcher, 3, nullptr).ok());
  REQUIRE(session.project().trackers.size() == 4);
  CHECK(session.project().trackers[2].id > session.project().trackers[1].id);
  CHECK(session.project().trackers.front().id == first_ids);
}

TEST_CASE("session: a failed or cancelled dense matcher leaves the session as it was", "[session][dense]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  const auto failing = [](std::span<const librecam::track::GrayImage>, int, int, const librecam::Session::Progress&,
                          const std::atomic<bool>*) -> librecam::Result<std::vector<librecam::track::DenseTrack>> {
    return librecam::Error{"RoMaV2 is not installed"};
  };
  const auto failed = session.track_dense(failing, 2, nullptr);
  REQUIRE_FALSE(failed.ok());
  CHECK(failed.error().message == "RoMaV2 is not installed");
  CHECK(session.project().trackers.empty());

  std::atomic<bool> cancel{false};
  const auto stopping = [&](std::span<const librecam::track::GrayImage>, int first, int,
                            const librecam::Session::Progress&,
                            const std::atomic<bool>*) -> librecam::Result<std::vector<librecam::track::DenseTrack>> {
    cancel = true;
    std::vector<librecam::track::DenseTrack> out(1);
    out[0].points = {{first, librecam::Vec2(10, 10), 1.0}, {first + 1, librecam::Vec2(11, 10), 1.0}};
    return out;
  };
  const auto stopped = session.track_dense(stopping, 2, nullptr, &cancel);
  REQUIRE_FALSE(stopped.ok());
  CHECK(librecam::is_cancelled(stopped.error()));
  CHECK(session.project().trackers.empty());
  CHECK_FALSE(session.track_dense(nullptr, 2, nullptr).ok());
}

TEST_CASE("session: roto masks keep auto-track out, switch off covered frames, and undo", "[session][roto]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::track::AutotrackSettings settings = librecam::track::autotrack_settings_for(kW, kH, 30);
  settings.min_track_length = 3;
  // The right part of the plate, a little past its edges.
  const std::vector<librecam::RotoVertex> right = {
      librecam::RotoVertex{librecam::Vec2(110.0, -5.0)}, librecam::RotoVertex{librecam::Vec2(205.0, -5.0)},
      librecam::RotoVertex{librecam::Vec2(205.0, 155.0)}, librecam::RotoVertex{librecam::Vec2(110.0, 155.0)}};

  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track(settings, 0, nullptr).ok());
  const auto id = session.add_roto_mask(right, 0, "right");
  REQUIRE(id.ok());
  REQUIRE(session.roto_mask(id.value()).has_value());
  CHECK(session.roto_mask(id.value())->name == "right");
  CHECK(session.roto_covers_point(3, librecam::Vec2(150.0, 75.0)));
  CHECK_FALSE(session.roto_covers_point(3, librecam::Vec2(50.0, 75.0)));

  // Points tracked before the mask was drawn: their frames inside it are switched off.
  const auto off = session.apply_roto_masks();
  REQUIRE(off.ok());
  CHECK(off.value() > 0);

  // The switch-off and the mask undo one step at a time, and come back.
  REQUIRE(session.undo_edit());
  CHECK(session.roto_masks().size() == 1);
  REQUIRE(session.undo_edit());
  CHECK(session.roto_masks().empty());
  REQUIRE(session.redo_edit());
  CHECK(session.roto_masks().size() == 1);

  // An edit keys one point on another frame; removing the mask is undoable too.
  librecam::RotoShape shape = *session.roto_mask(id.value());
  librecam::key_point(shape, 0, 5, librecam::RotoVertex{librecam::Vec2(120.0, -5.0)});
  REQUIRE(session.update_roto_mask(shape).ok());
  CHECK(librecam::point_key_frames(*session.roto_mask(id.value()), 0) == std::set<int>{0, 5});
  REQUIRE(session.remove_roto_mask(id.value()).ok());
  CHECK(session.roto_masks().empty());
  REQUIRE(session.undo_edit());
  CHECK(session.roto_masks().size() == 1);
  CHECK_FALSE(session.remove_roto_mask(99).ok());

  // A fresh run with the mask in place starts no features inside it.
  librecam::Session fresh;
  REQUIRE(fresh.open_sequence(scratch.path).ok());
  REQUIRE(fresh.add_roto_mask(right, 0).ok());
  REQUIRE(fresh.track(settings, 0, nullptr).ok());
  REQUIRE_FALSE(fresh.project().trackers.empty());
  for (const librecam::Tracker& t : fresh.project().trackers) {
    if (!t.samples().empty()) {
      CHECK(t.samples().begin()->second.position.x() <= 112.0);
    }
  }
}

TEST_CASE("session: the rotomation rig, its keys and its fit are kept with the project", "[session][rotomation]") {
  librecam::Session session;
  CHECK_FALSE(session.rotomation_setup().has_value());
  CHECK_FALSE(session.set_rotomation_key(1, 0, librecam::Vec3(1, 2, 3)).ok());  // no rig yet
  CHECK_FALSE(session.solve_rig().ok());

  librecam::RotoSetup setup;
  setup.rig.name = "arm";
  librecam::RigJoint shoulder;
  shoulder.name = "shoulder";
  librecam::RigJoint elbow;
  elbow.name = "elbow";
  elbow.parent = 0;
  elbow.offset = librecam::Vec3(0.3, 0.0, 0.0);
  setup.rig.joints = {shoulder, elbow};
  setup.bindings.push_back(librecam::RigBinding{7, 1, librecam::Vec3(0.1, 0, 0), false});
  REQUIRE(session.set_rotomation_setup(setup).ok());
  REQUIRE(session.rotomation_setup().has_value());
  CHECK(session.rotomation_setup()->rig.joints.size() == 2);

  REQUIRE(session.set_rotomation_key(4, 1, librecam::Vec3(0, 0, 45)).ok());
  CHECK(session.rotomation_setup()->keys.angles_deg.at(4).at(1) == librecam::Vec3(0, 0, 45));
  CHECK_FALSE(session.set_rotomation_key(4, 5, librecam::Vec3(0, 0, 45)).ok());  // no such joint
  REQUIRE(session.set_rotomation_key(4, 1, std::nullopt).ok());
  CHECK(session.rotomation_setup()->keys.angles_deg.empty());
  CHECK_FALSE(session.set_rotomation_key(4, 1, std::nullopt).ok());

  const auto unsolved = session.solve_rig();
  REQUIRE_FALSE(unsolved.ok());
  CHECK(unsolved.error().message.find("camera") != std::string::npos);
  CHECK_FALSE(session.rotomation_solution().has_value());

  librecam::RotoSetup broken = setup;
  broken.rig.joints[1].parent = 1;
  CHECK_FALSE(session.set_rotomation_setup(broken).ok());
  REQUIRE(session.set_rotomation_setup(std::nullopt).ok());
  CHECK_FALSE(session.rotomation_setup().has_value());
}

TEST_CASE("session: a deforming object needs a group with a solved motion", "[session][deform_object]") {
  librecam::Session session;
  CHECK_FALSE(session.solve_deforming_group(3).ok());
  CHECK_FALSE(session.deforming_group(3).has_value());
  CHECK_FALSE(session.clear_deforming_group(3).ok());
  const auto group = session.add_point_group("face");
  REQUIRE(group.ok());
  const auto r = session.solve_deforming_group(group.value());
  REQUIRE_FALSE(r.ok());
  CHECK(r.error().message.find("no solved motion") != std::string::npos);
}
TEST_CASE("session: a mocap clip is loaded, kept by its path, bound and refused until the camera is solved",
          "[session][mocap]") {
  Scratch scratch;
  fs::create_directories(scratch.path);
  const fs::path file = scratch.path / "walk.bvh";
  {
    std::ofstream out(file);
    out << "HIERARCHY\nROOT Hips\n{\n OFFSET 0 0 0\n CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation "
           "Yrotation\n JOINT Head\n {\n  OFFSET 0 60 0\n  CHANNELS 3 Zrotation Xrotation Yrotation\n"
           "  End Site\n  {\n   OFFSET 0 20 0\n  }\n }\n}\nMOTION\nFrames: 3\nFrame Time: 0.04\n"
           "0 90 0 0 0 0 0 0 0\n1 90 0 0 0 0 0 0 0\n2 90 0 0 0 0 0 0 0\n";
  }
  librecam::Session session;
  CHECK(session.mocap_clip() == nullptr);
  CHECK_FALSE(session.quick_align_mocap({}).ok());
  CHECK_FALSE(session.load_mocap(scratch.path / "missing.bvh").ok());
  REQUIRE(session.load_mocap(file).ok());
  REQUIRE(session.mocap_clip() != nullptr);
  CHECK(session.mocap_clip()->joints.size() == 3);
  CHECK(std::abs(session.mocap_clip()->fps - 25.0) < 1e-9);
  CHECK(session.mocap_file() == file);
  CHECK_FALSE(session.bind_mocap({12345}, 1).ok());  // no such point
  CHECK_FALSE(session.bind_mocap({}, 9).ok());        // no such joint
  const auto unsolved = session.quick_align_mocap({});
  REQUIRE_FALSE(unsolved.ok());
  CHECK(unsolved.error().message.find("camera") != std::string::npos);
  CHECK_FALSE(session.export_mocap(scratch.path, "walk").ok());  // nothing aligned
  session.clear_mocap();
  CHECK(session.mocap_clip() == nullptr);
  CHECK_FALSE(session.mocap_file().has_value());
}
TEST_CASE("session: mocap is aligned through the lens, not as if the plate were undistorted", "[session][mocap]") {
  Scratch scratch;
  fs::create_directories(scratch.path);
  // A camera dollying past a figure of four joints standing still; the plate has strong barrel distortion.
  librecam::Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = p.camera.fy = 1400.0;
  p.camera.cx = 960.0;
  p.camera.cy = 540.0;
  p.lens = librecam::ProjectLens{"brown_conrady", 1, {}, librecam::ParamSource::kKnown};
  auto made = librecam::make_lens_model("brown_conrady");
  REQUIRE(made.ok());
  const std::unique_ptr<librecam::LensModel> model = std::move(made.value());
  p.lens->version = model->version();
  p.lens->params.assign(static_cast<std::size_t>(model->parameter_count()), 0.0);
  p.lens->params[0] = -0.15;
  const std::vector<librecam::Vec3> joints = {{-1.2, 0.8, 3.0}, {1.2, 0.8, 3.3}, {0.9, -0.7, 2.8}, {-1.0, -0.6, 3.5}};
  for (int f = 0; f < 20; ++f) {
    const librecam::Vec3 centre(-0.5 + 0.05 * f, 0.0, 0.0);
    p.poses.push_back(librecam::FramePose{f, Sophus::SE3d(Sophus::SO3d(), -centre)});
  }
  nlohmann::json clip = {{"format", "librecam-mocap"}, {"version", 1}, {"fps", 24}, {"units", "m"}, {"space", "world"}};
  for (std::size_t j = 0; j < joints.size(); ++j) {
    clip["joints"].push_back({{"name", "j" + std::to_string(j)}, {"parent", -1}});
    librecam::Track t;
    t.id = static_cast<int>(j) + 1;
    librecam::Tracker tracker;
    tracker.id = t.id;
    tracker.name = "p" + std::to_string(t.id);
    for (const librecam::FramePose& pose : p.poses) {
      const librecam::Vec3 c = pose.camera_from_world * joints[j];
      const librecam::Vec2 ideal(c.x() / c.z(), c.y() / c.z());
      librecam::Vec2 bent;
      REQUIRE(model->distort(p.lens->params.data(), ideal, bent));
      const librecam::Vec2 uv(1400.0 * bent.x() + 960.0, 1400.0 * bent.y() + 540.0);
      t.observations.push_back(librecam::Observation{pose.frame, uv});
      if (pose.frame == 0) {
        tracker.set_start(0, uv);
      } else {
        tracker.set_tracked(pose.frame, uv);
      }
    }
    p.tracks.push_back(std::move(t));
    p.trackers.push_back(std::move(tracker));
  }
  for (int f = 0; f < 20; ++f) {
    nlohmann::json row = nlohmann::json::array();
    for (const librecam::Vec3& x : joints) {
      row.push_back({x.x(), x.y(), x.z()});
    }
    clip["frames"].push_back(row);
  }
  const fs::path project_file = scratch.path / "shot.lcam";
  const fs::path clip_file = scratch.path / "figure.json";
  REQUIRE(librecam::save_project(project_file, p).ok());
  {
    std::ofstream out(clip_file);
    out << clip.dump();
  }
  librecam::Session session;
  REQUIRE(session.load(project_file).ok());
  REQUIRE(session.load_mocap(clip_file).ok());
  for (int j = 0; j < 4; ++j) {
    REQUIRE(session.bind_mocap({j + 1}, j).ok());
  }
  librecam::MocapAlignOptions o;
  o.space = librecam::MocapSpace::kWorld;
  o.refine_offset = false;
  const auto aligned = session.align_mocap(o);
  REQUIRE(aligned.ok());
  CHECK(aligned.value().rms_px < 0.05);
  // And the same joint drawn on the plate lands on the tracked pixel.
  const auto uv = session.plate_point(0, joints[0], false);
  REQUIRE(uv.has_value());
  CHECK((*uv - p.tracks[0].observations[0].uv).norm() < 0.05);

  // Refined motion is kept with the project, used for the pose, and dropped when a binding changes.
  CHECK_FALSE(session.mocap_refined());
  const auto refined = session.refine_mocap();
  REQUIRE(refined.ok());
  CHECK(refined.value().rms_px < 0.05);
  CHECK(session.mocap_refined());
  const auto pose = session.mocap_pose(3);
  REQUIRE(pose.has_value());
  CHECK((pose->positions[0] - joints[0]).norm() < 0.01);
  CHECK(session.mocap_motion().frames.size() == 20);
  REQUIRE(session.bind_mocap({4}, -1).ok());
  CHECK_FALSE(session.mocap_refined());

  // The model's own 2D joints, from a half-size image: points already bound, in a group that is not a rigid object.
  nlohmann::json kp = {{"format", "librecam-keypoints"}, {"version", 1}, {"fps", 24}, {"image_width", 960},
                       {"image_height", 540},           {"joints", {"j0", "j2", "nobody"}}};
  for (int f = 0; f < 20; ++f) {
    const auto& a = p.tracks[0].observations[static_cast<std::size_t>(f)].uv;
    const auto& b = p.tracks[2].observations[static_cast<std::size_t>(f)].uv;
    kp["frames"].push_back({{a.x() / 2, a.y() / 2, 0.9}, {b.x() / 2, b.y() / 2, f < 3 ? 0.1 : 0.9}, nullptr});
  }
  const fs::path kp_file = scratch.path / "figure_2d.json";
  {
    std::ofstream out(kp_file);
    out << kp.dump();
  }
  const auto imported = session.import_mocap_keypoints(kp_file, {});
  REQUIRE(imported.ok());
  REQUIRE(imported.value().size() == 2);
  CHECK(session.mocap_bindings().size() == 5);
  CHECK(session.ml_proposals().size() == 2);
  CHECK(session.object_solutions().empty());
  const librecam::Project ideal = session.pinhole_project();
  const auto track = std::find_if(ideal.tracks.begin(), ideal.tracks.end(),
                                  [&](const librecam::Track& t) { return t.id == imported.value()[1]; });
  REQUIRE(track != ideal.tracks.end());
  CHECK(track->observations.size() == 17);  // the unsure frames are left out

  // Export: the joints and a USD skeleton, from the refined motion.
  REQUIRE(session.refine_mocap().ok());
  const auto written = session.export_mocap(scratch.path / "out", "figure");
  REQUIRE(written.ok());
  CHECK(written.value() == std::vector<std::string>{"figure_mocap_joints.json", "figure_mocap.usda"});
  std::ifstream usd(scratch.path / "out" / "figure_mocap.usda");
  std::stringstream text;
  text << usd.rdbuf();
  CHECK(text.str().starts_with("#usda 1.0"));
  CHECK(text.str().find("def Skeleton") != std::string::npos);
  CHECK(text.str().find("quatf[] rotations.timeSamples") != std::string::npos);
}
TEST_CASE("session: imported landmark points reach the tracks the solvers read", "[session][landmarks]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  librecam::MlPlugin plugin;
  plugin.id = "test.landmarks";
  plugin.name = "test";
  plugin.landmarks = {librecam::MlLandmark{"nose", false, std::nullopt}};
  librecam::LandmarkResult result;
  for (int f = 1; f <= 5; ++f) {
    result.tracks["nose"][f] = librecam::LandmarkSample{librecam::Vec2(100.0 + f, 80.0), 0.9};
  }
  librecam::LandmarkTrackerOptions options;
  options.rigid_only = false;
  const auto imported = session.import_landmarks(plugin, result, "head", options);
  REQUIRE(imported.ok());
  REQUIRE(imported.value().trackers.size() == 1);
  const int id = imported.value().trackers[0];
  const auto& tracks = session.project().tracks;
  const auto track =
      std::find_if(tracks.begin(), tracks.end(), [&](const librecam::Track& t) { return t.id == id; });
  REQUIRE(track != tracks.end());
  CHECK(track->observations.size() == 5);
}
TEST_CASE("session: a moving object is solved through the lens, and a refinement does not outlive its camera",
          "[session][lens-object]") {
  Scratch scratch;
  fs::create_directories(scratch.path);
  librecam::Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = p.camera.fy = 1400.0;
  p.camera.cx = 960.0;
  p.camera.cy = 540.0;
  auto made = librecam::make_lens_model("brown_conrady");
  REQUIRE(made.ok());
  const std::unique_ptr<librecam::LensModel> model = std::move(made.value());
  p.lens = librecam::ProjectLens{"brown_conrady", model->version(), {}, librecam::ParamSource::kKnown};
  p.lens->params.assign(static_cast<std::size_t>(model->parameter_count()), 0.0);
  p.lens->params[0] = -0.15;
  // Thirty points in a box, turning and crossing the frame.
  std::vector<librecam::Vec3> body;
  for (int i = 0; i < 30; ++i) {
    body.emplace_back(0.9 * std::sin(1.7 * i), 0.7 * std::sin(2.3 * i + 1.0), 0.8 * std::sin(3.1 * i + 2.0));
  }
  for (int i = 0; i < 30; ++i) {
    librecam::Track t;
    t.id = i + 1;
    librecam::Tracker tracker;
    tracker.id = t.id;
    tracker.name = "p" + std::to_string(t.id);
    for (int f = 0; f < 30; ++f) {
      const librecam::Vec3 centre(-0.3 + 0.02 * f, 0.0, 0.0);
      const Sophus::SE3d camera(Sophus::SO3d(), -centre);
      const Sophus::SE3d object(Sophus::SO3d::rotY(0.04 * f), librecam::Vec3(-0.8 + 0.055 * f, 0.1, 4.0));
      const librecam::Vec3 c = camera * (object * body[static_cast<std::size_t>(i)]);
      librecam::Vec2 bent;
      REQUIRE(model->distort(p.lens->params.data(), librecam::Vec2(c.x() / c.z(), c.y() / c.z()), bent));
      const librecam::Vec2 uv(1400.0 * bent.x() + 960.0, 1400.0 * bent.y() + 540.0);
      t.observations.push_back(librecam::Observation{f, uv});
      if (f == 0) {
        tracker.set_start(0, uv);
        p.poses.push_back(librecam::FramePose{0, camera});
      } else {
        tracker.set_tracked(f, uv);
      }
      if (i == 0 && f > 0) {
        p.poses.push_back(librecam::FramePose{f, camera});
      }
    }
    if (i == 0) {
      std::sort(p.poses.begin(), p.poses.end(), [](const auto& a, const auto& b) { return a.frame < b.frame; });
    }
    p.tracks.push_back(std::move(t));
    p.trackers.push_back(std::move(tracker));
  }
  for (int i = 0; i < 8; ++i) {  // a still set, so the world can be moved
    p.points.push_back(librecam::PointEntry{100 + i, librecam::Vec3(i % 3 - 1.0, 1.0, 5.0 + i % 2)});
  }
  const fs::path file = scratch.path / "shot.json";
  REQUIRE(librecam::save_project(file, p).ok());
  librecam::Session session;
  REQUIRE(session.load(file).ok());
  const auto group = session.add_point_group("box");
  REQUIRE(group.ok());
  std::vector<int> ids;
  for (int i = 1; i <= 30; ++i) {
    ids.push_back(i);
  }
  REQUIRE(session.assign_point_group(ids, group.value()).ok());
  const auto& solved = session.object_solutions();
  INFO(session.object_note());
  REQUIRE(solved.size() == 1);
  CHECK(solved[0].rms_px < 0.1);

  // A mocap refinement is in world coordinates: once the camera changes it is not shown any more.
  nlohmann::json clip = {{"format", "librecam-mocap"}, {"version", 1}, {"fps", 24}, {"units", "m"}, {"space", "camera"},
                         {"joints", {{{"name", "a"}, {"parent", -1}}}}};
  for (int f = 0; f < 30; ++f) {
    clip["frames"].push_back({{0.01 * f, 0.1, 4.0}});
  }
  const fs::path clip_file = scratch.path / "one.json";
  {
    std::ofstream out(clip_file);
    out << clip.dump();
  }
  REQUIRE(session.load_mocap(clip_file).ok());
  REQUIRE(session.bind_mocap({1}, 0).ok());
  librecam::MocapAlignOptions o;
  o.space = librecam::MocapSpace::kCamera;
  o.refine_offset = false;
  REQUIRE(session.align_mocap(o).ok());
  REQUIRE(session.refine_mocap().ok());
  CHECK(session.mocap_refined());
  librecam::Similarity move;
  move.scale = 2.0;
  const librecam::Vec3 before = session.mocap_pose(5)->positions[0];
  const double scale_before = session.mocap_alignment()->scale;
  move.translation = librecam::Vec3(0.5, -1.0, 2.0);
  move.rotation = Eigen::AngleAxisd(0.5, librecam::Vec3::UnitY()).toRotationMatrix();
  REQUIRE(session.transform_world(move).ok());
  // The refinement and the alignment go with the world, and undo brings them back.
  CHECK(session.mocap_refined());
  CHECK((session.mocap_pose(5)->positions[0] - (2.0 * (move.rotation * before) + move.translation)).norm() < 1e-6);
  session.clear_mocap_refinement();
  CHECK(session.mocap_alignment()->scale == Catch::Approx(2.0 * scale_before));
  REQUIRE(session.undo_world());
  CHECK(session.mocap_alignment()->scale == Catch::Approx(scale_before));
  CHECK(session.mocap_refined());
}
TEST_CASE("session: the depth scene and mesh are unprojected through the lens, and a scale can be applied",
          "[session][depth-lens]") {
  Scratch scratch;
  fs::create_directories(scratch.path / "depth");
  librecam::Project p;
  p.camera.image_width = 192;
  p.camera.image_height = 108;
  p.camera.fx = p.camera.fy = 140.0;
  p.camera.cx = 96.0;
  p.camera.cy = 54.0;
  auto made = librecam::make_lens_model("brown_conrady");
  REQUIRE(made.ok());
  const std::unique_ptr<librecam::LensModel> model = std::move(made.value());
  p.lens = librecam::ProjectLens{"brown_conrady", model->version(), {}, librecam::ParamSource::kKnown};
  p.lens->params.assign(static_cast<std::size_t>(model->parameter_count()), 0.0);
  p.lens->params[0] = -0.15;
  for (int f = 0; f < 6; ++f) {
    p.poses.push_back(librecam::FramePose{f, Sophus::SE3d()});
  }
  // Points on a wall ten units away, seen where the lens puts them.
  for (int i = 0; i < 30; ++i) {
    const librecam::Vec3 x(-4.0 + 0.9 * (i % 10), -1.5 + 1.4 * (i / 10), 10.0);
    p.points.push_back(librecam::PointEntry{i + 1, x});
    librecam::Vec2 bent;
    REQUIRE(model->distort(p.lens->params.data(), librecam::Vec2(x.x() / 10.0, x.y() / 10.0), bent));
    librecam::Track t;
    t.id = i + 1;
    for (int f = 0; f < 6; ++f) {
      t.observations.push_back(librecam::Observation{f, librecam::Vec2(140.0 * bent.x() + 96.0, 140.0 * bent.y() + 54.0)});
    }
    p.tracks.push_back(std::move(t));
  }
  const fs::path file = scratch.path / "shot.json";
  REQUIRE(librecam::save_project(file, p).ok());
  for (int f = 0; f < 6; ++f) {
    librecam::ImageFrame img;
    img.width = 192;
    img.height = 108;
    img.rgba.assign(192U * 108U * 4U, 10.0F);
    char name[64];
    std::snprintf(name, sizeof(name), "d.%04d.exr", f);
    REQUIRE(librecam::write_image(scratch.path / "depth" / name, img).ok());
  }
  librecam::Session session;
  REQUIRE(session.load(file).ok());
  librecam::DepthPassSpec spec;
  spec.path = (scratch.path / "depth").string();
  REQUIRE(session.set_depth_pass(spec).ok());
  const auto scene = session.build_depth_scene();
  REQUIRE(scene.ok());
  REQUIRE_FALSE(scene.value().cloud.points.empty());
  // The picture's corner, undistorted, reaches further out than the distorted corner (96/140 of the depth).
  double widest = 0.0;
  for (const auto& point : scene.value().cloud.points) {
    CHECK(point.position.z() == Catch::Approx(10.0).margin(0.05));
    widest = std::max(widest, std::abs(point.position.x()));
  }
  CHECK(widest > 7.4);
  const auto mesh = session.depth_mesh(0);
  REQUIRE(mesh.ok());
  CHECK(mesh.value().triangles.size() > 1000);
  CHECK(librecam::depth_mesh_ply(mesh.value(), 0.0, "m.ply").text.find("element face") != std::string::npos);

  REQUIRE(session.apply_scale(0.5, "test", false).ok());
  CHECK(session.project().points[0].position.z() == Catch::Approx(5.0));
  CHECK(session.depth_scene() == nullptr);  // the world it was made in has gone
  REQUIRE(session.undo_world());
  CHECK(session.project().points[0].position.z() == Catch::Approx(10.0));
}
TEST_CASE("session: a solve of a shot that cannot measure its focal length says so", "[session][focal-report]") {
  Scratch scratch;
  write_plate(scratch.path);
  librecam::Session session;
  REQUIRE(session.open_sequence(scratch.path).ok());
  REQUIRE(session.track({}, 0, nullptr).ok());
  const auto solved = session.solve();
  REQUIRE(solved.ok());
  const auto report = session.focal_report();
  REQUIRE(report.has_value());
  CHECK(report->low_px <= report->focal_px);
  CHECK(report->high_px >= report->focal_px);
  bool said = false;
  for (const std::string& note : solved.value().notes) {
    said = said || note.find("does not measure the focal length") != std::string::npos;
  }
  CHECK(said == !report->measured);
  session.set_known_focal(report->focal_px);
  CHECK_FALSE(session.focal_report().has_value());  // given, not measured
}
TEST_CASE("session: a clip becomes a rig that is posed by dragging and exported", "[session][rig]") {
  Scratch scratch;
  fs::create_directories(scratch.path);
  librecam::Project proj;
  proj.camera.image_width = 1920;
  proj.camera.image_height = 1080;
  proj.camera.fx = proj.camera.fy = 1400.0;
  proj.camera.cx = 960.0;
  proj.camera.cy = 540.0;
  for (int f = 0; f < 10; ++f) {
    proj.poses.push_back(librecam::FramePose{f, Sophus::SE3d()});
  }
  librecam::Track t;
  librecam::Tracker tracker;
  t.id = tracker.id = 1;
  tracker.set_start(0, librecam::Vec2(960.0, 540.0));
  for (int f = 0; f < 10; ++f) {
    t.observations.push_back(librecam::Observation{f, librecam::Vec2(960.0, 540.0)});
    if (f > 0) {
      tracker.set_tracked(f, librecam::Vec2(960.0, 540.0));
    }
  }
  proj.tracks.push_back(t);
  proj.trackers.push_back(tracker);
  const fs::path file = scratch.path / "shot.json";
  REQUIRE(librecam::save_project(file, proj).ok());
  const fs::path bvh = scratch.path / "arm.bvh";
  {
    std::ofstream out(bvh);
    out << "HIERARCHY\nROOT a\n{\n OFFSET 0 0 0\n CHANNELS 6 Xposition Yposition Zposition Zrotation Yrotation "
           "Xrotation\n JOINT b\n {\n  OFFSET 30 0 0\n  CHANNELS 3 Zrotation Yrotation Xrotation\n"
           "  End Site\n  {\n   OFFSET 25 0 0\n  }\n }\n}\nMOTION\nFrames: 10\nFrame Time: 0.04\n";
    for (int f = 0; f < 10; ++f) {
      out << "0 0 0 0 0 0 0 0 0\n";
    }
  }
  librecam::Session session;
  REQUIRE(session.load(file).ok());
  REQUIRE(session.load_mocap(bvh).ok());
  REQUIRE(session.bind_mocap({1}, 0).ok());
  CHECK_FALSE(session.rig_from_clip().ok());  // not aligned
  // A world clip three units ahead, in metres.
  librecam::MocapAlignment a;
  a.scale = 0.01;
  a.translation = librecam::Vec3(0.0, 0.0, 3.0);
  a.bindings = session.mocap_bindings();
  librecam::Project with = session.project();
  with.extra["mocap"]["alignment"] = librecam::mocap_alignment_to_json(a);
  REQUIRE(librecam::save_project(scratch.path / "aligned.json", with).ok());
  librecam::Session placed;
  REQUIRE(placed.load(scratch.path / "aligned.json").ok());
  REQUIRE(placed.rig_from_clip(5).ok());
  const auto pose = placed.rig_pose(3);
  REQUIRE(pose.has_value());
  CHECK(pose->root_translation.z() == Catch::Approx(3.0));
  // Drag the tip down the picture: the middle joint turns to follow.
  const librecam::Vec2 target(1400.0 * 0.30 / 3.0 + 960.0, 1400.0 * 0.25 / 3.0 + 540.0);
  REQUIRE(placed.drag_rig_joint(3, 2, target, true).ok());
  const auto moved = placed.rig_pose(3);
  const auto joints = librecam::forward_kinematics(placed.rotomation_setup()->rig, *moved);
  const auto uv = placed.plate_point(3, joints[2].translation(), true);
  REQUIRE(uv.has_value());
  CHECK((*uv - target).norm() < 1.0);
  const auto written = placed.export_rig(scratch.path / "out", "arm");
  REQUIRE(written.ok());
  CHECK(written.value() == std::vector<std::string>{"arm_rig.bvh", "arm_rig.usda"});
  CHECK(librecam::read_mocap_file(scratch.path / "out" / "arm_rig.bvh").ok());
  CHECK_FALSE(placed.export_deforming_points(1, scratch.path / "out", "face").ok());
  // The 3D view gets the skeleton and the rig, posed on every frame.
  const auto scene = placed.scene();
  REQUIRE(scene.skeletons.size() == 2);
  CHECK(scene.skeletons[1].name == "rig");
  CHECK(scene.skeletons[1].frames.size() == 10);
  CHECK(scene.cloud.empty());
  CHECK_FALSE(placed.scan_check().ok());
  CHECK_FALSE(placed.solve_with_scan().ok());
}
