#include "librecam/moving_tracks.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <random>
#include <set>

using librecam::MovingTrack;
using librecam::MovingTrackOptions;
using librecam::Observation;
using librecam::Project;
using librecam::Track;
using librecam::Vec2;

namespace {

constexpr int kFrames = 60;

Track make_track(int id, const std::vector<Vec2>& path, std::mt19937& rng) {
  std::normal_distribution<double> noise(0.0, 0.08);
  Track t;
  t.id = id;
  for (int f = 0; f < static_cast<int>(path.size()); ++f) {
    t.observations.push_back(Observation{f, Vec2(path[static_cast<std::size_t>(f)].x() + noise(rng),
                                                 path[static_cast<std::size_t>(f)].y() + noise(rng))});
  }
  return t;
}

}  // namespace

// A camera that slides sideways sees every static point shift along its row, by an amount that
// depends on its depth. Parallax must never be taken for a moving object; a track that also moves
// up and down, or drifts onto something that does, must be.
TEST_CASE("moving_tracks: tracks that slide against the scene are found, parallax is not", "[moving]") {
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> x0(100.0, 1100.0);
  std::uniform_real_distribution<double> y0(100.0, 600.0);
  std::uniform_real_distribution<double> disparity(0.5, 6.0);  // px per frame: depth
  std::uniform_real_distribution<double> side(-3.0, 3.0);

  Project project;
  for (int i = 0; i < 120; ++i) {  // static scene, many depths
    const double x = x0(rng);
    const double y = y0(rng);
    const double d = disparity(rng);
    std::vector<Vec2> path;
    for (int f = 0; f < kFrames; ++f) {
      path.emplace_back(x + d * f, y);
    }
    project.tracks.push_back(make_track(i + 1, path, rng));
  }
  for (int i = 0; i < 12; ++i) {  // things that move on their own
    const double x = x0(rng);
    const double y = y0(rng);
    const double vx = side(rng);
    const double vy = (i % 2 == 0 ? 2.5 : -2.5);
    std::vector<Vec2> path;
    for (int f = 0; f < kFrames; ++f) {
      path.emplace_back(x + vx * f, y + vy * f);
    }
    project.tracks.push_back(make_track(1001 + i, path, rng));
  }
  for (int i = 0; i < 6; ++i) {  // static for half the shot, then drifting onto a mover
    const double x = x0(rng);
    const double y = y0(rng);
    const double d = disparity(rng);
    std::vector<Vec2> path;
    for (int f = 0; f < kFrames; ++f) {
      path.emplace_back(x + d * f, y + (f < 30 ? 0.0 : 2.5 * (f - 30)));
    }
    project.tracks.push_back(make_track(2001 + i, path, rng));
  }

  const auto found = librecam::detect_moving_tracks(project);
  REQUIRE(found.ok());
  const librecam::MovingTrackReport& report = found.value();
  CAPTURE(report.note, report.pairs_used, report.pairs_skipped, report.tracks_tested);
  REQUIRE(report.pairs_used > 10);

  std::set<int> whole;
  std::set<int> partial;
  for (const MovingTrack& m : report.moving) {
    (m.whole ? whole : partial).insert(m.track_id);
  }
  for (int i = 0; i < 12; ++i) {
    CHECK(whole.count(1001 + i) == 1);
  }
  for (int id = 1; id <= 120; ++id) {
    CHECK(whole.count(id) == 0);  // parallax is not independent motion
    CHECK(partial.count(id) == 0);
  }
  int stretches = 0;
  for (int i = 0; i < 6; ++i) {
    stretches += static_cast<int>(partial.count(2001 + i) + whole.count(2001 + i));
  }
  CHECK(stretches >= 4);
  for (const MovingTrack& m : report.moving) {
    if (!m.whole && m.track_id >= 2001) {
      REQUIRE_FALSE(m.frames.empty());
      CHECK(m.frames.front().last >= 30);  // the stretch lies where it moved
    }
  }
}

TEST_CASE("moving_tracks: switched-off tracks are left out, and too few frames say so", "[moving]") {
  Project project;
  Track t;
  t.id = 1;
  t.weight = 0.0;
  for (int f = 0; f < 4; ++f) {
    t.observations.push_back(Observation{f, Vec2(10.0 + f, 20.0)});
  }
  project.tracks.push_back(t);
  const auto found = librecam::detect_moving_tracks(project);
  REQUIRE(found.ok());
  CHECK(found.value().moving.empty());
  CHECK_FALSE(found.value().note.empty());
}
