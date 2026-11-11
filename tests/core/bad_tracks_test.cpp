#include "librecam/bad_tracks.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cstddef>
#include <set>
#include <vector>

#include "support/scene.hpp"

using librecam::BadTrackOptions;
using librecam::SolveOutput;
using librecam::SolveProblem;
using librecam::SolverOptions;
using librecam::TrackVerdict;
using librecam::Vec2;

namespace {

struct CorruptedShot {
  SolveProblem problem;
  std::set<int> corrupted;  // Track ids.
};

// 100 tracks over 24 frames with 0.3 px noise; every track whose id is a multiple of 20/3 (15 of
// them) is spoiled in one of three ways.
CorruptedShot make_shot(std::uint64_t seed) {
  librecam::testing::Scene scene = librecam::testing::make_scene(24, 100, 0.3, 0.01, 0.02, seed);
  librecam::testing::TestRng rng(seed + 77);
  CorruptedShot shot;
  int kind = 0;
  for (std::size_t t = 0; t < scene.project.tracks.size(); ++t) {
    if ((t * 3) % 20 >= 3) {
      continue;
    }
    librecam::Track& track = scene.project.tracks[t];
    shot.corrupted.insert(track.id);
    const std::size_t n = track.observations.size();
    for (std::size_t i = 0; i < n; ++i) {
      Vec2& uv = track.observations[i].uv;
      const double s = static_cast<double>(i) / static_cast<double>(n - 1);
      switch (kind % 3) {
        case 0:  // Slips onto a neighbouring feature half way through.
          uv += i >= n / 2 ? Vec2(4.0, 5.0) : Vec2::Zero();
          break;
        case 1:  // Slides steadily, across the camera's travel.
          uv += Vec2(1.0, 9.0) * s;
          break;
        default:  // Jitters: a poor, noisy lock.
          uv += 2.5 * Vec2(rng.normal(), rng.normal());
          break;
      }
    }
    ++kind;
  }
  auto problem = librecam::build_problem(scene.project);
  REQUIRE(problem.ok());
  shot.problem = std::move(problem.value());
  for (int i = 0; i < 4; ++i) {
    shot.problem.intrinsics.fix(i);
  }
  return shot;
}

SolverOptions robust_options() {
  SolverOptions options;
  options.loss.kind = librecam::LossKind::kCauchy;
  options.loss.scale_px = 1.0;
  return options;
}

SolveOutput solve_shot(const CorruptedShot& shot) {
  auto solved = librecam::solve(shot.problem, robust_options());
  REQUIRE(solved.ok());
  return std::move(solved.value());
}

}  // namespace

TEST_CASE("bad_tracks: corrupted tracks are found with high recall and precision",
          "[core][bad_tracks]") {
  for (const std::uint64_t seed : {3U, 4U, 5U}) {
    const CorruptedShot shot = make_shot(seed);
    REQUIRE(shot.corrupted.size() == 15);
    const SolveOutput solved = solve_shot(shot);
    const std::vector<TrackVerdict> verdicts = librecam::detect_bad_tracks(solved);
    REQUIRE(verdicts.size() == shot.problem.points.size());
    int flagged = 0;
    int hits = 0;
    for (const TrackVerdict& v : verdicts) {
      CHECK(v.length >= 2);
      CHECK(v.max_px >= v.rms_px);
      flagged += v.bad ? 1 : 0;
      hits += v.bad && shot.corrupted.contains(v.track_id) ? 1 : 0;
    }
    REQUIRE(flagged > 0);
    const double recall = static_cast<double>(hits) / static_cast<double>(shot.corrupted.size());
    const double precision = static_cast<double>(hits) / flagged;
    CAPTURE(seed, flagged, hits, recall, precision);
    CHECK(recall > 0.9);
    CHECK(precision > 0.8);
  }
}

TEST_CASE("bad_tracks: sensitivity moves the limit", "[core][bad_tracks]") {
  const SolveOutput solved = solve_shot(make_shot(3));
  const auto count = [&](double sensitivity) {
    BadTrackOptions options;
    options.sensitivity = sensitivity;
    int flagged = 0;
    for (const TrackVerdict& v : librecam::detect_bad_tracks(solved, options)) {
      flagged += v.bad ? 1 : 0;
    }
    return flagged;
  };
  CHECK(count(0.2) <= count(1.0));
  CHECK(count(1.0) < count(3.0));
  CHECK(count(0.01) == 0);
  BadTrackOptions invalid;
  invalid.sensitivity = 0.0;
  CHECK(librecam::detect_bad_tracks(solved, invalid).empty());
}

TEST_CASE("bad_tracks: removing the worst tracks and re-solving is undoable",
          "[core][bad_tracks]") {
  const CorruptedShot shot = make_shot(4);
  const SolveOutput solved = solve_shot(shot);
  const auto clean = librecam::remove_worst_and_resolve(solved, 15.0, robust_options());
  REQUIRE(clean.ok());
  const librecam::CleanOutput& c = clean.value();
  CHECK(c.changes.tracks.size() == 15);
  CHECK(c.output.problem.points.size() == shot.problem.points.size() - 15);
  CHECK(c.output.problem.stats.track_count == static_cast<int>(c.output.problem.points.size()));
  CAPTURE(solved.summary.rms_px, c.output.summary.rms_px);
  CHECK(c.output.summary.rms_px < 0.5);
  CHECK(c.output.summary.rms_px < 0.5 * solved.summary.rms_px);
  std::size_t removed_corrupt = 0;
  for (const auto& track : c.changes.tracks) {
    removed_corrupt += shot.corrupted.contains(track.track_id) ? 1 : 0;
  }
  CHECK(removed_corrupt >= 14);

  // Undo: the same tracks and observations, in the same places, on the re-solved cameras.
  const auto undone = librecam::restore_tracks(c.output.problem, c.changes);
  REQUIRE(undone.ok());
  const SolveProblem& u = undone.value();
  CHECK(u.track_ids == solved.problem.track_ids);
  REQUIRE(u.observations.size() == solved.problem.observations.size());
  for (std::size_t i = 0; i < u.observations.size(); ++i) {
    REQUIRE(u.observations[i].camera_index == solved.problem.observations[i].camera_index);
    REQUIRE(u.observations[i].point_index == solved.problem.observations[i].point_index);
    REQUIRE(u.observations[i].uv == solved.problem.observations[i].uv);
  }
  CHECK(u.stats.observation_count == solved.problem.stats.observation_count);
  for (const auto& track : c.changes.tracks) {
    CHECK(u.points.at(track.point_index) == solved.problem.points.at(track.point_index));
  }
  // A change set that does not fit the problem is refused.
  librecam::TrackChangeSet broken = c.changes;
  broken.tracks.back().point_index = 100000;
  CHECK_FALSE(librecam::restore_tracks(c.output.problem, broken).ok());
}

TEST_CASE("bad_tracks: removal limits and errors", "[core][bad_tracks]") {
  const CorruptedShot shot = make_shot(5);
  const SolveOutput solved = solve_shot(shot);
  // Asking for more than are bad, with only_bad, removes no good track.
  const auto capped =
      librecam::remove_worst_and_resolve(solved, 60.0, robust_options(), BadTrackOptions{}, true);
  REQUIRE(capped.ok());
  CHECK(capped.value().changes.tracks.size() < 25);
  CHECK(capped.value().changes.tracks.size() >= 14);
  const auto none = librecam::remove_worst_and_resolve(solved, 0.0, robust_options());
  REQUIRE(none.ok());
  CHECK(none.value().changes.empty());
  CHECK_FALSE(librecam::remove_worst_and_resolve(solved, 120.0, robust_options()).ok());
  CHECK_FALSE(librecam::remove_worst_and_resolve(solved, 100.0, robust_options()).ok());
  const auto [same, nothing] = librecam::remove_tracks(solved.problem, {987654});
  CHECK(nothing.empty());
  CHECK(same.track_ids == solved.problem.track_ids);
}
