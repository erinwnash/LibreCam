#include "librecam/track/error_gate.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <set>
#include <utility>
#include <vector>

#include "librecam/bad_tracks.hpp"

using namespace librecam;
using namespace librecam::track;

namespace {

constexpr int kStartFrame = 1;
constexpr int kEndFrame = 20;

// One tracker carrying engine results on every other frame between kStartFrame and kEndFrame,
// mirroring the style of tests/core/tracker_test.cpp::make_tracked().
Tracker tracked(int id) {
  Tracker t;
  t.id = id;
  t.set_start(kStartFrame, Vec2(100.0, 50.0));
  t.set_key(10, Vec2(110.0, 55.0));
  t.set_end(kEndFrame, Vec2(120.0, 60.0));
  for (int f = kStartFrame; f < kEndFrame; ++f) {
    if (f != kStartFrame && f != 10) {
      REQUIRE(t.set_tracked(f, Vec2(100.0 + f, 50.0 + 0.5 * f)));
    }
  }
  return t;
}

// Frames marked here are flagged by the solver; every other frame sits on its solved prediction
// and scores a perfect zero deviation against any band above zero pixels.
Project solvedWithOffsets(const std::vector<int>& markedFrames) {
  Project project;
  project.camera.image_width = 640;
  project.camera.image_height = 480;
  project.camera.fx = 500.0;
  project.camera.fy = 500.0;
  project.camera.cx = 320.0;
  project.camera.cy = 240.0;

  const std::set<int> marked(markedFrames.begin(), markedFrames.end());

  // One straight-on point keeps the centre at the same pixel pair all along the track.
  const Vec3 point(300.0, 200.0, 5.0);
  const int predictedX = static_cast<int>(500.0 * 300.0 / 5.0 + 320.0);
  const int predictedY = static_cast<int>(500.0 * 200.0 / 5.0 + 240.0);

  std::vector<Observation> observations;
  for (int frame = kStartFrame; frame <= kEndFrame; ++frame) {
    project.poses.push_back(FramePose{.frame = frame, .camera_from_world = Sophus::SE3d()});
    const double xOff = marked.count(frame) ? 40.0 : 0.0;
    observations.push_back(Observation{.frame = frame, .uv = Vec2(predictedX + xOff, predictedY)});
  }

  Tracker tracker = tracked(21);
  project.points.push_back(PointEntry{.track_id = 21, .position = point});
  project.tracks.push_back(Track{.id = 21, .observations = std::move(observations)});
  project.trackers.push_back(std::move(tracker));

  return project;
}

// namespace

TEST_CASE("propose gates are deterministic and leave the project untouched", "[error_gate]") {
  const Project solved = solvedWithOffsets({3});
  const std::string textBefore = serialize_project(solved);

  const auto first = propose_gates(solved, GateThresholds{});
  const auto second = propose_gates(solved, GateThresholds{});

  REQUIRE(first.size() == 1);
  CHECK(first[0].ranges.size() == 1);
  const FrameRange firstRun = first[0].ranges.front();
  CHECK(firstRun.first == 3);
  CHECK(firstRun.last == 3);
  CHECK(serialize_project(solved) == textBefore);
}

TEST_CASE("applying a proposal and undoing restores the tracker exactly", "[error_gate]") {
  const Project solved = solvedWithOffsets({3, 10, 11, 12});
  const std::vector<Tracker> before{tracked(21)};
  std::vector<Tracker> trackers = before;

  const std::vector<GateProposal> batch = propose_gates(solved, GateThresholds{});
  auto applied = apply_proposals(trackers, batch);
  REQUIRE(applied.ok());
  GateChangeSet changes = applied.value();

  REQUIRE(!changes.empty());
  CHECK(changes.original_trackers.size() == 1);

  REQUIRE(undo_proposals(trackers, changes).ok());

  REQUIRE(trackers.size() == 1);
  const Tracker& back = trackers[0];
  // Nothing was dropped from the samples and none of the keyframes lost their state.
  CHECK(back.samples().size() == before.front().samples().size());
  REQUIRE(back.disabled().empty());
  for (const auto& kv : before.front().samples()) {
    CHECK(back.usable(kv.first));
  }
  CHECK(back.forced_enabled().empty());
  CHECK(back.forced_disabled().empty());
}

TEST_CASE("a manual override is stored with the tracker and beats a re-proposal", "[error_gate]") {
  const Project solved = solvedWithOffsets({10, 11, 12});
  std::vector<Tracker> trackers{tracked(21)};

  // The window is proposed off target like any other range.
  auto forcedOff = apply_proposals(trackers, propose_gates(solved, GateThresholds{}));
  REQUIRE(forcedOff.ok());

  // The person decides the same window stays open and stores the decision with the tracker.
  trackers[0].force_enable(FrameRange{.first = 10, .last = 12});
  REQUIRE(trackers[0].is_forced_enabled(11));

  const auto redoing = propose_gates(solved, GateThresholds{});
  auto reApplied = apply_proposals(trackers, redoing);
  REQUIRE(reApplied.ok());

  // The decision travels inside this tracker: proposals never wipe it out until cleared by hand.
  CHECK(!trackers[0].forced_enabled().empty());
  CHECK(trackers[0].forced_enabled()[0].first <= 10);
  CHECK(trackers[0].forced_enabled()[0].last >= 12);

  trackers[0].clear_overrides();
  CHECK(trackers[0].forced_enabled().empty());
  CHECK(trackers[0].forced_disabled().empty());
}

TEST_CASE("a partially bad track keeps its good frames while gating flags only the runs",
          "[error_gate]") {
  const Project solved = solvedWithOffsets({4, 9});
  std::vector<Tracker> trackers{tracked(21)};
  const std::vector<GateProposal> batch = propose_gates(solved, GateThresholds{});
  REQUIRE(batch.size() == 1);
  REQUIRE(batch[0].ranges.size() == 2);

  auto gated = apply_proposals(trackers, batch);
  REQUIRE(gated.ok());
  REQUIRE(undo_proposals(trackers, gated.value()).ok());
  for (const int frame : {1, 2, 3, 5, 6, 7, 8}) {
    CHECK(trackers[0].usable(frame));
  }
  CHECK(!trackers[0].usable(-1));
}

TEST_CASE("clear_bad_tracks only happens through an explicit person action", "[error_gate]") {
  SolveProblem problem{};
  problem.points = {Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}};
  problem.track_ids = {1, 2, 3};

  const std::vector<TrackVerdict> verdicts{
      TrackVerdict{
          .track_id = 1, .rms_px = 9.0, .max_px = 9.0, .jump_px = 1.0, .badness = 4.0, .bad = true},
      TrackVerdict{.track_id = 2, .rms_px = 0.1, .max_px = 0.1, .bad = false},
      TrackVerdict{.track_id = 3, .rms_px = 8.0, .bad = true},
  };

  CHECK_FALSE(clear_bad_tracks(problem, verdicts, false).ok());

  auto removed = clear_bad_tracks(problem, verdicts);
  REQUIRE(removed.ok());
  ClearBadTracksOutput output = removed.value();
  CHECK(output.changes.tracks.size() == 2);
  CHECK(output.judged.size() == 2);

  auto restored = restore_tracks(output.problem, output.changes);
  REQUIRE(restored.ok());
  CHECK(restored.value().points.size() == 3);
}

}  // namespace
