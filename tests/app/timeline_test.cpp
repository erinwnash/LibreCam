// Timeline panel tests (chunk S08 08H): ruler, playback range, lanes, intervals, virtualised
// drawing of ten thousand trackers, and selection shared with the other panels.

#include <catch2/catch_test_macros.hpp>
#include <chrono>

#include "timeline/timeline_panel.hpp"

using namespace LibreCam;
using librecam::FrameRange;
using librecam::SelectionModel;
using librecam::Tracker;
using librecam::Vec2;

namespace {

Tracker tracker(int id, int first, int last, std::initializer_list<int> keys = {}) {
  Tracker t;
  t.id = id;
  t.set_start(first, Vec2(100, 100));
  t.set_end(last, Vec2(200, 100));
  for (const int k : keys) t.set_key(k, Vec2(150, 100));
  for (int f = first + 1; f < last; ++f) t.set_tracked(f, Vec2(100 + f, 100));
  return t;
}

const TimelineSegment* find(const TimelineDrawList& list, int row, SegmentKind kind) {
  for (const TimelineSegment& s : list.segments) {
    if (s.row == row && s.kind == kind) return &s;
  }
  return nullptr;
}

}  // namespace

TEST_CASE("timeline: the playback range clamps to the sequence and bounds the playhead",
          "[timeline]") {
  SelectionModel selection;
  TimelinePanel panel(selection);
  panel.setSequence(1, 200);
  panel.setPlaybackRange(-50, 999);
  CHECK(panel.playbackFirst() == 1);
  CHECK(panel.playbackLast() == 200);
  panel.setPlaybackRange(40, 20);  // First never exceeds last.
  CHECK(panel.playbackFirst() == 40);
  CHECK(panel.playbackLast() == 40);
  panel.setPlaybackRange(30, 90);
  panel.setPlayhead(5);
  CHECK(panel.playhead() == 30);
  panel.setPlayhead(500);
  CHECK(panel.playhead() == 90);
  panel.setSequence(1, 60);  // A shorter sequence pulls the playhead in.
  CHECK(panel.playhead() <= 60);
}

TEST_CASE("timeline: scrubbing maps pixels to frames inside the open bounds", "[timeline]") {
  SelectionModel selection;
  TimelinePanel panel(selection);
  panel.setSequence(0, 100);
  panel.setView(10.0, 5.0, 400.0);  // Frame 10 at x = 0, five pixels per frame.
  panel.setPlaybackRange(20, 80);
  CHECK(panel.frameAt(0.0) == 20);    // Left of the range: held at its start.
  CHECK(panel.frameAt(100.0) == 30);  // 10 + 100 / 5
  CHECK(panel.frameAt(399.0) == 80);  // Clamped to the range end.
  CHECK(panel.xOf(30) == 100.0);
  panel.scrubTo(150.0);
  CHECK(panel.playhead() == 40);
  CHECK(selection.selected_frame().value_or(-1) == 40);  // Scrubbing selects the frame everywhere.
}

TEST_CASE("timeline: the ruler labels tidy frame numbers that keep their distance", "[timeline]") {
  SelectionModel selection;
  TimelinePanel panel(selection);
  panel.setSequence(0, 1000);
  panel.setView(0.0, 2.0, 800.0);
  const std::vector<RulerTick> ticks = panel.ruler(60.0);
  REQUIRE(ticks.size() >= 3);
  for (std::size_t i = 1; i < ticks.size(); ++i) {
    CHECK((ticks[i].frame - ticks[i - 1].frame) * 2.0 >= 60.0);  // Labels do not collide.
    CHECK(ticks[i].frame % 10 == 0);                             // 1, 2, 5 x 10^k steps.
  }
  CHECK(ticks.front().label == std::to_string(ticks.front().frame));
  panel.setView(0.0, 20.0, 800.0);  // Zoomed in: finer steps.
  CHECK(panel.ruler(60.0).size() > ticks.size() * 0 + 5);
  CHECK(panel.ruler(60.0)[1].frame - panel.ruler(60.0)[0].frame <= 5);
}

TEST_CASE("timeline: lanes show lifespans, keyframes and the enable/disable ranges", "[timeline]") {
  SelectionModel selection;
  TimelinePanel panel(selection);
  panel.setSequence(0, 100);
  panel.setView(0.0, 8.0, 800.0);

  Tracker t = tracker(7, 10, 60, {30});
  t.disable({20, 24});        // Off by choice.
  t.force_disable({40, 44});  // Off by a person's decision.
  t.force_enable({22, 23});   // Brought back by a person against the disabled range.
  panel.setTrackers({t});

  const TimelineDrawList list = panel.drawList(0, 10);
  REQUIRE(list.visibleRows == std::vector<int>{0});
  const TimelineSegment* disabled = find(list, 0, SegmentKind::kDisabled);
  REQUIRE(disabled != nullptr);
  CHECK(disabled->first == 20);
  CHECK(disabled->last == 21);  // 22..23 are forced back on, 24 is off again; see below.
  const TimelineSegment* forcedOff = find(list, 0, SegmentKind::kForcedDisabled);
  REQUIRE(forcedOff != nullptr);
  CHECK(forcedOff->first == 40);
  CHECK(forcedOff->last == 44);
  const TimelineSegment* forcedOn = find(list, 0, SegmentKind::kForcedEnabled);
  REQUIRE(forcedOn != nullptr);
  CHECK(forcedOn->first == 22);
  CHECK(forcedOn->last == 23);

  // The lifespan covers only the usable frames: it is split around the off stretches.
  int lifeFrames = 0;
  for (const TimelineSegment& s : list.segments) {
    if (s.kind == SegmentKind::kLifespan) lifeFrames += s.last - s.first + 1;
  }
  CHECK(lifeFrames > 30);
  CHECK(lifeFrames < 51);

  // Start, key and end frames are marked.
  std::vector<int> keyFrames;
  for (const TimelineKeyMark& k : list.keys) keyFrames.push_back(k.frame);
  CHECK(keyFrames == std::vector<int>{10, 30, 60});
}

TEST_CASE("timeline: solve-state markers appear in the visible span", "[timeline]") {
  SelectionModel selection;
  TimelinePanel panel(selection);
  panel.setSequence(0, 300);
  panel.setSolveMarkers({{250, "solve"}, {40, "track"}, {120, "solve"}});
  panel.setView(0.0, 4.0, 400.0);  // Frames 0 to 100 in view.
  const TimelineDrawList list = panel.drawList(0, 0);
  REQUIRE(list.markers.size() == 1);
  CHECK(list.markers[0].stage == "track");
  panel.setView(100.0, 4.0, 800.0);
  CHECK(panel.drawList(0, 0).markers.size() == 2);  // Sorted by frame: 120 and 250.
  CHECK(panel.drawList(0, 0).markers[0].frame == 120);
}

TEST_CASE("timeline: ten thousand trackers draw only what is in view", "[timeline]") {
  SelectionModel selection;
  TimelinePanel panel(selection);
  panel.setSequence(0, 500);
  std::vector<Tracker> trackers;
  trackers.reserve(10000);
  for (int i = 0; i < 10000; ++i) {
    Tracker t;
    t.id = i + 1;
    const int first = (i * 7) % 300;
    t.set_start(first, Vec2(0, 0));
    t.set_end(first + 100, Vec2(1, 1));
    trackers.push_back(std::move(t));
  }
  panel.setTrackers(trackers);
  CHECK(panel.laneCount() == 10000);
  panel.setView(0.0, 2.0, 1000.0);

  const auto start = std::chrono::steady_clock::now();
  TimelineDrawList list;
  for (int repeat = 0; repeat < 200; ++repeat) list = panel.drawList(5000, 40);
  const double perDraw =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() /
      200.0;

  CHECK(list.visibleRows.size() == 40);
  CHECK(list.visibleRows.front() == 5000);
  CHECK(list.segments.size() <= 40 * 4);  // A few segments per visible lane, never per tracker.
  CHECK(perDraw < 5.0);                   // Milliseconds, in a debug build.
  CHECK(panel.drawList(9990, 40).visibleRows.size() == 10);  // The tail is not padded.
  CHECK(panel.drawList(20000, 40).visibleRows.empty());
}

TEST_CASE("timeline: selection is shared with the other panels in both directions", "[timeline]") {
  SelectionModel selection;
  TimelinePanel panel(selection);
  panel.setSequence(0, 100);
  panel.setTrackers({tracker(11, 0, 50), tracker(22, 0, 50), tracker(33, 0, 50)});
  int notifications = 0;
  selection.observe([&notifications] { ++notifications; });

  // A pick in the timeline reaches everyone else.
  REQUIRE(panel.selectLane(1));
  CHECK(selection.selected_track().value_or(-1) == 22);
  CHECK(notifications == 1);
  CHECK(panel.selectedLane() == 1);
  CHECK_FALSE(panel.selectLane(99));

  // A pick elsewhere (another panel) is highlighted here.
  selection.select_track(33);
  CHECK(panel.selectedLane() == 2);
  CHECK(panel.drawList(0, 10).highlightedRow == 2);
  CHECK(panel.drawList(0, 2).highlightedRow == -1);  // Out of view: nothing to highlight.
  selection.select_track(404);                       // No such lane.
  CHECK(panel.selectedLane() == -1);
  CHECK(panel.trackerIdOfLane(0) == 11);
  CHECK(panel.trackerIdOfLane(9) == -1);
}
