#include "librecam/tracker.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <string>

#include "librecam/project.hpp"

using Catch::Matchers::ContainsSubstring;
using librecam::FrameRange;
using librecam::Tracker;
using librecam::TrackerState;
using librecam::Vec2;

namespace {

// Start at 0, key at 10, end at 20, engine results on every other frame.
Tracker make_tracked() {
  Tracker t;
  t.id = 7;
  t.name = "corner";
  t.set_start(0, Vec2(100.0, 50.0));
  t.set_key(10, Vec2(110.0, 55.0));
  t.set_end(20, Vec2(120.0, 60.0));
  for (int f = 1; f < 20; ++f) {
    if (f != 10) {
      REQUIRE(t.set_tracked(f, Vec2(100.0 + f, 50.0 + 0.5 * f)));
    }
  }
  return t;
}

TrackerState state_at(const Tracker& t, int frame) {
  const auto s = t.sample(frame);
  REQUIRE(s.has_value());
  return s.value_or(librecam::TrackerSample{}).state;
}

Vec2 position_at(const Tracker& t, int frame) {
  const auto s = t.sample(frame);
  REQUIRE(s.has_value());
  return s.value_or(librecam::TrackerSample{}).position;
}

}  // namespace

TEST_CASE("tracker: anchors are never overwritten by engine results", "[core][tracker]") {
  Tracker t = make_tracked();
  CHECK(state_at(t, 0) == TrackerState::kStart);
  CHECK(state_at(t, 10) == TrackerState::kUserKey);
  CHECK(state_at(t, 20) == TrackerState::kEnd);
  CHECK_FALSE(t.set_tracked(10, Vec2(0.0, 0.0)));
  CHECK_FALSE(t.set_interpolated(0, Vec2(0.0, 0.0)));
  CHECK_FALSE(t.invalidate(20));
  CHECK_FALSE(t.set_tracked(-1, Vec2(0.0, 0.0)));
  CHECK_FALSE(t.set_tracked(21, Vec2(0.0, 0.0)));
  CHECK(position_at(t, 10).x() == 110.0);
}

TEST_CASE("tracker: editing a key invalidates only the neighbouring tracked frames",
          "[core][tracker]") {
  Tracker t = make_tracked();
  REQUIRE(t.set_interpolated(15, Vec2(115.0, 57.5)));

  // A new key at 5 sits between the start (0) and the key at 10.
  t.set_key(5, Vec2(105.5, 52.0));
  CHECK(state_at(t, 5) == TrackerState::kUserKey);
  for (int f = 1; f < 10; ++f) {
    if (f != 5) {
      CHECK(state_at(t, f) == TrackerState::kInvalid);
    }
  }
  for (int f = 11; f < 20; ++f) {
    CHECK(state_at(t, f) != TrackerState::kInvalid);
  }
  CHECK(state_at(t, 15) == TrackerState::kInterpolated);
  CHECK(position_at(t, 3).x() == 103.0);  // Position kept as a hint.

  // Moving the key at 10 reaches back to 5 and forward to the end, no further.
  REQUIRE(t.set_tracked(3, Vec2(103.0, 51.5)));
  t.set_key(10, Vec2(111.0, 55.0));
  CHECK(state_at(t, 3) == TrackerState::kTracked);
  CHECK(state_at(t, 7) == TrackerState::kInvalid);
  CHECK(state_at(t, 15) == TrackerState::kInvalid);

  // Tracking again clears the invalid state; removing a key invalidates across the gap it left.
  REQUIRE(t.set_tracked(7, Vec2(107.0, 53.5)));
  CHECK(state_at(t, 7) == TrackerState::kTracked);
  CHECK(t.remove_key(5));
  CHECK_FALSE(t.sample(5).has_value());
  CHECK(state_at(t, 3) == TrackerState::kInvalid);
  CHECK(state_at(t, 7) == TrackerState::kInvalid);
  CHECK_FALSE(t.remove_key(0));
}

TEST_CASE("tracker: start and end bound the tracker and keep their role when moved",
          "[core][tracker]") {
  Tracker t = make_tracked();
  t.set_key(0, Vec2(101.0, 50.0));
  CHECK(state_at(t, 0) == TrackerState::kStart);
  t.set_start(4, Vec2(104.0, 52.0));
  CHECK_FALSE(t.sample(2).has_value());
  CHECK(state_at(t, 4) == TrackerState::kStart);
  t.set_end(12, Vec2(112.0, 56.0));
  CHECK_FALSE(t.sample(20).has_value());
  CHECK(state_at(t, 12) == TrackerState::kEnd);
  CHECK(t.samples().rbegin()->first == 12);
}

TEST_CASE("tracker: disabled ranges merge, split and gate use", "[core][tracker]") {
  Tracker t = make_tracked();
  t.disable(FrameRange{.first = 3, .last = 5});
  t.disable(FrameRange{.first = 6, .last = 8});
  t.disable(FrameRange{.first = 15, .last = 16});
  REQUIRE(t.disabled().size() == 2);
  CHECK(t.disabled().front().first == 3);
  CHECK(t.disabled().front().last == 8);
  CHECK_FALSE(t.is_enabled(4));
  CHECK_FALSE(t.usable(4));
  CHECK(t.usable(9));
  t.enable(FrameRange{.first = 5, .last = 6});
  REQUIRE(t.disabled().size() == 3);
  CHECK(t.is_enabled(5));
  CHECK_FALSE(t.is_enabled(7));

  REQUIRE(t.invalidate(9));
  const librecam::Track track = librecam::to_track(t);
  CHECK(track.id == 7);
  // 21 samples, minus 3,4,7,8,15,16 disabled, minus 9 invalid.
  CHECK(track.observations.size() == 14);
}

TEST_CASE("tracker: round trips through the project file at schema v1", "[core][tracker]") {
  Tracker t = make_tracked();
  t.pattern = {.half_width = 6.0, .half_height = 9.0};
  t.search = {.half_width = 40.0, .half_height = 24.0};
  t.channel.rgb_weights = {0.0, 1.0, 0.0};
  t.mode = librecam::TrackerMode::kCorner;
  t.point_group = 3;
  t.quality[12] = 0.25;
  t.disable(FrameRange{.first = 2, .last = 3});
  REQUIRE(t.invalidate(13));

  librecam::Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.trackers.push_back(t);
  const std::string text = librecam::serialize_project(p);
  CHECK_THAT(text, ContainsSubstring("\"schema_version\": \"1.4\""));

  const auto back = librecam::parse_project(text);
  REQUIRE(back.ok());
  REQUIRE(back.value().trackers.size() == 1);
  const Tracker& r = back.value().trackers.front();
  CHECK(r.id == 7);
  CHECK(r.name == "corner");
  CHECK(r.pattern.half_height == 9.0);
  CHECK(r.search.half_width == 40.0);
  CHECK(r.channel.rgb_weights.at(1) == 1.0);
  CHECK(r.mode == librecam::TrackerMode::kCorner);
  CHECK(r.point_group == 3);
  REQUIRE(r.quality.size() == 1);
  CHECK(r.quality.at(12) == 0.25);
  REQUIRE(r.disabled().size() == 1);
  CHECK(r.disabled().front().last == 3);
  REQUIRE(r.samples().size() == t.samples().size());
  for (const auto& [frame, s] : t.samples()) {
    CHECK(state_at(r, frame) == s.state);
    CHECK(position_at(r, frame) == s.position);
  }
  CHECK(librecam::serialize_project(back.value()) == text);
}

TEST_CASE("tracker: a v0 project migrates to v1 without trackers", "[core][tracker]") {
  const auto r = librecam::parse_project(
      R"({"schema_version": "0.1",
          "camera": {"image_width": 640, "image_height": 480, "fx": 500.0, "fy": 500.0,
                     "cx": 320.0, "cy": 240.0, "source": "estimated"},
          "tracks": [{"id": 1, "obs": [[0, 10.0, 20.0]]}]})");
  REQUIRE(r.ok());
  CHECK(r.value().trackers.empty());
  REQUIRE(r.value().tracks.size() == 1);
  CHECK_THAT(librecam::serialize_project(r.value()),
             ContainsSubstring("\"schema_version\": \"1.4\""));
}

TEST_CASE("tracker: malformed tracker JSON is rejected clearly", "[core][tracker]") {
  const auto r = librecam::parse_project(
      R"({"schema_version": "1.0",
          "camera": {"image_width": 640, "image_height": 480, "fx": 500.0, "fy": 500.0,
                     "cx": 320.0, "cy": 240.0, "source": "known"},
          "trackers": [{"id": 1, "samples": [[0, 1.0, 2.0, "wobbly"]]}]})");
  REQUIRE_FALSE(r.ok());
  CHECK_THAT(r.error().message, ContainsSubstring("wobbly"));
}

TEST_CASE("tracker: ending or starting on a frame where it already is leaves the results beside it valid",
          "[core][tracker]") {
  // Ending the track before it goes bad: the frame keeps its position, so what was tracked up to it is
  // still good and still shown. Only what lay after it is dropped.
  Tracker ended = make_tracked();
  REQUIRE(state_at(ended, 12) == TrackerState::kTracked);
  ended.set_end(12, position_at(ended, 12));
  CHECK(state_at(ended, 12) == TrackerState::kEnd);
  CHECK_FALSE(ended.sample(13).has_value());
  for (int f = 11; f > 10; --f) {
    CHECK(state_at(ended, f) == TrackerState::kTracked);  // up to the key at 10
  }
  CHECK(state_at(ended, 10) == TrackerState::kUserKey);

  // The same for a start: what follows it stays valid, what lay before it is dropped.
  Tracker started = make_tracked();
  started.set_start(4, position_at(started, 4));
  CHECK_FALSE(started.sample(3).has_value());
  for (int f = 5; f < 10; ++f) {
    CHECK(state_at(started, f) == TrackerState::kTracked);
  }

  // Moving the end to a new position does change what is between it and the key before it.
  Tracker moved = make_tracked();
  moved.set_end(12, Vec2(115.0, 56.0));
  CHECK(state_at(moved, 11) == TrackerState::kInvalid);
}

TEST_CASE("tracker: frames made stale by an anchor edit are outdated, lost ones are not", "[tracker][outdated]") {
  using namespace librecam;
  Tracker t;
  t.set_start(0, Vec2(10, 10));
  t.set_end(6, Vec2(16, 10));
  for (int f = 1; f <= 5; ++f) {
    t.set_tracked(f, Vec2(10 + f, 10));
  }
  CHECK(t.invalidate(5));  // Lost by hand / by the engine.
  CHECK_FALSE(t.is_outdated(5));
  t.set_key(3, Vec2(13.5, 10.5));  // Moving a key makes what was tracked from it stale.
  CHECK(t.is_outdated(1));
  CHECK(t.is_outdated(2));
  CHECK_FALSE(t.is_outdated(3));  // The key itself is not.
  CHECK_FALSE(t.is_outdated(0));
  CHECK(t.sample(2)->position.x() == 12.0);  // The old position stays as a hint.
  t.set_tracked(2, Vec2(12.2, 10));  // Tracked again: no longer outdated.
  CHECK_FALSE(t.is_outdated(2));
  CHECK(t.is_outdated(1));
}

TEST_CASE("tracker: a key can carry its own boxes, which apply until the next key that has some", "[tracker][boxes]") {
  using namespace librecam;
  Tracker t;
  t.pattern = {8.0, 8.0};
  t.search = {32.0, 32.0};
  t.set_start(0, Vec2(10, 10));
  t.set_key(10, Vec2(20, 10));
  t.set_end(20, Vec2(30, 10));
  CHECK(t.pattern_at(5).half_width == 8.0);  // No overrides: the tracker's own.
  CHECK_FALSE(t.set_key_boxes(5, {4, 4}, {16, 16}));  // Not a key.
  CHECK(t.set_key_boxes(10, {12, 6}, {40, 20}));
  CHECK(t.pattern_at(9).half_width == 8.0);
  CHECK(t.pattern_at(10).half_width == 12.0);
  CHECK(t.pattern_at(15).half_height == 6.0);
  CHECK(t.search_at(20).half_width == 40.0);
  // Round trip.
  const auto again = Tracker::from_json(t.to_json());
  REQUIRE(again.ok());
  CHECK(again.value().pattern_at(10).half_width == 12.0);
  CHECK(again.value().all_key_boxes().size() == 1);
  // An offset box survives the round trip too.
  Tracker shifted;
  shifted.pattern = {8.0, 8.0, 5.0, -3.0};
  const auto shifted_again = Tracker::from_json(shifted.to_json());
  REQUIRE(shifted_again.ok());
  CHECK(shifted_again.value().pattern.offset_x == 5.0);
  CHECK(shifted_again.value().pattern.offset_y == -3.0);
  CHECK(shifted_again.value().search.offset_is_zero());
  // Dropping the key drops its boxes with it.
  CHECK(t.remove_key(10));
  CHECK(t.pattern_at(15).half_width == 8.0);
  // Copy to every key.
  t.set_key(7, Vec2(17, 10));
  t.apply_boxes_to_all_keys({5, 5}, {20, 20});
  CHECK(t.all_key_boxes().size() == 3);  // start, key, end
  CHECK(t.pattern_at(0).half_width == 5.0);
  CHECK(t.clear_key_boxes(7));
  CHECK(t.pattern_at(7).half_width == 5.0);  // Falls back to the start's.
}

TEST_CASE("tracker: a frame without a result is shown between the results beside it, not at its stored hint",
          "[core][tracker]") {
  Tracker t;
  t.set_start(10, Vec2(0.0, 0.0));
  for (int f = 11; f <= 16; ++f) {
    REQUIRE(t.set_tracked(f, Vec2(f - 10.0, 2.0 * (f - 10.0))));
  }
  // Lost on 13, its hint left at the start, as a pass with only a start used to leave it.
  REQUIRE(t.set_tracked(13, Vec2(0.0, 0.0)));
  REQUIRE(t.invalidate(13));
  REQUIRE(t.shown_position(13).has_value());
  CHECK((*t.shown_position(13) - Vec2(3.0, 6.0)).norm() < 1e-12);
  CHECK((*t.between_results(13) - Vec2(3.0, 6.0)).norm() < 1e-12);
  // A result is shown where it is; a frame with no sample shows nothing.
  CHECK((*t.shown_position(12) - Vec2(2.0, 4.0)).norm() < 1e-12);
  CHECK_FALSE(t.shown_position(40).has_value());
  // Past the last result: at the last one.
  REQUIRE(t.set_tracked(18, Vec2(99.0, 99.0)));
  REQUIRE(t.invalidate(18));
  CHECK((*t.shown_position(18) - Vec2(6.0, 12.0)).norm() < 1e-12);
  // Made stale by a key edit: its own old position is the better hint and is kept.
  t.set_key(15, Vec2(5.5, 10.0));
  REQUIRE(t.is_outdated(14));
  CHECK((*t.shown_position(14) - t.sample(14)->position).norm() < 1e-12);
}
