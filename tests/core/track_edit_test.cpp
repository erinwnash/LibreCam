#include "librecam/track_edit.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <vector>

using Catch::Approx;
using librecam::FrameRange;
using librecam::Tracker;
using librecam::TrackerState;
using librecam::Vec2;

namespace {

// A key at `first`, results up to `last`, an end at `last`. Positions x = 10 * frame, y = id.
Tracker make(int id, int first, int last, bool end = true) {
  Tracker t;
  t.id = id;
  t.name = "t" + std::to_string(id);
  t.set_key(first, Vec2(10.0 * first, id));
  if (end) {
    t.set_end(last, Vec2(10.0 * last, id));
  }
  for (int f = first + 1; f < (end ? last : last + 1); ++f) {
    REQUIRE(t.set_tracked(f, Vec2(10.0 * f, id)));
  }
  for (int f = first; f <= last; ++f) {
    t.quality[f] = 0.5 + 0.01 * id;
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

TEST_CASE("track edit: merging joins two curves that follow one another", "[core][track_edit]") {
  const Tracker a = make(1, 0, 10);
  const Tracker b = make(2, 15, 25);
  const auto merged = librecam::merge_trackers({a, b}, 7);
  REQUIRE(merged.ok());
  const Tracker& m = merged.value();
  CHECK(m.id == 7);
  CHECK(m.name == a.name);
  CHECK(m.samples().size() == 22);
  // The first tracker's end is not the end of the merged curve: it becomes a key.
  CHECK(state_at(m, 10) == TrackerState::kUserKey);
  CHECK(state_at(m, 25) == TrackerState::kEnd);
  CHECK(state_at(m, 15) == TrackerState::kUserKey);
  CHECK(position_at(m, 20).y() == Approx(2.0));
  CHECK(m.quality.at(20) == Approx(0.52));
  CHECK_FALSE(m.sample(12).has_value());
}

TEST_CASE("track edit: on a shared frame an anchor beats a result and the first tracker wins a tie",
          "[core][track_edit]") {
  Tracker a = make(1, 0, 10);
  Tracker b = make(2, 5, 12);
  b.set_key(8, Vec2(80.0, 99.0));
  const auto merged = librecam::merge_trackers({a, b}, 1);
  REQUIRE(merged.ok());
  const Tracker& m = merged.value();
  CHECK(position_at(m, 8).y() == Approx(99.0));  // b's key beats a's result
  CHECK(state_at(m, 8) == TrackerState::kUserKey);
  CHECK(position_at(m, 6).y() == Approx(1.0));   // both results: a comes first
  CHECK(position_at(m, 11).y() == Approx(2.0));  // only b has it
  CHECK(state_at(m, 12) == TrackerState::kEnd);
}

TEST_CASE("track edit: merging needs two trackers", "[core][track_edit]") {
  CHECK_FALSE(librecam::merge_trackers({make(1, 0, 5)}, 1).ok());
}

TEST_CASE("track edit: switched-off frames travel with the samples they belong to", "[core][track_edit]") {
  Tracker a = make(1, 0, 10);
  Tracker b = make(2, 20, 30);
  b.disable(FrameRange{22, 24});
  const auto merged = librecam::merge_trackers({a, b}, 1);
  REQUIRE(merged.ok());
  CHECK_FALSE(merged.value().is_enabled(23));
  CHECK(merged.value().is_enabled(5));
}

TEST_CASE("track edit: splitting moves a stretch into a new tracker with its own ends", "[core][track_edit]") {
  const Tracker t = make(3, 0, 30);
  const auto split = librecam::split_tracker(t, FrameRange{10, 20}, 9);
  REQUIRE(split.ok());
  const Tracker& kept = split.value().kept;
  const Tracker& taken = split.value().taken;
  CHECK(kept.id == 3);
  CHECK(taken.id == 9);
  CHECK_FALSE(kept.sample(15).has_value());
  CHECK(kept.sample(9).has_value());
  CHECK(kept.sample(21).has_value());
  CHECK(taken.samples().size() == 11);
  CHECK(state_at(taken, 10) == TrackerState::kStart);
  CHECK(state_at(taken, 20) == TrackerState::kEnd);
  CHECK(taken.mode == t.mode);
  // The kept part has keys on both sides of the gap (a start and an end belong only at its ends).
  CHECK(state_at(kept, 9) == TrackerState::kUserKey);
  CHECK(state_at(kept, 21) == TrackerState::kUserKey);
  CHECK(state_at(kept, 30) == TrackerState::kEnd);
}

TEST_CASE("track edit: splitting off everything or nothing is refused", "[core][track_edit]") {
  const Tracker t = make(3, 0, 10);
  CHECK_FALSE(librecam::split_tracker(t, FrameRange{0, 10}, 9).ok());
  CHECK_FALSE(librecam::split_tracker(t, FrameRange{40, 50}, 9).ok());
}

TEST_CASE("track edit: shifting moves every frame-keyed part of a curve", "[core][track_edit]") {
  Tracker t = make(4, 10, 20);
  t.disable(FrameRange{12, 13});
  const Tracker s = librecam::shift_tracker(t, -5);
  CHECK(state_at(s, 5) == TrackerState::kUserKey);
  CHECK(state_at(s, 15) == TrackerState::kEnd);
  CHECK(position_at(s, 5).x() == Approx(100.0));
  CHECK(s.quality.count(5) == 1);
  CHECK_FALSE(s.is_enabled(7));
  CHECK(s.is_enabled(12));
}

TEST_CASE("track edit: swapping exchanges curves but keeps who each tracker is", "[core][track_edit]") {
  Tracker a = make(1, 0, 5);
  Tracker b = make(2, 10, 20);
  a.name = "left";
  librecam::swap_curves(a, b);
  CHECK(a.id == 1);
  CHECK(a.name == "left");
  CHECK(a.sample(15).has_value());
  CHECK_FALSE(a.sample(2).has_value());
  CHECK(b.sample(2).has_value());
}

TEST_CASE("track edit: filling replaces results between keys with a smooth curve", "[core][track_edit]") {
  Tracker t;
  t.id = 1;
  t.set_key(0, Vec2(0.0, 0.0));
  t.set_key(10, Vec2(100.0, 0.0));
  t.set_key(20, Vec2(200.0, 0.0));
  for (int f = 1; f < 20; ++f) {
    if (f != 10) {
      REQUIRE(t.set_tracked(f, Vec2(10.0 * f, 50.0)));  // a bad bump in y
    }
  }
  const int filled = librecam::fill_between_keys(t, FrameRange{0, 20});
  CHECK(filled == 18);
  CHECK(state_at(t, 5) == TrackerState::kInterpolated);
  CHECK(position_at(t, 5).y() == Approx(0.0).margin(1e-9));
  CHECK(position_at(t, 15).x() == Approx(150.0));
  CHECK(state_at(t, 10) == TrackerState::kUserKey);
}

TEST_CASE("track edit: filling leaves frames outside the keys alone", "[core][track_edit]") {
  Tracker t;
  t.id = 1;
  t.set_key(5, Vec2(50.0, 0.0));
  t.set_key(10, Vec2(100.0, 0.0));
  REQUIRE(t.set_tracked(12, Vec2(120.0, 7.0)));
  const int filled = librecam::fill_between_keys(t, FrameRange{0, 20});
  CHECK(filled == 4);  // 6..9
  CHECK(state_at(t, 12) == TrackerState::kTracked);
  CHECK(position_at(t, 12).y() == Approx(7.0));
}

TEST_CASE("tracker: assigning samples keeps a single start and end at the ends", "[core][tracker]") {
  Tracker t;
  std::map<int, librecam::TrackerSample> samples;
  samples[0] = {Vec2(0, 0), TrackerState::kEnd};
  samples[5] = {Vec2(5, 0), TrackerState::kStart};
  samples[9] = {Vec2(9, 0), TrackerState::kTracked};
  t.assign_samples(samples);
  CHECK(state_at(t, 0) == TrackerState::kUserKey);
  CHECK(state_at(t, 5) == TrackerState::kUserKey);
  CHECK(state_at(t, 9) == TrackerState::kTracked);
}
