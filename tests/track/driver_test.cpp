#include "librecam/track/driver.hpp"
#include "librecam/track/modes.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <random>
#include <set>
#include <span>
#include <string>
#include <vector>

using librecam::FrameRange;
using librecam::Tracker;
using librecam::TrackerMode;
using librecam::TrackerState;
using librecam::Vec2;
using librecam::track::DriverOptions;
using librecam::track::dead_frame_needs;
using librecam::track::DriverReport;
using librecam::track::fill_dead_frames;
using librecam::track::FillOptions;
using librecam::track::FillReport;
using librecam::track::GrayImage;
using librecam::track::run_tracker;
using librecam::track::StopEvent;
using librecam::track::StopReason;
using librecam::track::TrackDirection;

namespace {

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

double texture(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.31 * x + 0.5) * std::cos(0.23 * y) +
         0.14 * std::sin(0.17 * x - 0.41 * y + 1.3) + 0.10 * std::cos(0.45 * x + 0.29 * y) +
         0.06 * std::sin(0.61 * y - 0.2);
}

double other_texture(double x, double y) {
  return 0.5 + 0.2 * std::sin(0.52 * x - 0.11 * y) * std::sin(0.37 * y + 0.9) +
         0.15 * std::cos(0.21 * x + 0.48 * y);
}

Vec2 origin() {
  return {44.0, 40.0};
}

Vec2 path(int frame, int count) {
  const double s = static_cast<double>(frame) / (count - 1);
  return origin() + Vec2(12.0 * std::sin(2.0 * s) + 3.0 * s, 8.0 * (1.0 - std::cos(2.6 * s)));
}

struct Shot {
  std::vector<GrayImage> frames;
  std::vector<Vec2> truth;
};

// A textured surface sliding along `path`. On frames in `covered` the surface is mixed with an
// unrelated one: `mix` 1 hides it completely.
Shot render_shot(int count, unsigned seed, const std::set<int>& covered = {}, double mix = 1.0) {
  Shot shot;
  std::mt19937 rng = make_rng(seed);
  std::normal_distribution<double> noise(0.0, 1.0);
  for (int f = 0; f < count; ++f) {
    const Vec2 position = path(f, count);
    const double m = covered.contains(f) ? mix : 0.0;
    GrayImage image(104, 88);
    for (int y = 0; y < image.height; ++y) {
      for (int x = 0; x < image.width; ++x) {
        const Vec2 source = origin() + Vec2(x, y) - position;
        image.at(x, y) = static_cast<float>((1.0 - m) * texture(source.x(), source.y()) +
                                            m * other_texture(x + 3.0 * f, y) + 0.004 * noise(rng));
      }
    }
    shot.frames.push_back(std::move(image));
    shot.truth.push_back(position);
  }
  return shot;
}

Tracker make_tracker() {
  Tracker tracker;
  tracker.id = 7;
  tracker.search = librecam::TrackerRegion{.half_width = 5.0, .half_height = 5.0};
  return tracker;
}

double worst_error(const Tracker& tracker, const Shot& shot, int first, int last) {
  double worst = 0.0;
  for (int f = first; f <= last; ++f) {
    const auto sample = tracker.sample(f);
    REQUIRE(sample.has_value());
    REQUIRE(tracker.usable(f));
    worst = std::max(worst, (sample.value_or(librecam::TrackerSample{}).position -
                             shot.truth.at(static_cast<std::size_t>(f)))
                                .norm());
  }
  return worst;
}

DriverReport run(Tracker& tracker, const Shot& shot, const DriverOptions& options) {
  auto report = run_tracker(tracker, shot.frames, options);
  REQUIRE(report.ok());
  return report.value();
}

}  // namespace

TEST_CASE("driver: a tracker is extended into frames added before and after it", "[track][driver]") {
  using librecam::track::extend_tracker;
  using librecam::track::ExtendReport;
  const Shot shot = render_shot(40, 5);
  const auto slice = [&](int last) {
    return std::span<const GrayImage>(shot.frames).first(static_cast<std::size_t>(last) + 1);
  };

  // Tracked on frames 12..27 only: start at 12, nothing after the last frame it reached.
  Tracker tracker = make_tracker();
  tracker.set_start(12, shot.truth.at(12));
  REQUIRE(run_tracker(tracker, slice(27), DriverOptions{}).ok());
  REQUIRE(tracker.sample(27).has_value());
  CHECK_FALSE(tracker.sample(28).has_value());
  CHECK_FALSE(tracker.sample(11).has_value());

  // The range grows in both directions: the whole shot is there now.
  const auto extended = extend_tracker(tracker, shot.frames, DriverOptions{});
  REQUIRE(extended.ok());
  const ExtendReport report = extended.value();
  CHECK(report.added_before == 12);  // frames 0..11
  CHECK(report.added_after == 12);   // frames 28..39
  CHECK(worst_error(tracker, shot, 0, 39) < 0.15);
  // It starts at the first frame now; the old start is a key the track passes through.
  CHECK(tracker.sample(0).value_or(librecam::TrackerSample{}).state == TrackerState::kStart);
  CHECK(tracker.sample(12).value_or(librecam::TrackerSample{}).state == TrackerState::kUserKey);
  CHECK(tracker.sample(6).value_or(librecam::TrackerSample{}).state == TrackerState::kTracked);
  CHECK(tracker.sample(33).value_or(librecam::TrackerSample{}).state == TrackerState::kTracked);

  // Asking again has nothing to add.
  const auto again = extend_tracker(tracker, shot.frames, DriverOptions{});
  REQUIRE(again.ok());
  CHECK(again.value().added_before == 0);
  CHECK(again.value().added_after == 0);
}

TEST_CASE("driver: extending leaves alone a tracker the user ended and one that was lost",
          "[track][driver]") {
  using librecam::track::extend_tracker;
  const Shot shot = render_shot(40, 6);

  // A user-set end is a decision: nothing is added after it. Backward still extends.
  Tracker ended = make_tracker();
  ended.set_start(10, shot.truth.at(10));
  ended.set_end(20, shot.truth.at(20));
  REQUIRE(run_tracker(ended, std::span<const GrayImage>(shot.frames).first(21), DriverOptions{}).ok());
  const auto from_ended = extend_tracker(ended, shot.frames, DriverOptions{});
  REQUIRE(from_ended.ok());
  CHECK(from_ended.value().added_after == 0);
  CHECK(from_ended.value().added_before == 10);
  CHECK_FALSE(ended.sample(21).has_value());
  CHECK(ended.sample(0).has_value());

  // A tracker whose last sample was lost has nothing to continue from.
  Tracker lost = make_tracker();
  lost.set_start(5, shot.truth.at(5));
  REQUIRE(run_tracker(lost, std::span<const GrayImage>(shot.frames).first(15), DriverOptions{}).ok());
  REQUIRE(lost.invalidate(14));
  const auto from_lost = extend_tracker(lost, shot.frames, DriverOptions{});
  REQUIRE(from_lost.ok());
  CHECK(from_lost.value().added_after == 0);
}

TEST_CASE("driver: both passes run between anchors and meet them", "[track][driver]") {
  const Shot shot = render_shot(31, 2);
  Tracker tracker = make_tracker();
  tracker.set_start(0, shot.truth.at(0));
  tracker.set_key(15, shot.truth.at(15));
  tracker.set_end(30, shot.truth.at(30));
  const DriverReport report = run(tracker, shot, DriverOptions{});
  CHECK(report.tracked == 28);
  CHECK(report.invalid.empty());
  REQUIRE(report.stops.size() == 4);
  for (const StopEvent& stop : report.stops) {
    CHECK(stop.reason == StopReason::kReachedAnchor);
    CHECK(stop.closure_px >= 0.0);
    CHECK(stop.closure_px < 0.1);
  }
  CHECK(report.stops.at(0).anchor_frame == 0);
  CHECK(report.stops.at(0).forward);
  CHECK(report.stops.at(0).frame == 15);
  CHECK(report.stops.at(1).anchor_frame == 15);
  CHECK_FALSE(report.stops.at(1).forward);
  CHECK(report.stops.at(1).frame == 0);
  CHECK(report.max_pass_disagreement_px < 0.1);
  const double worst = worst_error(tracker, shot, 0, 30);
  CAPTURE(worst);
  CHECK(worst < 0.08);
  CHECK(tracker.sample(15).value_or(librecam::TrackerSample{}).state == TrackerState::kUserKey);
  CHECK(tracker.sample(7).value_or(librecam::TrackerSample{}).state == TrackerState::kTracked);
}

TEST_CASE("driver: direction chooses the passes and open ends run to the last frame",
          "[track][driver]") {
  const Shot shot = render_shot(16, 3);
  DriverOptions options;

  Tracker forward = make_tracker();
  forward.set_key(6, shot.truth.at(6));
  options.direction = TrackDirection::kForward;
  DriverReport report = run(forward, shot, options);
  REQUIRE(report.stops.size() == 1);
  CHECK(report.stops.front().reason == StopReason::kEndOfRange);
  CHECK(report.stops.front().frame == 15);
  CHECK(report.tracked == 9);
  CHECK_FALSE(forward.sample(5).has_value());
  CHECK(worst_error(forward, shot, 6, 15) < 0.08);

  Tracker backward = make_tracker();
  backward.set_key(6, shot.truth.at(6));
  options.direction = TrackDirection::kBackward;
  report = run(backward, shot, options);
  REQUIRE(report.stops.size() == 1);
  CHECK(report.stops.front().reason == StopReason::kEndOfRange);
  CHECK(report.stops.front().frame == 0);
  CHECK_FALSE(report.stops.front().forward);
  CHECK(report.tracked == 6);
  CHECK(worst_error(backward, shot, 0, 6) < 0.08);

  Tracker both = make_tracker();
  both.set_key(6, shot.truth.at(6));
  options.direction = TrackDirection::kBoth;
  report = run(both, shot, options);
  CHECK(report.stops.size() == 2);
  CHECK(report.tracked == 15);
}

TEST_CASE("driver: every error limit stops the pass and is reported", "[track][driver]") {
  const Shot hidden = render_shot(12, 4, {7, 8, 9, 10, 11}, 1.0);
  const Shot veiled = render_shot(12, 4, {7, 8, 9, 10, 11}, 0.4);
  DriverOptions options;
  options.direction = TrackDirection::kForward;

  SECTION("lost or uncorrelated when the surface is hidden") {
    Tracker tracker = make_tracker();
    tracker.set_start(0, hidden.truth.at(0));
    const DriverReport report = run(tracker, hidden, options);
    REQUIRE(report.stops.size() == 1);
    const StopEvent& stop = report.stops.front();
    CHECK(stop.frame == 7);
    CHECK((stop.reason == StopReason::kLost || stop.reason == StopReason::kLowCorrelation));
    CHECK(stop.reacquired_frame == -1);
    CHECK(report.tracked == 6);
    REQUIRE(report.invalid.size() == 1);
    CHECK(report.invalid.front().first == 7);
    CHECK(report.invalid.front().last == 11);
    CHECK(worst_error(tracker, hidden, 0, 6) < 0.08);
    CHECK_FALSE(tracker.usable(9));
    CHECK(tracker.sample(9).value_or(librecam::TrackerSample{}).state == TrackerState::kInvalid);
  }
  SECTION("correlation limit") {
    Tracker tracker = make_tracker();
    tracker.set_start(0, veiled.truth.at(0));
    options.min_correlation = 0.95;
    options.max_residual_jump = 2.0;
    options.max_forward_backward_px = 1e9;
    const DriverReport report = run(tracker, veiled, options);
    REQUIRE(report.stops.size() == 1);
    CHECK(report.stops.front().frame == 7);
    CHECK(report.stops.front().reason == StopReason::kLowCorrelation);
  }
  SECTION("residual jump limit") {
    Tracker tracker = make_tracker();
    tracker.set_start(0, veiled.truth.at(0));
    options.min_correlation = 0.0;
    options.max_residual_jump = 0.05;
    options.max_forward_backward_px = 1e9;
    const DriverReport report = run(tracker, veiled, options);
    REQUIRE(report.stops.size() == 1);
    CHECK(report.stops.front().frame == 7);
    CHECK(report.stops.front().reason == StopReason::kResidualJump);
  }
  SECTION("forward-backward limit") {
    Tracker tracker = make_tracker();
    tracker.set_start(0, veiled.truth.at(0));
    options.max_forward_backward_px = 1e-9;
    const DriverReport report = run(tracker, veiled, options);
    REQUIRE(report.stops.size() == 1);
    CHECK(report.stops.front().frame == 1);
    CHECK(report.stops.front().reason == StopReason::kForwardBackward);
    CHECK(report.tracked == 0);
  }
  CHECK(std::string(librecam::track::to_string(StopReason::kResidualJump)) == "residual_jump");
}

TEST_CASE("driver: the track is picked up again after an occlusion when asked", "[track][driver]") {
  const Shot shot = render_shot(30, 6, {12, 13, 14, 15, 16, 17}, 1.0);
  DriverOptions options;
  options.direction = TrackDirection::kForward;

  Tracker plain = make_tracker();
  plain.set_start(0, shot.truth.at(0));
  const DriverReport stopped = run(plain, shot, options);
  CHECK(stopped.tracked == 11);
  REQUIRE(stopped.invalid.size() == 1);
  CHECK(stopped.invalid.front().last == 29);

  Tracker tracker = make_tracker();
  tracker.set_start(0, shot.truth.at(0));
  options.reacquire = true;
  const DriverReport report = run(tracker, shot, options);
  REQUIRE(report.stops.size() == 2);
  CHECK(report.stops.at(0).frame == 12);
  CHECK(report.stops.at(0).reacquired_frame == 18);
  CHECK(report.stops.at(1).reason == StopReason::kEndOfRange);
  CHECK(report.tracked == 23);
  REQUIRE(report.invalid.size() == 1);
  CHECK(report.invalid.front().first == 12);
  CHECK(report.invalid.front().last == 17);
  CHECK(worst_error(tracker, shot, 0, 11) < 0.08);
  const double after = worst_error(tracker, shot, 18, 29);
  CAPTURE(after);
  CHECK(after < 0.15);

  // Without the flag a far anchor does the same job from the other side.
  Tracker bracketed = make_tracker();
  bracketed.set_start(0, shot.truth.at(0));
  bracketed.set_end(29, shot.truth.at(29));
  options.reacquire = false;
  options.direction = TrackDirection::kBoth;
  const DriverReport both = run(bracketed, shot, options);
  REQUIRE(both.invalid.size() == 1);
  CHECK(both.invalid.front().first == 12);
  CHECK(both.invalid.front().last == 17);
  CHECK(worst_error(bracketed, shot, 18, 29) < 0.08);
}

TEST_CASE("driver: a track never jumps out of its search box to a look-alike, manual or auto", "[track][driver][search_box]") {
  // From frame 12 on, the feature is gone from where it was and the same texture is 12 px to the right: outside the
  // 5 px box. Picking the track up again must not latch onto it: those frames are lost, not a jump.
  const int count = 30;
  Shot shot;
  std::mt19937 rng = make_rng(11);
  std::normal_distribution<double> noise(0.0, 1.0);
  for (int f = 0; f < count; ++f) {
    const Vec2 position = path(f, count) + (f >= 12 ? Vec2(12.0, 0.0) : Vec2(0.0, 0.0));
    GrayImage image(104, 88);
    for (int y = 0; y < image.height; ++y) {
      for (int x = 0; x < image.width; ++x) {
        const Vec2 source = origin() + Vec2(x, y) - position;
        image.at(x, y) = static_cast<float>(texture(source.x(), source.y()) + 0.004 * noise(rng));
      }
    }
    shot.frames.push_back(std::move(image));
    shot.truth.push_back(position);
  }
  for (const bool follow : {false, true}) {
    CAPTURE(follow);
    Tracker tracker = make_tracker();
    tracker.set_start(0, shot.truth.at(0));
    DriverOptions options;
    options.direction = TrackDirection::kForward;
    options.reacquire = true;  // on in the app by default
    options.follow_motion = follow;
    const DriverReport report = run(tracker, shot, options);
    CHECK(report.tracked == 11);  // frames 1 to 11
    Vec2 last = shot.truth.at(0);
    for (int f = 1; f < count; ++f) {
      if (!tracker.usable(f)) {
        continue;
      }
      const Vec2 p = tracker.sample(f).value_or(librecam::TrackerSample{}).position;
      CHECK(std::abs(p.x() - last.x()) <= 5.0);
      CHECK(std::abs(p.y() - last.y()) <= 5.0);
      last = p;
    }
  }
}

namespace {
// The textured surface along `path`, shifted by `jump(frame)`, hidden (another texture) on `covered` frames.
template <typename Jump>
Shot render_jumping(int count, unsigned seed, Jump jump, const std::set<int>& covered = {}, bool still = false) {
  Shot shot;
  std::mt19937 rng = make_rng(seed);
  std::normal_distribution<double> noise(0.0, 1.0);
  for (int f = 0; f < count; ++f) {
    const Vec2 position = (still ? origin() : path(f, count)) + jump(f);
    GrayImage image(104, 88);
    for (int y = 0; y < image.height; ++y) {
      for (int x = 0; x < image.width; ++x) {
        const Vec2 source = origin() + Vec2(x, y) - position;
        const double v = covered.contains(f) ? other_texture(x + 3.0 * f, y) : texture(source.x(), source.y());
        image.at(x, y) = static_cast<float>(v + 0.004 * noise(rng));
      }
    }
    shot.frames.push_back(std::move(image));
    shot.truth.push_back(position);
  }
  return shot;
}
}  // namespace

TEST_CASE("driver: a feature that comes back a little off after being hidden is found in the larger box, never further",
          "[track][driver][search_box]") {
  // A still feature, hidden on frames 12 to 15; from frame 16 it is 7 px right of where it was: outside 1.2 x the
  // 5 px box (6 px, and a match at its edge is not taken), inside 1.8 x (9 px). The second stage finds it.
  const Shot near = render_jumping(30, 12, [](int f) { return f >= 16 ? Vec2(7.0, 0.0) : Vec2(0.0, 0.0); },
                                   {12, 13, 14, 15}, true);
  Tracker tracker = make_tracker();
  tracker.set_start(0, near.truth.at(0));
  DriverOptions options;
  options.direction = TrackDirection::kForward;
  options.reacquire = true;
  const DriverReport found = run(tracker, near, options);
  REQUIRE_FALSE(found.stops.empty());
  CHECK(found.stops.front().reacquired_frame >= 16);
  REQUIRE(tracker.usable(25));
  CHECK((tracker.sample(25).value_or(librecam::TrackerSample{}).position - near.truth.at(25)).norm() < 0.2);
  // 12 px off is beyond even that: never picked up.
  const Shot far = render_jumping(30, 12, [](int f) { return f >= 16 ? Vec2(12.0, 0.0) : Vec2(0.0, 0.0); },
                                  {12, 13, 14, 15}, true);
  Tracker lost = make_tracker();
  lost.set_start(0, far.truth.at(0));
  const DriverReport none = run(lost, far, options);
  CHECK(none.tracked == 11);
  for (int f = 12; f < 30; ++f) {
    CHECK_FALSE(lost.usable(f));
  }
}

TEST_CASE("driver: a single frame that jumps away and straight back is dropped, not kept", "[track][driver][search_box]") {
  // On frame 15 alone the picture is 4 px off (inside the box), then back: the match follows it there and back.
  const Shot shot = render_jumping(30, 13, [](int f) { return f == 15 ? Vec2(4.0, 0.0) : Vec2(0.0, 0.0); });
  Tracker tracker = make_tracker();
  tracker.set_start(0, shot.truth.at(0));
  DriverOptions options;
  options.direction = TrackDirection::kForward;
  options.reacquire = true;
  run(tracker, shot, options);
  CHECK_FALSE(tracker.usable(15));  // the spike (the frame after it may be lost too, coming back)
  CHECK(tracker.usable(14));
  CHECK(tracker.usable(17));
  CHECK(tracker.usable(29));
  for (int f = 1; f < 30; ++f) {
    if (tracker.usable(f)) {
      CHECK((tracker.sample(f).value_or(librecam::TrackerSample{}).position - shot.truth.at(static_cast<std::size_t>(f))).norm() < 0.5);
    }
  }
}

TEST_CASE("driver: marker trackers are located frame by frame", "[track][driver]") {
  std::vector<GrayImage> frames;
  std::vector<Vec2> truth;
  for (int f = 0; f < 20; ++f) {
    const Vec2 centre = path(f, 20);
    GrayImage image(104, 88);
    for (int y = 0; y < image.height; ++y) {
      for (int x = 0; x < image.width; ++x) {
        const double coverage = std::clamp(3.5 - (Vec2(x, y) - centre).norm() + 0.5, 0.0, 1.0);
        // The spot is missing on frames 8 and 9.
        image.at(x, y) = static_cast<float>(0.2 + (f == 8 || f == 9 ? 0.0 : 0.6 * coverage));
      }
    }
    frames.push_back(std::move(image));
    truth.push_back(centre);
  }
  Tracker tracker = make_tracker();
  tracker.mode = TrackerMode::kMarker;
  tracker.set_start(0, truth.at(0) + Vec2(0.8, -0.6));
  DriverOptions options;
  options.direction = TrackDirection::kForward;
  options.reacquire = true;
  const auto report = run_tracker(tracker, frames, options);
  REQUIRE(report.ok());
  REQUIRE(report.value().stops.size() == 2);
  CHECK(report.value().stops.front().frame == 8);
  CHECK(report.value().stops.front().reason == StopReason::kLost);
  CHECK(report.value().stops.front().reacquired_frame == 10);
  CHECK(report.value().tracked == 17);
  for (int f = 1; f < 20; ++f) {
    if (f == 8 || f == 9) {
      CHECK_FALSE(tracker.usable(f));
      continue;
    }
    CHECK((tracker.sample(f).value_or(librecam::TrackerSample{}).position -
           truth.at(static_cast<std::size_t>(f)))
              .norm() < 0.05);
  }
}

TEST_CASE("driver: a tracker with nothing to start from is refused", "[track][driver]") {
  const Shot shot = render_shot(3, 1);
  Tracker tracker = make_tracker();
  CHECK_FALSE(run_tracker(tracker, shot.frames).ok());
  CHECK_FALSE(run_tracker(tracker, {}).ok());
  tracker.set_start(5, origin());
  CHECK_FALSE(run_tracker(tracker, shot.frames).ok());
}

TEST_CASE("driver: a step follows the point one frame, forward or back, and no further",
          "[track][driver][step]") {
  using librecam::track::step_tracker;
  const Shot shot = render_shot(40, 8);
  Tracker tracker = make_tracker();
  tracker.set_start(10, shot.truth.at(10));

  std::set<int> seen;
  DriverOptions options;
  options.on_sample = [&](int, int frame, const Vec2&, double, double) { seen.insert(frame); };

  const auto forward = step_tracker(tracker, 10, true, shot.frames, options);
  REQUIRE(forward.ok());
  CHECK(forward.value().found);
  CHECK((forward.value().position - shot.truth.at(11)).norm() < 0.15);
  CHECK(forward.value().score > 0.9);
  CHECK(seen == std::set<int>{11});  // one frame was matched, not the rest of the shot

  seen.clear();
  const auto back = step_tracker(tracker, 10, false, shot.frames, options);
  REQUIRE(back.ok());
  CHECK(back.value().found);
  CHECK((back.value().position - shot.truth.at(9)).norm() < 0.15);
  CHECK(seen == std::set<int>{9});

  // The tracker given is only read: the caller decides what to keep.
  CHECK(tracker.samples().size() == 1);

  // Nothing to step to beyond the ends, or from a frame the tracker has no position on.
  CHECK_FALSE(step_tracker(tracker, 10, true, std::span<const GrayImage>(shot.frames).first(11), options).ok());
  CHECK_FALSE(step_tracker(tracker, 20, true, shot.frames, options).ok());
}

TEST_CASE("driver: a step onto a frame where the point is hidden says it was not found",
          "[track][driver][step]") {
  using librecam::track::step_tracker;
  const Shot shot = render_shot(40, 9, {11}, 1.0);
  Tracker tracker = make_tracker();
  tracker.set_start(10, shot.truth.at(10));
  const auto lost = step_tracker(tracker, 10, true, shot.frames, DriverOptions{});
  REQUIRE(lost.ok());
  CHECK_FALSE(lost.value().found);
  CHECK(lost.value().score < 0.75);
}

TEST_CASE("driver: frames can be supplied as the track reaches them, so the first result shows before the rest are read",
          "[track][driver][lazy]") {
  const Shot shot = render_shot(30, 9);
  // Nothing but the start frame is there at first; each frame is filled in when the driver asks.
  std::vector<GrayImage> lazy(shot.frames.size());
  lazy[0] = shot.frames[0];
  std::vector<int> asked;
  int furthest_when_reported = -1;
  int worst_ahead = 0;

  Tracker tracker = make_tracker();
  tracker.set_start(0, shot.truth.at(0));
  DriverOptions options;
  options.before_frame = [&](int f) {
    asked.push_back(f);
    lazy[static_cast<std::size_t>(f)] = shot.frames[static_cast<std::size_t>(f)];
  };
  options.on_sample = [&](int, int frame, const Vec2&, double, double) {
    // When a frame is reported, the frames after it have not been read yet (at most the next one).
    furthest_when_reported = asked.empty() ? -1 : asked.back();
    worst_ahead = std::max(worst_ahead, furthest_when_reported - frame);
  };
  const auto report = run_tracker(tracker, lazy, options);
  REQUIRE(report.ok());
  CHECK(worst_error(tracker, shot, 0, 29) < 0.15);
  REQUIRE_FALSE(asked.empty());
  CHECK(asked.front() == 1);  // the first frame after the start is the first one read
  CHECK(worst_ahead <= 0);    // never read ahead of the frame being reported
  CHECK(static_cast<int>(asked.size()) >= 29);
}

TEST_CASE("driver: a corner tracker whose edges are not square still follows the corner", "[track][driver][corner]") {
  // Two edges 66 degrees apart: a perfectly good corner whose structure-tensor score is well under
  // the 0.75 a pattern match must reach. Corner and marker scores are not correlations and must not
  // be held to that limit.
  const double phi = 1.15;  // edges about 66 degrees apart: score about 0.6
  std::vector<GrayImage> frames;
  std::vector<Vec2> truth;
  for (int f = 0; f < 12; ++f) {
    const Vec2 apex(40.0 + 1.2 * f, 36.0 + 0.5 * f);
    GrayImage image(104, 88);
    for (int y = 0; y < image.height; ++y) {
      for (int x = 0; x < image.width; ++x) {
        const double dx = x - apex.x();
        const double dy = y - apex.y();
        const double u = dy;
        const double v = -dx * std::sin(phi) + dy * std::cos(phi);
        image.at(x, y) = static_cast<float>(0.5 + 0.3 * std::tanh(u / 1.5) * std::tanh(v / 1.5));
      }
    }
    frames.push_back(std::move(image));
    truth.push_back(apex);
  }
  Tracker tracker = make_tracker();
  tracker.mode = TrackerMode::kCorner;
  tracker.pattern = {8.0, 8.0};
  tracker.search = {12.0, 12.0};
  tracker.set_start(0, truth.front());
  const auto first = librecam::track::locate_feature(tracker, frames.front(), truth.front());
  REQUIRE(first.found);
  CHECK(first.score < 0.75);  // the case this test is about
  DriverOptions options;
  options.direction = TrackDirection::kForward;
  const auto report = run_tracker(tracker, frames, options);
  REQUIRE(report.ok());
  CHECK(report.value().tracked == 11);
  for (int f = 1; f < 12; ++f) {
    REQUIRE(tracker.sample(f).has_value());
    CHECK((tracker.sample(f)->position - truth.at(static_cast<std::size_t>(f))).norm() < 0.2);
  }
}

TEST_CASE("driver: tracking from a frame goes to the next key and leaves the keys alone", "[track][driver][repair]") {
  const Shot shot = render_shot(40, 3);
  Tracker tracker = make_tracker();
  tracker.set_start(0, shot.truth.at(0));
  tracker.set_key(25, shot.truth.at(25) + Vec2(0.4, 0.0));  // a key a little off the truth: it must stay as it is
  tracker.set_end(39, shot.truth.at(39));
  REQUIRE(tracker.set_tracked(10, shot.truth.at(10)));
  const Tracker before = tracker;

  const auto forward = librecam::track::track_span(tracker, 10, true, shot.frames);
  REQUIRE(forward.ok());
  CHECK(forward.value().next_anchor == 25);
  CHECK(forward.value().reached_anchor);
  CHECK(forward.value().closure_px < 1.0);  // arrived near the key; the key itself is not moved
  CHECK(forward.value().positions.size() == 14);  // frames 11..24, nothing else
  CHECK(forward.value().positions.begin()->first == 11);
  CHECK(forward.value().positions.rbegin()->first == 24);
  for (const auto& [frame, position] : forward.value().positions) {
    CHECK((position - shot.truth.at(static_cast<std::size_t>(frame))).norm() < 0.35);
  }
  // The tracker itself was only read.
  CHECK(tracker.samples().size() == before.samples().size());
  CHECK(tracker.sample(25)->position == before.sample(25)->position);

  // Backward from a frame between keys goes to the key behind it and no further.
  REQUIRE(tracker.set_tracked(20, shot.truth.at(20)));
  const auto back = librecam::track::track_span(tracker, 20, false, shot.frames);
  REQUIRE(back.ok());
  CHECK(back.value().next_anchor == 0);  // the start; the tracked frame at 10 is not a key
  CHECK(back.value().positions.rbegin()->first == 19);
  CHECK(back.value().positions.count(25) == 0);
  CHECK(back.value().positions.count(20) == 0);
}

TEST_CASE("driver: a step is checked against the good frame ahead and a bump is refused", "[track][driver][repair]") {
  const Shot shot = render_shot(30, 4);
  const auto build = [&](const Vec2& wrong_by) {
    Tracker tracker = make_tracker();
    tracker.set_start(0, shot.truth.at(0));
    tracker.set_end(29, shot.truth.at(29));
    for (int f = 1; f < 29; ++f) {
      if (f == 10 || f == 11) {
        continue;  // a gap: the frames the step walks into
      }
      REQUIRE(tracker.set_tracked(f, shot.truth.at(static_cast<std::size_t>(f)) + (f == 12 ? wrong_by : Vec2::Zero())));
    }
    return tracker;
  };
  // The frame ahead is right: the step agrees with it and says what it was checked against.
  {
    const Tracker tracker = build(Vec2::Zero());
    const auto stepped = librecam::track::step_tracker(tracker, 9, true, shot.frames);
    REQUIRE(stepped.ok());
    CHECK(stepped.value().found);
    CHECK(stepped.value().validated);
    CHECK(stepped.value().validated_against == 12);
    CHECK(stepped.value().disagreement_px < 0.5);
    CHECK((stepped.value().position - shot.truth.at(10)).norm() < 0.25);
  }
  // The frame ahead is 3 px off: its pattern pulls the other way, the two disagree, and the step is not
  // accepted rather than leaving a bump.
  {
    const Tracker tracker = build(Vec2(3.0, 0.0));
    const auto stepped = librecam::track::step_tracker(tracker, 9, true, shot.frames);
    REQUIRE(stepped.ok());
    CHECK_FALSE(stepped.value().found);
    CHECK_FALSE(stepped.value().validated);
    CHECK(stepped.value().disagreement_px > 1.0);
  }
}

TEST_CASE("driver: a frame lost between results carries a position between them, not the start's",
          "[track][driver][dead]") {
  // One frame hidden, the track picked up on the next: the hole's stored position is on the path, so a mark drawn
  // there does not jump back to where the track began.
  const Shot shot = render_shot(30, 6, {14}, 1.0);
  DriverOptions options;
  options.direction = TrackDirection::kForward;
  options.reacquire = true;
  Tracker tracker = make_tracker();
  tracker.set_start(0, shot.truth.at(0));
  const DriverReport report = run(tracker, shot, options);
  REQUIRE(report.invalid.size() == 1);
  REQUIRE(report.invalid.front().first == 14);
  REQUIRE(report.invalid.front().last == 14);
  const auto hole = tracker.sample(14);
  REQUIRE(hole.has_value());
  CHECK(hole->state == librecam::TrackerState::kInvalid);
  const Vec2 between = 0.5 * (tracker.sample(13)->position + tracker.sample(15)->position);
  CHECK((hole->position - between).norm() < 1e-9);
  CHECK((hole->position - shot.truth.at(14)).norm() < 1.0);
}

TEST_CASE("driver: dead frames are mended from both sides where they agree, and left where they do not",
          "[track][driver][dead]") {
  const Shot shot = render_shot(30, 6);
  DriverOptions options;
  options.direction = TrackDirection::kForward;
  Tracker tracker = make_tracker();
  tracker.set_start(0, shot.truth.at(0));
  run(tracker, shot, options);
  REQUIRE(worst_error(tracker, shot, 0, 29) < 0.08);
  // Frames 10 (alone) and 20-21 (a pair) left dead with their stored positions far off, as an old pass left them.
  for (const int f : {10, 20, 21}) {
    REQUIRE(tracker.set_tracked(f, shot.truth.at(0)));
    REQUIRE(tracker.invalidate(f));
  }
  const auto needs = dead_frame_needs(tracker);
  CHECK(needs == std::vector<int>{9, 10, 11, 19, 20, 21, 22});
  const FillReport filled = fill_dead_frames(tracker, shot.frames);
  CHECK(filled.filled == std::vector<int>{10, 20, 21});
  CHECK(filled.left.empty());
  CHECK(worst_error(tracker, shot, 0, 29) < 0.08);

  // A dead frame on which the feature is hidden: neither side finds it, so it stays dead.
  const Shot hidden = render_shot(30, 6, {10}, 1.0);
  Tracker other = make_tracker();
  other.set_start(0, hidden.truth.at(0));
  DriverOptions again;
  again.direction = TrackDirection::kForward;
  again.reacquire = true;
  run(other, hidden, again);
  REQUIRE(other.sample(10)->state == librecam::TrackerState::kInvalid);
  const FillReport none = fill_dead_frames(other, hidden.frames);
  CHECK(none.filled.empty());
  CHECK(none.left == std::vector<int>{10});
  CHECK(other.sample(10)->state == librecam::TrackerState::kInvalid);

  // Longer stretches than asked for are not looked at.
  Tracker gap = tracker;
  for (int f = 5; f <= 9; ++f) {
    REQUIRE(gap.invalidate(f));
  }
  FillOptions three;
  three.max_run = 3;
  CHECK(dead_frame_needs(gap, three).empty());
}
