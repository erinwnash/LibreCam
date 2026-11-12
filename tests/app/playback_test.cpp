#include "playback/playback.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <vector>

#include "model/selection.hpp"
#include "theme/tokens.hpp"

using Catch::Approx;
using Catch::Matchers::WithinAbs;
using namespace LibreCam;
using librecam::SelectionModel;

TEST_CASE("playback: in/out range clamps to sequence and bounds playhead", "[playback]") {
  PlaybackController ctrl(0, 100);
  CHECK(ctrl.sequence_first() == 0);
  CHECK(ctrl.sequence_last() == 100);
  CHECK(ctrl.in_point() == 0);
  CHECK(ctrl.out_point() == 100);
  CHECK(ctrl.range_length() == 101);

  // Set in and out points
  ctrl.set_range(10, 50);
  CHECK(ctrl.in_point() == 10);
  CHECK(ctrl.out_point() == 50);
  CHECK(ctrl.range_length() == 41);

  // Setting in-point beyond out-point is clamped
  ctrl.set_in_point(80);
  CHECK(ctrl.in_point() == 50);

  // Setting out-point before in-point is clamped
  ctrl.set_out_point(20);
  CHECK(ctrl.out_point() == 50);

  // Clamping current frame inside new in/out bounds
  ctrl.set_current_frame(5);
  CHECK(ctrl.current_frame() == 5);  // current_frame clamps to sequence range [0, 100]
  ctrl.set_range(20, 60);
  ctrl.jump_to_in();
  CHECK(ctrl.current_frame() == 20);
  ctrl.jump_to_out();
  CHECK(ctrl.current_frame() == 60);

  // Reset range restores full sequence range
  ctrl.reset_range();
  CHECK(ctrl.in_point() == 0);
  CHECK(ctrl.out_point() == 100);

  // Inverted range order is normalized automatically
  ctrl.set_range(70, 30);
  CHECK(ctrl.in_point() == 30);
  CHECK(ctrl.out_point() == 70);
  ctrl.reset_range();

  // Changing sequence range updates in/out points and clamps playhead
  ctrl.set_sequence_range(20, 80);
  CHECK(ctrl.sequence_first() == 20);
  CHECK(ctrl.sequence_last() == 80);
  CHECK(ctrl.in_point() >= 20);
  CHECK(ctrl.out_point() <= 80);
}

TEST_CASE("playback: transport controls and state transitions", "[playback]") {
  PlaybackController ctrl(1, 50);
  SelectionModel selection;
  ctrl.set_selection_model(&selection);

  std::vector<int> observed_frames;
  ctrl.add_frame_observer([&](int frame) { observed_frames.push_back(frame); });

  CHECK(ctrl.is_stopped());
  CHECK(ctrl.current_frame() == 1);

  // Stepping forward and backward
  ctrl.step_forward(5);
  CHECK(ctrl.current_frame() == 6);
  CHECK(selection.selected_frame() == 6);
  CHECK(!observed_frames.empty());
  CHECK(observed_frames.back() == 6);

  ctrl.step_backward(2);
  CHECK(ctrl.current_frame() == 4);
  CHECK(selection.selected_frame() == 4);

  // Play and pause
  ctrl.play();
  CHECK(ctrl.is_playing());

  ctrl.pause();
  CHECK(ctrl.is_paused());

  ctrl.toggle_play();
  CHECK(ctrl.is_playing());

  ctrl.toggle_play();
  CHECK(ctrl.is_paused());

  // Stop resets to in_point
  ctrl.set_current_frame(25);
  ctrl.stop();
  CHECK(ctrl.is_stopped());
  CHECK(ctrl.current_frame() == ctrl.in_point());

  // Jumps
  ctrl.set_range(10, 40);
  ctrl.jump_to_out();
  CHECK(ctrl.current_frame() == 40);
  ctrl.jump_to_in();
  CHECK(ctrl.current_frame() == 10);
  ctrl.jump_to_start();
  CHECK(ctrl.current_frame() == 1);
  ctrl.jump_to_end();
  CHECK(ctrl.current_frame() == 50);
}

TEST_CASE("playback: loop mode wraps seamlessly around in/out range in both directions",
          "[playback]") {
  PlaybackController ctrl(0, 100, 24.0);
  ctrl.set_range(10, 20);  // 11 frames: 10..20
  ctrl.set_mode(PlaybackMode::kLoop);
  ctrl.set_current_frame(18);
  ctrl.play();

  // Advancing 5 frames forward from 18 in [10, 20]:
  // 18 -> 19 -> 20 -> 10 -> 11 -> 12
  const double dt_5_frames = 5.0 * ctrl.frame_duration();
  ctrl.tick(dt_5_frames);
  CHECK(ctrl.current_frame() == 12);

  // Reverse direction loop
  ctrl.set_direction(PlaybackDirection::kBackward);
  ctrl.set_current_frame(12);
  // Advancing 4 frames backward from 12 in [10, 20]:
  // 12 -> 11 -> 10 -> 20 -> 19
  const double dt_4_frames = 4.0 * ctrl.frame_duration();
  ctrl.tick(dt_4_frames);
  CHECK(ctrl.current_frame() == 19);
}

TEST_CASE("playback: ping-pong mode bounces between in/out boundaries", "[playback]") {
  PlaybackController ctrl(0, 100, 24.0);
  ctrl.set_range(0, 10);  // span = 10, period = 20
  ctrl.set_mode(PlaybackMode::kPingPong);
  ctrl.set_direction(PlaybackDirection::kForward);
  ctrl.set_current_frame(8);
  ctrl.play();

  // Advance 5 frames from 8:
  // 8 -> 9 (1) -> 10 (2, hits out_point and reverses) -> 9 (3) -> 8 (4) -> 7 (5)
  const double dt_5 = 5.0 * ctrl.frame_duration();
  ctrl.tick(dt_5);
  CHECK(ctrl.current_frame() == 7);
  CHECK(ctrl.direction() == PlaybackDirection::kBackward);

  // Advance another 8 frames backward from 7:
  // 7 -> 6 (1) -> 5 (2) -> ... -> 0 (7, hits in_point and reverses) -> 1 (8)
  const double dt_8 = 8.0 * ctrl.frame_duration();
  ctrl.tick(dt_8);
  CHECK(ctrl.current_frame() == 1);
  CHECK(ctrl.direction() == PlaybackDirection::kForward);

  // Full cycle bounce: advancing full period (20 frames) lands at the same position
  const double dt_cycle = 20.0 * ctrl.frame_duration();
  ctrl.tick(dt_cycle);
  CHECK(ctrl.current_frame() == 1);
  CHECK(ctrl.direction() == PlaybackDirection::kForward);
}

TEST_CASE("playback: once mode stops at boundaries", "[playback]") {
  PlaybackController ctrl(0, 100, 24.0);
  ctrl.set_range(10, 30);
  ctrl.set_mode(PlaybackMode::kOnce);
  ctrl.set_direction(PlaybackDirection::kForward);
  ctrl.set_current_frame(25);
  ctrl.play();

  // Advance 10 frames from 25: hits out_point 30 and pauses
  const double dt_10 = 10.0 * ctrl.frame_duration();
  ctrl.tick(dt_10);
  CHECK(ctrl.current_frame() == 30);
  CHECK(ctrl.is_paused());

  // Playing backward stops at in_point
  ctrl.set_direction(PlaybackDirection::kBackward);
  ctrl.set_current_frame(15);
  ctrl.play();

  const double dt_15 = 15.0 * ctrl.frame_duration();
  ctrl.tick(dt_15);
  CHECK(ctrl.current_frame() == 10);
  CHECK(ctrl.is_paused());
}

TEST_CASE("playback: real-time clock and audio-free timing calculation", "[playback]") {
  PlaybackController ctrl(0, 100, 24.0);
  CHECK_THAT(ctrl.frame_duration(), WithinAbs(1.0 / 24.0, 1e-6));

  ctrl.set_fps(60.0);
  CHECK_THAT(ctrl.frame_duration(), WithinAbs(1.0 / 60.0, 1e-6));

  ctrl.set_fps(24.0);
  ctrl.set_speed(2.0);  // double speed
  CHECK_THAT(ctrl.frame_duration(), WithinAbs(1.0 / 48.0, 1e-6));

  ctrl.set_speed(0.5);  // half speed
  CHECK_THAT(ctrl.frame_duration(), WithinAbs(1.0 / 12.0, 1e-6));

  // Small sub-frame ticks do not advance until duration accumulates
  ctrl.set_speed(1.0);
  ctrl.set_range(0, 100);
  ctrl.set_current_frame(0);
  ctrl.play();

  const double small_tick = 0.01;  // 10 ms < 41.67 ms
  ctrl.tick(small_tick);
  CHECK(ctrl.current_frame() == 0);

  ctrl.tick(small_tick);
  CHECK(ctrl.current_frame() == 0);

  ctrl.tick(0.025);  // total 0.045 s > 0.04167 s
  CHECK(ctrl.current_frame() == 1);
}

TEST_CASE("playback: degrades by dropping frames rather than stalling under load", "[playback]") {
  // Requirement 2: Playback degrades by dropping frames rather than stalling.
  PlaybackController ctrl(0, 1000, 24.0);
  ctrl.set_range(0, 1000);
  ctrl.set_current_frame(0);
  ctrl.play();

  // If a heavy operation delays the main loop by 250ms (~6 frames at 24fps):
  // Instead of advancing 1 frame and lagging behind (stalling), the controller
  // advances 6 frames immediately and records 5 dropped frames!
  const double heavy_dt = 0.250;  // 250 ms = 6 frames at 24fps (each 41.67ms)
  ctrl.tick(heavy_dt);

  CHECK(ctrl.current_frame() == 6);
  CHECK(ctrl.metrics().displayed_frames == 1);
  CHECK(ctrl.metrics().dropped_frames == 5);
  CHECK(ctrl.dropped_frames_count() == 5);

  // Next heavy tick drops another batch of frames without falling behind real time
  ctrl.tick(heavy_dt);
  CHECK(ctrl.current_frame() == 12);
  CHECK(ctrl.metrics().displayed_frames == 2);
  CHECK(ctrl.metrics().dropped_frames == 10);

  // Total time tracked accurately matches real elapsed time
  CHECK_THAT(ctrl.metrics().total_time_sec, WithinAbs(0.500, 1e-6));
  CHECK(ctrl.metrics().drop_rate() > 0.8);
}

TEST_CASE("playback: cache fill indicator accurately tracks cached frames and fill ratios",
          "[playback]") {
  // Requirement 1: Cache bar shows fill state in the timeline.
  CacheBar cache(1, 100);
  CHECK(cache.sequence_first() == 1);
  CHECK(cache.sequence_last() == 100);
  CHECK(cache.sequence_length() == 100);
  CHECK(cache.cached_frames_count() == 0);
  CHECK(cache.fill_state() == CacheFillState::kEmpty);
  CHECK_THAT(cache.fill_ratio(), WithinAbs(0.0, 1e-6));
  CHECK_THAT(cache.fill_percentage(), WithinAbs(0.0, 1e-6));

  // Mark a single frame
  cache.mark_cached(15);
  CHECK(cache.is_cached(15));
  CHECK(!cache.is_cached(16));
  CHECK(cache.cached_frames_count() == 1);
  CHECK(cache.fill_state() == CacheFillState::kPartial);

  // Mark a range
  cache.mark_range_cached(20, 39);  // 20 frames
  CHECK(cache.cached_frames_count() == 21);
  CHECK_THAT(cache.fill_ratio(), WithinAbs(0.21, 1e-6));
  CHECK_THAT(cache.fill_ratio_in_range(20, 39), WithinAbs(1.0, 1e-6));
  CHECK(cache.fill_state_in_range(20, 39) == CacheFillState::kFull);
  CHECK(cache.fill_state_in_range(1, 10) == CacheFillState::kEmpty);

  // Mark loading state
  cache.mark_loading(50);
  CHECK(cache.status_at(50) == FrameCacheStatus::kLoading);
  CHECK(!cache.is_cached(50));  // loading is not yet cached

  // Unmarking frames
  cache.mark_uncached(15);
  CHECK(!cache.is_cached(15));
  cache.mark_range_uncached(25, 30);
  CHECK(cache.cached_frames_count() == 14);

  // Full sequence cached
  cache.mark_range_cached(1, 100);
  CHECK(cache.fill_state() == CacheFillState::kFull);
  CHECK_THAT(cache.fill_ratio(), WithinAbs(1.0, 1e-6));

  // Fill summary string
  const std::string summary = cache.fill_summary();
  CHECK(summary.find("100/100") != std::string::npos);
  CHECK(summary.find("100.0%") != std::string::npos);

  // Clear
  cache.clear();
  CHECK(cache.cached_frames_count() == 0);
  CHECK(cache.fill_state() == CacheFillState::kEmpty);
}

TEST_CASE("playback: cache bar generates virtualised draw segments for timeline", "[playback]") {
  CacheBar cache(1, 100);
  cache.mark_range_cached(10, 20);
  cache.mark_loading(21);
  cache.mark_range_cached(22, 30);

  const auto segments = cache.segments();
  // Expect segments: [1, 9] uncached, [10, 20] cached, [21, 21] loading, [22, 30] cached, [31, 100]
  // uncached
  REQUIRE(segments.size() == 5);
  CHECK(segments[0].first == 1);
  CHECK(segments[0].last == 9);
  CHECK(segments[0].status == FrameCacheStatus::kUncached);
  CHECK(segments[0].color_hex == std::string(Theme::kSurfaceAlt));

  CHECK(segments[1].first == 10);
  CHECK(segments[1].last == 20);
  CHECK(segments[1].status == FrameCacheStatus::kCached);
  CHECK(segments[1].color_hex == std::string(Theme::kStateTracked));

  CHECK(segments[2].first == 21);
  CHECK(segments[2].last == 21);
  CHECK(segments[2].status == FrameCacheStatus::kLoading);
  CHECK(segments[2].color_hex == std::string(Theme::kStateWarning));

  CHECK(segments[3].first == 22);
  CHECK(segments[3].last == 30);
  CHECK(segments[3].status == FrameCacheStatus::kCached);

  // Virtualised timeline draw rects
  // view: first visible frame = 10.0, 5.0 pixels per frame, width = 100.0 (covers frames 10..30)
  const auto rects = cache.draw_rects(10.0, 5.0, 100.0);
  REQUIRE(!rects.empty());
  // First rect should start at x = 0.0 (frame 10)
  CHECK_THAT(rects[0].x, WithinAbs(0.0, 1e-4));
  CHECK(rects[0].status == FrameCacheStatus::kCached);

  // Total width of rendered rects should not exceed view_width
  for (const auto& r : rects) {
    CHECK(r.x >= 0.0);
    CHECK(r.x + r.width <= 100.0 + 1e-4);
  }
}

TEST_CASE("playback: LRU eviction limits cache size and updates fill state", "[playback]") {
  // Bounded cache holding at most 5 frames
  CacheBar cache(1, 20, 5);
  CHECK(cache.capacity() == 5);

  for (int f = 1; f <= 5; ++f) {
    cache.mark_cached(f);
  }
  CHECK(cache.cached_frames_count() == 5);
  CHECK(cache.eviction_count() == 0);

  // Adding 6th frame evicts oldest (frame 1)
  cache.mark_cached(6);
  CHECK(cache.cached_frames_count() == 5);
  CHECK(cache.eviction_count() == 1);
  CHECK(!cache.is_cached(1));
  CHECK(cache.is_cached(6));

  // Touching frame 2 puts it at MRU; then adding frame 7 evicts frame 3 (not 2)
  cache.mark_cached(2);  // touch
  cache.mark_cached(7);
  CHECK(cache.eviction_count() == 2);
  CHECK(cache.is_cached(2));
  CHECK(!cache.is_cached(3));
}

TEST_CASE("playback: degrades by dropping uncached frames during real-time playback",
          "[playback]") {
  PlaybackController ctrl(0, 100, 24.0);
  CacheBar cache(0, 100);

  // Cache only even frames
  for (int f = 0; f <= 10; f += 2) {
    cache.mark_cached(f);
  }

  ctrl.set_range(0, 10);
  ctrl.set_current_frame(0);
  ctrl.set_drop_uncached_frames(true);
  ctrl.play();

  // Tick 1 frame at 24fps: moves from 0 to 1 (frame 1 is uncached)
  const double dt_1 = ctrl.frame_duration();
  ctrl.tick(dt_1, cache);

  CHECK(ctrl.current_frame() == 1);
  CHECK(ctrl.metrics().dropped_frames == 1);

  // Tick another frame: moves from 1 to 2 (frame 2 is cached)
  ctrl.tick(dt_1, cache);
  CHECK(ctrl.current_frame() == 2);
  CHECK(ctrl.metrics().displayed_frames == 1);
  CHECK(ctrl.metrics().dropped_frames == 1);
}
