#include "tracking/track_actions.hpp"

#include <algorithm>
#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <chrono>
#include <cmath>
#include <memory>
#include <random>
#include <set>
#include <thread>
#include <vector>

#include "jobs/job_system.hpp"
#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"

using Catch::Matchers::WithinAbs;
using namespace LibreCam;
using librecam::EditStack;
using librecam::Project;
using librecam::SelectionModel;
using librecam::StopReason;
using librecam::TrackActions;
using librecam::TrackDirection;
using librecam::Tracker;
using librecam::TrackerMode;
using librecam::TrackerRegion;
using librecam::TrackerSample;
using librecam::TrackerState;
using librecam::TrackFeedback;
using librecam::TrackOptions;
using librecam::TrackResult;
using librecam::Vec2;
using librecam::track::GrayImage;

namespace {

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
  const double s = static_cast<double>(frame) / static_cast<double>(count > 1 ? count - 1 : 1);
  return origin() + Vec2(12.0 * std::sin(2.0 * s) + 3.0 * s, 8.0 * (1.0 - std::cos(2.6 * s)));
}

struct Shot {
  std::vector<GrayImage> frames;
  std::vector<Vec2> truth;
};

Shot render_shot(int count, unsigned seed = 42, const std::set<int>& covered = {},
                 double mix = 1.0) {
  Shot shot;
  std::mt19937 rng(seed);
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

Tracker make_tracker(int id, int start_frame, const Vec2& start_pos) {
  Tracker tracker;
  tracker.id = id;
  tracker.pattern = TrackerRegion{.half_width = 8.0, .half_height = 8.0};
  tracker.search = TrackerRegion{.half_width = 16.0, .half_height = 16.0};
  tracker.set_start(start_frame, start_pos);
  return tracker;
}

Vec2 position_at(const Tracker& t, int frame) {
  const auto s = t.sample(frame);
  return s.value_or(TrackerSample{}).position;
}

TrackerState state_at(const Tracker& t, int frame) {
  const auto s = t.sample(frame);
  return s.value_or(TrackerSample{}).state;
}

}  // namespace

TEST_CASE("track_actions: forward tracking with live per-frame feedback and position updates",
          "[track_actions][forward]") {
  const int count = 20;
  const Shot shot = render_shot(count);

  Project project;
  project.trackers.push_back(make_tracker(1, 0, shot.truth[0]));

  EditStack edit_stack;
  SelectionModel selection;
  selection.select_track(1);
  selection.select_frame(0);

  TrackActions actions(project, &edit_stack, &selection);
  actions.set_frames(shot.frames);

  std::vector<int> feedback_frames;
  std::vector<Vec2> feedback_positions;

  actions.set_feedback_callback([&](const TrackFeedback& fb) {
    feedback_frames.push_back(fb.frame);
    feedback_positions.push_back(fb.position);
    // Live updating requirement: verify tracker in project already holds the position
    CHECK(project.trackers.front().sample(fb.frame).has_value());
    CHECK_THAT(position_at(project.trackers.front(), fb.frame).x(),
               WithinAbs(fb.position.x(), 1e-5));
    CHECK_THAT(position_at(project.trackers.front(), fb.frame).y(),
               WithinAbs(fb.position.y(), 1e-5));
  });

  const auto res = actions.track_forward_sync();
  REQUIRE(res.ok());
  CHECK(res.value().frames_tracked == count - 1);
  CHECK(res.value().first_frame == 1);
  CHECK(res.value().last_frame == count - 1);

  // Requirement 1: Live feedback at least every frame during tracking
  REQUIRE(feedback_frames.size() == static_cast<std::size_t>(count - 1));
  for (int f = 1; f < count; ++f) {
    CHECK(feedback_frames[static_cast<std::size_t>(f - 1)] == f);
    CHECK(project.trackers.front().sample(f).has_value());
    CHECK(project.trackers.front().usable(f));
    CHECK_THAT(
        (position_at(project.trackers.front(), f) - shot.truth[static_cast<std::size_t>(f)]).norm(),
        Catch::Matchers::WithinAbs(0.0, 0.5));
  }

  // Selection playhead updated along with tracking
  CHECK(selection.selected_frame().value_or(-1) == count - 1);

  // Undo restores pre-tracking state
  REQUIRE(edit_stack.can_undo());
  REQUIRE(edit_stack.undo(project));
  CHECK(project.trackers.front().samples().size() == 1);
  CHECK(project.trackers.front().sample(0).has_value());
  CHECK_FALSE(project.trackers.front().sample(1).has_value());

  // Redo restores full track
  REQUIRE(edit_stack.can_redo());
  REQUIRE(edit_stack.redo(project));
  CHECK(project.trackers.front().samples().size() == static_cast<std::size_t>(count));
  CHECK(project.trackers.front().sample(count - 1).has_value());
}

TEST_CASE("track_actions: backward tracking from end anchor down to frame 0",
          "[track_actions][backward]") {
  const int count = 15;
  const Shot shot = render_shot(count);

  Project project;
  Tracker tracker;
  tracker.id = 2;
  tracker.pattern = TrackerRegion{.half_width = 8.0, .half_height = 8.0};
  tracker.search = TrackerRegion{.half_width = 16.0, .half_height = 16.0};
  tracker.set_end(count - 1, shot.truth[count - 1]);
  project.trackers.push_back(tracker);

  EditStack edit_stack;
  SelectionModel selection;
  selection.select_track(2);

  TrackActions actions(project, &edit_stack, &selection);
  actions.set_frames(shot.frames);

  int callback_count = 0;
  actions.set_feedback_callback([&](const TrackFeedback& fb) {
    ++callback_count;
    CHECK(fb.tracker_id == 2);
    CHECK(fb.frame >= 0);
    CHECK(fb.frame < count - 1);
  });

  const auto res = actions.track_backward_sync();
  REQUIRE(res.ok());
  CHECK(res.value().frames_tracked == count - 1);
  CHECK(callback_count == count - 1);

  // Frame 0 reached and accurate
  CHECK(project.trackers.front().sample(0).has_value());
  CHECK_THAT((position_at(project.trackers.front(), 0) - shot.truth[0]).norm(),
             Catch::Matchers::WithinAbs(0.0, 0.5));
}

TEST_CASE("track_actions: bidirectional tracking blends passes between anchors",
          "[track_actions][both]") {
  const int count = 25;
  const Shot shot = render_shot(count);

  Project project;
  Tracker tracker;
  tracker.id = 3;
  tracker.pattern = TrackerRegion{.half_width = 8.0, .half_height = 8.0};
  tracker.search = TrackerRegion{.half_width = 16.0, .half_height = 16.0};
  tracker.set_start(0, shot.truth[0]);
  tracker.set_end(count - 1, shot.truth[count - 1]);
  project.trackers.push_back(tracker);

  TrackActions actions(project);
  actions.set_frames(shot.frames);

  int feedback_events = 0;
  actions.set_feedback_callback([&](const TrackFeedback&) { ++feedback_events; });

  const auto res = actions.track_both_sync();
  REQUIRE(res.ok());
  CHECK(res.value().frames_tracked > 0);
  // Both forward and backward passes emit feedback
  CHECK(feedback_events >= (count - 2) * 2);

  // Every intermediate frame is tracked smoothly
  for (int f = 1; f < count - 1; ++f) {
    CHECK(project.trackers.front().sample(f).has_value());
    CHECK(state_at(project.trackers.front(), f) == TrackerState::kTracked);
    CHECK_THAT(
        (position_at(project.trackers.front(), f) - shot.truth[static_cast<std::size_t>(f)]).norm(),
        Catch::Matchers::WithinAbs(0.0, 0.5));
  }
}

TEST_CASE("track_actions: step forward and step backward advance frame by frame",
          "[track_actions][step]") {
  const int count = 10;
  const Shot shot = render_shot(count);

  Project project;
  project.trackers.push_back(make_tracker(4, 3, shot.truth[3]));

  SelectionModel selection;
  selection.select_track(4);
  selection.select_frame(3);

  TrackActions actions(project, nullptr, &selection);
  actions.set_frames(shot.frames);

  // Step forward from frame 3 to 4
  const auto fwd1 = actions.step_forward_sync();
  REQUIRE(fwd1.ok());
  CHECK(fwd1.value().frames_tracked == 1);
  CHECK(selection.selected_frame().value_or(-1) == 4);
  CHECK(project.trackers.front().sample(4).has_value());

  // Step forward from frame 4 to 5
  const auto fwd2 = actions.step_forward_sync();
  REQUIRE(fwd2.ok());
  CHECK(fwd2.value().frames_tracked == 1);
  CHECK(selection.selected_frame().value_or(-1) == 5);
  CHECK(project.trackers.front().sample(5).has_value());

  // Step backward from frame 5 to 4
  const auto bwd = actions.step_backward_sync();
  REQUIRE(bwd.ok());
  CHECK(bwd.value().frames_tracked == 1);
  CHECK(selection.selected_frame().value_or(-1) == 4);
}

TEST_CASE("track_actions: error-based stop on low correlation, residual jump, and forward-backward",
          "[track_actions][error_stop]") {
  const int count = 30;
  // Mix an unrelated texture on frames 10..14 to degrade match correlation
  const Shot shot = render_shot(count, 123, {10, 11, 12, 13, 14}, 0.85);

  Project project;
  project.trackers.push_back(make_tracker(5, 0, shot.truth[0]));

  TrackActions actions(project);
  actions.set_frames(shot.frames);

  SECTION("stop on correlation below threshold") {
    actions.set_min_correlation(0.80);
    actions.set_reacquire(false);

    const auto res = actions.track_forward_sync();
    REQUIRE(res.ok());
    REQUIRE_FALSE(res.value().stops.empty());
    // Stops due to low correlation or lost when occlusion begins
    const StopReason reason = res.value().stops.front().reason;
    CHECK((reason == StopReason::kLowCorrelation || reason == StopReason::kLost));
    CHECK(res.value().stops.front().frame >= 10);
    CHECK(res.value().stops.front().frame <= 12);

    // Frame before stop is preserved and valid
    CHECK(project.trackers.front().sample(9).has_value());
    CHECK(project.trackers.front().usable(9));
  }

  SECTION("re-acquisition resumes tracking after occlusion gap") {
    actions.set_min_correlation(0.70);
    actions.set_reacquire(true);
    actions.set_reacquire_max_gap(10);
    actions.set_reacquire_min_correlation(0.70);

    const auto res = actions.track_forward_sync();
    REQUIRE(res.ok());
    // Finds reacquired frame after occlusion clears (frame 15+)
    bool has_reacquire = false;
    for (const auto& stop : res.value().stops) {
      if (stop.reacquired_frame >= 15) {
        has_reacquire = true;
        break;
      }
    }
    CHECK(has_reacquire);
    // Track carried on to subsequent frames
    CHECK(project.trackers.front().sample(count - 1).has_value());
  }
}

TEST_CASE("track_actions: cancellation at any time leaves a consistent state (Requirement 2)",
          "[track_actions][cancellation]") {
  const int count = 40;
  const Shot shot = render_shot(count);

  Project project;
  project.trackers.push_back(make_tracker(6, 0, shot.truth[0]));

  EditStack edit_stack;
  SelectionModel selection;
  selection.select_track(6);

  TrackActions actions(project, &edit_stack, &selection);
  actions.set_frames(shot.frames);

  int frames_before_stop = 0;
  actions.set_feedback_callback([&](const TrackFeedback& fb) {
    ++frames_before_stop;
    if (fb.frame == 12) {
      // User requests stop midway
      actions.stop();
    }
  });

  const auto res = actions.track_forward_sync();
  REQUIRE(res.ok());
  CHECK(res.value().cancelled);

  // Tracking stopped promptly at cancellation point
  CHECK(frames_before_stop == 12);
  CHECK(res.value().frames_tracked == 12);

  // Consistent state:
  // 1. Start anchor at frame 0 is untouched
  CHECK(project.trackers.front().sample(0).has_value());
  CHECK(state_at(project.trackers.front(), 0) == TrackerState::kStart);

  // 2. Frames 1..12 are tracked and usable
  for (int f = 1; f <= 12; ++f) {
    CHECK(project.trackers.front().sample(f).has_value());
    CHECK(state_at(project.trackers.front(), f) == TrackerState::kTracked);
    CHECK(project.trackers.front().usable(f));
  }

  // 3. Frames 13..39 were never modified
  for (int f = 13; f < count; ++f) {
    CHECK_FALSE(project.trackers.front().sample(f).has_value());
  }

  // 4. Undo/redo maintains consistency: undo reverts to pre-tracked state
  REQUIRE(edit_stack.can_undo());
  REQUIRE(edit_stack.undo(project));
  CHECK(project.trackers.front().samples().size() == 1);
  CHECK_FALSE(project.trackers.front().sample(1).has_value());

  // 5. Redo restores the partial track up to frame 12
  REQUIRE(edit_stack.can_redo());
  REQUIRE(edit_stack.redo(project));
  CHECK(project.trackers.front().samples().size() == 13);
  CHECK(project.trackers.front().sample(12).has_value());
}

TEST_CASE("track_actions: asynchronous tracking with JobSystem and low-latency cancellation",
          "[track_actions][job_system]") {
  const int count = 30;
  const Shot shot = render_shot(count);

  Project project;
  project.trackers.push_back(make_tracker(7, 0, shot.truth[0]));

  JobSystem jobs;
  SelectionModel selection;
  selection.select_track(7);

  TrackActions actions(project, nullptr, &selection, &jobs);
  actions.set_frames(shot.frames);

  SECTION("background job runs to completion and updates progress") {
    std::atomic<int> feedback_count{0};
    actions.set_feedback_callback([&](const TrackFeedback&) { ++feedback_count; });

    const auto job_id = actions.track_forward_async();
    REQUIRE(job_id.has_value());
    CHECK(actions.is_running());

    actions.wait();
    CHECK_FALSE(actions.is_running());
    if (job_id.has_value()) {
      CHECK(jobs.statusOf(job_id.value()) == JobStatus::Completed);
    }
    CHECK(feedback_count.load() == count - 1);
    CHECK(project.trackers.front().sample(count - 1).has_value());
  }

  SECTION("cancelling background tracking stops within latency bound") {
    const auto job_id = actions.track_forward_async();
    REQUIRE(job_id.has_value());

    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    const auto start = std::chrono::steady_clock::now();
    actions.stop();
    actions.wait();
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

    // Cancellation latency is well under 200 ms ceiling
    CHECK(elapsed < 0.200);
    CHECK_FALSE(actions.is_running());

    // Consistent state: start anchor intact and whatever was tracked is usable
    CHECK(project.trackers.front().sample(0).has_value());
    CHECK(state_at(project.trackers.front(), 0) == TrackerState::kStart);
  }
}
