#include "timeline/key_edit.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <random>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "tracking/track_actions.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

double texture(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.31 * x + 0.5) * std::cos(0.23 * y) +
         0.14 * std::sin(0.17 * x - 0.41 * y + 1.3) + 0.10 * std::cos(0.45 * x + 0.29 * y) +
         0.06 * std::sin(0.61 * y - 0.2);
}

Vec2 origin() {
  return {44.0, 40.0};
}

Vec2 path(int frame, int count) {
  const double s = static_cast<double>(frame) / static_cast<double>(count > 1 ? count - 1 : 1);
  return origin() + Vec2(12.0 * std::sin(2.0 * s) + 3.0 * s, 8.0 * (1.0 - std::cos(2.6 * s)));
}

struct Shot {
  std::vector<track::GrayImage> frames;
  std::vector<Vec2> truth;
};

Shot render_shot(int count, unsigned seed = 42) {
  Shot shot;
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, 1.0);
  for (int f = 0; f < count; ++f) {
    const Vec2 position = path(f, count);
    track::GrayImage image(104, 88);
    for (int y = 0; y < image.height; ++y) {
      for (int x = 0; x < image.width; ++x) {
        const Vec2 source = origin() + Vec2(x, y) - position;
        image.at(x, y) = static_cast<float>(texture(source.x(), source.y()) + 0.002 * noise(rng));
      }
    }
    shot.frames.push_back(std::move(image));
    shot.truth.push_back(position);
  }
  return shot;
}

Tracker make_test_tracker(int id, int first, int last, const Shot* shot = nullptr) {
  Tracker t;
  t.id = id;
  t.name = "track_" + std::to_string(id);
  t.pattern = TrackerRegion{.half_width = 6.0, .half_height = 6.0};
  t.search = TrackerRegion{.half_width = 12.0, .half_height = 12.0};
  const Vec2 p_start =
      shot != nullptr ? shot->truth.at(static_cast<std::size_t>(first)) : Vec2(100.0, 100.0);
  const Vec2 p_end =
      shot != nullptr ? shot->truth.at(static_cast<std::size_t>(last)) : Vec2(200.0, 100.0);
  t.set_start(first, p_start);
  t.set_end(last, p_end);
  return t;
}

TrackerState state_at(const Tracker& t, int frame) {
  return t.sample(frame).value_or(TrackerSample{}).state;
}

Vec2 position_at(const Tracker& t, int frame) {
  return t.sample(frame).value_or(TrackerSample{}).position;
}

}  // namespace

TEST_CASE("key_edit: insert_key adds a user key and invalidates around it", "[key_edit]") {
  Project project;
  EditStack edit_stack;
  SelectionModel selection;

  Tracker t = make_test_tracker(1, 0, 50);
  for (int f = 1; f < 50; ++f) {
    t.set_tracked(f, Vec2(100.0 + f, 100.0));
  }
  project.trackers.push_back(t);

  KeyEdit editor(project, edit_stack, selection);

  // Insert key at frame 25 without retracking
  const auto res = editor.insert_key(1, 25, Vec2(125.0, 105.0), /*retrack=*/false);
  REQUIRE(res.ok());
  CHECK(res.value().keys_affected == 1);
  CHECK(res.value().trackers_affected == 1);
  CHECK(res.value().frames_retracked == 0);

  const Tracker& current = project.trackers.front();
  CHECK(current.sample(25).has_value());
  CHECK(state_at(current, 25) == TrackerState::kUserKey);
  CHECK_THAT(position_at(current, 25).x(), WithinAbs(125.0, 1e-4));
  CHECK_THAT(position_at(current, 25).y(), WithinAbs(105.0, 1e-4));

  // Frame 25 invalidated around it: neighbouring frames between anchors become invalid
  CHECK(current.sample(24).has_value());
  CHECK(state_at(current, 24) == TrackerState::kInvalid);

  CHECK(current.sample(26).has_value());
  CHECK(state_at(current, 26) == TrackerState::kInvalid);

  // Selection synced to tracker
  CHECK(selection.selected_track().value_or(-1) == 1);
}

TEST_CASE("key_edit: insert_key with retrack only retracks neighbouring frames", "[key_edit]") {
  const Shot shot = render_shot(70);

  Project project;
  EditStack edit_stack;
  SelectionModel selection;

  // Tracker with anchors at 0, 20, 60
  Tracker t = make_test_tracker(1, 0, 60, &shot);
  t.set_key(20, shot.truth.at(20));

  // Run initial track across all frames
  track::DriverOptions opts;
  const auto init_report = track::run_tracker(t, shot.frames, opts);
  REQUIRE(init_report.ok());

  // Confirm frames 1..19 and 21..59 are tracked
  CHECK(state_at(t, 10) == TrackerState::kTracked);
  CHECK(state_at(t, 40) == TrackerState::kTracked);
  const Vec2 initial_pos_10 = position_at(t, 10);

  project.trackers.push_back(t);

  KeyEdit editor(project, edit_stack, selection);
  editor.set_frames(shot.frames);

  // Requirement 1: Editing a key retracks ONLY neighbouring frames on request.
  // Insert a key at frame 40 with retracking requested.
  // Neighbouring frames are between anchor 20 and anchor 60.
  // Frames between 0 and 20 are NOT neighbouring and must remain untouched!
  const auto res = editor.insert_key(1, 40, shot.truth.at(40) + Vec2(0.1, -0.1), /*retrack=*/true);
  REQUIRE(res.ok());
  CHECK(res.value().frames_retracked > 0);

  const Tracker& cur = project.trackers.front();
  // Anchor at 20 is intact
  CHECK(state_at(cur, 20) == TrackerState::kUserKey);

  // Key at 40 is placed
  CHECK(state_at(cur, 40) == TrackerState::kUserKey);

  // Anchor at 60 is intact
  CHECK(state_at(cur, 60) == TrackerState::kEnd);

  // Frames in segment (20..40) and (40..60) were retracked and are valid
  CHECK(state_at(cur, 30) == TrackerState::kTracked);
  CHECK(state_at(cur, 50) == TrackerState::kTracked);

  // Distant segment (0..20) was NOT retracked and kept its exact previous position
  CHECK(state_at(cur, 10) == TrackerState::kTracked);
  CHECK_THAT(position_at(cur, 10).x(), WithinAbs(initial_pos_10.x(), 1e-6));
  CHECK_THAT(position_at(cur, 10).y(), WithinAbs(initial_pos_10.y(), 1e-6));
}

TEST_CASE("key_edit: move_key relocates key and optionally retracks", "[key_edit]") {
  const Shot shot = render_shot(60);

  Project project;
  EditStack edit_stack;
  SelectionModel selection;

  Tracker t = make_test_tracker(1, 0, 50, &shot);
  t.set_key(25, shot.truth.at(25));
  REQUIRE(track::run_tracker(t, shot.frames).ok());

  project.trackers.push_back(t);
  KeyEdit editor(project, edit_stack, selection);
  editor.set_frames(shot.frames);

  // Move key from 25 to 30 with retrack
  const Vec2 new_pos = shot.truth.at(30);
  const auto res = editor.move_key(1, 25, 30, new_pos, /*retrack=*/true);
  REQUIRE(res.ok());

  const Tracker& cur = project.trackers.front();
  // Old frame 25 is no longer an anchor
  CHECK(state_at(cur, 25) != TrackerState::kUserKey);

  // New frame 30 is a user key
  CHECK(cur.sample(30).has_value());
  CHECK(state_at(cur, 30) == TrackerState::kUserKey);
  CHECK_THAT(position_at(cur, 30).x(), WithinAbs(new_pos.x(), 1e-4));
  CHECK_THAT(position_at(cur, 30).y(), WithinAbs(new_pos.y(), 1e-4));

  // Neighbouring frames were retracked
  CHECK(state_at(cur, 15) == TrackerState::kTracked);
  CHECK(state_at(cur, 40) == TrackerState::kTracked);
}

TEST_CASE("key_edit: delete_key removes anchor and retracks span between remaining anchors",
          "[key_edit]") {
  const Shot shot = render_shot(60);

  Project project;
  EditStack edit_stack;
  SelectionModel selection;

  // Tracker with anchors at 0, 20, 40, 55
  Tracker t = make_test_tracker(1, 0, 55, &shot);
  t.set_key(20, shot.truth.at(20));
  t.set_key(40, shot.truth.at(40));
  REQUIRE(track::run_tracker(t, shot.frames).ok());
  const Vec2 pos_before_10 = position_at(t, 10);

  project.trackers.push_back(t);
  KeyEdit editor(project, edit_stack, selection);
  editor.set_frames(shot.frames);

  // Delete key at 40 with retracking requested
  // Remaining anchors around 40 are 20 and 55.
  // Neighbouring frames between 20 and 55 must be retracked.
  // Distant frames (0..20) must NOT be retracked.
  const auto res = editor.delete_key(1, 40, /*retrack=*/true);
  REQUIRE(res.ok());

  const Tracker& cur = project.trackers.front();
  // Key at 40 was removed
  CHECK(state_at(cur, 40) != TrackerState::kUserKey);

  // Anchor 20 and 55 remain
  CHECK(state_at(cur, 20) == TrackerState::kUserKey);
  CHECK(state_at(cur, 55) == TrackerState::kEnd);

  // Frames between 20 and 55 were retracked
  CHECK(state_at(cur, 30) == TrackerState::kTracked);
  CHECK(state_at(cur, 48) == TrackerState::kTracked);

  // Distant frames 0..20 were untouched
  CHECK(state_at(cur, 10) == TrackerState::kTracked);
  CHECK_THAT(position_at(cur, 10).x(), WithinAbs(pos_before_10.x(), 1e-6));
  CHECK_THAT(position_at(cur, 10).y(), WithinAbs(pos_before_10.y(), 1e-6));
}

TEST_CASE("key_edit: multi-tracker range edits invalidate, disable and enable", "[key_edit]") {
  Project project;
  EditStack edit_stack;
  SelectionModel selection;

  // Create 3 trackers
  for (int id = 1; id <= 3; ++id) {
    Tracker t = make_test_tracker(id, 0, 60);
    t.set_key(30, Vec2(130.0, 100.0));
    for (int f = 1; f < 60; ++f) {
      if (f != 30) {
        t.set_tracked(f, Vec2(100.0 + f, 100.0));
      }
    }
    project.trackers.push_back(t);
  }

  KeyEdit editor(project, edit_stack, selection);
  const std::vector<int> all_ids = {1, 2, 3};

  // 1. Multi-tracker mark_invalid_range
  const auto inv_res = editor.mark_invalid_range(all_ids, FrameRange{.first = 10, .last = 15});
  REQUIRE(inv_res.ok());
  CHECK(inv_res.value().trackers_affected == 3);
  for (const auto& t : project.trackers) {
    for (int f = 10; f <= 15; ++f) {
      CHECK(t.sample(f).has_value());
      CHECK(state_at(t, f) == TrackerState::kInvalid);
    }
    // Outside frames still tracked
    CHECK(state_at(t, 8) == TrackerState::kTracked);
    CHECK(state_at(t, 18) == TrackerState::kTracked);
  }

  // 2. Multi-tracker disable_range
  const auto dis_res = editor.disable_range(all_ids, FrameRange{.first = 20, .last = 28});
  REQUIRE(dis_res.ok());
  for (const auto& t : project.trackers) {
    CHECK(!t.is_enabled(20));
    CHECK(!t.is_enabled(25));
    CHECK(!t.is_enabled(28));
    CHECK(t.is_enabled(29));
  }

  // 3. Multi-tracker enable_range (carve out 22..24 back into enabled)
  const auto en_res = editor.enable_range(all_ids, FrameRange{.first = 22, .last = 24});
  REQUIRE(en_res.ok());
  for (const auto& t : project.trackers) {
    CHECK(t.is_enabled(23));
    CHECK(!t.is_enabled(21));
    CHECK(!t.is_enabled(26));
  }

  // 4. Multi-tracker force_disable_range and clear_overrides
  const auto fdis_res = editor.force_disable_range(all_ids, FrameRange{.first = 45, .last = 50});
  REQUIRE(fdis_res.ok());
  for (const auto& t : project.trackers) {
    CHECK(t.is_forced_disabled(47));
  }

  const auto clr_res = editor.clear_overrides(all_ids);
  REQUIRE(clr_res.ok());
  for (const auto& t : project.trackers) {
    CHECK(!t.is_forced_disabled(47));
  }
}

TEST_CASE("key_edit: multi-tracker delete_keys_in_range", "[key_edit]") {
  Project project;
  EditStack edit_stack;
  SelectionModel selection;

  for (int id = 1; id <= 3; ++id) {
    Tracker t = make_test_tracker(id, 0, 80);
    t.set_key(20, Vec2(120.0, 100.0));
    t.set_key(35, Vec2(135.0, 100.0));
    t.set_key(50, Vec2(150.0, 100.0));
    project.trackers.push_back(t);
  }

  KeyEdit editor(project, edit_stack, selection);
  const std::vector<int> ids = {1, 2, 3};

  // Delete keys in range [30, 60] across all 3 trackers
  const auto res = editor.delete_keys_in_range(ids, FrameRange{.first = 30, .last = 60});
  REQUIRE(res.ok());
  CHECK(res.value().keys_affected == 6);  // 2 keys per tracker * 3 trackers
  CHECK(res.value().trackers_affected == 3);

  for (const auto& t : project.trackers) {
    CHECK(state_at(t, 20) == TrackerState::kUserKey);
    CHECK(state_at(t, 35) != TrackerState::kUserKey);
    CHECK(state_at(t, 50) != TrackerState::kUserKey);
  }
}

TEST_CASE("key_edit: undo and redo multi-tracker edits in a single step", "[key_edit]") {
  Project project;
  EditStack edit_stack;
  SelectionModel selection;

  for (int id = 1; id <= 2; ++id) {
    Tracker t = make_test_tracker(id, 0, 50);
    t.set_key(25, Vec2(125.0, 100.0));
    project.trackers.push_back(t);
  }

  KeyEdit editor(project, edit_stack, selection);
  const std::vector<int> ids = {1, 2};

  // Disable range on both trackers
  REQUIRE(editor.disable_range(ids, FrameRange{.first = 10, .last = 20}).ok());
  CHECK(!project.trackers[0].is_enabled(15));
  CHECK(!project.trackers[1].is_enabled(15));

  // Undo restores both trackers in one step
  REQUIRE(edit_stack.undo(project));
  CHECK(project.trackers[0].is_enabled(15));
  CHECK(project.trackers[1].is_enabled(15));

  // Redo reapplies to both trackers
  REQUIRE(edit_stack.redo(project));
  CHECK(!project.trackers[0].is_enabled(15));
  CHECK(!project.trackers[1].is_enabled(15));
}
