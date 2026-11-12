// Track health display tests (chunk S09 09H).
//
// Requirements:
// 1. Consistent colour semantics across panels (viewer, list, timeline).
// 2. Colour-blind-safe check in tests.

#include "tracking/track_health.hpp"

#include <array>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <string>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "theme/tokens.hpp"
#include "viewer/overlay.hpp"

using namespace LibreCam;
using Catch::Matchers::WithinAbs;
using librecam::FrameRange;
using librecam::HealthState;
using librecam::HealthThresholds;
using librecam::Project;
using librecam::Tracker;
using librecam::Vec2;

namespace {

Tracker make_test_tracker(int id, const std::string& name, int first, int last) {
  Tracker t;
  t.id = id;
  t.name = name;
  t.set_start(first, Vec2(100.0, 100.0));
  t.set_end(last, Vec2(200.0, 100.0));
  for (int f = first + 1; f < last; ++f) {
    t.set_tracked(f, Vec2(100.0 + f, 100.0));
  }
  return t;
}

}  // namespace

// ---------------------------------------------------------------------------
// Requirement 2: Colour-blind-safe check in tests
// ---------------------------------------------------------------------------

TEST_CASE("track_health: state palette matches theme tokens and design language",
          "[track_health][color_blind]") {
  // Theme state tokens are the single source of truth:
  // kStateIdle    = #7D8188 (Mid grey, neutral)
  // kStateTracked = #009E73 (Okabe-Ito BluishGreen)
  // kStateWarning = #C2A35A (Warm amber)
  // kStateError   = #D55E00 (Okabe-Ito Vermillion)
  CHECK(std::string(health_color_hex(HealthState::kIdle)) == Theme::kStateIdle);
  CHECK(std::string(health_color_hex(HealthState::kTracked)) == Theme::kStateTracked);
  CHECK(std::string(health_color_hex(HealthState::kWarning)) == Theme::kStateWarning);
  CHECK(std::string(health_color_hex(HealthState::kFailed)) == Theme::kStateError);

  // Overlay token string mappings
  CHECK(std::string(health_token_name(HealthState::kIdle)) == "idle");
  CHECK(std::string(health_token_name(HealthState::kTracked)) == "tracked");
  CHECK(std::string(health_token_name(HealthState::kWarning)) == "warning");
  CHECK(std::string(health_token_name(HealthState::kFailed)) == "error");

  // Round-trip token to health state
  CHECK(health_state_from_token("idle") == HealthState::kIdle);
  CHECK(health_state_from_token("tracked") == HealthState::kTracked);
  CHECK(health_state_from_token("warning") == HealthState::kWarning);
  CHECK(health_state_from_token("error") == HealthState::kFailed);
  CHECK(health_state_from_token("failed") == HealthState::kFailed);

  // Enum conversions
  CHECK(to_tracker_state(HealthState::kIdle) == TrackerState::Idle);
  CHECK(to_tracker_state(HealthState::kTracked) == TrackerState::Tracked);
  CHECK(to_tracker_state(HealthState::kWarning) == TrackerState::Warning);
  CHECK(to_tracker_state(HealthState::kFailed) == TrackerState::Failed);

  CHECK(to_health_state(TrackerState::Idle) == HealthState::kIdle);
  CHECK(to_health_state(TrackerState::Tracked) == HealthState::kTracked);
  CHECK(to_health_state(TrackerState::Warning) == HealthState::kWarning);
  CHECK(to_health_state(TrackerState::Failed) == HealthState::kFailed);
}

TEST_CASE("track_health: colour-blind safety verified under CVD simulations",
          "[track_health][color_blind]") {
  const std::array<const char*, 4> states = {
      Theme::kStateIdle,
      Theme::kStateTracked,
      Theme::kStateWarning,
      Theme::kStateError,
  };

  const std::array<CvdType, 3> cvd_types = {
      CvdType::kProtanopia,
      CvdType::kDeuteranopia,
      CvdType::kTritanopia,
  };

  // Every pair of states must remain distinguishable under protanopia, deuteranopia, and tritanopia
  for (const CvdType cvd : cvd_types) {
    for (std::size_t i = 0; i < 4; ++i) {
      for (std::size_t j = i + 1; j < 4; ++j) {
        const double dist = color_distance(simulate_cvd(parse_hex_color(states[i]), cvd),
                                           simulate_cvd(parse_hex_color(states[j]), cvd));
        INFO("Comparing " << states[i] << " and " << states[j] << " under CVD type "
                          << static_cast<int>(cvd) << ": dist = " << dist);
        // Minimum discrimination threshold: distance in normalized RGB >= 0.05
        CHECK(dist >= 0.05);
      }
    }
  }

  // Under monochrome (relative luminance / greyscale printing),
  // Tracked (#009E73) and Warning (#C2A35A) remain distinctly readable
  const RgbColor tracked = parse_hex_color(Theme::kStateTracked);
  const RgbColor warning = parse_hex_color(Theme::kStateWarning);
  const RgbColor idle = parse_hex_color(Theme::kStateIdle);
  const RgbColor error = parse_hex_color(Theme::kStateError);

  const double warn_error_mono = color_distance(simulate_cvd(warning, CvdType::kMonochrome),
                                                simulate_cvd(error, CvdType::kMonochrome));
  CHECK(warn_error_mono >= 0.10);
  const double tracked_idle_mono = color_distance(simulate_cvd(tracked, CvdType::kMonochrome),
                                                  simulate_cvd(idle, CvdType::kMonochrome));
  CHECK(tracked_idle_mono >= 0.05);

  const double protan_dist = color_distance(simulate_cvd(tracked, CvdType::kProtanopia),
                                            simulate_cvd(error, CvdType::kProtanopia));
  const double deutan_dist = color_distance(simulate_cvd(tracked, CvdType::kDeuteranopia),
                                            simulate_cvd(error, CvdType::kDeuteranopia));
  const double tritan_dist = color_distance(simulate_cvd(tracked, CvdType::kTritanopia),
                                            simulate_cvd(error, CvdType::kTritanopia));

  CHECK(protan_dist > 0.40);
  CHECK(deutan_dist > 0.40);
  CHECK(tritan_dist > 0.80);

  // Negative validation: pure red (#FF0000) vs pure green (#00FF00) fails CVD safety
  // (would confuse red-green colour-blind observers)
  CHECK_FALSE(check_color_blind_safety("#FF0000", "#00FF00", CvdType::kDeuteranopia, 0.50));

  // WCAG contrast check: all state colours must have >= 3:1 contrast on surface backgrounds
  for (const char* col : states) {
    CHECK(wcagContrast(col, Theme::kBackground) >= 3.0);
    CHECK(wcagContrast(col, Theme::kSurface) >= 3.0);
    CHECK(wcagContrast(col, Theme::kSurfaceAlt) >= 3.0);
  }
}

// ---------------------------------------------------------------------------
// Requirement 1: Consistent colour semantics across panels
// ---------------------------------------------------------------------------

TEST_CASE("track_health: consistent colour semantics across viewer, list, and timeline",
          "[track_health][consistency]") {
  // Create a tracker spanning frames 10..40 with varied quality scores:
  // Frame 10: anchor start (unscored -> tracked)
  // Frame 11..15: high quality 0.95 -> kTracked (BluishGreen #009E73)
  // Frame 16..20: marginal quality 0.65 -> kWarning (Amber #C2A35A)
  // Frame 21..25: poor quality 0.25 -> kFailed (Vermillion #D55E00)
  // Frame 26..30: disabled frames -> kIdle (Grey #7D8188)
  Tracker t = make_test_tracker(1, "feature_pt", 10, 40);
  for (int f = 11; f <= 15; ++f) t.quality[f] = 0.95;
  for (int f = 16; f <= 20; ++f) t.quality[f] = 0.65;
  for (int f = 21; f <= 25; ++f) t.quality[f] = 0.25;
  t.disable(FrameRange{.first = 26, .last = 30});

  // Verify health evaluation directly
  CHECK(evaluate_frame_health(t, 12) == HealthState::kTracked);
  CHECK(evaluate_frame_health(t, 18) == HealthState::kWarning);
  CHECK(evaluate_frame_health(t, 22) == HealthState::kFailed);
  CHECK(evaluate_frame_health(t, 28) == HealthState::kIdle);
  CHECK(evaluate_frame_health(t, 5) == HealthState::kIdle);  // Outside lifespan

  // 1. Viewer marks check
  const auto marks_good = build_health_tracker_marks({t}, 12);
  REQUIRE(marks_good.size() == 1);
  CHECK(marks_good.front().state == "tracked");

  const auto marks_warn = build_health_tracker_marks({t}, 18);
  REQUIRE(marks_warn.size() == 1);
  CHECK(marks_warn.front().state == "warning");

  const auto marks_err = build_health_tracker_marks({t}, 22);
  REQUIRE(marks_err.size() == 1);
  CHECK(marks_err.front().state == "error");

  const auto marks_idle = build_health_tracker_marks({t}, 28);
  REQUIRE(marks_idle.size() == 1);
  CHECK(marks_idle.front().state == "idle");

  auto overlay = create_track_health_overlay({t}, 12);
  REQUIRE(overlay != nullptr);
  CHECK(overlay->id() == "trackers");

  // 2. List / tracker health evaluation check (consistent colour semantics)
  const auto row_good = get_frame_health(t, 12);
  CHECK(row_good.state == HealthState::kTracked);
  CHECK(std::string(row_good.color_hex) == Theme::kStateTracked);

  const auto row_warn = get_frame_health(t, 18);
  CHECK(row_warn.state == HealthState::kWarning);
  CHECK(std::string(row_warn.color_hex) == Theme::kStateWarning);

  const auto row_err = get_frame_health(t, 22);
  CHECK(row_err.state == HealthState::kFailed);
  CHECK(std::string(row_err.color_hex) == Theme::kStateError);

  const auto row_idle = get_frame_health(t, 28);
  CHECK(row_idle.state == HealthState::kIdle);
  CHECK(std::string(row_idle.color_hex) == Theme::kStateIdle);

  // 3. Timeline intervals check (consistent colour semantics)
  const auto intervals = compute_timeline_health_intervals(t, 10, 30);
  REQUIRE(!intervals.empty());

  bool found_good = false;
  bool found_warn = false;
  bool found_err = false;
  bool found_disabled = false;

  for (const auto& iv : intervals) {
    if (iv.first <= 12 && iv.last >= 12) {
      CHECK(iv.state == HealthState::kTracked);
      CHECK(std::string(iv.color_hex) == Theme::kStateTracked);
      found_good = true;
    }
    if (iv.first <= 18 && iv.last >= 18) {
      CHECK(iv.state == HealthState::kWarning);
      CHECK(std::string(iv.color_hex) == Theme::kStateWarning);
      found_warn = true;
    }
    if (iv.first <= 22 && iv.last >= 22) {
      CHECK(iv.state == HealthState::kFailed);
      CHECK(std::string(iv.color_hex) == Theme::kStateError);
      found_err = true;
    }
    if (iv.first <= 28 && iv.last >= 28) {
      CHECK(iv.state == HealthState::kIdle);
      CHECK(std::string(iv.color_hex) == Theme::kStateIdle);
      found_disabled = true;
    }
  }

  CHECK(found_good);
  CHECK(found_warn);
  CHECK(found_err);
  CHECK(found_disabled);
}

// ---------------------------------------------------------------------------
// Per-tracker summary and helper tests
// ---------------------------------------------------------------------------

TEST_CASE("track_health: evaluate_tracker_health aggregates correctly", "[track_health][summary]") {
  Tracker t = make_test_tracker(42, "landmark", 0, 10);
  t.quality[0] = 0.9;
  t.quality[1] = 0.85;
  t.quality[2] = 0.95;
  t.quality[3] = 0.70;  // warning
  t.quality[4] = 0.60;  // warning

  const TrackerHealthSummary summary = evaluate_tracker_health(t);
  CHECK(summary.tracker_id == 42);
  CHECK(summary.name == "landmark");
  CHECK(summary.scored_frames == 5);
  CHECK_THAT(summary.min_quality, WithinAbs(0.60, 1e-4));
  CHECK_THAT(summary.max_quality, WithinAbs(0.95, 1e-4));
  CHECK(summary.good_frames == 3);
  CHECK(summary.warning_frames == 2);
  CHECK(summary.failed_frames == 0);
  CHECK(summary.overall_state == HealthState::kWarning);
  CHECK(std::string(summary.color_hex) == Theme::kStateWarning);
  CHECK(std::string(summary.token) == "warning");
}

TEST_CASE("track_health: timeline intervals partition continuous runs",
          "[track_health][timeline]") {
  Tracker t = make_test_tracker(5, "runner", 10, 30);
  for (int f = 10; f <= 15; ++f) t.quality[f] = 0.9;
  for (int f = 16; f <= 20; ++f) t.quality[f] = 0.4;  // failed
  for (int f = 21; f <= 30; ++f) t.quality[f] = 0.9;

  const auto intervals = compute_timeline_health_intervals(t, 10, 30);
  REQUIRE(intervals.size() == 3);

  CHECK(intervals[0].first == 10);
  CHECK(intervals[0].last == 15);
  CHECK(intervals[0].state == HealthState::kTracked);
  CHECK(std::string(intervals[0].color_hex) == Theme::kStateTracked);

  CHECK(intervals[1].first == 16);
  CHECK(intervals[1].last == 20);
  CHECK(intervals[1].state == HealthState::kFailed);
  CHECK(std::string(intervals[1].color_hex) == Theme::kStateError);

  CHECK(intervals[2].first == 21);
  CHECK(intervals[2].last == 30);
  CHECK(intervals[2].state == HealthState::kTracked);
  CHECK(std::string(intervals[2].color_hex) == Theme::kStateTracked);
}

TEST_CASE("track_health: viewer marks overlay generation with quality colouring",
          "[track_health][viewer]") {
  Tracker t = make_test_tracker(101, "track_101", 0, 10);
  t.quality[5] = 0.3;  // Error at frame 5
  t.quality[6] = 0.9;  // Good at frame 6

  auto marks5 = build_health_tracker_marks({t}, 5);
  REQUIRE(marks5.size() == 1);
  CHECK(marks5[0].state == "error");

  auto marks6 = build_health_tracker_marks({t}, 6);
  REQUIRE(marks6.size() == 1);
  CHECK(marks6[0].state == "tracked");

  auto overlay = create_track_health_overlay({t}, 5);
  REQUIRE(overlay != nullptr);
  CHECK(overlay->id() == "trackers");
}
