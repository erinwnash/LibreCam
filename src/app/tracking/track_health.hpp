#pragma once

#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "theme/tokens.hpp"
#include "viewer/overlay.hpp"

namespace librecam {

/// Health/quality rating for a tracker or a single frame of a tracker.
/// Follows the colour-blind-safe four-state design language palette:
///   kIdle     - unmeasured or no active sample (neutral grey)
///   kTracked  - good tracking confidence (Okabe-Ito BluishGreen)
///   kWarning  - marginal quality worth inspecting (amber/yellow)
///   kFailed   - poor tracking confidence or invalid (Okabe-Ito Vermillion)
enum class HealthState : std::uint8_t {
  kIdle = 0,
  kTracked = 1,
  kWarning = 2,
  kFailed = 3,
};

/// Configurable thresholds mapping continuous quality scores in [0.0, 1.0] to discrete health
/// states.
struct HealthThresholds {
  double good_threshold = 0.8;     ///< Score >= 0.8 is kTracked.
  double warning_threshold = 0.5;  ///< Score in [0.5, 0.8) is kWarning; < 0.5 is kFailed.
};

[[nodiscard]] constexpr LibreCam::TrackerState to_tracker_state(HealthState s) noexcept {
  switch (s) {
    case HealthState::kIdle:
      return LibreCam::TrackerState::Idle;
    case HealthState::kTracked:
      return LibreCam::TrackerState::Tracked;
    case HealthState::kWarning:
      return LibreCam::TrackerState::Warning;
    case HealthState::kFailed:
      return LibreCam::TrackerState::Failed;
  }
  return LibreCam::TrackerState::Idle;
}

[[nodiscard]] constexpr HealthState to_health_state(LibreCam::TrackerState s) noexcept {
  switch (s) {
    case LibreCam::TrackerState::Idle:
      return HealthState::kIdle;
    case LibreCam::TrackerState::Tracked:
      return HealthState::kTracked;
    case LibreCam::TrackerState::Warning:
      return HealthState::kWarning;
    case LibreCam::TrackerState::Failed:
      return HealthState::kFailed;
  }
  return HealthState::kIdle;
}

/// State palette colour hex code (#RRGGBB).
[[nodiscard]] constexpr const char* health_color_hex(HealthState state) noexcept {
  return LibreCam::stateHex(to_tracker_state(state));
}

/// Token name used by viewer overlay primitives ("tracked", "warning", "error", "idle").
[[nodiscard]] constexpr const char* health_token_name(HealthState state) noexcept {
  switch (state) {
    case HealthState::kIdle:
      return "idle";
    case HealthState::kTracked:
      return "tracked";
    case HealthState::kWarning:
      return "warning";
    case HealthState::kFailed:
      return "error";
  }
  return "idle";
}

[[nodiscard]] HealthState health_state_from_token(std::string_view token) noexcept;

[[nodiscard]] HealthState health_state_from_score(double score,
                                                  const HealthThresholds& thresholds = {}) noexcept;

/// Detailed per-frame health assessment.
struct FrameHealthInfo {
  int frame = 0;
  std::optional<double> score;
  HealthState state = HealthState::kIdle;
  const char* color_hex = LibreCam::Theme::kStateIdle;
  const char* token = "idle";
  bool is_usable = false;
  bool is_key = false;
};

/// Evaluates health for one frame of a tracker.
[[nodiscard]] FrameHealthInfo get_frame_health(const Tracker& tracker, int frame,
                                               const HealthThresholds& thresholds = {});

[[nodiscard]] HealthState evaluate_frame_health(const Tracker& tracker, int frame,
                                                const HealthThresholds& thresholds = {});

/// Per-tracker health summary aggregated over all frames.
struct TrackerHealthSummary {
  int tracker_id = 0;
  std::string name;
  double average_quality = 0.0;
  double min_quality = 1.0;
  double max_quality = 0.0;
  std::size_t total_frames = 0;
  std::size_t scored_frames = 0;
  std::size_t unscored_frames = 0;
  std::size_t good_frames = 0;
  std::size_t warning_frames = 0;
  std::size_t failed_frames = 0;
  HealthState overall_state = HealthState::kIdle;
  const char* color_hex = LibreCam::Theme::kStateIdle;
  const char* token = "idle";
};

/// Evaluates overall health for an entire tracker.
[[nodiscard]] TrackerHealthSummary evaluate_tracker_health(const Tracker& tracker,
                                                           const HealthThresholds& thresholds = {});

// ---- Viewer panel integration ----

/// Builds TrackerMark objects with state tokens ("tracked", "warning", "error", "idle")
/// matching per-tracker quality at the given frame.
[[nodiscard]] std::vector<LibreCam::TrackerMark> build_health_tracker_marks(
    const std::vector<Tracker>& trackers, int frame, const HealthThresholds& thresholds = {});

/// Creates a viewer overlay displaying quality-coloured tracker marks.
[[nodiscard]] std::unique_ptr<LibreCam::Overlay> create_track_health_overlay(
    const std::vector<Tracker>& trackers, int frame, const HealthThresholds& thresholds = {});

// ---- Timeline panel integration ----

/// A contiguous frame interval with uniform health state.
struct TimelineHealthInterval {
  int first = 0;
  int last = 0;
  HealthState state = HealthState::kIdle;
  const char* color_hex = LibreCam::Theme::kStateIdle;
  double average_score = 0.0;
};

/// Computes partitioned health intervals for a tracker over a visible range.
[[nodiscard]] std::vector<TimelineHealthInterval> compute_timeline_health_intervals(
    const Tracker& tracker, int first_frame, int last_frame,
    const HealthThresholds& thresholds = {});

// ---- Colour-blind safety validation helpers ----

enum class CvdType : std::uint8_t {
  kProtanopia = 0,    ///< Red cone deficiency
  kDeuteranopia = 1,  ///< Green cone deficiency
  kTritanopia = 2,    ///< Blue cone deficiency
  kMonochrome = 3,    ///< Greyscale / relative luminance
};

struct RgbColor {
  double r = 0.0;
  double g = 0.0;
  double b = 0.0;
};

[[nodiscard]] RgbColor parse_hex_color(const char* hex) noexcept;
[[nodiscard]] RgbColor simulate_cvd(RgbColor rgb, CvdType type) noexcept;
[[nodiscard]] double color_distance(RgbColor c1, RgbColor c2) noexcept;
[[nodiscard]] bool check_color_blind_safety(const char* hex1, const char* hex2, CvdType type,
                                            double min_distance = 0.08) noexcept;

}  // namespace librecam

namespace LibreCam {  // NOLINT(readability-identifier-naming)
using librecam::build_health_tracker_marks;
using librecam::check_color_blind_safety;
using librecam::color_distance;
using librecam::compute_timeline_health_intervals;
using librecam::create_track_health_overlay;
using librecam::CvdType;
using librecam::evaluate_frame_health;
using librecam::evaluate_tracker_health;
using librecam::FrameHealthInfo;
using librecam::get_frame_health;
using librecam::health_color_hex;
using librecam::health_state_from_score;
using librecam::health_state_from_token;
using librecam::health_token_name;
using librecam::HealthState;
using librecam::HealthThresholds;
using librecam::parse_hex_color;
using librecam::RgbColor;
using librecam::simulate_cvd;
using librecam::TimelineHealthInterval;
using librecam::to_health_state;
using librecam::to_tracker_state;
using librecam::TrackerHealthSummary;
}  // namespace LibreCam
