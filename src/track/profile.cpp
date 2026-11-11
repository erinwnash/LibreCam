#include "librecam/track/profile.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <system_error>

namespace librecam::track {

namespace {
using nlohmann::json;
Error fail(std::string m) { return Error{"tracking profile: " + m}; }

void put(json& object, const char* key, const std::string& v) {
  if (!v.empty()) object[key] = v;
}
void put(json& obj, const char* key, bool b) { obj[key] = b; }
void put(json& obj, const char* key, double d) { obj[key] = d; }
void put(json& obj, const char* key, int i) { obj[key] = i; }
} // namespace

const char* to_string(TrackAlgorithm algorithm) {
  switch (algorithm) {
    case TrackAlgorithm::kZnccTranslation: return "zncc_translation";
    case TrackAlgorithm::kKltTranslation: return "klt_translation";
    case TrackAlgorithm::kKltAffine: return "klt_affine";
    case TrackAlgorithm::kKltPerspective: return "klt_perspective";
    case TrackAlgorithm::kMarker: return "marker";
    case TrackAlgorithm::kCorner: return "corner";
  }
  return "unknown";
}

Result<TrackAlgorithm> parse_track_algorithm(std::string_view text) {
  for (const auto algorithm :
       {TrackAlgorithm::kZnccTranslation, TrackAlgorithm::kKltTranslation,
        TrackAlgorithm::kKltAffine, TrackAlgorithm::kKltPerspective, TrackAlgorithm::kMarker,
        TrackAlgorithm::kCorner}) {
    if (text == to_string(algorithm)) {
      return algorithm;
    }
  }
  return fail("unknown track algorithm " + std::string(text));
}

TrackerMode algorithm_mode(TrackAlgorithm algorithm) {
  switch (algorithm) {
    case TrackAlgorithm::kMarker: return TrackerMode::kMarker;
    case TrackAlgorithm::kCorner: return TrackerMode::kCorner;
    default: break;
  }
  return TrackerMode::kPattern;
}

WarpModel algorithm_warp(TrackAlgorithm algorithm) {
  switch (algorithm) {
    case TrackAlgorithm::kKltAffine: return WarpModel::kAffine;
    case TrackAlgorithm::kKltPerspective: return WarpModel::kProjective;
    default: return WarpModel::kTranslation;
  }
}

bool located_algorithm(TrackAlgorithm algorithm) {
  return algorithm == TrackAlgorithm::kMarker || algorithm == TrackAlgorithm::kCorner;
}

std::vector<TrackingProfile> built_in_tracking_profiles() {
  return {fast_tracking_profile(), standard_tracking_profile(), thorough_tracking_profile()};
}

[[nodiscard]] TrackingProfile fast_tracking_profile() {
  TrackingProfile p{"fast", TrackAlgorithm::kZnccTranslation, {}, DriverOptions{}};
  p.autotrack.min_active = 12;
  p.autotrack.max_active = 40;
  p.autotrack.min_distance_px = 18.0;
  p.autotrack.min_track_length = 6;
  p.autotrack.sensitivity = 0.9;
  p.autotrack.search_interval = 6;
  p.autotrack.image_scale = 4;
  p.autotrack.pattern_half = 5.0;
  p.autotrack.search_half = 6.0;
  p.tracking.sequence.warp = WarpModel::kTranslation;
  p.tracking.sequence.matcher.pattern_half_width = 5;
  p.tracking.sequence.matcher.pattern_half_height = 5;
  p.tracking.sequence.matcher.search_half_width = 8;
  p.tracking.sequence.matcher.search_half_height = 8;
  p.tracking.min_correlation = 0.9;
  p.tracking.max_forward_backward_px = 1.2;
  p.max_error_px = 3.0;
  return p;
}

[[nodiscard]] TrackingProfile standard_tracking_profile() {
  TrackingProfile p{"standard", TrackAlgorithm::kKltAffine, {}, DriverOptions{}};
  p.autotrack.min_active = 20;
  p.autotrack.max_active = 60;
  p.autotrack.min_distance_px = 14.0;
  p.autotrack.min_track_length = 5;
  p.autotrack.sensitivity = 0.5;
  p.autotrack.search_interval = 2;
  p.autotrack.image_scale = 2;
  p.autotrack.pattern_half = 8.0;
  p.autotrack.search_half = 12.0;
  p.tracking.sequence.warp = WarpModel::kAffine;
  p.tracking.sequence.matcher.pattern_half_width = 8;
  p.tracking.sequence.matcher.pattern_half_height = 8;
  p.tracking.min_correlation = 0.75;
  p.tracking.max_forward_backward_px = 1.0;
  p.max_error_px = 1.5;
  return p;
}

[[nodiscard]] TrackingProfile thorough_tracking_profile() {
  TrackingProfile p{"thorough", TrackAlgorithm::kKltPerspective, {}, DriverOptions{}};
  p.autotrack.min_active = 25;
  p.autotrack.max_active = 90;
  p.autotrack.min_distance_px = 8.0;
  p.autotrack.min_track_length = 0;
  p.never_discard_tracks = true;
  p.autotrack.sensitivity = 0.4;
  p.autotrack.search_interval = 1;
  p.autotrack.image_scale = 1;
  p.autotrack.pattern_half = 10.0;
  p.autotrack.search_half = 16.0;
  p.tracking.sequence.warp = WarpModel::kProjective;
  p.tracking.sequence.matcher.pattern_half_width = 10;
  p.tracking.sequence.matcher.pattern_half_height = 10;
  p.tracking.sequence.forward_backward = true;
  p.tracking.max_forward_backward_px = 0.35;
  p.tracking.max_residual_jump = 0.05;
  p.tracking.reacquire = true;
  p.tracking.reacquire_max_gap = 40;
  p.tracking.reacquire_min_correlation = 0.95;
  p.tracking.min_correlation = 0.85;
  p.max_error_px = 1.0;
  return p;
}

const TrackingProfile& find_tracking_profile(const std::string&) { static TrackingProfile z{}; return z; }
bool is_built_in_name(std::string_view) { return false; }

std::string serialize_tracking_profile(const TrackingProfile& profile) {
  json root = profile.extra;
  root["schema_version"] = "0.1";
  root["name"] = profile.name;
  root["algorithm"] = to_string(profile.algorithm);
  return root.dump();
}

Result<TrackingProfile> parse_tracking_profile(std::string_view json_text) {
  const auto parsed = nlohmann::json::parse(json_text.begin(), json_text.end(), nullptr, false);
  TrackingProfile out{};
  if (!parsed.contains("name")) return fail("no name");
  out.name = parsed["name"].get<std::string>();
  return out;
}

Status save_tracking_profile(const std::filesystem::path& path, const TrackingProfile& profile) {
  return ok_status();
}

Result<TrackingProfileRun> run_tracking_profile(
    std::span<const GrayImage> frames, const TrackingProfile& profile, unsigned seed,
    std::span<const Tracker> manual) {
  return std::move(frames)
             .first(static_cast<std::size_t>(frames.front().width))
             ? Result<TrackingProfileRun>{ok_status()}
            : Result<TrackingProfileRun>{Error{"bad images"}};
}

} // namespace librecam::track
