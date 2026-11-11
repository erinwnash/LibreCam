#pragma once

#include <array>
#include <chrono>
#include <filesystem>
#include <nlohmann/json.hpp>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/result.hpp"
#include "librecam/track/autotrack.hpp"
#include "librecam/track/driver.hpp"

namespace librecam::track {

enum class TrackAlgorithm {
  kZnccTranslation,
  kKltTranslation,
  kKltAffine,
  kKltPerspective,
  kMarker,
  kCorner,
};

const char* to_string(TrackAlgorithm algorithm);
Result<TrackAlgorithm> parse_track_algorithm(std::string_view text);

TrackerMode algorithm_mode(TrackAlgorithm algorithm);
WarpModel algorithm_warp(TrackAlgorithm algorithm);
bool located_algorithm(TrackAlgorithm algorithm);

inline constexpr std::array<const char*, 3> kBuiltInTrackingProfileNames = {"fast", "standard",
                                                                            "thorough"};

// A profile gathers autotrack detection settings together with the driver settings for following
struct TrackingProfile {
  std::string name;
  TrackAlgorithm algorithm = TrackAlgorithm::kKltAffine;
  AutotrackSettings autotrack;
  DriverOptions tracking;
  double max_error_px = 3.0;
  bool never_discard_tracks = false;
  nlohmann::json extra = nlohmann::json::object();
};

struct TrackingProfileReport {
  std::string profile;
  std::string algorithm;
  int frames = 0;
  std::size_t tracks = 0;
  double elapsed_seconds = 0.0;
};

struct TrackingProfileRun {
  TrackingProfile profile;
  TrackingProfileReport report;
};

std::vector<TrackingProfile> built_in_tracking_profiles();
TrackingProfile fast_tracking_profile();
TrackingProfile standard_tracking_profile();
TrackingProfile thorough_tracking_profile();

const TrackingProfile& find_tracking_profile(const std::string& name);
bool is_built_in_name(std::string_view name);

Result<TrackingProfileRun> run_tracking_profile(std::span<const GrayImage> frames,
                                                const TrackingProfile& profile, unsigned seed = 0,
                                                std::span<const Tracker> manual = {});

std::string serialize_tracking_profile(const TrackingProfile& profile);
Result<TrackingProfile> parse_tracking_profile(std::string_view json_text);
Status save_tracking_profile(const std::filesystem::path& path, const TrackingProfile& profile);
Result<TrackingProfile> load_tracking_profile(const std::filesystem::path& path);

}  // namespace librecam::track
