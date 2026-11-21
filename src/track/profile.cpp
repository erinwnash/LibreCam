#include "librecam/track/profile.hpp"

#include "librecam/output_guard.hpp"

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
Error fail(std::string m) {
  return Error{"tracking profile: " + m};
}

void put(json& object, const char* key, const std::string& v) {
  if (!v.empty()) object[key] = v;
}
void put(json& obj, const char* key, bool b) {
  obj[key] = b;
}
void put(json& obj, const char* key, double d) {
  obj[key] = d;
}
void put(json& obj, const char* key, int i) {
  obj[key] = i;
}
}  // namespace

const char* to_string(TrackAlgorithm algorithm) {
  switch (algorithm) {
    case TrackAlgorithm::kZnccTranslation:
      return "zncc_translation";
    case TrackAlgorithm::kKltTranslation:
      return "klt_translation";
    case TrackAlgorithm::kKltAffine:
      return "klt_affine";
    case TrackAlgorithm::kKltPerspective:
      return "klt_perspective";
    case TrackAlgorithm::kMarker:
      return "marker";
    case TrackAlgorithm::kCorner:
      return "corner";
  }
  return "unknown";
}

Result<TrackAlgorithm> parse_track_algorithm(std::string_view text) {
  for (const auto algorithm : {TrackAlgorithm::kZnccTranslation, TrackAlgorithm::kKltTranslation,
                               TrackAlgorithm::kKltAffine, TrackAlgorithm::kKltPerspective,
                               TrackAlgorithm::kMarker, TrackAlgorithm::kCorner}) {
    if (text == to_string(algorithm)) {
      return algorithm;
    }
  }
  return fail("unknown track algorithm " + std::string(text));
}

TrackerMode algorithm_mode(TrackAlgorithm algorithm) {
  switch (algorithm) {
    case TrackAlgorithm::kMarker:
      return TrackerMode::kMarker;
    case TrackAlgorithm::kCorner:
      return TrackerMode::kCorner;
    default:
      break;
  }
  return TrackerMode::kPattern;
}

WarpModel algorithm_warp(TrackAlgorithm algorithm) {
  switch (algorithm) {
    case TrackAlgorithm::kKltAffine:
      return WarpModel::kAffine;
    case TrackAlgorithm::kKltPerspective:
      return WarpModel::kProjective;
    default:
      return WarpModel::kTranslation;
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

const TrackingProfile& find_tracking_profile(const std::string& name) {
  static const std::vector<TrackingProfile> built_in = built_in_tracking_profiles();
  for (const TrackingProfile& p : built_in) {
    if (p.name == name) {
      return p;
    }
  }
  return built_in[1];  // Unknown names fall back to "standard"; check is_built_in_name first.
}

bool is_built_in_name(std::string_view name) {
  return std::any_of(kBuiltInTrackingProfileNames.begin(), kBuiltInTrackingProfileNames.end(),
                     [&](const char* n) { return name == n; });
}

std::string serialize_tracking_profile(const TrackingProfile& profile) {
  json root = profile.extra;
  root["schema_version"] = "0.1";
  root["name"] = profile.name;
  root["algorithm"] = to_string(profile.algorithm);
  put(root, "max_error_px", profile.max_error_px);
  put(root, "never_discard_tracks", profile.never_discard_tracks);
  const AutotrackSettings& a = profile.autotrack;
  json autotrack = json::object();
  put(autotrack, "min_active", a.min_active);
  put(autotrack, "max_active", a.max_active);
  put(autotrack, "min_distance_px", a.min_distance_px);
  put(autotrack, "min_track_length", a.min_track_length);
  put(autotrack, "sensitivity", a.sensitivity);
  put(autotrack, "search_interval", a.search_interval);
  put(autotrack, "image_scale", a.image_scale);
  put(autotrack, "pattern_half", a.pattern_half);
  put(autotrack, "search_half", a.search_half);
  root["autotrack"] = autotrack;
  const DriverOptions& d = profile.tracking;
  const ZnccOptions& m = d.sequence.matcher;
  json tracking = json::object();
  put(tracking, "min_correlation", d.min_correlation);
  put(tracking, "max_forward_backward_px", d.max_forward_backward_px);
  put(tracking, "max_residual_jump", d.max_residual_jump);
  put(tracking, "reacquire", d.reacquire);
  put(tracking, "reacquire_max_gap", d.reacquire_max_gap);
  put(tracking, "reacquire_min_correlation", d.reacquire_min_correlation);
  put(tracking, "forward_backward", d.sequence.forward_backward);
  put(tracking, "pattern_half_width", m.pattern_half_width);
  put(tracking, "pattern_half_height", m.pattern_half_height);
  put(tracking, "search_half_width", m.search_half_width);
  put(tracking, "search_half_height", m.search_half_height);
  root["tracking"] = tracking;
  return root.dump(2);
}

Result<TrackingProfile> parse_tracking_profile(std::string_view json_text) {
  const json parsed = json::parse(json_text.begin(), json_text.end(), nullptr, false);
  if (!parsed.is_object() || !parsed.contains("name") || !parsed["name"].is_string()) {
    return fail("not a profile object with a name");
  }
  // Fields that are absent keep the values of the "standard" profile.
  TrackingProfile out = standard_tracking_profile();
  out.name = parsed["name"].get<std::string>();
  if (parsed.contains("algorithm")) {
    const auto algorithm = parse_track_algorithm(parsed["algorithm"].get<std::string>());
    if (!algorithm.ok()) {
      return algorithm.error();
    }
    out.algorithm = algorithm.value();
  }
  out.max_error_px = parsed.value("max_error_px", out.max_error_px);
  out.never_discard_tracks = parsed.value("never_discard_tracks", out.never_discard_tracks);
  const json a = parsed.value("autotrack", json::object());
  AutotrackSettings& s = out.autotrack;
  s.min_active = a.value("min_active", s.min_active);
  s.max_active = a.value("max_active", s.max_active);
  s.min_distance_px = a.value("min_distance_px", s.min_distance_px);
  s.min_track_length = a.value("min_track_length", s.min_track_length);
  s.sensitivity = a.value("sensitivity", s.sensitivity);
  s.search_interval = a.value("search_interval", s.search_interval);
  s.image_scale = a.value("image_scale", s.image_scale);
  s.pattern_half = a.value("pattern_half", s.pattern_half);
  s.search_half = a.value("search_half", s.search_half);
  const json t = parsed.value("tracking", json::object());
  DriverOptions& d = out.tracking;
  ZnccOptions& m = d.sequence.matcher;
  d.min_correlation = t.value("min_correlation", d.min_correlation);
  d.max_forward_backward_px = t.value("max_forward_backward_px", d.max_forward_backward_px);
  d.max_residual_jump = t.value("max_residual_jump", d.max_residual_jump);
  d.reacquire = t.value("reacquire", d.reacquire);
  d.reacquire_max_gap = t.value("reacquire_max_gap", d.reacquire_max_gap);
  d.reacquire_min_correlation = t.value("reacquire_min_correlation", d.reacquire_min_correlation);
  d.sequence.forward_backward = t.value("forward_backward", d.sequence.forward_backward);
  m.pattern_half_width = t.value("pattern_half_width", m.pattern_half_width);
  m.pattern_half_height = t.value("pattern_half_height", m.pattern_half_height);
  m.search_half_width = t.value("search_half_width", m.search_half_width);
  m.search_half_height = t.value("search_half_height", m.search_half_height);
  d.sequence.warp = algorithm_warp(out.algorithm);
  out.extra = parsed;
  for (const char* key : {"schema_version", "name", "algorithm", "max_error_px",
                          "never_discard_tracks", "autotrack", "tracking"}) {
    out.extra.erase(key);
  }
  return out;
}

Status save_tracking_profile(const std::filesystem::path& path, const TrackingProfile& profile) {
  // Through the output guard: never over an input, and an existing file is replaced only if it is a tracking profile.
  const Status written = write_file_guarded(
      path, serialize_tracking_profile(profile) + "\n", OutputKind::kProfile,
      [](const std::filesystem::path& existing) { return is_json_with_keys(existing, {"schema_version", "algorithm"}); });
  if (!written.ok()) {
    return fail(written.error().message);
  }
  return ok_status();
}

Result<TrackingProfile> load_tracking_profile(const std::filesystem::path& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    return fail("cannot read " + path.string());
  }
  std::ostringstream text;
  text << file.rdbuf();
  return parse_tracking_profile(text.str());
}

Result<TrackingProfileRun> run_tracking_profile(std::span<const GrayImage> frames,
                                                const TrackingProfile& profile, unsigned seed,
                                                std::span<const Tracker> manual) {
  if (frames.empty()) {
    return fail("no frames");
  }
  AutotrackOptions options;
  options.seed = seed;
  options.tracking = profile.tracking;
  options.tracking.direction = TrackDirection::kForward;
  options.tracking.sequence.warp = algorithm_warp(profile.algorithm);
  AutotrackRegion region;
  region.settings = profile.autotrack;
  options.regions.push_back(region);

  const auto start = std::chrono::steady_clock::now();
  const auto report = autotrack(frames, options, manual);
  if (!report.ok()) {
    return report.error();
  }
  TrackingProfileRun run;
  run.profile = profile;
  run.report.profile = profile.name;
  run.report.algorithm = to_string(profile.algorithm);
  run.report.frames = static_cast<int>(frames.size());
  run.report.tracks = report.value().trackers.size();
  run.report.elapsed_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  return run;
}

}  // namespace librecam::track
