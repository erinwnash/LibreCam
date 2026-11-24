#include "librecam/report/report.hpp"

#include <zlib.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iterator>
#include <list>
#include <random>
#include <regex>
#include <sstream>
#include <thread>

#include "librecam/output_guard.hpp"
#include "librecam/report/score_map.hpp"
#include "librecam/version.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <winreg.h>
#else
#include <sys/utsname.h>
#include <unistd.h>
#ifdef __APPLE__
#include <sys/sysctl.h>
#endif
#endif

#ifndef LIBRECAM_COMMIT
#define LIBRECAM_COMMIT "unknown"
#endif
#ifndef LIBRECAM_REPORT_EMAIL
#define LIBRECAM_REPORT_EMAIL "ping@hifx.io"
#endif

namespace librecam::report {

namespace {

using nlohmann::json;

// ---- Identifying text ----

// A path (drive letter, UNC, a rooted path under the usual top folders, home, or a climb out of a folder), an e-mail
// address, or a web link.
const std::regex& identifying_pattern() {
  static const std::regex pattern(
      R"((?:[A-Za-z]:[\\/])|(?:\\\\[^\\\s]+)|(?:(?:^|[^\w.:])/(?:home|Users|mnt|tmp|var|etc|media|opt|srv|Volumes|run|pool|net|data|proj|projects|jobs|shows|work|private|root|usr)\b)|(?:~[/\\])|(?:(?:^|[^\w.])\.\.[\\/])|(?:[^\s@/\\<>]+@[^\s@/\\<>]+\.[A-Za-z]{2,})|(?:\b(?:https?|ftp|file|smb)://))",
      std::regex::ECMAScript | std::regex::optimize);
  return pattern;
}

bool looks_identifying(const std::string& text) {
  return std::regex_search(text, identifying_pattern());
}

void collect_identifying(const json& value, const std::string& where,
                         std::vector<std::pair<std::string, std::string>>& out) {
  if (value.is_string()) {
    const auto& text = value.get_ref<const std::string&>();
    if (looks_identifying(text)) {
      out.emplace_back(where, text.size() <= 60 ? text : text.substr(0, 57) + "...");
    }
  } else if (value.is_object()) {
    for (const auto& [key, item] : value.items()) {
      if (looks_identifying(key)) {
        out.emplace_back(where + "." + key, key);
      }
      collect_identifying(item, where + "." + key, out);
    }
  } else if (value.is_array()) {
    for (std::size_t i = 0; i < value.size(); ++i) {
      collect_identifying(value[i], where + "[" + std::to_string(i) + "]", out);
    }
  }
}

// Replaces identifying strings in place, noting where.
void scrub_json(json& value, const std::string& where, std::vector<std::string>& removed) {
  if (value.is_string()) {
    if (looks_identifying(value.get_ref<const std::string&>())) {
      value = "<removed>";
      removed.push_back(where);
    }
  } else if (value.is_object()) {
    json out = json::object();
    for (auto& [key, item] : value.items()) {
      const std::string k = looks_identifying(key) ? std::string("<removed>") : key;
      scrub_json(item, where + "." + k, removed);
      out[k] = item;
    }
    value = std::move(out);
  } else if (value.is_array()) {
    for (std::size_t i = 0; i < value.size(); ++i) {
      scrub_json(value[i], where + "[" + std::to_string(i) + "]", removed);
    }
  }
}

// ---- The project ----

// Fields a report keeps from the project file's top level (they are read into Project::extra) and from the camera's
// unknown fields. Everything else is left out: a field added later stays out until it is listed here.
const std::vector<std::string>& kept_project_fields() {
  static const std::vector<std::string> keys = {
      "units",          "world_up",         "fps",           "pixel_aspect",      "squeeze",
      "solve_profile",  "switched_off",     "point_groups",  "region_groups",     "zoom_curve",
      "zoom_locked",    "constraints",      "survey_points", "alignment",         "alignment_history",
      "dummies",        "frozen_points",    "camera_entry",  "distortion_setup",  "filmback_w",
      "filmback_h",     "lens_model",       "lens_params",   "distortion_curves", "animated",
      "depth_cue_in_solve", "camera_path_edited", "point_colours", "model", "focal_plane"};
  return keys;
}

// Fields placed in world coordinates, dropped when the world is moved at random.
const std::vector<std::string>& world_placed_fields() {
  static const std::vector<std::string> keys = {"survey_points", "alignment", "alignment_history", "dummies",
                                                "constraints", "focal_plane"};
  return keys;
}

// Keys that hold words a person typed (or a file name), wherever they sit. "name" is replaced, so lists keep their
// shape; the others are left out.
bool is_text_key(const std::string& key) {
  static const std::vector<std::string> keys = {"label", "note", "notes", "comment", "comments", "description",
                                                "title", "text", "path", "paths", "file", "files", "spec",
                                                "filename", "folder", "directory", "user", "author",
                                                "host", "machine", "email"};
  return std::find(keys.begin(), keys.end(), key) != keys.end();
}

void strip_text(json& value, const std::string& where, std::vector<std::string>& removed) {
  if (value.is_object()) {
    json out = json::object();
    int index = 0;
    for (auto& [key, item] : value.items()) {
      if (key == "name" && item.is_string()) {
        out[key] = "name" + std::to_string(index++);
        continue;
      }
      if (is_text_key(key)) {
        removed.push_back(where + "." + key);
        continue;
      }
      strip_text(item, where + "." + key, removed);
      out[key] = std::move(item);
    }
    value = std::move(out);
  } else if (value.is_array()) {
    for (std::size_t i = 0; i < value.size(); ++i) {
      strip_text(value[i], where + "[" + std::to_string(i) + "]", removed);
      // Give list entries distinct names: "name0" in every entry would merge them in a reader keyed by name.
      if (value[i].is_object() && value[i].contains("name") && value[i]["name"].is_string()) {
        value[i]["name"] = "name" + std::to_string(i);
      }
    }
  }
}

void round_floats(json& value, double step) {
  if (value.is_number_float()) {
    value = std::round(value.get<double>() / step) * step;
  } else if (value.is_structured()) {
    for (auto& item : value) {
      round_floats(item, step);
    }
  }
}

json filtered(const json& source, const std::string& where, std::vector<std::string>& removed) {
  json out = json::object();
  if (!source.is_object()) {
    return out;
  }
  const auto& keep = kept_project_fields();
  for (const auto& [key, item] : source.items()) {
    if (std::find(keep.begin(), keep.end(), key) != keep.end()) {
      out[key] = item;
    } else {
      removed.push_back(where + "." + key);
    }
  }
  return out;
}

// Moves, turns and scales the world: x' = s R x + t. Poses follow (a camera keeps seeing the same thing; its
// translation scales with the scene, which projection does not see), points and the up direction too.
void randomise_world(Project& project, std::uint64_t seed, std::vector<std::string>& removed) {
  std::mt19937_64 rng(seed ^ 0x9e3779b97f4a7c15ULL);
  std::normal_distribution<double> normal(0.0, 1.0);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  Eigen::Quaterniond q(normal(rng), normal(rng), normal(rng), normal(rng));
  q.normalize();
  const Eigen::Matrix3d r = q.toRotationMatrix();
  const double s = std::exp(std::log(0.25) + uniform(rng) * (std::log(4.0) - std::log(0.25)));
  const Vec3 t(normal(rng) * 50.0, normal(rng) * 50.0, normal(rng) * 50.0);
  for (FramePose& pose : project.poses) {
    const Eigen::Matrix3d rc = pose.camera_from_world.rotationMatrix();
    const Vec3 tc = pose.camera_from_world.translation();
    const Eigen::Matrix3d rn = rc * r.transpose();
    const Vec3 tn = s * tc - rn * t;
    pose.camera_from_world = Sophus::SE3d(Sophus::SO3d::fitToSO3(rn), tn);
  }
  for (PointEntry& point : project.points) {
    point.position = s * (r * point.position) + t;
  }
  if (project.extra.contains("world_up") && project.extra["world_up"].is_object() &&
      project.extra["world_up"].contains("v") && project.extra["world_up"]["v"].is_array() &&
      project.extra["world_up"]["v"].size() == 3) {
    const json& v = project.extra["world_up"]["v"];
    const Vec3 up = r * Vec3(v[0].get<double>(), v[1].get<double>(), v[2].get<double>());
    project.extra["world_up"]["v"] = {up.x(), up.y(), up.z()};
  }
  for (const std::string& key : world_placed_fields()) {
    if (project.extra.contains(key)) {
      project.extra.erase(key);
      removed.push_back("$.project." + key + " (world moved)");
    }
  }
}

// ---- Measuring at flagged frames ----

class FrameCache {
 public:
  explicit FrameCache(const FrameSource& source) : source_(source) {}
  const track::GrayImage* get(int frame) {
    for (auto& [f, image] : held_) {
      if (f == frame) {
        return &image;
      }
    }
    if (!source_) {
      return nullptr;
    }
    auto read = source_(frame);
    if (!read.ok()) {
      return nullptr;
    }
    if (held_.size() >= 6) {
      held_.erase(held_.begin());
    }
    held_.emplace_back(frame, std::move(read.value()));
    return &held_.back().second;
  }

 private:
  const FrameSource& source_;
  // A list: what `get` hands out stays where it is while later frames are read (until it is the oldest of six).
  std::list<std::pair<int, track::GrayImage>> held_;
};

json peak_json(const Peak& p) {
  return {{"dx", p.dx}, {"dy", p.dy}, {"score", std::round(p.score * 1e4) / 1e4}};
}

json stats_json(const PatchStats& s) {
  const auto r = [](double v) { return std::round(v * 1e5) / 1e5; };
  return {{"mean", r(s.mean)},          {"contrast", r(s.contrast)},   {"noise", r(s.noise)},
          {"gradient", r(s.gradient)},  {"sharpness", r(s.sharpness)}, {"clipped", r(s.clipped)}};
}

std::optional<int> usable_before(const Tracker& t, int frame) {
  const auto& samples = t.samples();
  for (auto it = samples.lower_bound(frame); it != samples.begin();) {
    --it;
    if (holds_position(t, it->first)) {
      return it->first;
    }
  }
  return std::nullopt;
}

std::optional<int> anchor_at_or_before(const Tracker& t, int frame) {
  const auto& samples = t.samples();
  for (auto it = samples.upper_bound(frame); it != samples.begin();) {
    --it;
    const TrackerState s = it->second.state;
    if (s == TrackerState::kStart || s == TrackerState::kUserKey || s == TrackerState::kEnd) {
      return it->first;
    }
  }
  return std::nullopt;
}

// What a report says about one flagged frame: where the track is, and, when the frames can be read, the score map of
// the pattern from the frame the search started from, the score against the key the track runs from, and the patch.
json measure(const Tracker& tracker, const Flag& flag, FrameCache& frames, double scale, bool with_map,
             int max_search_half) {
  json out = {{"tracker", tracker.id}, {"frame", flag.frame}};
  json reasons = json::array();
  for (FlagReason r : flag.reasons) {
    reasons.push_back(to_string(r));
  }
  out["reasons"] = reasons;
  if (flag.score >= 0.0) {
    out["score"] = std::round(flag.score * 1e4) / 1e4;
  }
  if (flag.error_px >= 0.0) {
    out["error_px"] = std::round(flag.error_px * 1e4) / 1e4;
  }
  const auto sample = tracker.sample(flag.frame);
  if (sample) {
    out["position"] = {std::round(sample->position.x() * 1e4) / 1e4, std::round(sample->position.y() * 1e4) / 1e4};
    out["state"] = to_string(sample->state);
  }
  if (!with_map || !sample) {
    return out;
  }

  // Lost: the frame is the last good one; the failure is on the frame after. Otherwise the search started from the
  // good frame before.
  const bool lost_here = flag.reasons.front() == FlagReason::kLost;
  std::optional<int> ref = lost_here ? std::optional<int>(flag.frame) : usable_before(tracker, flag.frame);
  const int target_frame = lost_here ? flag.frame + 1 : flag.frame;
  if (!ref) {
    return out;
  }
  const auto ref_sample = tracker.sample(*ref);
  const track::GrayImage* ref_image = frames.get(*ref);
  const track::GrayImage* target = frames.get(target_frame);
  if (!ref_sample || ref_image == nullptr || target == nullptr) {
    out["measured"] = false;
    return out;
  }
  const TrackerRegion pattern = tracker.pattern_at(*ref);
  const TrackerRegion search = tracker.search_at(*ref);
  const Vec2 pattern_offset(pattern.offset_x, pattern.offset_y);
  const Vec2 ref_centre = (ref_sample->position + pattern_offset) * scale;
  const Vec2 search_centre = (ref_sample->position + Vec2(search.offset_x, search.offset_y)) * scale;
  const int phw = std::max(1, static_cast<int>(std::lround(pattern.half_width * scale)));
  const int phh = std::max(1, static_cast<int>(std::lround(pattern.half_height * scale)));
  const int shw = std::clamp(static_cast<int>(std::lround(search.half_width * scale)), 1, max_search_half);
  const int shh = std::clamp(static_cast<int>(std::lround(search.half_height * scale)), 1, max_search_half);
  const auto map = score_map(*ref_image, ref_centre, *target, search_centre, phw, phh, shw, shh);
  out["measured"] = map.has_value();
  if (map) {
    json values = json::array();
    for (float v : map->scores) {
      values.push_back(static_cast<int>(std::lround(v * 1000.0F)));
    }
    json m = {{"reference_frame", *ref},
              {"target_frame", target_frame},
              {"centre", {map->centre_x, map->centre_y}},
              {"half", {map->half_width, map->half_height}},
              {"pattern_half", {phw, phh}},
              {"scale", 1000},
              {"values", std::move(values)},
              {"best", peak_json(map->best)},
              {"second", peak_json(map->second)},
              {"sharpness", std::round(map->sharpness * 1e4) / 1e4}};
    if (scale != 1.0) {
      m["image_scale"] = scale;
    }
    // Where the track put the frame, on the map's grid: next to `best` it shows whether the tracker took the peak.
    if (!lost_here) {
      const Vec2 at = (sample->position + Vec2(search.offset_x, search.offset_y)) * scale;
      m["result"] = {std::round((at.x() - map->centre_x) * 1e3) / 1e3, std::round((at.y() - map->centre_y) * 1e3) / 1e3};
    }
    out["score_map"] = std::move(m);
  }
  if (const auto stats = patch_stats(*ref_image, ref_centre, phw, phh)) {
    out["reference_patch"] = stats_json(*stats);
  }
  if (!lost_here) {
    const Vec2 at = (sample->position + pattern_offset) * scale;
    if (const auto stats = patch_stats(*target, at, phw, phh)) {
      out["patch"] = stats_json(*stats);
    }
    if (const auto anchor = anchor_at_or_before(tracker, flag.frame); anchor && *anchor != flag.frame) {
      if (const track::GrayImage* anchor_image = frames.get(*anchor)) {
        const Vec2 anchor_centre = (tracker.sample(*anchor)->position + pattern_offset) * scale;
        const double s = track::zncc_score(*anchor_image, anchor_centre, *target, at, phw, phh);
        out["anchor"] = {{"frame", *anchor}, {"score", std::round(s * 1e4) / 1e4}};
      }
    }
  }
  return out;
}

json tracker_summary(const Tracker& t, std::size_t flags) {
  int tracked = 0;
  int interpolated = 0;
  int invalid = 0;
  int keys = 0;
  int usable = 0;
  for (const auto& [frame, s] : t.samples()) {
    switch (s.state) {
      case TrackerState::kTracked:
        ++tracked;
        break;
      case TrackerState::kInterpolated:
        ++interpolated;
        break;
      case TrackerState::kInvalid:
        ++invalid;
        break;
      default:
        ++keys;
        break;
    }
    usable += t.usable(frame) ? 1 : 0;
  }
  double sum = 0.0;
  double lo = 1.0;
  for (const auto& [frame, q] : t.quality) {
    sum += q;
    lo = std::min(lo, q);
  }
  json out = {{"id", t.id},
              {"mode", to_string(t.mode)},
              {"point_group", t.point_group},
              {"samples", t.samples().size()},
              {"usable", usable},
              {"tracked", tracked},
              {"interpolated", interpolated},
              {"invalid", invalid},
              {"keys", keys},
              {"pattern_half", {t.pattern.half_width, t.pattern.half_height}},
              {"search_half", {t.search.half_width, t.search.half_height}},
              {"flags", flags}};
  if (!t.samples().empty()) {
    out["first"] = t.samples().begin()->first;
    out["last"] = t.samples().rbegin()->first;
  }
  if (!t.quality.empty()) {
    out["mean_score"] = std::round(sum / static_cast<double>(t.quality.size()) * 1e4) / 1e4;
    out["min_score"] = std::round(lo * 1e4) / 1e4;
  }
  return out;
}

json error_summary(const std::map<int, std::map<int, double>>& errors) {
  json out = json::array();
  for (const auto& [id, by_frame] : errors) {
    std::vector<double> v;
    for (const auto& [frame, px] : by_frame) {
      v.push_back(px);
    }
    if (v.empty()) {
      continue;
    }
    std::sort(v.begin(), v.end());
    const auto over = std::count_if(v.begin(), v.end(), [](double px) { return px > 1.0; });
    out.push_back({{"track", id},
                   {"frames", v.size()},
                   {"median_px", std::round(v[v.size() / 2] * 1e4) / 1e4},
                   {"max_px", std::round(v.back() * 1e4) / 1e4},
                   {"over_1px", over}});
  }
  return out;
}

std::string hex_id(std::uint64_t seed) {
  std::mt19937_64 rng(seed);
  std::ostringstream s;
  s << std::hex;
  s.width(16);
  s.fill('0');
  s << rng();
  return s.str();
}

std::string utc_date() {
  const std::time_t now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm tm{};
#ifdef _WIN32
  gmtime_s(&tm, &now);
#else
  gmtime_r(&now, &tm);
#endif
  char buf[32];
  std::strftime(buf, sizeof buf, "%Y-%m-%dT%H:%MZ", &tm);
  return buf;
}

json environment_json(const Environment& e) {
  json out = {{"version", e.version}, {"commit", e.commit},     {"build_type", e.build_type},
              {"compiler", e.compiler}, {"os", e.os},          {"os_release", e.os_release},
              {"arch", e.arch},       {"cpu", e.cpu},           {"cores", e.cores},
              {"memory_gb", std::round(e.memory_gb * 10.0) / 10.0}};
  if (!e.qt.empty()) {
    out["qt"] = e.qt;
  }
  if (!e.gpu.empty()) {
    out["gpu"] = e.gpu;
  }
  return out;
}

// Flags across every tracker, most telling first, so the measuring budget goes to them.
std::vector<std::pair<const Tracker*, Flag>> ranked_flags(const Project& project, const ReportInput& input,
                                                          const ReportOptions& options) {
  std::vector<std::pair<const Tracker*, Flag>> all;
  for (const Tracker& t : project.trackers) {
    const auto it = input.errors.find(t.id);
    for (Flag& f : find_flags(t, it == input.errors.end() ? std::map<int, double>{} : it->second, options.flags)) {
      all.emplace_back(&t, std::move(f));
    }
  }
  const auto picked = [&](int id) {
    return std::find(input.problem.trackers.begin(), input.problem.trackers.end(), id) != input.problem.trackers.end();
  };
  std::stable_sort(all.begin(), all.end(), [&](const auto& a, const auto& b) {
    // What the user pointed at goes first: the tracker they picked, then the frame they named.
    const bool pa = picked(a.first->id);
    const bool pb = picked(b.first->id);
    if (pa != pb) {
      return pa;
    }
    if (input.problem.frame >= 0) {
      const int da = std::abs(a.second.frame - input.problem.frame);
      const int db = std::abs(b.second.frame - input.problem.frame);
      if ((da <= 2) != (db <= 2)) {
        return da <= 2;
      }
    }
    return a.second.reasons.front() < b.second.reasons.front();
  });
  return all;
}

}  // namespace

// ---- Public ----

std::vector<std::pair<std::string, std::string>> find_identifying(const json& value) {
  std::vector<std::pair<std::string, std::string>> out;
  collect_identifying(value, "$", out);
  return out;
}

std::string scrub_text(std::string_view text) {
  // Whole words that hold a match go: "see /home/me/shot/a.exr please" -> "see <removed> please".
  std::string out;
  std::string word;
  const auto flush = [&] {
    if (!word.empty()) {
      out += looks_identifying(word) ? "<removed>" : word;
      word.clear();
    }
  };
  for (char c : text) {
    if (c == ' ' || c == '\n' || c == '\t' || c == '\r') {
      flush();
      out += c;
    } else {
      word += c;
    }
  }
  flush();
  return out;
}

std::string_view report_contact() {
  return LIBRECAM_REPORT_EMAIL;
}

Environment current_environment() {
  Environment e;
  e.version = std::string(librecam::version());
  e.commit = LIBRECAM_COMMIT;
#ifdef NDEBUG
  e.build_type = "release";
#else
  e.build_type = "debug";
#endif
#if defined(__clang__)
  e.compiler = "clang " __clang_version__;
#elif defined(__GNUC__)
  e.compiler = "gcc " __VERSION__;
#elif defined(_MSC_VER)
  e.compiler = "msvc " + std::to_string(_MSC_VER);
#endif
  e.cores = static_cast<int>(std::thread::hardware_concurrency());
#ifdef _WIN32
  e.os = "windows";
  SYSTEM_INFO info;
  GetNativeSystemInfo(&info);
  e.arch = info.wProcessorArchitecture == PROCESSOR_ARCHITECTURE_AMD64   ? "x86_64"
           : info.wProcessorArchitecture == PROCESSOR_ARCHITECTURE_ARM64 ? "arm64"
                                                                          : "other";
  const auto registry_text = [](const char* key, const char* value) {
    char buffer[256] = {};
    DWORD size = sizeof buffer;
    if (RegGetValueA(HKEY_LOCAL_MACHINE, key, value, RRF_RT_REG_SZ, nullptr, buffer, &size) == ERROR_SUCCESS) {
      return std::string(buffer);
    }
    return std::string();
  };
  e.cpu = registry_text("HARDWARE\\DESCRIPTION\\System\\CentralProcessor\\0", "ProcessorNameString");
  e.os_release = registry_text("SOFTWARE\\Microsoft\\Windows NT\\CurrentVersion", "CurrentBuild");
  MEMORYSTATUSEX memory;
  memory.dwLength = sizeof memory;
  if (GlobalMemoryStatusEx(&memory)) {
    e.memory_gb = static_cast<double>(memory.ullTotalPhys) / (1024.0 * 1024.0 * 1024.0);
  }
#else
  utsname name{};
  if (uname(&name) == 0) {
    e.os = name.sysname;
    e.os_release = name.release;  // the kernel's version; the host name is not read
    e.arch = name.machine;
  }
  const long pages = sysconf(_SC_PHYS_PAGES);
  const long page = sysconf(_SC_PAGESIZE);
  if (pages > 0 && page > 0) {
    e.memory_gb = static_cast<double>(pages) * static_cast<double>(page) / (1024.0 * 1024.0 * 1024.0);
  }
#ifdef __APPLE__
  char brand[256] = {};
  std::size_t brand_size = sizeof brand;
  if (sysctlbyname("machdep.cpu.brand_string", brand, &brand_size, nullptr, 0) == 0) {
    e.cpu = brand;
  }
  e.os = "macOS";
#endif
  std::ifstream cpuinfo("/proc/cpuinfo");  // Linux; absent elsewhere
  for (std::string line; std::getline(cpuinfo, line);) {
    if (line.rfind("model name", 0) == 0) {
      const auto colon = line.find(':');
      if (colon != std::string::npos) {
        e.cpu = line.substr(line.find_first_not_of(' ', colon + 1));
      }
      break;
    }
  }
#endif
  return e;
}

json anonymised_project(const Project& project, std::vector<std::string>* removed) {
  std::vector<std::string> gone;
  Project copy = project;
  for (Tracker& t : copy.trackers) {
    t.name = "t" + std::to_string(t.id);
  }
  json doc = json::parse(serialize_project(copy));

  json out = json::object();
  for (const char* key : {"schema_version", "camera", "lens", "poses", "tracks", "trackers", "points", "priors",
                          "proxy"}) {
    if (doc.contains(key)) {
      out[key] = std::move(doc[key]);
      doc.erase(key);
    }
  }
  if (out.contains("camera") && out["camera"].is_object()) {
    // The camera's own fields are numbers; anything unknown is filtered as the top level is.
    json camera = json::object();
    for (auto& [key, item] : out["camera"].items()) {
      if (item.is_number() || item.is_boolean() || key == "source") {
        camera[key] = item;
      } else if (std::find(kept_project_fields().begin(), kept_project_fields().end(), key) !=
                 kept_project_fields().end()) {
        camera[key] = item;
      } else {
        gone.push_back("$.project.camera." + key);
      }
    }
    out["camera"] = std::move(camera);
  }
  // Provenance names the plate files: only the frame range and the colour space are kept.
  if (doc.contains("provenance")) {
    const json& seq = doc["provenance"].value("sequence", json::object());
    json kept = json::object();
    for (const char* key : {"first", "last", "input_space"}) {
      if (seq.is_object() && seq.contains(key)) {
        kept[key] = seq[key];
      }
    }
    out["provenance"] = {{"sequence", kept}};
    gone.push_back("$.project.provenance (all but the frame range and colour space)");
    doc.erase("provenance");
  }
  // The session block: the last health check's numbers, not its notes or the kept solves.
  if (doc.contains("session") && doc["session"].is_object()) {
    const json& s = doc["session"];
    json kept = json::object();
    if (s.contains("health") && s["health"].is_object()) {
      kept["health"] = s["health"];
    }
    if (s.contains("edited_since_solve")) {
      kept["edited_since_solve"] = s["edited_since_solve"];
    }
    out["session"] = std::move(kept);
    gone.push_back("$.project.session (all but the health check)");
    doc.erase("session");
  }
  const json kept_fields = filtered(doc, "$.project", gone);
  for (const auto& [key, item] : kept_fields.items()) {
    out[key] = item;
  }
  strip_text(out, "$.project", gone);
  // Tracker positions to 1e-4 px and scores to 1e-4: far below what tracking resolves, and much smaller.
  if (out.contains("trackers")) {
    for (json& t : out["trackers"]) {
      for (const char* key : {"samples", "quality", "sigma_px"}) {
        if (t.contains(key)) {
          round_floats(t[key], 1e-4);
        }
      }
    }
  }
  if (out.contains("tracks")) {
    for (json& t : out["tracks"]) {
      if (t.contains("observations")) {
        round_floats(t["observations"], 1e-4);
      }
    }
  }
  if (removed != nullptr) {
    *removed = std::move(gone);
  }
  return out;
}

Result<json> build_report(const ReportInput& input, const ReportOptions& options) {
  if (input.project == nullptr) {
    return Error{"no project to report on"};
  }
  const std::uint64_t seed = options.seed != 0 ? options.seed : std::random_device{}() * 0x100000001b3ULL + 1;
  std::vector<std::string> removed;

  Project project = *input.project;
  if (options.randomise_world) {
    randomise_world(project, seed, removed);
  }

  json report = json::object();
  report["librecam_problem_report"] = kReportFormat;
  report["report_id"] = hex_id(seed);
  report["created_utc"] = utc_date();
  report["app"] = environment_json(input.environment);

  const std::string category =
      std::find(std::begin(kCategories), std::end(kCategories), input.problem.category) != std::end(kCategories)
          ? input.problem.category
          : std::string("other");
  json problem = {{"category", category}};
  if (!input.problem.description.empty()) {
    problem["description"] = scrub_text(input.problem.description.substr(0, 4000));
  }
  if (input.problem.frame >= 0) {
    problem["frame"] = input.problem.frame;
  }
  if (!input.problem.trackers.empty()) {
    problem["trackers"] = input.problem.trackers;
  }
  report["problem"] = problem;

  const CameraDef& camera = project.camera;
  json plate = {{"width", camera.image_width},
                {"height", camera.image_height},
                {"first", input.first_frame},
                {"last", input.last_frame},
                {"frames", input.last_frame >= input.first_frame ? input.last_frame - input.first_frame + 1 : 0},
                {"pixel_aspect", camera_pixel_aspect(camera)}};
  if (input.fps > 0.0) {
    plate["fps"] = input.fps;
  }
  if (!input.plate_format.empty() && FlightRecorder::is_code(input.plate_format)) {
    plate["format"] = input.plate_format;
  }
  if (!input.input_space.empty()) {
    plate["input_space"] = input.input_space;
  }
  report["plate"] = plate;

  std::vector<std::string> project_removed;
  report["project"] = anonymised_project(project, &project_removed);
  removed.insert(removed.end(), project_removed.begin(), project_removed.end());
  report["world"] = options.randomise_world ? "randomised" : "as_solved";

  // Flags, measured most telling first while the budget lasts.
  auto flags = ranked_flags(project, input, options);
  const double scale = [&] {
    if (!input.frames || camera.image_width <= 0 || input.first_frame > input.last_frame) {
      return 1.0;
    }
    const auto first = input.frames(input.first_frame);
    return first.ok() && first.value().width > 0 ? static_cast<double>(first.value().width) / camera.image_width
                                                 : 1.0;
  }();
  FrameCache frames(input.frames);
  json flagged = json::array();
  std::map<int, std::size_t> per_tracker;
  int maps = 0;
  int unmeasured = 0;
  for (const auto& [tracker, flag] : flags) {
    const bool with_map = options.score_maps && static_cast<bool>(input.frames) && maps < options.max_score_maps;
    json entry = measure(*tracker, flag, frames, scale, with_map, options.max_search_half);
    if (entry.contains("score_map")) {
      ++maps;
    } else if (with_map) {
      ++unmeasured;
    }
    flagged.push_back(std::move(entry));
    ++per_tracker[tracker->id];
    if (flagged.size() >= 5000) {
      break;
    }
  }
  report["flags"] = flagged;
  json trackers = json::array();
  for (const Tracker& t : project.trackers) {
    trackers.push_back(tracker_summary(t, per_tracker[t.id]));
  }
  report["trackers"] = trackers;

  json solve = input.solve.is_object() ? FlightRecorder::clean(input.solve) : json::object();
  solve["track_errors"] = error_summary(input.errors);
  report["solve"] = solve;
  report["events"] = input.events != nullptr ? input.events->to_json() : json::array();
  if (input.events != nullptr && input.events->dropped() > 0) {
    report["events_dropped"] = input.events->dropped();
  }
  if (input.crash.is_object() && !input.crash.empty()) {
    report["crash"] = input.crash;
  }
  if (input.probes.is_array() && !input.probes.empty()) {
    report["probes"] = input.probes;
  }
  report["limits"] = {{"score_maps", maps},
                      {"score_maps_max", options.max_score_maps},
                      {"unmeasured", unmeasured},
                      {"flags", flags.size()},
                      {"flags_kept", report["flags"].size()}};

  // Last pass over everything: any string still looking like a path, address or link is replaced and noted.
  scrub_json(report, "$", removed);
  report["redaction"] = {{"removed", removed}, {"pixels", "none"}};
  if (const auto left = find_identifying(report); !left.empty()) {
    return Error{"the report still holds something that looks like a path or an address at " + left.front().first +
                 "; it was not made"};
  }

  // Fit the size: drop score maps from the least telling flags until it does.
  auto encoded = encode_report(report);
  if (!encoded.ok()) {
    return encoded.error();
  }
  int dropped_maps = 0;
  while (encoded.value().size() > options.max_bytes) {
    int drop = std::max(1, maps / 4);
    bool any = false;
    for (auto it = report["flags"].rbegin(); it != report["flags"].rend() && drop > 0; ++it) {
      if (it->contains("score_map")) {
        it->erase("score_map");
        --drop;
        --maps;
        ++dropped_maps;
        any = true;
      }
    }
    if (!any) {
      return Error{"the report is larger than the limit even without score maps"};
    }
    report["limits"]["score_maps"] = maps;
    report["limits"]["score_maps_dropped_for_size"] = dropped_maps;
    encoded = encode_report(report);
    if (!encoded.ok()) {
      return encoded.error();
    }
  }
  report["limits"]["bytes"] = encoded.value().size();
  return report;
}

Result<std::string> gzip_compress(std::string_view bytes) {
  z_stream stream{};
  if (deflateInit2(&stream, 9, Z_DEFLATED, 15 + 16, 9, Z_DEFAULT_STRATEGY) != Z_OK) {
    return Error{"could not start compressing"};
  }
  std::string out;
  out.resize(deflateBound(&stream, static_cast<uLong>(bytes.size())) + 64);
  stream.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(bytes.data()));
  stream.avail_in = static_cast<uInt>(bytes.size());
  stream.next_out = reinterpret_cast<Bytef*>(out.data());
  stream.avail_out = static_cast<uInt>(out.size());
  const int result = deflate(&stream, Z_FINISH);
  out.resize(stream.total_out);
  deflateEnd(&stream);
  if (result != Z_STREAM_END) {
    return Error{"could not compress the report"};
  }
  return out;
}

Result<std::string> gzip_decompress(std::string_view bytes, std::size_t max_bytes) {
  z_stream stream{};
  if (inflateInit2(&stream, 15 + 32) != Z_OK) {
    return Error{"could not start reading the compressed file"};
  }
  stream.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(bytes.data()));
  stream.avail_in = static_cast<uInt>(bytes.size());
  std::string out;
  char buffer[1 << 16];
  int result = Z_OK;
  while (result != Z_STREAM_END) {
    stream.next_out = reinterpret_cast<Bytef*>(buffer);
    stream.avail_out = sizeof buffer;
    result = inflate(&stream, Z_NO_FLUSH);
    if (result != Z_OK && result != Z_STREAM_END) {
      inflateEnd(&stream);
      return Error{"the file is not a complete gzip stream"};
    }
    out.append(buffer, sizeof buffer - stream.avail_out);
    if (out.size() > max_bytes) {
      inflateEnd(&stream);
      return Error{"the file unpacks to more than the limit"};
    }
    if (result == Z_OK && stream.avail_in == 0 && stream.avail_out != 0) {
      inflateEnd(&stream);
      return Error{"the file ends early"};
    }
  }
  inflateEnd(&stream);
  return out;
}

Result<std::string> encode_report(const json& report) {
  return gzip_compress(report.dump(-1, ' ', false, json::error_handler_t::replace));
}

Result<json> decode_report(std::string_view bytes) {
  auto text = gzip_decompress(bytes);
  if (!text.ok()) {
    return text.error();
  }
  json doc = json::parse(text.value(), nullptr, false);
  if (doc.is_discarded() || !doc.is_object() || !doc.contains("librecam_problem_report")) {
    return Error{"not a LibreCam problem report"};
  }
  if (!doc["librecam_problem_report"].is_number_integer() || doc["librecam_problem_report"].get<int>() > kReportFormat) {
    return Error{"the report is of a newer format than this build reads"};
  }
  return doc;
}

Result<json> read_report(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return Error{"could not open the report"};
  }
  std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  return decode_report(bytes);
}

bool is_report_file(const std::filesystem::path& path) {
  return read_report(path).ok();
}

Status write_report(const std::filesystem::path& path, const json& report) {
  auto bytes = encode_report(report);
  if (!bytes.ok()) {
    return bytes.error();
  }
  return write_file_guarded(path, bytes.value(), OutputKind::kProject,
                            [](const std::filesystem::path& p) { return is_report_file(p); });
}

std::string describe_report(const json& report) {
  std::ostringstream s;
  const json& app = report.value("app", json::object());
  const json& plate = report.value("plate", json::object());
  const json& project = report.value("project", json::object());
  const json& limits = report.value("limits", json::object());
  s << "LibreCam problem report " << report.value("report_id", std::string("?")) << ", made "
    << report.value("created_utc", std::string("?")) << "\n";
  s << "Build: " << app.value("version", std::string("?")) << " (" << app.value("commit", std::string("?")) << ", "
    << app.value("build_type", std::string("?")) << ") on " << app.value("os", std::string("?")) << " "
    << app.value("arch", std::string("")) << "\n";
  s << "Problem: " << report.value("problem", json::object()).value("category", std::string("other"));
  if (report.value("problem", json::object()).contains("description")) {
    s << ", with your description";
  }
  s << "\n";
  s << "Plate: " << plate.value("width", 0) << " x " << plate.value("height", 0) << ", frames "
    << plate.value("first", 0) << "-" << plate.value("last", 0) << " (no image data)\n";
  s << "Project: " << project.value("trackers", json::array()).size() << " trackers, "
    << project.value("poses", json::array()).size() << " solved frames, " << project.value("points", json::array()).size()
    << " points; names replaced by numbers, paths and notes left out\n";
  s << "Flagged frames: " << report.value("flags", json::array()).size() << ", with " << limits.value("score_maps", 0)
    << " score maps (match scores, not pixels)\n";
  s << "Recent actions: " << report.value("events", json::array()).size() << "\n";
  if (report.contains("crash")) {
    s << "Crash trace: included (function names only)\n";
  }
  if (report.contains("probes")) {
    s << "Probe results: " << report["probes"].size() << "\n";
  }
  s << "World: " << report.value("world", std::string("as_solved")) << "\n";
  const auto removed = report.value("redaction", json::object()).value("removed", json::array());
  s << "Taken out: " << removed.size() << " fields\n";
  if (limits.contains("bytes")) {
    s << "Size: " << (limits["bytes"].get<double>() / 1024.0) << " KB compressed\n";
  }
  return s.str();
}

}  // namespace librecam::report
