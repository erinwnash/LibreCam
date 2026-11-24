#pragma once

// Problem reports: one file a user makes and sends by hand, holding what is needed to see and replay a problem and
// none of the shot's pixels or names. See docs/report/README.md (what is in it and what never is) and
// docs/report/format.md (the format).
//
// The file is a single JSON document, gzip-compressed: `gunzip -c report.lcreport` shows every byte of it. It holds
// the build and the machine (no host or user name), the problem as the user put it, the plate's size and frame range,
// the project with every name, path and note taken out, per-tracker summaries, score maps and patch statistics at the
// flagged frames, and the flight recorder. Before it is written every string in it is checked: anything that looks
// like a path, an address or a web link is replaced and listed under "redaction", and the report is refused if any is
// left.

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/report/flags.hpp"
#include "librecam/report/flight_recorder.hpp"
#include "librecam/result.hpp"
#include "librecam/track/zncc.hpp"

namespace librecam::report {

inline constexpr int kReportFormat = 1;
inline constexpr std::string_view kReportExtension = ".lcreport";
/// The kinds of problem a report can be about.
inline constexpr std::string_view kCategories[] = {"tracking", "solve", "lens", "export", "crash",
                                                   "performance", "interface", "other"};

/// The address users are asked to send reports to (LIBRECAM_REPORT_EMAIL at build time, ping@hifx.io by default).
/// LibreCam never sends anything itself; this is only shown.
[[nodiscard]] std::string_view report_contact();

/// The build and the machine. Nothing in it names a person, a host or a place on disk.
struct Environment {
  std::string version;
  std::string commit;
  std::string build_type;
  std::string compiler;
  std::string os;
  std::string os_release;
  std::string arch;
  std::string cpu;
  int cores = 0;
  double memory_gb = 0.0;
  std::string qt;   ///< Filled in by the window application.
  std::string gpu;  ///< Filled in when a GPU is in use.
};

/// This build on this machine.
[[nodiscard]] Environment current_environment();

struct Problem {
  std::string category = "other";  ///< One of kCategories.
  /// What the user wrote, if anything. Paths and addresses in it are replaced; read it back before sending.
  std::string description;
  int frame = -1;             ///< The frame the problem shows on, -1 when none was given.
  std::vector<int> trackers;  ///< Trackers the problem is about, empty when none were picked.
};

/// The tracking image of a frame, as the tracker sees it. Used only to measure score maps and patch statistics.
using FrameSource = std::function<Result<track::GrayImage>(int frame)>;

struct ReportInput {
  const Project* project = nullptr;  ///< Required.
  Problem problem;
  Environment environment;
  int first_frame = 0;
  int last_frame = -1;
  double fps = 0.0;
  std::string plate_format;  ///< The plate files' extension, e.g. "exr".
  std::string input_space;   ///< The colour space the plate is read as.
  const FlightRecorder* events = nullptr;
  FrameSource frames;  ///< Unset: no score maps or patch statistics.
  /// Per tracker id, per frame, the solve's reprojection error in pixels (empty without a solve).
  std::map<int, std::map<int, double>> errors;
  /// What the last solve said (numbers and codes). The report adds "track_errors": per track, the median and largest
  /// error and the frames over a pixel.
  nlohmann::json solve = nlohmann::json::object();
  nlohmann::json crash = nlohmann::json::object();  ///< A crash trace of the last run, when there was one.
  nlohmann::json probes = nlohmann::json::array();  ///< Results of local probes (see docs/report/probes.md).
};

struct ReportOptions {
  bool score_maps = true;
  int max_score_maps = 400;
  int max_search_half = 40;  ///< A larger search box is measured over its middle part.
  /// Move, turn and scale the solved scene by a random amount. Solving does not depend on where the world sits, so
  /// a replay comes out the same; it hides the layout of the set. Off by default: it drops what is placed in world
  /// coordinates (ground, survey points, dummies) and hides an upside-down scene.
  bool randomise_world = false;
  std::size_t max_bytes = 25u * 1024u * 1024u;  ///< Compressed; score maps are dropped, least telling first, to fit.
  FlagOptions flags;
  std::uint64_t seed = 0;  ///< For the report id and the random world; 0 picks one.
};

/// Makes a report. An error when no project is given, or when something identifying is left after cleaning.
[[nodiscard]] Result<nlohmann::json> build_report(const ReportInput& input, const ReportOptions& options = {});

/// The project as a report carries it: names replaced by ids, paths, notes, labels and unknown fields left out,
/// tracker positions rounded to 1e-4 px. `removed` gets what was taken out.
[[nodiscard]] nlohmann::json anonymised_project(const Project& project, std::vector<std::string>* removed = nullptr);

/// Every string in `value` that looks like a file path, an e-mail address or a web link: (location, text).
[[nodiscard]] std::vector<std::pair<std::string, std::string>> find_identifying(const nlohmann::json& value);
/// The text with path-like, address-like and link-like parts replaced by "<removed>".
[[nodiscard]] std::string scrub_text(std::string_view text);

[[nodiscard]] Result<std::string> gzip_compress(std::string_view bytes);
/// Refuses output over `max_bytes`, so a crafted file cannot exhaust memory.
[[nodiscard]] Result<std::string> gzip_decompress(std::string_view bytes, std::size_t max_bytes = 512u << 20);

[[nodiscard]] Result<std::string> encode_report(const nlohmann::json& report);
[[nodiscard]] Result<nlohmann::json> decode_report(std::string_view bytes);
[[nodiscard]] Result<nlohmann::json> read_report(const std::filesystem::path& path);
/// Writes through the output guard: a new file, or one that is already a report.
[[nodiscard]] Status write_report(const std::filesystem::path& path, const nlohmann::json& report);
[[nodiscard]] bool is_report_file(const std::filesystem::path& path);

/// What the report holds, in plain lines, for the user to read before sending it.
[[nodiscard]] std::string describe_report(const nlohmann::json& report);

}  // namespace librecam::report
