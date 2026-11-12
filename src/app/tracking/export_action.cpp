#include "tracking/export_action.hpp"

#include <algorithm>
#include <filesystem>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/track_export.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "tracking/tracker_list.hpp"

namespace librecam {

namespace {

using nlohmann::json;

Error fail(std::string message) {
  return Error{std::move(message)};
}

std::string to_lower(std::string_view s) {
  std::string out;
  out.reserve(s.size());
  for (const char c : s) {
    out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
  }
  return out;
}

}  // namespace

const char* to_string(ExportScope scope) noexcept {
  switch (scope) {
    case ExportScope::kSelected:
      return "selected";
    case ExportScope::kAll:
      return "all";
  }
  return "selected";
}

std::optional<ExportScope> parse_export_scope(std::string_view str) noexcept {
  const std::string lower = to_lower(str);
  if (lower == "selected" || lower == "export_selected") {
    return ExportScope::kSelected;
  }
  if (lower == "all" || lower == "export_all") {
    return ExportScope::kAll;
  }
  return std::nullopt;
}

const char* to_string(ExportTarget target) noexcept {
  switch (target) {
    case ExportTarget::kTracks:
      return "tracks";
    case ExportTarget::kPoints:
      return "points";
    case ExportTarget::kTracksAndPoints:
      return "tracks_and_points";
  }
  return "tracks";
}

std::optional<ExportTarget> parse_export_target(std::string_view str) noexcept {
  const std::string lower = to_lower(str);
  if (lower == "tracks" || lower == "track") {
    return ExportTarget::kTracks;
  }
  if (lower == "points" || lower == "point") {
    return ExportTarget::kPoints;
  }
  if (lower == "tracks_and_points" || lower == "both" || lower == "all") {
    return ExportTarget::kTracksAndPoints;
  }
  return std::nullopt;
}

std::optional<TrackFormat> parse_track_format(std::string_view str) noexcept {
  const std::string lower = to_lower(str);
  if (lower == "csv") return TrackFormat::kCsv;
  if (lower == "csv_wide" || lower == "wide") return TrackFormat::kCsvWide;
  if (lower == "tsv") return TrackFormat::kTsv;
  if (lower == "json") return TrackFormat::kJson;
  if (lower == "ascii" || lower == "txt") return TrackFormat::kAscii;
  if (lower == "compositor" || lower == "nuke") return TrackFormat::kCompositor;
  return std::nullopt;
}

std::optional<PointFormat> parse_point_format(std::string_view str) noexcept {
  const std::string lower = to_lower(str);
  if (lower == "csv") return PointFormat::kCsv;
  if (lower == "json") return PointFormat::kJson;
  if (lower == "ply") return PointFormat::kPly;
  if (lower == "xyz") return PointFormat::kXyz;
  if (lower == "obj") return PointFormat::kObj;
  return std::nullopt;
}

std::optional<ExportCoordinates> parse_export_coordinates(std::string_view str) noexcept {
  const std::string lower = to_lower(str);
  if (lower == "internal") return ExportCoordinates::kInternal;
  if (lower == "top_left_corner" || lower == "top_left") return ExportCoordinates::kTopLeftCorner;
  if (lower == "bottom_left_corner" || lower == "bottom_left")
    return ExportCoordinates::kBottomLeftCorner;
  return std::nullopt;
}

Result<TrackerExportResult> export_trackers(const Project& project,
                                            const TrackerExportOptions& options,
                                            const std::vector<int>& selected_ids) {
  // Determine candidate tracker IDs
  std::vector<int> candidate_ids;
  if (!options.explicit_ids.empty()) {
    candidate_ids = options.explicit_ids;
  } else if (options.scope == ExportScope::kSelected) {
    candidate_ids = selected_ids;
  } else {
    if (!project.trackers.empty()) {
      candidate_ids.reserve(project.trackers.size());
      for (const auto& t : project.trackers) {
        candidate_ids.push_back(t.id);
      }
    } else {
      candidate_ids.reserve(project.tracks.size());
      for (const auto& t : project.tracks) {
        candidate_ids.push_back(t.id);
      }
    }
  }

  // Check for known IDs in project
  std::set<int> known_ids;
  for (const auto& t : project.trackers) {
    known_ids.insert(t.id);
  }
  for (const auto& t : project.tracks) {
    known_ids.insert(t.id);
  }

  for (const int id : candidate_ids) {
    if (!known_ids.contains(id)) {
      return fail("cannot export tracker " + std::to_string(id) +
                  ": the project has no such tracker");
    }
  }

  TrackerExportResult result;

  if (candidate_ids.empty()) {
    if (options.scope == ExportScope::kSelected) {
      return fail("No trackers selected for export");
    }
    return fail("Project has no trackers to export");
  }

  // Set of solved point IDs in project
  std::set<int> solved_point_ids;
  for (const auto& pt : project.points) {
    solved_point_ids.insert(pt.track_id);
  }

  // Analyse candidates: count usable samples and check 3D points
  const auto in_range = [&](int frame) {
    return !options.frames || (frame >= options.frames->first && frame <= options.frames->last);
  };

  for (const int id : candidate_ids) {
    bool has_usable_samples = false;

    // Check project.trackers first
    const auto it_tracker = std::find_if(project.trackers.begin(), project.trackers.end(),
                                         [id](const Tracker& t) { return t.id == id; });
    if (it_tracker != project.trackers.end()) {
      for (const auto& [frame, sample] : it_tracker->samples()) {
        const bool invalid = sample.state == TrackerState::kInvalid;
        if (!in_range(frame)) continue;
        if (invalid && !options.include_invalid) continue;
        if (!it_tracker->is_enabled(frame) && !options.include_disabled) continue;
        has_usable_samples = true;
        break;
      }
    } else {
      // Check plain tracks
      const auto it_track = std::find_if(project.tracks.begin(), project.tracks.end(),
                                         [id](const Track& t) { return t.id == id; });
      if (it_track != project.tracks.end()) {
        for (const auto& obs : it_track->observations) {
          if (in_range(obs.frame)) {
            has_usable_samples = true;
            break;
          }
        }
      }
    }

    if (!has_usable_samples) {
      result.empty_track_samples.push_back(id);
    }

    if (!solved_point_ids.contains(id)) {
      result.unsolved_trackers.push_back(id);
    }
  }

  // Determine empty_trackers based on requested target
  if (options.target == ExportTarget::kTracks) {
    result.empty_trackers = result.empty_track_samples;
  } else if (options.target == ExportTarget::kPoints) {
    result.empty_trackers = result.unsolved_trackers;
  } else {
    // Both tracks and points: a tracker had nothing to export if it lacks BOTH samples and points
    std::set<int> empty_sample_set(result.empty_track_samples.begin(),
                                   result.empty_track_samples.end());
    for (const int id : result.unsolved_trackers) {
      if (empty_sample_set.contains(id)) {
        result.empty_trackers.push_back(id);
      }
    }
  }

  // Trackers that had something exported
  std::set<int> empty_set(result.empty_trackers.begin(), result.empty_trackers.end());
  for (const int id : candidate_ids) {
    if (!empty_set.contains(id)) {
      result.exported_trackers.push_back(id);
    }
  }

  // 1. Export 2D tracks if requested
  if (options.exports_tracks()) {
    ExportOptions core_track_opts;
    core_track_opts.ids = candidate_ids;
    core_track_opts.coordinates = options.coordinates;
    core_track_opts.frames = options.frames;
    core_track_opts.include_invalid = options.include_invalid;
    core_track_opts.include_disabled = options.include_disabled;

    auto track_res = export_tracks(project, options.track_format, core_track_opts);
    if (!track_res.ok()) {
      return fail(track_res.error().message);
    }
    for (auto& f : track_res.value()) {
      result.files.push_back(std::move(f));
    }
    result.tracks_exported =
        static_cast<int>(candidate_ids.size() - result.empty_track_samples.size());
  }

  // 2. Export 3D points if requested
  if (options.exports_points()) {
    std::vector<int> solved_ids_to_export;
    std::set<int> unsolved_set(result.unsolved_trackers.begin(), result.unsolved_trackers.end());
    for (const int id : candidate_ids) {
      if (!unsolved_set.contains(id)) {
        solved_ids_to_export.push_back(id);
      }
    }

    if (!solved_ids_to_export.empty()) {
      ExportOptions core_point_opts;
      core_point_opts.ids = solved_ids_to_export;
      core_point_opts.coordinates = options.coordinates;
      core_point_opts.frames = options.frames;
      core_point_opts.include_invalid = options.include_invalid;
      core_point_opts.include_disabled = options.include_disabled;

      auto point_res = export_points(project, options.point_format, core_point_opts);
      if (!point_res.ok()) {
        return fail(point_res.error().message);
      }
      result.files.push_back(std::move(point_res.value()));
      result.points_exported = static_cast<int>(solved_ids_to_export.size());
    } else {
      result.points_exported = 0;
    }
  }

  // 3. Write files to output directory if specified
  if (!options.output_directory.empty() && !result.files.empty()) {
    auto write_status = write_exported(options.output_directory, result.files);
    if (!write_status.ok()) {
      return fail(write_status.error().message);
    }
    result.files_written.reserve(result.files.size());
    for (const auto& f : result.files) {
      result.files_written.push_back(options.output_directory / f.name);
    }
  }

  return result;
}

ExportAction::ExportAction(const Project& project, const SelectionModel* selection)
    : project_(&project), selection_(selection), tracker_list_(nullptr) {}

ExportAction::ExportAction(const TrackerList& tracker_list)
    : selection_(nullptr), tracker_list_(&tracker_list) {
  if (tracker_list.trackers().empty()) {
    fallback_project_ = std::make_unique<Project>();
    project_ = fallback_project_.get();
  } else {
    fallback_project_ = std::make_unique<Project>();
    fallback_project_->trackers = tracker_list.trackers();
    project_ = fallback_project_.get();
  }
}

ExportAction::ExportAction(const Project& project, const TrackerList& tracker_list)
    : project_(&project), selection_(nullptr), tracker_list_(&tracker_list) {}

std::vector<std::string> ExportAction::context_actions() const {
  return {"Export selected", "Export all"};
}

bool ExportAction::can_export_selected() const {
  return !selected_tracker_ids().empty();
}

bool ExportAction::can_export_all() const {
  return !all_tracker_ids().empty();
}

std::vector<int> ExportAction::selected_tracker_ids() const {
  if (tracker_list_ != nullptr) {
    const auto list_sel = tracker_list_->selected_tracks();
    if (!list_sel.empty()) {
      return list_sel;
    }
    if (const auto st = tracker_list_->selected_track()) {
      return {*st};
    }
  }
  if (selection_ != nullptr) {
    if (const auto st = selection_->selected_track()) {
      return {*st};
    }
  }
  return {};
}

std::vector<int> ExportAction::all_tracker_ids() const {
  if (tracker_list_ != nullptr && !tracker_list_->trackers().empty()) {
    std::vector<int> ids;
    ids.reserve(tracker_list_->trackers().size());
    for (const auto& t : tracker_list_->trackers()) {
      ids.push_back(t.id);
    }
    return ids;
  }
  if (project_ != nullptr) {
    std::vector<int> ids;
    if (!project_->trackers.empty()) {
      ids.reserve(project_->trackers.size());
      for (const auto& t : project_->trackers) {
        ids.push_back(t.id);
      }
    } else {
      ids.reserve(project_->tracks.size());
      for (const auto& t : project_->tracks) {
        ids.push_back(t.id);
      }
    }
    return ids;
  }
  return {};
}

std::vector<int> ExportAction::resolve_tracker_ids(ExportScope scope) const {
  if (scope == ExportScope::kSelected) {
    return selected_tracker_ids();
  }
  return all_tracker_ids();
}

Result<TrackerExportResult> ExportAction::execute(const TrackerExportOptions& options) const {
  if (project_ == nullptr) {
    return fail("No active project");
  }
  return export_trackers(*project_, options, selected_tracker_ids());
}

Result<TrackerExportResult> ExportAction::export_selected(
    const TrackerExportOptions& options) const {
  TrackerExportOptions opt = options;
  opt.scope = ExportScope::kSelected;
  return execute(opt);
}

Result<TrackerExportResult> ExportAction::export_all(const TrackerExportOptions& options) const {
  TrackerExportOptions opt = options;
  opt.scope = ExportScope::kAll;
  return execute(opt);
}

Result<TrackerExportResult> ExportAction::export_tracks(ExportScope scope, TrackFormat format,
                                                        ExportCoordinates coords,
                                                        bool include_invalid, bool include_disabled,
                                                        const std::filesystem::path& dir) const {
  TrackerExportOptions opt;
  opt.scope = scope;
  opt.target = ExportTarget::kTracks;
  opt.track_format = format;
  opt.coordinates = coords;
  opt.include_invalid = include_invalid;
  opt.include_disabled = include_disabled;
  opt.output_directory = dir;
  return execute(opt);
}

Result<TrackerExportResult> ExportAction::export_points(ExportScope scope, PointFormat format,
                                                        const std::filesystem::path& dir) const {
  TrackerExportOptions opt;
  opt.scope = scope;
  opt.target = ExportTarget::kPoints;
  opt.point_format = format;
  opt.output_directory = dir;
  return execute(opt);
}

std::string ExportAction::execute_json(const std::string& json_spec) const {
  json in;
  try {
    in = json::parse(json_spec);
  } catch (const std::exception& e) {
    return json{{"success", false}, {"error", std::string("Malformed JSON: ") + e.what()}}.dump();
  }

  TrackerExportOptions opt;
  if (in.contains("scope")) {
    const auto sc = parse_export_scope(in["scope"].get<std::string>());
    if (!sc) {
      return json{{"success", false}, {"error", "Unknown scope"}}.dump();
    }
    opt.scope = *sc;
  }
  if (in.contains("target")) {
    const auto tg = parse_export_target(in["target"].get<std::string>());
    if (!tg) {
      return json{{"success", false}, {"error", "Unknown target"}}.dump();
    }
    opt.target = *tg;
  }
  if (in.contains("track_format")) {
    const auto tf = parse_track_format(in["track_format"].get<std::string>());
    if (!tf) {
      return json{{"success", false}, {"error", "Unknown track_format"}}.dump();
    }
    opt.track_format = *tf;
  }
  if (in.contains("point_format")) {
    const auto pf = parse_point_format(in["point_format"].get<std::string>());
    if (!pf) {
      return json{{"success", false}, {"error", "Unknown point_format"}}.dump();
    }
    opt.point_format = *pf;
  }
  if (in.contains("coordinates")) {
    const auto coord = parse_export_coordinates(in["coordinates"].get<std::string>());
    if (!coord) {
      return json{{"success", false}, {"error", "Unknown coordinates"}}.dump();
    }
    opt.coordinates = *coord;
  }
  if (in.contains("include_invalid")) {
    opt.include_invalid = in["include_invalid"].get<bool>();
  }
  if (in.contains("include_disabled")) {
    opt.include_disabled = in["include_disabled"].get<bool>();
  }
  if (in.contains("output_directory")) {
    opt.output_directory = in["output_directory"].get<std::string>();
  }
  if (in.contains("ids")) {
    opt.explicit_ids = in["ids"].get<std::vector<int>>();
  }
  if (in.contains("frames")) {
    const auto f = in["frames"];
    if (f.is_array() && f.size() == 2) {
      opt.frames = FrameRange{.first = f[0].get<int>(), .last = f[1].get<int>()};
    }
  }

  const auto r = execute(opt);
  if (!r.ok()) {
    return json{{"success", false}, {"error", r.error().message}}.dump();
  }

  const auto& res = r.value();
  std::vector<std::string> written;
  written.reserve(res.files_written.size());
  for (const auto& p : res.files_written) {
    written.push_back(p.string());
  }

  json files_arr = json::array();
  for (const auto& f : res.files) {
    files_arr.push_back({{"name", f.name}, {"text", f.text}});
  }

  json out = {
      {"success", true},
      {"files_written", written},
      {"files", files_arr},
      {"empty_trackers", res.empty_trackers},
      {"exported_trackers", res.exported_trackers},
      {"unsolved_trackers", res.unsolved_trackers},
      {"empty_track_samples", res.empty_track_samples},
      {"tracks_exported", res.tracks_exported},
      {"points_exported", res.points_exported},
  };
  return out.dump();
}

std::string ExportAction::export_tracks_json(const std::string& json_spec) const {
  json in = json::parse(json_spec, nullptr, false);
  if (in.is_discarded()) {
    in = json::object();
  }
  in["target"] = "tracks";
  return execute_json(in.dump());
}

std::string ExportAction::export_points_json(const std::string& json_spec) const {
  json in = json::parse(json_spec, nullptr, false);
  if (in.is_discarded()) {
    in = json::object();
  }
  in["target"] = "points";
  return execute_json(in.dump());
}

std::string ExportAction::list_supported_formats_json() const {
  json j = {
      {"track_formats", {"csv", "csv_wide", "tsv", "json", "ascii", "compositor"}},
      {"point_formats", {"csv", "json", "ply", "xyz", "obj"}},
      {"coordinates", {"internal", "top_left_corner", "bottom_left_corner"}},
      {"scopes", {"selected", "all"}},
      {"targets", {"tracks", "points", "tracks_and_points"}},
  };
  return j.dump();
}

Result<TrackerExportResult> export_tracks(const Project& project, TrackFormat format,
                                          const TrackerExportOptions& options) {
  TrackerExportOptions opt = options;
  opt.target = ExportTarget::kTracks;
  opt.track_format = format;
  return export_trackers(project, opt);
}

Result<TrackerExportResult> export_points(const Project& project, PointFormat format,
                                          const TrackerExportOptions& options) {
  TrackerExportOptions opt = options;
  opt.target = ExportTarget::kPoints;
  opt.point_format = format;
  return export_trackers(project, opt);
}

std::string export_tracks_json(const std::string& project_json, const std::string& json_spec) {
  auto prj_res = parse_project(project_json);
  if (!prj_res.ok()) {
    return json{{"success", false}, {"error", prj_res.error().message}}.dump();
  }
  ExportAction action(prj_res.value());
  return action.export_tracks_json(json_spec);
}

std::string export_points_json(const std::string& project_json, const std::string& json_spec) {
  auto prj_res = parse_project(project_json);
  if (!prj_res.ok()) {
    return json{{"success", false}, {"error", prj_res.error().message}}.dump();
  }
  ExportAction action(prj_res.value());
  return action.export_points_json(json_spec);
}

}  // namespace librecam
