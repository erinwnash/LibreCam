#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/track_export.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"

namespace librecam {

class TrackerList;

/// Scope of trackers to export.
enum class ExportScope : std::uint8_t {
  kSelected = 0,  ///< Export only selected trackers.
  kAll = 1,       ///< Export all trackers in the project.
};

[[nodiscard]] const char* to_string(ExportScope scope) noexcept;
[[nodiscard]] std::optional<ExportScope> parse_export_scope(std::string_view str) noexcept;

/// Target data to export (points can be exported with or without trackers).
enum class ExportTarget : std::uint8_t {
  kTracks = 0,           ///< 2D tracks only.
  kPoints = 1,           ///< Solved 3D points only (without trackers).
  kTracksAndPoints = 2,  ///< Both 2D tracks and solved 3D points.
};

[[nodiscard]] const char* to_string(ExportTarget target) noexcept;
[[nodiscard]] std::optional<ExportTarget> parse_export_target(std::string_view str) noexcept;

[[nodiscard]] std::optional<TrackFormat> parse_track_format(std::string_view str) noexcept;
[[nodiscard]] std::optional<PointFormat> parse_point_format(std::string_view str) noexcept;
[[nodiscard]] std::optional<ExportCoordinates> parse_export_coordinates(
    std::string_view str) noexcept;

/// Configuration options for the export action.
struct TrackerExportOptions {
  ExportScope scope = ExportScope::kSelected;
  ExportTarget target = ExportTarget::kTracks;
  TrackFormat track_format = TrackFormat::kCsv;
  PointFormat point_format = PointFormat::kCsv;
  ExportCoordinates coordinates = ExportCoordinates::kInternal;
  std::optional<FrameRange> frames = std::nullopt;
  bool include_invalid = false;
  bool include_disabled = false;
  std::filesystem::path output_directory{};
  std::vector<int> explicit_ids{};

  [[nodiscard]] bool exports_tracks() const noexcept {
    return target == ExportTarget::kTracks || target == ExportTarget::kTracksAndPoints;
  }
  [[nodiscard]] bool exports_points() const noexcept {
    return target == ExportTarget::kPoints || target == ExportTarget::kTracksAndPoints;
  }
};

/// Result of executing an export action.
/// Reports files written, in-memory generated files, and any selected tracker that had nothing to
/// export.
struct TrackerExportResult {
  bool success = true;
  std::string error;
  std::vector<ExportedFile> files{};
  std::vector<std::filesystem::path> files_written{};
  std::vector<int> empty_trackers{};       ///< Selected trackers that yielded nothing to export.
  std::vector<int> exported_trackers{};    ///< Trackers with at least one exported sample or point.
  std::vector<int> unsolved_trackers{};    ///< Trackers requested for points but not solved.
  std::vector<int> empty_track_samples{};  ///< Trackers requested for tracks but having no valid
                                           ///< samples.
  int tracks_exported = 0;
  int points_exported = 0;

  [[nodiscard]] bool ok() const noexcept {
    return success;
  }
  [[nodiscard]] bool has_empty_trackers() const noexcept {
    return !empty_trackers.empty();
  }
  [[nodiscard]] std::vector<std::string> written_file_paths() const {
    std::vector<std::string> paths;
    paths.reserve(files_written.size());
    for (const auto& p : files_written) {
      paths.push_back(p.string());
    }
    return paths;
  }
};

/// Low-level function to export tracker and point data for a project.
[[nodiscard]] Result<TrackerExportResult> export_trackers(
    const Project& project, const TrackerExportOptions& options,
    const std::vector<int>& selected_ids = {});

/// Context action controller for exporting from UI panels (tracker list and timeline).
class ExportAction {
 public:
  explicit ExportAction(const Project& project, const SelectionModel* selection = nullptr);
  explicit ExportAction(const TrackerList& tracker_list);
  ExportAction(const Project& project, const TrackerList& tracker_list);

  [[nodiscard]] const Project& project() const noexcept {
    return *project_;
  }
  [[nodiscard]] const SelectionModel* selection() const noexcept {
    return selection_;
  }

  // --- Context action queries (Requirement 1) ---
  [[nodiscard]] std::vector<std::string> context_actions() const;
  [[nodiscard]] bool can_export_selected() const;
  [[nodiscard]] bool can_export_all() const;

  // --- Target tracker ID resolution ---
  [[nodiscard]] std::vector<int> selected_tracker_ids() const;
  [[nodiscard]] std::vector<int> all_tracker_ids() const;
  [[nodiscard]] std::vector<int> resolve_tracker_ids(ExportScope scope) const;

  // --- Execution ---
  [[nodiscard]] Result<TrackerExportResult> execute(const TrackerExportOptions& options) const;
  [[nodiscard]] Result<TrackerExportResult> export_selected(
      const TrackerExportOptions& options = {}) const;
  [[nodiscard]] Result<TrackerExportResult> export_all(
      const TrackerExportOptions& options = {}) const;

  // --- Convenience helpers ---
  [[nodiscard]] Result<TrackerExportResult> export_tracks(
      ExportScope scope, TrackFormat format,
      ExportCoordinates coords = ExportCoordinates::kInternal, bool include_invalid = false,
      bool include_disabled = false, const std::filesystem::path& dir = {}) const;

  [[nodiscard]] Result<TrackerExportResult> export_points(
      ExportScope scope, PointFormat format, const std::filesystem::path& dir = {}) const;

  // --- Python / Scripting API (Requirement 3) ---
  [[nodiscard]] std::string execute_json(const std::string& json_spec) const;
  [[nodiscard]] std::string export_tracks_json(const std::string& json_spec) const;
  [[nodiscard]] std::string export_points_json(const std::string& json_spec) const;
  [[nodiscard]] std::string list_supported_formats_json() const;

 private:
  const Project* project_{nullptr};
  const SelectionModel* selection_{nullptr};
  const TrackerList* tracker_list_{nullptr};
  std::unique_ptr<Project> fallback_project_{nullptr};
};

/// Python-scriptable free functions (Requirement 3)
[[nodiscard]] Result<TrackerExportResult> export_tracks(const Project& project,
                                                        TrackFormat format = TrackFormat::kCsv,
                                                        const TrackerExportOptions& options = {});

[[nodiscard]] Result<TrackerExportResult> export_points(const Project& project,
                                                        PointFormat format = PointFormat::kCsv,
                                                        const TrackerExportOptions& options = {});

[[nodiscard]] std::string export_tracks_json(const std::string& project_json,
                                             const std::string& json_spec = "{}");

[[nodiscard]] std::string export_points_json(const std::string& project_json,
                                             const std::string& json_spec = "{}");

}  // namespace librecam

namespace LibreCam {
using librecam::ExportAction;
using librecam::ExportCoordinates;
using librecam::ExportScope;
using librecam::ExportTarget;
using librecam::PointFormat;
using librecam::TrackerExportOptions;
using librecam::TrackerExportResult;
using librecam::TrackFormat;
}  // namespace LibreCam
