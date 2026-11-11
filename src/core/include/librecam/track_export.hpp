#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Where pixel positions are measured from in an exported file.
///   kInternal          top-left, the centre of the top-left pixel is (0, 0) (as in the project)
///   kTopLeftCorner     top-left, the top-left corner of the image is (0, 0)
///   kBottomLeftCorner  bottom-left, the bottom-left corner is (0, 0), y up: the usual convention
///                      of compositors. x' = x + 0.5, y' = height - (y + 0.5).
enum class ExportCoordinates { kInternal, kTopLeftCorner, kBottomLeftCorner };

const char* to_string(ExportCoordinates c);

/// Formats for 2D tracker data.
///   kCsv          one row per track and frame: track,name,frame,x,y,state,quality
///   kCsvWide      one row per frame, an x and a y column per track
///   kTsv          as kCsv, tab separated
///   kJson         tracks with their samples, and the conventions used
///   kAscii        one file per track: "frame x y" lines, '#' comments
///   kCompositor   Nuke-compatible ASCII: one file holding every track as "# track <name>" blocks
///   of
///                 "frame x y" lines in the bottom-left corner convention, for pasting or
///                 importing into Nuke and other compositors
enum class TrackFormat { kCsv, kCsvWide, kTsv, kJson, kAscii, kCompositor };

/// Formats for 3D points.
///   kCsv   track,name,x,y,z      kJson   points with conventions      kPly   ASCII PLY vertices
///   kXyz   "x y z" lines         kObj    "v x y z" lines
enum class PointFormat { kCsv, kJson, kPly, kXyz, kObj };

const char* to_string(TrackFormat f);
const char* to_string(PointFormat f);
[[nodiscard]] std::string extension_of(TrackFormat f);
[[nodiscard]] std::string extension_of(PointFormat f);

struct ExportOptions {
  /// Tracker ids to export (the selection). Empty exports all. An id the project lacks is an error.
  std::vector<int> ids;
  ExportCoordinates coordinates = ExportCoordinates::kInternal;
  /// Frames to export (inclusive); unset exports every frame.
  std::optional<FrameRange> frames;
  /// Include frames whose result is invalid, or that the user disabled. Off by default.
  bool include_invalid = false;
  bool include_disabled = false;
};

struct ExportedFile {
  std::string name;  ///< File name without a directory.
  std::string text;
};

/// 2D tracker data. Trackers are used when the project has them, otherwise its plain tracks.
[[nodiscard]] Result<std::vector<ExportedFile>> export_tracks(const Project& project,
                                                              TrackFormat format,
                                                              const ExportOptions& options = {});

/// 3D points of the solved trackers (the selection, or all). Coordinates do not apply.
[[nodiscard]] Result<ExportedFile> export_points(const Project& project, PointFormat format,
                                                 const ExportOptions& options = {});

/// Writes the files into `directory` (created if needed); existing files of the same name are
/// replaced. Names are checked to stay inside the directory.
[[nodiscard]] Status write_exported(const std::filesystem::path& directory,
                                    const std::vector<ExportedFile>& files);

}  // namespace librecam
