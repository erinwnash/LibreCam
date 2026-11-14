#pragma once

// Nuke scene exporter (chunk 15A): the solved camera, the solved points and, when the project has
// a lens, the STMap nodes, as a `.nk` script.
//
// STATUS: UNVERIFIED. The syntax is written from public node documentation. No scene saved by a
// real Nuke has been compared with it yet (the owner supplies one per version into
// tests/export/golden/nuke/), so every version in the table says `verified = false`, the export
// report says so, and nothing here should be trusted until a golden file exists for that version.
//
// What is written:
//   Root       frame range, fps, the image format
//   Camera2    translate, rotate (rotation order ZXY), focal, haperture, vaperture, win_translate,
//              each animated as a curve over the solved frames (runs split at gaps)
//   Axis2      one per solved point, named "track_<id>"
//   Read, STMap  (only with a lens) the STMaps of the lens exporter, "stmap_undistort.exr" and
//              "stmap_redistort.exr", which the user writes beside the script with the lens export
// What is not written: Tracker nodes. Their node syntax cannot be guessed; plain tracker data is in
// the CSV and CHAN exports, and tracker nodes wait for a golden file.
//
// win_translate is written in units of the half image width and height; that convention is assumed
// and flagged in the report until a golden confirms it.
//
// Settings: "nuke_version": one of nuke_versions() (default the first); "frames": [first, last];
// "scale": multiply positions; "fps": default 24.

#include <string>
#include <vector>

#include "librecam/export/exporter.hpp"

namespace librecam {

struct NukeVersion {
  std::string id;  ///< "14.0": what the setting names.
  int major = 0;   ///< The header line: "version <major> <minor> v<release>".
  int minor = 0;
  int release = 0;
  bool verified = false;  ///< True only once tests/export/golden/nuke/<id>.nk exists and matches.
};

/// The supported versions, newest first. The list is a suggestion until the owner names the ones in
/// use.
[[nodiscard]] const std::vector<NukeVersion>& nuke_versions();

/// Adds the "nuke" exporter.
[[nodiscard]] Status register_nuke_exporter(ExporterRegistry& registry);

}  // namespace librecam
