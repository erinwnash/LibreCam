#pragma once

// The ML plugin boundary (docs/ml/plugins.md). LibreCam bundles no model and links no inference runtime: a model
// runs in a program the person installs (Python with ONNX Runtime, say), described by a manifest, run as a separate
// process, fed frames and read back through JSON. What comes back is a proposal: trackers marked estimated, in an
// object group of their own, never used by the camera solve unless the person moves them there.
//
// The rules (docs/future-roadmap.md, "Optional neural and ML features"):
//  - The licence of the plugin's code and of the model's weights are both read from the manifest and checked against
//    a list of permissive licences before the plugin is even listed. A non-commercial, no-derivatives, unknown or
//    missing licence refuses the plugin, with the reason shown. The person remains responsible for the licence being
//    true; the check stops the plainly unusable ones.
//  - When the manifest gives the weights' SHA-256, the file must match it.
//
// The first kind of plugin is "landmarks": named points per frame (a face's landmarks for head tracking, a car's
// wheel hubs, a body's joints). Landmarks marked rigid can come with a template, their positions on a mean shape:
// those become known points of the object, so the hard-surface solve (rigid_object.hpp) places the object from them.
//
// Manifest (librecam-ml.json in the plugin's folder):
//   { "protocol": 1, "id": "vendor.head_landmarks", "name": "...", "kind": "landmarks",
//     "command": ["python3", "run.py"],               // run in the plugin's folder; "python3" is found on the PATH
//     "code_licence": "MIT",
//     "model": { "name": "...", "licence": "Apache-2.0", "source": "https://...", "file": "models/face.onnx",
//                "sha256": "..." },
//     "landmarks": [ { "name": "nose_tip", "rigid": true, "template": [0, 0, 0] }, ... ],
//     "template_units": "cm" }
//
// Request (the plugin's standard input, one JSON document):
//   { "protocol": 1, "image_width": 1920, "image_height": 1080, "region": [x0, y0, x1, y1] or null,
//     "frames": [ { "frame": 1001, "path": "/abs/plate.1001.exr" }, ... ] }
// Answer (its standard output, one JSON document): pixel centres at whole numbers (as OpenCV), y down:
//   { "protocol": 1, "frames": [ { "frame": 1001, "landmarks": [ { "name": "nose_tip", "x": 812.4, "y": 430.1,
//     "confidence": 0.93 } ] } ] }

#include <array>
#include <filesystem>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/result.hpp"
#include "librecam/tracker.hpp"

namespace librecam {

inline constexpr int kMlProtocol = 1;
inline constexpr const char* kMlManifestName = "librecam-ml.json";

struct LicenceVerdict {
  bool allowed = false;
  std::string reason;  ///< Why not; empty when allowed.
};
/// Whether an SPDX licence expression may be used: every licence in it on the permissive list (an "OR" needs one
/// allowed branch, an "AND" all of them). Non-commercial (NC), no-derivatives (ND), research-only and unknown
/// licences are refused.
[[nodiscard]] LicenceVerdict check_licence(const std::string& spdx);

struct MlLandmark {
  std::string name;
  bool rigid = false;
  std::optional<Vec3> template_position;  ///< On the mean shape, in template_units.
};

struct MlPlugin {
  std::string id;
  std::string name;
  std::string kind;  ///< "landmarks"
  std::vector<std::string> command;
  std::filesystem::path folder;  ///< Where the manifest is; the command runs here.
  std::string code_licence;
  std::string model_name;
  std::string model_licence;
  std::string model_source;
  std::filesystem::path model_file;  ///< Absolute; empty when the manifest names none.
  std::string model_sha256;
  std::vector<MlLandmark> landmarks;
  std::string template_units = "m";
};

/// Reads and checks a manifest (licences included; the weights' checksum when given). Errors say what is wrong.
[[nodiscard]] Result<MlPlugin> parse_ml_manifest(const nlohmann::json& manifest, const std::filesystem::path& folder);

struct MlDiscovery {
  std::vector<MlPlugin> plugins;
  std::vector<std::pair<std::filesystem::path, std::string>> refused;  ///< Manifest, why.
};
/// Every plugin in the folders directly under `root` (each with a librecam-ml.json), sorted by name.
[[nodiscard]] MlDiscovery discover_ml_plugins(const std::filesystem::path& root);

struct MlFrame {
  int frame = 0;
  std::filesystem::path path;
};
[[nodiscard]] nlohmann::json ml_request(const std::vector<MlFrame>& frames, int image_width, int image_height,
                                        const std::optional<std::array<double, 4>>& region);

struct LandmarkSample {
  Vec2 position = Vec2::Zero();
  double confidence = 1.0;
};
struct LandmarkResult {
  std::map<std::string, std::map<int, LandmarkSample>> tracks;  ///< Landmark name -> frame -> sample.
};
/// Reads a plugin's answer. Landmarks the manifest does not name, and non-finite positions, are errors: a plugin
/// that answers what it did not promise is not trusted with the rest.
[[nodiscard]] Result<LandmarkResult> parse_landmark_answer(const nlohmann::json& answer, const MlPlugin& plugin,
                                                           int image_width, int image_height);

struct LandmarkTrackerOptions {
  double min_confidence = 0.5;  ///< Samples below this are left out.
  bool rigid_only = true;       ///< Only the landmarks the manifest marks rigid.
  int min_samples = 3;          ///< A landmark seen on fewer frames makes no tracker.
};
/// Trackers for the landmarks (ids from `first_id` up, in `group`), each sample a tracked result. Named
/// "<landmark> (<plugin name>)".
[[nodiscard]] std::vector<Tracker> landmark_trackers(const LandmarkResult& result, const MlPlugin& plugin,
                                                     int first_id, int group, const LandmarkTrackerOptions& options = {});
/// The template of the rigid landmarks, by landmark name, converted to `scene_units` (empty when there is none, or a
/// unit is unknown).
[[nodiscard]] std::map<std::string, Vec3> landmark_template(const MlPlugin& plugin, const std::string& scene_units);

}  // namespace librecam
