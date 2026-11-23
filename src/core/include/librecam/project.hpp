#pragma once

#include <filesystem>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/prior.hpp"
#include "librecam/proxy.hpp"
#include "librecam/result.hpp"
#include "librecam/tracker.hpp"

namespace librecam {

/// Where a parameter value came from. kEstimated values are guesses and must stay flagged.
enum class ParamSource { kKnown, kEstimated, kSolved };

const char* to_string(ParamSource s);

struct CameraDef {
  int image_width = 0;
  int image_height = 0;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  ParamSource source = ParamSource::kEstimated;
  nlohmann::json extra = nlohmann::json::object();  ///< Unknown fields, preserved on round trip.
};

/// The ratio of the two focal lengths, fy / fx, that the pixels of the plate imply: 1 for square pixels, the squeeze
/// for an anamorphic plate (the lens records the scene squeezed horizontally by s, so fx = f / s and fy = f), the
/// pixel aspect for non-square video. It is kept in `camera.extra["pixel_aspect"]`, so project files carry it with no
/// schema change and older readers keep it as an unknown field. 1 when absent or not a sensible value.
[[nodiscard]] double camera_pixel_aspect(const CameraDef& camera);
/// Stores the ratio (1 removes it). Values outside 0.25 to 4 are ignored.
void set_camera_pixel_aspect(CameraDef& camera, double aspect);

/// The lens the observations were seen through (schema 1.3). Absent means an ideal plate. `params`
/// follow the model's own order and units (see `LensModel::parameters`); `source` says whether they
/// were given (kKnown), guessed or fitted from the tracks (kEstimated), or solved in a refine
/// (kSolved). A fitted lens stays flagged as an estimate.
struct ProjectLens {
  std::string model;  ///< Registry id, e.g. "brown_conrady".
  int version = 1;
  std::vector<double> params;
  ParamSource source = ParamSource::kEstimated;
};

struct FramePose {
  int frame = 0;
  Sophus::SE3d camera_from_world;
};

struct Observation {
  int frame = 0;
  Vec2 uv = Vec2::Zero();
  /// One-sigma position uncertainty in pixels from the tracker; 0 when not measured.
  double sigma_px = 0.0;
};

/// How much the solve leans on one observation, next to the track's own weight: 1 for a position
/// good to about a tenth of a pixel or when it was not measured, less as the uncertainty grows, never
/// under a quarter. It only lowers a weight; a clean match is not trusted more than a normal one.
[[nodiscard]] inline double observation_weight(double sigma_px) {
  constexpr double kReference = 0.15;
  if (!(sigma_px > kReference)) {
    return 1.0;
  }
  return sigma_px >= 4.0 * kReference ? 0.25 : kReference / sigma_px;
}

struct Track {
  int id = 0;
  std::vector<Observation> observations;
  /// How hard the fit leans on this track (schema 1.4). It multiplies the track's pixel residuals
  /// in the bundle adjustment: 1 is a normal track, 0.5 a doubtful one, and 0 keeps it in the
  /// project but out of the solve altogether.
  double weight = 1.0;
};

struct PointEntry {
  int track_id = 0;
  Vec3 position = Vec3::Zero();
};

/// Project file model, schema v1.x. See docs/schema/project.v1.schema.json. Files of schema v0.x
/// (docs/schema/project.v0.schema.json) are read as well: v1 only adds `trackers`, so a v0 file
/// migrates to a v1 project without trackers and is written back as v1.
struct Project {
  CameraDef camera;
  std::vector<FramePose> poses;
  std::vector<Track> tracks;
  /// Editable trackers (schema v1). `tracks` stays the plain observation list solvers read.
  std::vector<Tracker> trackers;
  std::vector<PointEntry> points;
  nlohmann::json provenance = nlohmann::json::object();
  /// Named soft priors on parameter blocks, e.g. "focal_length_px". See `librecam/prior.hpp`.
  PriorMap priors;
  /// How frames become the single-channel images the trackers see; unset means the default luma.
  std::optional<ProxySpec> proxy;
  /// Lens distortion of the plate (schema 1.3); unset means an ideal, undistorted plate.
  std::optional<ProjectLens> lens;
  nlohmann::json extra = nlohmann::json::object();  ///< Unknown top-level fields.
};

inline constexpr int kProjectSchemaMajor = 1;
inline constexpr int kProjectSchemaMinor = 4;
/// Oldest major this build still reads (and migrates on load).
inline constexpr int kProjectSchemaOldestMajor = 0;

/// Observations of the frames a solve may use (not invalid, not disabled), as a plain track.
[[nodiscard]] Track to_track(const Tracker& tracker);

Result<Project> parse_project(std::string_view json_text);
std::string serialize_project(const Project& project);

Result<Project> load_project(const std::filesystem::path& path);
Status save_project(const std::filesystem::path& path, const Project& project);

/// Scene units: one world unit is one of these. "m" (the default), "cm", "mm", "ft" or "in". Kept in the
/// project's extra fields as "units", so older readers keep it untouched.
inline constexpr std::string_view kSceneUnits[] = {"m", "cm", "mm", "ft", "in"};
/// Metres in one unit, or 0 for a unit this build does not know.
[[nodiscard]] constexpr double meters_per_unit(std::string_view unit) {
  if (unit == "m") return 1.0;
  if (unit == "cm") return 0.01;
  if (unit == "mm") return 0.001;
  if (unit == "ft") return 0.3048;
  if (unit == "in") return 0.0254;
  return 0.0;
}
/// The project's scene units ("m" when none is set, or the one set is not known).
[[nodiscard]] inline std::string project_units(const Project& project) {
  const nlohmann::json unit = project.extra.value("units", nlohmann::json("m"));
  return unit.is_string() && meters_per_unit(unit.get<std::string>()) > 0.0 ? unit.get<std::string>() : "m";
}

}  // namespace librecam
