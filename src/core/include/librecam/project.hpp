#pragma once

#include <filesystem>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/prior.hpp"
#include "librecam/result.hpp"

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

struct FramePose {
  int frame = 0;
  Sophus::SE3d camera_from_world;
};

struct Observation {
  int frame = 0;
  Vec2 uv = Vec2::Zero();
};

struct Track {
  int id = 0;
  std::vector<Observation> observations;
};

struct PointEntry {
  int track_id = 0;
  Vec3 position = Vec3::Zero();
};

/// Project file model, schema v0.x. See docs/schema/project.v0.schema.json.
struct Project {
  CameraDef camera;
  std::vector<FramePose> poses;
  std::vector<Track> tracks;
  std::vector<PointEntry> points;
  nlohmann::json provenance = nlohmann::json::object();
  /// Named soft priors on parameter blocks, e.g. "focal_length_px". See `librecam/prior.hpp`.
  PriorMap priors;
  nlohmann::json extra = nlohmann::json::object();  ///< Unknown top-level fields.
};

inline constexpr int kProjectSchemaMajor = 0;
inline constexpr int kProjectSchemaMinor = 1;

Result<Project> parse_project(std::string_view json_text);
std::string serialize_project(const Project& project);

Result<Project> load_project(const std::filesystem::path& path);
Status save_project(const std::filesystem::path& path, const Project& project);

}  // namespace librecam
