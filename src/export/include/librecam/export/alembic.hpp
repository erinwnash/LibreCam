#pragma once

// Alembic exporter (chunk 15C): the solved camera and points as an Ogawa archive, written through
// the Alembic library (BSD-3-Clause; HDF5 is not built).
//
// Conventions are those of the USD exporter: Y up, the camera looks down -z with +y up, and the
// camera is an OCamera under an OXform with one matrix per solved frame, on an acyclic time
// sampling (frame / fps seconds, so unsolved frames leave gaps rather than being invented). The
// points are an OPoints with their track ids. Focal length is in millimetres; Alembic's apertures
// and film offsets are in centimetres, and the writer converts. The lens model, its parameters and
// the scale and sensor states are user properties on the camera ("librecam").
//
// Each point also gets a locator, an OXform named track_<id> under /locators ("locators": false leaves them out).
// The ground and the proxy geometry the export was given (ExportInput::geometry) go on a layer of their own,
// /geometry: an OXform per
// object with its own pivot and an OPolyMesh under it (none for a locator), a "librecam" user property `kind` saying
// what it is.
//
// The scale of a solve is arbitrary unless a survey constraint fixed it: the report says so.
//
// Settings: "frames": [first, last]; "scale": multiply positions (default 1); "fps": the time
// base (default 24).
//
// `read_alembic` reads such an archive back with the same library's reader. FBX is not written by
// LibreCam: see docs/export/fbx-recipe.md.

#include <Eigen/Core>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/export/exporter.hpp"

namespace librecam {

struct AlembicFrame {
  double seconds = 0.0;
  Eigen::Matrix4d world_from_camera = Eigen::Matrix4d::Identity();  ///< Column-vector convention.
};

/// An object of the geometry group (the ground or a proxy), as written.
struct AlembicGeometry {
  std::string name;
  std::string kind;
  Eigen::Matrix4d world_from_local = Eigen::Matrix4d::Identity();  ///< Column-vector convention.
  std::vector<Eigen::Vector3d> points;
  std::vector<int> face_vertex_indices;  ///< Three per triangle, clockwise from the front (Alembic's way).
};

struct AlembicScene {
  double focal_length_mm = 0.0;
  double horizontal_aperture_cm = 0.0;
  double vertical_aperture_cm = 0.0;
  double horizontal_offset_cm = 0.0;
  double vertical_offset_cm = 0.0;
  std::vector<AlembicFrame> frames;
  std::vector<Eigen::Vector3d> points;
  std::vector<unsigned long long> point_ids;
  std::string lens_model;
  std::string scale_state;
  std::vector<double> lens_params;
  std::vector<std::pair<std::string, Eigen::Vector3d>> locators;  ///< Name (track_<id>) and position.
  std::vector<AlembicGeometry> geometry;
};

/// Adds the "alembic" exporter.
[[nodiscard]] Status register_alembic_exporter(ExporterRegistry& registry);

[[nodiscard]] Result<AlembicScene> read_alembic(std::string_view bytes);

}  // namespace librecam
