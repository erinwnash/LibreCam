#pragma once

// USD exporter (chunk 15B): the solved camera, points and lens as a `.usda` text file written by
// our own writer. No USD library is linked.
//
// Conventions. The file is Y up with metersPerUnit 1, the camera looks down -z with +y up, and the
// camera transform is baked per frame as a matrix4d time sample (USD's row-vector layout: the
// translation is the last row). The solve is gauge-free, so the scale is arbitrary unless a
// survey constraint fixed it: the file says so (`librecam:scale_state`), and the report warns.
// Focal length and apertures are in millimetres. The principal point is carried as the aperture
// offsets. The lens model and its parameters are custom attributes with their provenance; USD's
// camera has no distortion, so undistort the plate with the STMaps from the lens exporter.
//
// Each point also gets a locator, an Xform named track_<id> under /LibreCam/locators ("locators": false leaves them
// out). The ground and the proxy geometry the export was given (ExportInput::geometry) go on a layer of their own,
// /LibreCam/geometry: an
// Xform per object with its own pivot and a Mesh under it (none for a locator), `librecam:kind` saying what it is.
//
// Settings: "frames": [first, last]; "scale": multiply positions (default 1); "fps": the file's
// timeCodesPerSecond (default 24).
//
// `read_usda` is a minimal reader for the files this writer produces. It is not a USD parser: it
// proves the structure in tests, and the independent check is tools/gate/usd_reader_check.py.

#include <Eigen/Core>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/export/exporter.hpp"

namespace librecam {

struct UsdCameraFrame {
  double time = 0.0;
  Eigen::Matrix4d world_from_camera = Eigen::Matrix4d::Identity();  ///< Column-vector convention.
};

/// The locator of a point, under /LibreCam/locators.
struct UsdLocator {
  std::string name;
  int track_id = -1;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
};

/// An object of the geometry scope (the ground or a proxy), as written.
struct UsdGeometry {
  std::string name;
  std::string kind;
  Eigen::Matrix4d world_from_local = Eigen::Matrix4d::Identity();  ///< Column-vector convention.
  std::vector<Eigen::Vector3d> points;
  std::vector<int> face_vertex_indices;  ///< Three per triangle.
};

struct UsdScene {
  std::string up_axis;
  double meters_per_unit = 0.0;
  double focal_length_mm = 0.0;
  double horizontal_aperture_mm = 0.0;
  double vertical_aperture_mm = 0.0;
  double horizontal_offset_mm = 0.0;
  double vertical_offset_mm = 0.0;
  std::vector<UsdCameraFrame> frames;
  std::vector<Eigen::Vector3d> points;
  std::vector<int> track_ids;
  std::string lens_model;
  std::string scale_state;
  std::vector<UsdLocator> locators;
  std::vector<UsdGeometry> geometry;
};

/// Adds the "usd" exporter.
[[nodiscard]] Status register_usd_exporter(ExporterRegistry& registry);

[[nodiscard]] Result<UsdScene> read_usda(std::string_view text);

}  // namespace librecam
