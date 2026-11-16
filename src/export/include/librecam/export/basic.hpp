#pragma once

// Plain exporters (chunk 12B): the solved camera path and points as JSON and CSV, and the camera
// as a CHAN file, with readers for each so an export can be read straight back.
//
// Conventions. Our camera looks down +z with +x right and +y down (image convention). Settings:
//   "convention": "native" keeps that; "cg" turns the camera to look down -z with +y up, the
//                 convention of most 3D and compositing programs (the camera is rotated half a
//                 turn about its x axis; the world is untouched). Defaults: json and csv "native",
//                 chan "cg".
//   "frames":     [first, last], inclusive; default every solved frame.
//   "rotation_order": chan only, one of XYZ XZY YXZ YZX ZXY ZYX; default ZXY. "ZXY" means
//                 R = Rz(rz) * Rx(rx) * Ry(ry), angles in degrees.
// Rows are in frame order. Numbers carry 12 significant digits.
//
// CHAN is a bare text format: one line per frame, "frame tx ty tz rx ry rz vfov", positions in
// scene units, rotations in degrees, vfov in degrees from the vertical focal length and the image
// height. It carries no sensor size and no lens, so those are in the report beside it.

#include <Eigen/Core>
#include <sophus/se3.hpp>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/export/exporter.hpp"

namespace librecam {

/// A camera pose read back from an export.
struct CameraSample {
  int frame = 0;
  Sophus::SE3d camera_from_world;
  double vfov_deg = 0.0;  ///< Only CHAN carries it; 0 otherwise.
};

/// Adds the "json", "csv" and "chan" exporters.
[[nodiscard]] Status register_basic_exporters(ExporterRegistry& registry);

/// `native` true reads poses written with convention "native", false "cg".
[[nodiscard]] Result<std::vector<CameraSample>> read_camera_csv(std::string_view text);
[[nodiscard]] Result<std::vector<CameraSample>> read_camera_chan(std::string_view text,
                                                                 bool cg_convention,
                                                                 std::string_view rotation_order);
[[nodiscard]] Result<std::vector<CameraSample>> read_camera_json(std::string_view text);

/// Euler angles in degrees for R = R_a(first) * R_b(second) * R_c(third) where `order` names the
/// axes "a b c". The second angle is kept within +-90 degrees. Fails for an invalid order.
[[nodiscard]] Result<Eigen::Vector3d> euler_degrees(const Eigen::Matrix3d& rotation,
                                                    std::string_view order);
/// Moves each of `angles` (degrees) by whole turns so it lies within half a turn of `previous`: an
/// angle that reads 359 after 1 is -1, not a 358 degree swing. The same rotation, kept continuous.
[[nodiscard]] Eigen::Vector3d unwrap_euler_toward(const Eigen::Vector3d& previous,
                                                  const Eigen::Vector3d& angles);
[[nodiscard]] Result<Eigen::Matrix3d> rotation_from_euler(const Eigen::Vector3d& degrees,
                                                          std::string_view order);

}  // namespace librecam
