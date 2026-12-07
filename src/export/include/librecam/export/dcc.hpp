#pragma once

// Importer scripts for three 3D packages (chunk 12F): the solved camera, its lens setup where the
// package supports one, and the solved points. Each exporter writes one script that the user runs
// inside the package.
//
// The scripts are generated from documented scripting interfaces and have NOT been run inside
// the packages: every report says target_verified = false until someone does. What is tested
// here is the maths (a point seen through the exported camera lands on the pixel the solve says),
// and that the Python scripts compile.
//
// The camera is baked per frame: position, and rotation as Euler angles in the order the package
// uses, with angles unwrapped between frames so interpolation never takes the long way round. The
// world is turned to the package's up axis; the camera is turned to look down -z with +y up
// (`convention` "cg" of librecam/export/basic.hpp). Focal length in mm needs a sensor width, so
// the filmback's state is carried into the report: an estimated sensor gives a focal length that
// is only as good as the guess.
//
// A lens distortion model is recorded in the script as data (a comment and, where the package
// allows, a custom property); none of the three renders it natively, so use the STMaps from the
// lens exporter to undistort the plate.
//
// Settings: "frames": [first, last]; "scale": multiply positions (default 1); "keys": "linear" (default) or
// "spline". Linear keys follow the solved path exactly between frames, which matters where motion blur samples
// between them; "spline" leaves the package's default interpolation, which can overshoot slightly.

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "librecam/export/exporter.hpp"

namespace librecam {

enum class DccApp : std::uint8_t { kBlender, kMaya, kHoudini };

[[nodiscard]] const char* to_string(DccApp app);

struct DccFrame {
  int frame = 0;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d rotation_deg = Eigen::Vector3d::Zero();  ///< In the package's order, see below.
  /// The focal length on this frame in mm: the camera's, or the zoom curve's (ExportInput::zoom) on a zoom.
  double focal_mm = 0.0;
};

/// A moving object (ExportInput::moving_objects) in the package's axes: a transform keyed per frame (position and
/// angles as for the camera, focal_mm unused) with the object's points under it, in its own frame, scaled.
struct DccMovingObject {
  std::string name;
  std::vector<DccFrame> frames;
  std::vector<std::pair<int, Eigen::Vector3d>> points;
};

struct DccCamera {
  DccApp app = DccApp::kBlender;
  int width = 0;
  int height = 0;
  double focal_mm = 0.0;
  double sensor_width_mm = 0.0;
  double sensor_height_mm = 0.0;
  /// Where the optical axis meets the image, as an offset from the centre in pixels (+x right,
  /// +y down). Blender takes it as lens shift; the other two scripts leave it out and say so.
  double principal_offset_x_px = 0.0;
  double principal_offset_y_px = 0.0;
  std::vector<DccFrame> frames;
  std::vector<std::pair<int, Eigen::Vector3d>> points;  ///< Track id, position in package axes.
  /// How a world point became a package one: scale * (world * x). Geometry goes through the same.
  Eigen::Matrix3d world = Eigen::Matrix3d::Identity();
  double scale = 1.0;
  /// Key the camera with linear interpolation (the "keys" setting); false leaves the package's default spline.
  bool linear_keys = true;
  std::vector<DccMovingObject> objects;
};

/// The transform of an object (ExportGeometry::world_from_local) in the package's axes and scale, so it lands on the
/// camera and points as they were baked.
[[nodiscard]] Eigen::Matrix4d dcc_object_matrix(const DccCamera& camera, const Eigen::Matrix4d& world_from_local);

/// True when the focal length changes over the frames (a zoom): the scripts then key it.
[[nodiscard]] inline bool dcc_focal_animated(const DccCamera& camera) {
  for (const DccFrame& f : camera.frames) {
    if (std::abs(f.focal_mm - camera.focal_mm) > 1e-9 * std::max(1.0, camera.focal_mm)) {
      return true;
    }
  }
  return false;
}

/// The rotation order the package's Euler angles use, as for `euler_degrees`: R = Ra*Rb*Rc.
[[nodiscard]] const char* dcc_rotation_order(DccApp app);
/// The export's check file (<name>_<exporter>_check.json): for a sample of frames, solved points in the package's
/// axes as written, and where LibreCam's solved camera puts each on the plate (pixels from the top-left corner of the
/// image, pinhole, no lens). The tools/verify scripts project the same points with the package's own camera code and
/// report the difference, which is how an export is verified in the real package. `camera` is the camera's name there.
[[nodiscard]] ExportFile dcc_check_file(const ExportInput& input, const DccCamera& camera, const std::string& exporter_id,
                                        const std::string& camera_name);
/// A frame's angles about X, Y and Z (what a package's rotateX/Y/Z, rx/ry/rz or rotation_euler take): rotation_deg
/// holds them in the order dcc_rotation_order names (Z, Y, X), not X, Y, Z.
[[nodiscard]] inline Eigen::Vector3d dcc_rotation_xyz(const DccFrame& frame, DccApp app) {
  const char* order = dcc_rotation_order(app);
  Eigen::Vector3d out = Eigen::Vector3d::Zero();
  for (int i = 0; i < 3; ++i) {
    out[order[i] - 'X'] = frame.rotation_deg[i];
  }
  return out;
}
/// Maps a point of the exported world (ExportInput::up_axis says whether +Y or +Z is up in it) to the package's
/// world axes (a proper rotation): the identity when the package has the same up (Y: Maya, Houdini, Nuke, USD,
/// Alembic; Z: Blender), else the quarter turn about X that keeps the ground at the bottom.
[[nodiscard]] Eigen::Matrix3d dcc_world_from_native(DccApp app, char up_axis = 'y');

[[nodiscard]] Result<DccCamera> bake_dcc_camera(const ExportInput& input, DccApp app,
                                                const nlohmann::json& settings);

/// Adds "blender", "maya" and "houdini".
[[nodiscard]] Status register_dcc_exporters(ExporterRegistry& registry);

}  // namespace librecam
