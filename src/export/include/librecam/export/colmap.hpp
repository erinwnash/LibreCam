#pragma once

// COLMAP sparse model export: the solved camera, its intrinsics and the solved points as COLMAP's text model
// (cameras.txt, images.txt, points3D.txt), the layout Gaussian Splatting and NeRF trainers read as a dataset's
// sparse/0 folder.
//
// The cameras are PINHOLE. With a lens solved, the model describes the plate undistorted with the export's undistort
// STMap at the export's overscan: the image grows by the overscan margins, the principal point moves with them, and
// every 2D observation is undistorted through the lens. Without a lens the plate itself is described. Trainers that
// want undistorted images and a pinhole camera (most of them) then need no lens model of their own.
//
// Conventions are COLMAP's: the pose of an image is world-to-camera (quaternion w x y z, translation), the camera
// looks down +z with +x right and +y down (LibreCam's own "native" convention), and the centre of the top-left pixel
// is (0.5, 0.5), half a pixel more than LibreCam's pixel-index coordinates.
//
// Settings: "frames": [first, last]; "image_pattern": the image file name of each frame, with a run of '#' replaced by
// the frame number padded to that many digits (default "frame.####.png"; Session::export_to's "frame_offset" has
// already moved the frame numbers). The three files keep COLMAP's fixed names whatever the export is called, so write the
// export into a folder of its own (sparse/0 beside an images folder).
//
// Session::export_to also takes "masks": true for COLMAP: masks/<image name>.png from the exclusion matte (black where
// something moves in front of the scene, which COLMAP and the trainers then ignore), undistorted with the model when
// a lens is solved. Point COLMAP's --ImageReader.mask_path at that folder.

#include <Eigen/Core>
#include <array>
#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/export/exporter.hpp"

namespace librecam {

/// A COLMAP text model as read back (cameras, images and points), for checks and round trips.
struct ColmapCamera {
  int id = 0;
  std::string model;
  int width = 0;
  int height = 0;
  std::vector<double> params;
};

struct ColmapImage {
  int id = 0;
  Eigen::Vector4d qvec = Eigen::Vector4d(1, 0, 0, 0);  ///< w x y z, world to camera.
  Eigen::Vector3d tvec = Eigen::Vector3d::Zero();
  int camera_id = 0;
  std::string name;
  std::vector<Eigen::Vector2d> points2d;
  std::vector<long long> point3d_ids;  ///< -1 for an observation with no point.
};

struct ColmapPoint {
  long long id = 0;
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
  std::array<int, 3> rgb = {128, 128, 128};
  double error = 0.0;
  std::vector<std::pair<int, int>> track;  ///< (image id, index of the 2D point in that image).
};

struct ColmapModel {
  std::map<int, ColmapCamera> cameras;
  std::map<int, ColmapImage> images;
  std::map<long long, ColmapPoint> points;
};

/// The image name of a frame by the "image_pattern" rule: a run of '#' becomes the number padded to its length.
[[nodiscard]] std::string colmap_image_name(std::string_view pattern, int frame);

/// Reads the three text files (their contents). Errors name the file and the line.
[[nodiscard]] Result<ColmapModel> read_colmap_text(std::string_view cameras, std::string_view images,
                                                   std::string_view points);

/// Adds the "colmap" exporter.
[[nodiscard]] Status register_colmap_exporter(ExporterRegistry& registry);

}  // namespace librecam
