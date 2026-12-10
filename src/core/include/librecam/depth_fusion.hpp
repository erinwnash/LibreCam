// A rough scene from a depth pass after the solve (docs/future/depth-passes.md, step 5): each frame's depth is made to
// agree with the solve (the per-frame fit of step 2), unprojected through that frame's solved camera into the world,
// and fused over the frames in a voxel grid. A surface seen in several frames stays; something seen in too few (a moving
// person, a flicker) is dropped. Depth edges are not trusted. The result is a rough cloud, the ground it finds, and an
// export. Everything is an estimate: never a measurement, and its size is the solve's unless a scale is given.

#pragma once

#include <array>
#include <functional>
#include <string>
#include <vector>

#include "librecam/depth_align.hpp"
#include "librecam/depth_pass.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/track_export.hpp"

namespace librecam {

struct FusionOptions {
  /// Every n-th pixel of the pass in each direction is used.
  int pixel_stride = 4;
  /// Voxel edge in solve units; 0 chooses `voxel_fraction` of the typical depth of the solved points.
  double voxel = 0.0;
  double voxel_fraction = 0.01;
  /// A voxel needs this many different frames to be kept.
  int min_frames = 3;
  /// A pixel whose neighbour (one stride away, either direction) differs in depth by more than this fraction of its own
  /// depth sits on a depth edge and is left out.
  double edge_jump = 0.12;
  /// Refuses to build more voxels than this: raise the stride or the voxel instead.
  std::size_t max_voxels = 3'000'000;
  /// Maps a pixel of the plate to the undistorted pixel the solve's pinhole camera sees. Unset: the plate is taken as
  /// undistorted, which is wrong near the edges of a distorted plate.
  std::function<bool(double x, double y, double& ux, double& uy)> undistort;
};

struct FusedPoint {
  Vec3 position = Vec3::Zero();  ///< World, solve units.
  int support = 0;               ///< Different frames that saw this voxel.
};

struct FusedCloud {
  std::vector<FusedPoint> points;
  double voxel = 0.0;
  int frames_used = 0;
  int frames_skipped = 0;  ///< Frames the alignment could not fit, or that have no pass or no camera.
  std::size_t samples = 0;           ///< Pixels unprojected.
  std::size_t edge_pixels_skipped = 0;
  std::size_t voxels_total = 0;
  std::size_t voxels_dropped = 0;    ///< Seen in fewer than `min_frames` frames.
  std::string provenance = "estimated";
};

/// Needs an alignment made by `align_depth_pass` for this project and pass (it supplies the per-frame scale and shift).
[[nodiscard]] Result<FusedCloud> fuse_depth_pass(const Project& project, const DepthPass& pass,
                                                 const DepthAlignment& alignment, int plate_width, int plate_height,
                                                 const FusionOptions& options = {});

/// One frame of a depth pass as a surface: a grid over the picture, unprojected through that frame's camera, cut
/// where the depth jumps. Not a fused or watertight mesh: what this one view saw, as an estimate.
struct DepthMesh {
  std::vector<Vec3> vertices;               ///< World, solve units.
  std::vector<std::array<int, 3>> triangles;  ///< Facing the camera that saw them.
};
[[nodiscard]] Result<DepthMesh> depth_frame_mesh(const Project& project, const DepthPass& pass,
                                                 const DepthAlignment& alignment, int frame, int plate_width,
                                                 int plate_height, const FusionOptions& options = {});
/// ASCII PLY of the mesh; `metres_per_unit` as in fused_cloud_ply.
[[nodiscard]] ExportedFile depth_mesh_ply(const DepthMesh& mesh, double metres_per_unit, const std::string& name);

/// The largest flat surface in the cloud, taken as the ground, and which way is up.
struct GroundEstimate {
  bool found = false;
  Vec3 normal = Vec3::UnitY();  ///< Unit, pointing up (toward the way the cameras are held).
  double offset = 0.0;          ///< normal . x = offset, solve units.
  double inlier_fraction = 0.0;
  /// Angle between the plane's normal and the average way the cameras are held; a ground seen from a level camera is
  /// near 0, a wall or a ceiling near 90 or 180.
  double tilt_from_camera_up_degrees = 0.0;
  std::string note;
};

[[nodiscard]] GroundEstimate estimate_ground(const FusedCloud& cloud, const Project& project);

/// ASCII PLY of the cloud with the support as a vertex property, in the same world coordinates as the solve's own point
/// export. `metres_per_unit` > 0 scales the coordinates to metres; 0 leaves the solve's units. The header says it is an
/// estimate and what scale was applied.
[[nodiscard]] ExportedFile fused_cloud_ply(const FusedCloud& cloud, double metres_per_unit, const std::string& name);

}  // namespace librecam
