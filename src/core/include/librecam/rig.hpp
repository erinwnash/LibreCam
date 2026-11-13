#pragma once

// Multi-camera and stereo rigs (chunk 13A). Several cameras are bolted together: each one's pose
// is the pose of the rig (the reference camera, the first in the list) followed by a fixed
// transform, solved or held. Cameras may share a lens (one set of intrinsics) or have their own,
// and may be out of step with each other by a fraction of a frame (the sync offset).
//
// The observations of every camera look at the same 3D points. The rig path is solved at the
// frames of the reference camera; another camera's frame f is taken at rig time f + offset, so a
// pose between two reference frames is interpolated (rotation along the geodesic, position
// linearly).
//
// Scale. A bundle adjustment cannot tell a small scene from a big one, so with a free baseline the
// size of the world must be pinned: `scale_length` holds the distance between the first and the
// last rig positions (the longest stretch of the path pins it best). Use the length you trust (a
// survey, a known dolly move). The baseline is then measured in the same units.
//
// Only pinhole intrinsics are solved here; lens distortion is applied upstream.

#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct RigCameraSpec {
  std::string name;
  /// Camera pose relative to the rig. The first camera is the reference: its transform is
  /// identity and cannot be changed.
  Sophus::SE3d camera_from_rig;
  /// True holds `camera_from_rig` exactly (a calibrated rig); false solves it, starting there.
  bool fix_relative = false;
  /// Index into RigProblem::lenses. Cameras with the same index share a lens.
  int lens = 0;
  /// This camera's frame f was captured at rig time f + sync_offset (frames).
  double sync_offset = 0.0;
  bool solve_sync = false;
};

struct RigLens {
  Intrinsics intrinsics;
  bool solve = false;  ///< True solves fx, fy, cx, cy.
};

struct RigObservation {
  int camera = 0;  ///< Index into RigProblem::cameras.
  int frame = 0;   ///< The camera's own frame number.
  int point = 0;   ///< Index into RigProblem::points.
  Vec2 uv = Vec2::Zero();
};

struct RigProblem {
  std::vector<RigCameraSpec> cameras;  ///< At least one; the first is the reference.
  std::vector<RigLens> lenses;         ///< At least one.
  std::vector<int> times;              ///< Reference camera frames, strictly ascending, 2 or more.
  std::vector<Sophus::SE3d> rig_from_world;  ///< Initial reference camera pose per time.
  std::vector<Vec3> points;                  ///< Initial world position per point.
  std::vector<RigObservation> observations;
  /// Distance between the first and last rig positions, in world units; > 0 pins the scale, 0 holds
  /// the initial distance.
  double scale_length = 0.0;
};

struct RigOptions {
  int max_iterations = 100;
  /// 1 keeps results reproducible.
  int num_threads = 1;
};

struct RigSolution {
  std::vector<Sophus::SE3d> rig_from_world;  ///< Per time.
  std::vector<Vec3> points;
  std::vector<Sophus::SE3d> camera_from_rig;  ///< Per camera.
  std::vector<double> sync_offsets;           ///< Per camera.
  std::vector<Intrinsics> lenses;
  double rms_px = 0.0;
  int iterations = 0;
  bool converged = false;

  /// Distance between the centres of camera `camera` and the reference camera.
  [[nodiscard]] double baseline(int camera) const;
};

[[nodiscard]] Result<RigSolution> solve_rig(const RigProblem& problem,
                                            const RigOptions& options = {});

}  // namespace librecam
