#pragma once

// Non-rigid point tracking (chunk 13H). EXPERIMENTAL and off by default.
//
// A rigid scene point has one 3D position for the whole shot; a point on something that deforms (a
// face marker, a cloth tag, a motion-capture marker) has a position per frame. Given cameras with
// known poses, this recovers each such point's 3D path: one position per frame, tied together by a
// penalty on acceleration (second differences), so a point seen in few frames or briefly hidden
// is carried through by smooth motion instead of jumping.
//
// Cameras carry a time in frames that may be fractional. A camera exposed 0.4 frames after the
// rig's frame grid (a sync offset, see rig.hpp) sees the point at the position interpolated between
// two grid frames; the solver models exactly that, so subframe time shifts do not smear the path.
//
// What can and cannot be recovered. A single camera sees only a ray per frame: depth along the ray
// is then pinned by the smoothness penalty alone, which is a guess, not a measurement. Positions
// are reported as `well_determined` only where the rays that touch them cross at a useful angle
// (several cameras, or one camera that has moved while the point stayed put in the same frame
// interval). Use the flag; do not trust the other positions beyond "plausible and smooth".
//
// Experimental means: the interface may change, nothing else in LibreCam depends on it, and a call
// without `NonRigidOptions::enabled = true` is refused.

#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct NonRigidCamera {
  Sophus::SE3d camera_from_world;
  Intrinsics intrinsics;
  /// When this camera saw the scene, in frames of the shared grid. May be fractional.
  double time = 0.0;
};

struct NonRigidObservation {
  int camera = 0;  ///< Index into the camera list.
  int point = 0;   ///< Marker id; any integers, they need not be contiguous.
  Vec2 uv = Vec2::Zero();
};

struct NonRigidOptions {
  bool enabled = false;
  /// Weight of the acceleration penalty, in pixels per unit of world acceleration. Larger is
  /// smoother. 0 removes the penalty (then every frame is solved alone).
  double smoothness = 1.0;
  /// Starting depth along a ray when it is the only evidence, in world units.
  double initial_depth = 5.0;
  /// Positions whose rays cross at less than this angle are not `well_determined`.
  double min_ray_angle_deg = 1.0;
  int max_iterations = 100;
};

struct NonRigidTrajectory {
  int point = 0;
  std::vector<int> frames;            ///< Consecutive grid frames from the first to the last seen.
  std::vector<Vec3> positions;        ///< World position at each frame.
  std::vector<bool> well_determined;  ///< Rays crossed at the minimum angle or better.
  std::vector<double> ray_angle_deg;  ///< Largest angle between the rays that touch the frame.
};

struct NonRigidSolution {
  std::vector<NonRigidTrajectory> trajectories;  ///< Ascending marker id.
  double rms_px = 0.0;
};

[[nodiscard]] Result<NonRigidSolution> solve_nonrigid(
    const std::vector<NonRigidCamera>& cameras,
    const std::vector<NonRigidObservation>& observations, const NonRigidOptions& options);

}  // namespace librecam
