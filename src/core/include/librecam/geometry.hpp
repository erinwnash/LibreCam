#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <optional>
#include <sophus/se3.hpp>

namespace librecam {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;

/// The rotation a matrix holds, built through a normalised quaternion. Sophus's own matrix constructor aborts the
/// program when the matrix is off orthonormal by more than 1e-10, which a product of rotations reaches after a few
/// hundred steps (each world move multiplies every camera's rotation) and a rotation from SVD or Rodrigues can reach
/// at once. Use this, never Sophus::SO3d(matrix), for any matrix that was computed.
inline Sophus::SO3d rotation_from_matrix(const Eigen::Matrix3d& r) {
  return Sophus::SO3d(Eigen::Quaterniond(r).normalized());
}

/// Rigid camera pose stored as camera-from-world (maps world points into camera coordinates).
/// Camera axes: +x right, +y down, +z forward (image convention, origin at top-left).
struct Pose {
  Sophus::SE3d camera_from_world;

  /// Camera looking down +z with identity rotation, located at `position` in the world.
  static Pose from_camera_position(const Vec3& position);

  /// Transform a world point into camera coordinates.
  Vec3 to_camera(const Vec3& world_point) const;
};

/// Pinhole intrinsics in pixels. No distortion; lens models arrive in the lens library.
struct Intrinsics {
  double fx = 1.0;
  double fy = 1.0;
  double cx = 0.0;
  double cy = 0.0;
};

/// Project a world point to pixels. Returns nullopt when the point is not in front of the camera.
std::optional<Vec2> project(const Pose& pose, const Intrinsics& k, const Vec3& world_point);

/// Unit ray (camera coordinates) through a pixel.
Vec3 unproject(const Intrinsics& k, const Vec2& pixel);

}  // namespace librecam
