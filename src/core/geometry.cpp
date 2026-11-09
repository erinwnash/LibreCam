#include "librecam/geometry.hpp"

namespace librecam {

Pose Pose::from_camera_position(const Vec3& position) {
  return Pose{Sophus::SE3d(Sophus::SO3d(), -position)};
}

Vec3 Pose::to_camera(const Vec3& world_point) const {
  return camera_from_world * world_point;
}

std::optional<Vec2> project(const Pose& pose, const Intrinsics& k, const Vec3& world_point) {
  const Vec3 xc = pose.to_camera(world_point);
  if (xc.z() <= 0.0) {
    return std::nullopt;
  }
  return Vec2(k.fx * xc.x() / xc.z() + k.cx, k.fy * xc.y() / xc.z() + k.cy);
}

Vec3 unproject(const Intrinsics& k, const Vec2& pixel) {
  return Vec3((pixel.x() - k.cx) / k.fx, (pixel.y() - k.cy) / k.fy, 1.0).normalized();
}

}  // namespace librecam
