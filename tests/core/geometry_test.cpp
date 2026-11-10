#include "librecam/geometry.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

using Catch::Approx;
using librecam::Intrinsics;
using librecam::Pose;
using librecam::Vec2;
using librecam::Vec3;

namespace {
Intrinsics test_intrinsics() {
  return Intrinsics{1000.0, 1000.0, 960.0, 540.0};
}
}  // namespace

TEST_CASE("identity pose projects on-axis point to the principal point", "[core][geometry]") {
  const Pose pose;
  const auto uv = librecam::project(pose, test_intrinsics(), Vec3(0.0, 0.0, 5.0));
  REQUIRE(uv.has_value());
  CHECK(uv.value_or(Vec2::Zero())[0] == Approx(960.0));
  CHECK(uv.value_or(Vec2::Zero())[1] == Approx(540.0));
}

TEST_CASE("known point projects to hand-computed pixels", "[core][geometry]") {
  // X = (1, 2, 4) -> u = 1000*1/4 + 960 = 1210, v = 1000*2/4 + 540 = 1040
  const auto uv = librecam::project(Pose{}, test_intrinsics(), Vec3(1.0, 2.0, 4.0));
  REQUIRE(uv.has_value());
  CHECK(uv.value_or(Vec2::Zero())[0] == Approx(1210.0));
  CHECK(uv.value_or(Vec2::Zero())[1] == Approx(1040.0));
}

TEST_CASE("pose translation shifts the projection", "[core][geometry]") {
  // Camera moved +1 in world x: world point (1,0,4) is now on-axis.
  const Pose pose = Pose::from_camera_position(Vec3(1.0, 0.0, 0.0));
  const auto uv = librecam::project(pose, test_intrinsics(), Vec3(1.0, 0.0, 4.0));
  REQUIRE(uv.has_value());
  CHECK(uv.value_or(Vec2::Zero())[0] == Approx(960.0));
  CHECK(uv.value_or(Vec2::Zero())[1] == Approx(540.0));
}

TEST_CASE("points behind the camera do not project", "[core][geometry]") {
  CHECK_FALSE(librecam::project(Pose{}, test_intrinsics(), Vec3(0.0, 0.0, -1.0)).has_value());
  CHECK_FALSE(librecam::project(Pose{}, test_intrinsics(), Vec3(0.0, 0.0, 0.0)).has_value());
}

TEST_CASE("unproject returns a unit ray through the pixel", "[core][geometry]") {
  const Intrinsics k = test_intrinsics();
  const Vec3 ray = librecam::unproject(k, Vec2(1210.0, 1040.0));
  CHECK(ray.norm() == Approx(1.0));
  // The ray must be parallel to (1, 2, 4).
  const Vec3 expected = Vec3(1.0, 2.0, 4.0).normalized();
  CHECK((ray - expected).norm() < 1e-12);
}

TEST_CASE("project then unproject recovers the ray direction", "[core][geometry]") {
  const Intrinsics k = test_intrinsics();
  const Vec3 points[] = {{0.3, -0.2, 2.0}, {-1.5, 0.7, 9.0}, {2.0, 2.0, 1.0}};
  for (const Vec3& x : points) {
    const auto uv = librecam::project(Pose{}, k, x);
    REQUIRE(uv.has_value());
    const Vec3 ray = librecam::unproject(k, uv.value_or(Vec2::Zero()));
    CHECK((ray - x.normalized()).norm() < 1e-12);
  }
}

TEST_CASE("SE3 exp/log round trip", "[core][geometry]") {
  Sophus::SE3d::Tangent xi;
  xi << 0.1, -0.2, 0.3, 0.05, -0.04, 0.02;
  const Sophus::SE3d t = Sophus::SE3d::exp(xi);
  const Sophus::SE3d::Tangent back = t.log();
  CHECK((back - xi).norm() < 1e-12);
}

TEST_CASE("pose inverse composes to identity", "[core][geometry]") {
  Sophus::SE3d::Tangent xi;
  xi << 1.0, 2.0, 3.0, 0.2, 0.1, -0.3;
  const Pose pose{Sophus::SE3d::exp(xi)};
  const Sophus::SE3d id = pose.camera_from_world * pose.camera_from_world.inverse();
  CHECK((id.matrix() - Sophus::SE3d().matrix()).norm() < 1e-12);
}
