#include "view3d/manipulator.hpp"

#include <Eigen/Geometry>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <numbers>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;

namespace {

/// A straight-on view down -Z: 100 pixels a unit, the world origin at (500, 400), y down on the widget.
ManipView front_view() {
  ManipView v;
  v.project = [](const Vec3& p) -> std::optional<Vec2> { return Vec2(500.0 + 100.0 * p.x(), 400.0 - 100.0 * p.y()); };
  v.right = Vec3::UnitX();
  v.down = -Vec3::UnitY();
  v.forward = -Vec3::UnitZ();
  return v;
}

}  // namespace

TEST_CASE("manipulator: the handle length is set in pixels", "[manip]") {
  CHECK(manip_length(ManipState{}, front_view(), 80.0) == Approx(0.8));
}

TEST_CASE("manipulator: handles are picked by where they are drawn", "[manip]") {
  const ManipView v = front_view();
  const ManipState s;
  CHECK(pick_manip_handle(ManipMode::kMove, ManipSpace::kWorld, s, v, 1.0, Vec2(500, 400)) == ManipHandle::kFree);
  CHECK(pick_manip_handle(ManipMode::kMove, ManipSpace::kWorld, s, v, 1.0, Vec2(580, 402)) == ManipHandle::kX);
  CHECK(pick_manip_handle(ManipMode::kMove, ManipSpace::kWorld, s, v, 1.0, Vec2(501, 330)) == ManipHandle::kY);
  CHECK(pick_manip_handle(ManipMode::kMove, ManipSpace::kWorld, s, v, 1.0, Vec2(700, 700)) == ManipHandle::kNone);
  // Rotate: the Z ring faces the viewer, a circle of radius 100 pixels.
  CHECK(pick_manip_handle(ManipMode::kRotate, ManipSpace::kWorld, s, v, 1.0, Vec2(500 + 70.7, 400 - 70.7)) ==
        ManipHandle::kZ);
  CHECK(pick_manip_handle(ManipMode::kRotate, ManipSpace::kWorld, s, v, 1.0, Vec2(625, 400)) == ManipHandle::kFree);
}

TEST_CASE("manipulator: move along an axis, in the screen plane, and snapped", "[manip]") {
  const ManipView v = front_view();
  const ManipState s{.origin = Vec3(1, 1, 0)};
  const ManipState x = manip_drag(ManipMode::kMove, ManipSpace::kWorld, ManipHandle::kX, s, v, 1.0, Vec2(600, 300),
                                  Vec2(650, 340));
  CHECK((x.origin - Vec3(1.5, 1, 0)).norm() < 1e-12);  // only the X part of the drag
  const ManipState free = manip_drag(ManipMode::kMove, ManipSpace::kWorld, ManipHandle::kFree, s, v, 1.0,
                                     Vec2(600, 300), Vec2(650, 340));
  CHECK((free.origin - Vec3(1.5, 0.6, 0)).norm() < 1e-12);
  const ManipState snapped = manip_drag(ManipMode::kMove, ManipSpace::kWorld, ManipHandle::kX, s, v, 1.0,
                                        Vec2(600, 300), Vec2(637, 300), ManipSnap{.move = 0.25});
  CHECK(snapped.origin.x() == Approx(1.25));
  // Local space: the object turned a quarter about Z, so its X runs along world Y.
  ManipState turned = s;
  turned.rotation = Eigen::AngleAxisd(0.5 * std::numbers::pi, Vec3::UnitZ()).toRotationMatrix();
  const ManipState local = manip_drag(ManipMode::kMove, ManipSpace::kLocal, ManipHandle::kX, turned, v, 1.0,
                                      Vec2(600, 300), Vec2(600, 250));
  CHECK((local.origin - Vec3(1, 1.5, 0)).norm() < 1e-9);
}

TEST_CASE("manipulator: rotate about the axis facing the viewer follows the mouse round", "[manip]") {
  const ManipView v = front_view();
  const ManipState s;
  // From the right of the origin to above it: a quarter turn anticlockwise as seen, +90 degrees about +Z.
  const ManipState r = manip_drag(ManipMode::kRotate, ManipSpace::kWorld, ManipHandle::kZ, s, v, 1.0, Vec2(600, 400),
                                  Vec2(500, 300));
  CHECK((r.rotation * Vec3::UnitX() - Vec3::UnitY()).norm() < 1e-9);
  const ManipState snapped = manip_drag(ManipMode::kRotate, ManipSpace::kWorld, ManipHandle::kZ, s, v, 1.0,
                                        Vec2(600, 400), Vec2(600, 390), ManipSnap{.degrees = 15.0});
  CHECK(manip_xyz_degrees(snapped.rotation).z() == Approx(0.0).margin(1e-9));  // 5.7 degrees snaps to 0
}

TEST_CASE("manipulator: scale is along the object's axes, or uniform from the centre", "[manip]") {
  const ManipView v = front_view();
  const ManipState s{.size = Vec3(2, 1, 1)};
  const ManipState x = manip_drag(ManipMode::kScale, ManipSpace::kWorld, ManipHandle::kX, s, v, 1.0, Vec2(600, 400),
                                  Vec2(650, 400));
  CHECK(x.size.x() == Approx(3.0));
  CHECK(x.size.y() == Approx(1.0));
  const ManipState all = manip_drag(ManipMode::kScale, ManipSpace::kWorld, ManipHandle::kFree, s, v, 1.0,
                                    Vec2(550, 400), Vec2(600, 400));
  CHECK((all.size - Vec3(4, 2, 2)).norm() < 1e-12);
  const ManipState floor = manip_drag(ManipMode::kScale, ManipSpace::kWorld, ManipHandle::kX, s, v, 1.0,
                                      Vec2(600, 400), Vec2(100, 400));
  CHECK(floor.size.x() > 0.0);
}

TEST_CASE("manipulator: angles round-trip with the proxy's convention", "[manip]") {
  for (const Vec3 d : {Vec3(10, 20, 30), Vec3(-45, 60, 170), Vec3(0, 0, -90)}) {
    CHECK((manip_xyz_degrees(manip_rotation_from_xyz(d)) - d).norm() < 1e-9);
  }
  const Eigen::Matrix3d locked = manip_rotation_from_xyz(Vec3(30, 90, 0));
  CHECK((manip_rotation_from_xyz(manip_xyz_degrees(locked)) - locked).norm() < 1e-9);
}
