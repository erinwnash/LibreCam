#include "librecam/gauge.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <vector>

using Catch::Approx;
using namespace librecam;

namespace {

std::vector<CameraParams> make_cameras() {
  std::vector<CameraParams> cams;
  for (int i = 0; i < 3; ++i) {
    const Sophus::SE3d pose(Sophus::SO3d::exp(Vec3(0.0, 0.05 * i, 0.0)), Vec3(-1.0 * i, 0.1, 0.2));
    cams.push_back(to_params(pose));
  }
  return cams;
}

}  // namespace

TEST_CASE("camera params round trip through SE3", "[core][gauge]") {
  const Sophus::SE3d pose =
      Sophus::SE3d::exp((Sophus::SE3d::Tangent() << 0.3, -0.2, 0.1, 0.05, 0.02, -0.03).finished());
  const Sophus::SE3d back = to_pose(to_params(pose));
  CHECK((back.matrix() - pose.matrix()).norm() < 1e-12);
}

TEST_CASE("scale fix index is the largest baseline component in camera 1 coordinates",
          "[core][gauge]") {
  // Camera 0 at the origin, identity rotation; camera 1 displaced mostly along world x.
  const Sophus::SE3d c0;
  const Sophus::SE3d c1(Sophus::SO3d(), Vec3(-2.0, -0.1, -0.3));  // centre (2, 0.1, 0.3)
  CHECK(scale_fix_index(c0, c1) == 0);
  const Sophus::SE3d c1z(Sophus::SO3d(), Vec3(-0.1, -0.2, -3.0));
  CHECK(scale_fix_index(c0, c1z) == 2);
}

TEST_CASE("fix-first-camera-and-scale holds camera 0 and one component of camera 1",
          "[core][gauge]") {
  std::vector<CameraParams> cams = make_cameras();
  ceres::Problem problem;
  for (CameraParams& c : cams) {
    problem.AddParameterBlock(c.q, 4, new ceres::EigenQuaternionManifold);
    problem.AddParameterBlock(c.t, 3);
  }
  apply_gauge(problem, cams, GaugeConfig{GaugeKind::kFixFirstCameraAndScale});

  CHECK(problem.IsParameterBlockConstant(cams[0].q));
  CHECK(problem.IsParameterBlockConstant(cams[0].t));
  CHECK_FALSE(problem.IsParameterBlockConstant(cams[1].q));
  CHECK_FALSE(problem.IsParameterBlockConstant(cams[2].t));  // only a component is held
  // One translation component of the farthest camera (index 2) is held: tangent size 2, not 3.
  CHECK(problem.ParameterBlockTangentSize(cams[2].t) == 2);
  CHECK(problem.ParameterBlockTangentSize(cams[1].t) == 3);
}

TEST_CASE("fix-first-camera leaves the scale free", "[core][gauge]") {
  std::vector<CameraParams> cams = make_cameras();
  ceres::Problem problem;
  for (CameraParams& c : cams) {
    problem.AddParameterBlock(c.q, 4, new ceres::EigenQuaternionManifold);
    problem.AddParameterBlock(c.t, 3);
  }
  apply_gauge(problem, cams, GaugeConfig{GaugeKind::kFixFirstCamera});
  CHECK(problem.IsParameterBlockConstant(cams[0].t));
  CHECK(problem.ParameterBlockTangentSize(cams[1].t) == 3);
}

TEST_CASE("scale is pinned through the camera farthest from camera 0", "[core][gauge]") {
  std::vector<CameraParams> cams;
  for (const double x : {0.0, 0.1, 5.0, 2.0}) {
    cams.push_back(to_params(Sophus::SE3d(Sophus::SO3d(), Vec3(-x, 0.0, 0.0))));
  }
  CHECK(scale_fix_camera(cams) == 2);
  CHECK(scale_fix_camera({cams[0]}) == 0);
}

TEST_CASE("gauge needs at least two cameras for scale", "[core][gauge]") {
  std::vector<CameraParams> one = {make_cameras()[0]};
  ceres::Problem problem;
  problem.AddParameterBlock(one[0].q, 4, new ceres::EigenQuaternionManifold);
  problem.AddParameterBlock(one[0].t, 3);
  // Must not crash; only the first camera can be fixed.
  apply_gauge(problem, one, GaugeConfig{GaugeKind::kFixFirstCameraAndScale});
  CHECK(problem.IsParameterBlockConstant(one[0].t));
}
