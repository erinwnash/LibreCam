#include "librecam/residuals.hpp"

#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <memory>
#include <vector>

using Catch::Approx;
using namespace librecam;

namespace {

struct Setup {
  std::array<double, 4> rotation;  // [x, y, z, w]
  std::array<double, 3> translation;
  std::array<double, 3> point;
  std::array<double, 4> intrinsics;
};

Setup make_setup() {
  const Sophus::SE3d pose =
      Sophus::SE3d::exp((Sophus::SE3d::Tangent() << 0.2, -0.1, 0.3, 0.05, -0.04, 0.02).finished());
  const Eigen::Quaterniond q = pose.unit_quaternion();
  Setup s;
  s.rotation = {q.x(), q.y(), q.z(), q.w()};
  s.translation = {pose.translation().x(), pose.translation().y(), pose.translation().z()};
  s.point = {0.5, -0.3, 6.0};
  s.intrinsics = {1400.0, 1390.0, 960.0, 540.0};
  return s;
}

Vec2 project_setup(const Setup& s) {
  const Sophus::SE3d pose(
      Eigen::Quaterniond(s.rotation[3], s.rotation[0], s.rotation[1], s.rotation[2]),
      Vec3(s.translation[0], s.translation[1], s.translation[2]));
  const Intrinsics k{s.intrinsics[0], s.intrinsics[1], s.intrinsics[2], s.intrinsics[3]};
  const auto uv = librecam::project(Pose{pose}, k, Vec3(s.point[0], s.point[1], s.point[2]));
  REQUIRE(uv.has_value());
  return uv.value_or(Vec2::Zero());
}

}  // namespace

TEST_CASE("residual is zero when the observation equals the projection", "[core][residuals]") {
  const Setup s = make_setup();
  const std::unique_ptr<ceres::CostFunction> cost(ReprojectionCost::create(project_setup(s)));
  const double* blocks[] = {s.rotation.data(), s.translation.data(), s.point.data(),
                            s.intrinsics.data()};
  double r[2];
  REQUIRE(cost->Evaluate(blocks, r, nullptr));
  CHECK(std::abs(r[0]) < 1e-9);
  CHECK(std::abs(r[1]) < 1e-9);
}

TEST_CASE("residual is the pixel difference scaled by the weight", "[core][residuals]") {
  const Setup s = make_setup();
  const Vec2 uv = project_setup(s);
  const std::unique_ptr<ceres::CostFunction> cost(
      ReprojectionCost::create(uv + Vec2(3.0, -4.0), /*weight=*/2.0));
  const double* blocks[] = {s.rotation.data(), s.translation.data(), s.point.data(),
                            s.intrinsics.data()};
  double r[2];
  REQUIRE(cost->Evaluate(blocks, r, nullptr));
  CHECK(r[0] == Approx(-6.0));  // projected - observed = -3, times weight 2
  CHECK(r[1] == Approx(8.0));
}

TEST_CASE("points behind the camera fail evaluation", "[core][residuals]") {
  Setup s = make_setup();
  s.point = {0.0, 0.0, -50.0};
  const std::unique_ptr<ceres::CostFunction> cost(ReprojectionCost::create(Vec2(0, 0)));
  const double* blocks[] = {s.rotation.data(), s.translation.data(), s.point.data(),
                            s.intrinsics.data()};
  double r[2];
  CHECK_FALSE(cost->Evaluate(blocks, r, nullptr));
}

TEST_CASE("autodiff Jacobians match finite differences", "[core][residuals]") {
  Setup s = make_setup();
  const Vec2 observed = project_setup(s) + Vec2(1.5, -0.5);
  const std::unique_ptr<ceres::CostFunction> cost(ReprojectionCost::create(observed));

  ceres::EigenQuaternionManifold quat_manifold;
  ceres::EuclideanManifold<3> identity3;
  ceres::EuclideanManifold<4> identity4;
  std::vector<const ceres::Manifold*> manifolds = {&quat_manifold, &identity3, &identity3,
                                                   &identity4};

  ceres::NumericDiffOptions numeric;
  ceres::GradientChecker checker(cost.get(), &manifolds, numeric);
  double* params[] = {s.rotation.data(), s.translation.data(), s.point.data(), s.intrinsics.data()};
  ceres::GradientChecker::ProbeResults results;
  const bool ok = checker.Probe(params, 1e-6, &results);
  INFO(results.error_log);
  CHECK(ok);
}
