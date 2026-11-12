// Pure nodal pan (chunk 07D): rotation-only cameras, points as directions, focal from rotation.

#include "librecam/nodal.hpp"

#include <catch2/catch_test_macros.hpp>

#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

SceneSpec pan_spec() {
  SceneSpec spec;
  spec.path = PathKind::kPan;
  spec.pan_degrees = 40.0;
  spec.frames = 16;
  spec.points = 120;
  spec.noise_px = 0.2;
  return spec;
}

// Largest rotation difference between the solved and true camera, relative to the first frame.
double worst_rotation_error_deg(const Scene& scene, const NodalResult& result) {
  std::map<int, Sophus::SE3d> est;
  for (const FramePose& fp : result.project.poses) {
    est[fp.frame] = fp.camera_from_world;
  }
  const Sophus::SO3d e0 = est.begin()->second.so3();
  const Sophus::SO3d t0 = scene.truth.poses.at(est.begin()->first).so3();
  double worst = 0.0;
  for (const auto& [frame, pose] : est) {
    const Sophus::SO3d rel_e = pose.so3() * e0.inverse();
    const Sophus::SO3d rel_t = scene.truth.poses.at(frame).so3() * t0.inverse();
    worst = std::max(worst, (rel_e.inverse() * rel_t).log().norm() * 180.0 / 3.14159265358979);
  }
  return worst;
}

}  // namespace

TEST_CASE("nodal: a pure pan solves rotation to under 0.05 degrees", "[nodal]") {
  const Scene scene = make_scene(pan_spec());
  const auto result = solve_nodal(scene.project, NodalOptions{});
  REQUIRE(result.ok());
  CHECK(result.value().unregistered.empty());
  CHECK(worst_rotation_error_deg(scene, result.value()) < 0.05);
  CHECK(result.value().rms_px < 0.5);
}

TEST_CASE("nodal: the focal length comes from rotation consistency", "[nodal]") {
  const SceneSpec spec = pan_spec();
  Scene scene = make_scene(spec);
  scene.project.camera.fx = scene.project.camera.fy = 1100.0;  // 27 % too short.
  const auto result = solve_nodal(scene.project, NodalOptions{});
  REQUIRE(result.ok());
  CHECK(std::abs(result.value().focal_px - spec.focal_px) / spec.focal_px < 0.01);
  CHECK(result.value().project.camera.source == ParamSource::kSolved);
}

TEST_CASE("nodal: translation is exactly zero and points are directions", "[nodal]") {
  const Scene scene = make_scene(pan_spec());
  const auto result = solve_nodal(scene.project, NodalOptions{});
  REQUIRE(result.ok());
  for (const FramePose& fp : result.value().project.poses) {
    CHECK(fp.camera_from_world.translation().norm() == 0.0);
  }
  for (const PointEntry& p : result.value().project.points) {
    CHECK(std::abs(p.position.norm() - 1.0) < 1e-9);
  }
}

TEST_CASE("nodal: unusable input is an error and outliers are tolerated", "[nodal]") {
  Project empty;
  empty.camera.fx = empty.camera.fy = 1000.0;
  CHECK_FALSE(solve_nodal(empty, NodalOptions{}).ok());
  SceneSpec spec = pan_spec();
  spec.outlier_fraction = 0.1;
  const Scene scene = make_scene(spec);
  const auto result = solve_nodal(scene.project, NodalOptions{});
  REQUIRE(result.ok());
  CHECK(worst_rotation_error_deg(scene, result.value()) < 0.2);
}
