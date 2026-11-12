// Planar and low-parallax handling (chunk 07E).

#include "librecam/degenerate.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "librecam/solver.hpp"
#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

SceneSpec base_spec() {
  SceneSpec spec;
  spec.frames = 12;
  spec.points = 90;
  return spec;
}

SolveProblem solved_problem(const Scene& scene) {
  Project p = scene.project;
  for (const auto& [frame, pose] : scene.truth.poses) {
    p.poses.push_back(FramePose{frame, pose});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{id, x});
  }
  auto problem = build_problem(p);
  REQUIRE(problem.ok());
  for (int i = 0; i < 4; ++i) {
    problem.value().intrinsics.fix(i);
  }
  return problem.value();
}

}  // namespace

TEST_CASE("degenerate: shots are classified from their tracks", "[degenerate]") {
  SceneSpec general = base_spec();
  CHECK(classify_shot(make_scene(general).project).kind == ShotKind::kGeneral);

  SceneSpec planar = base_spec();
  planar.planar = true;
  planar.path = PathKind::kOrbit;
  planar.orbit_degrees = 35.0;
  const ShotClassification p = classify_shot(make_scene(planar).project);
  CHECK(p.kind == ShotKind::kPlanar);
  CHECK(p.homography_inlier_fraction > 0.9);
  CHECK(std::string(to_string(p.kind)) == "planar");

  SceneSpec pan = base_spec();
  pan.path = PathKind::kPan;
  pan.pan_degrees = 30.0;
  const ShotClassification n = classify_shot(make_scene(pan).project);
  CHECK(n.kind == ShotKind::kNodal);
  CHECK(n.rotation_inconsistency < 5e-3);

  CHECK(classify_shot(Project{}).kind == ShotKind::kUnknown);
}

TEST_CASE("degenerate: the plane homography decomposes to the true relative pose", "[degenerate]") {
  SceneSpec spec = base_spec();
  spec.planar = true;
  spec.path = PathKind::kOrbit;
  spec.orbit_degrees = 35.0;
  const Scene scene = make_scene(spec);
  std::vector<Match> matches;
  for (const Track& t : scene.project.tracks) {
    matches.push_back(Match{t.observations.front().uv, t.observations.back().uv});
  }
  TwoViewOptions options;
  options.calibration = scene.k;
  options.threshold_px = 2.0;
  const auto fit = homography_relative_pose(matches, options);
  REQUIRE(fit.ok());
  const Sophus::SE3d truth =
      scene.truth.poses.rbegin()->second * scene.truth.poses.begin()->second.inverse();
  const double rotation_error =
      (fit.value().relative.camera_from_world.so3().inverse() * truth.so3()).log().norm() * 180.0 /
      3.14159265358979;
  const double direction =
      std::acos(std::clamp(fit.value().relative.camera_from_world.translation().normalized().dot(
                               truth.translation().normalized()),
                           -1.0, 1.0)) *
      180.0 / 3.14159265358979;
  CHECK(rotation_error < 1.0);
  CHECK(direction < 5.0);
  CHECK(fit.value().inliers.size() > 60);
  CHECK_FALSE(homography_relative_pose(std::vector<Match>(3), options).ok());
}

TEST_CASE("degenerate: warnings come from the identifiability analysis with a fix",
          "[degenerate]") {
  SceneSpec planar = base_spec();
  planar.planar = true;
  const auto near_planar = analyze_degeneracy(solved_problem(make_scene(planar)));
  REQUIRE(near_planar.ok());
  CHECK(near_planar.value().near_planar);
  bool has_fix = false;
  for (const IdentifiabilityWarning& w : near_planar.value().warnings) {
    if (w.code == "near_planar") {
      has_fix = !w.capture_improvement.empty() && !w.message.empty();
    }
  }
  CHECK(has_fix);

  SceneSpec still = base_spec();
  still.path = PathKind::kPan;  // The camera turns without moving: no parallax at all.
  still.pan_degrees = 25.0;
  const auto low = analyze_degeneracy(solved_problem(make_scene(still)));
  REQUIRE(low.ok());
  CHECK(low.value().low_parallax);
  CHECK(low.value().median_parallax_degrees < 0.2);

  const auto fine = analyze_degeneracy(solved_problem(make_scene(base_spec())));
  REQUIRE(fine.ok());
  CHECK_FALSE(fine.value().near_planar);
  CHECK_FALSE(fine.value().low_parallax);
}
