// Incremental SfM (chunk 07B): shots solved from tracks alone, scored against the truth.

#include "librecam/sfm.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <vector>

#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

Metrics score(const Scene& scene, const SfmResult& r) {
  const auto m = evaluate(r.project, scene.truth);
  REQUIRE(m.ok());
  return m.value();
}

}  // namespace

TEST_CASE("sfm: a dolly shot solves from tracks with no truth seeding", "[sfm][slow]") {
  SceneSpec spec;
  spec.frames = 16;
  spec.points = 120;
  spec.path = PathKind::kDolly;
  const Scene scene = make_scene(spec);
  const auto result = solve_from_tracks(scene.project, SfmOptions{});
  REQUIRE(result.ok());
  CHECK(result.value().unregistered.empty());
  const Metrics m = score(scene, result.value());
  CHECK(m.reprojection_rms_px < 0.5);
  CHECK(m.abs_rotation_mean_deg < 0.2);
  CHECK(m.point_median_error < 0.05);
}

TEST_CASE("sfm: an earlier solve guides the extension into frames it did not cover",
          "[sfm][extend][slow]") {
  SceneSpec spec;
  spec.frames = 20;
  spec.points = 120;
  spec.path = PathKind::kDolly;
  const Scene scene = make_scene(spec);

  // The shot as first tracked: only the first 12 frames.
  Project early = scene.project;
  for (Track& t : early.tracks) {
    std::erase_if(t.observations, [](const Observation& o) { return o.frame >= 12; });
  }
  std::erase_if(early.tracks, [](const Track& t) { return t.observations.size() < 2; });
  const auto first = solve_from_tracks(early, SfmOptions{});
  REQUIRE(first.ok());
  REQUIRE(first.value().project.poses.size() == 12);

  // The tracks grow to the whole shot; the earlier solve is what guides the extension.
  Project grown = scene.project;
  grown.poses = first.value().project.poses;
  grown.points = first.value().project.points;
  const auto extended = extend_solve(grown, SfmOptions{});
  REQUIRE(extended.ok());
  const ExtendSolveResult& e = extended.value();
  CHECK(e.aligned);
  CHECK(e.unregistered.empty());
  CHECK(e.added.size() == 8);
  CHECK(e.project.poses.size() == 20);
  CHECK(e.max_rotation_drift_deg < 0.05);
  CHECK(e.max_centre_drift < 0.01);

  // The working camera stayed where it was on the frames it already covered ...
  for (const FramePose& before : first.value().project.poses) {
    const auto it = std::find_if(e.project.poses.begin(), e.project.poses.end(),
                                 [&](const FramePose& p) { return p.frame == before.frame; });
    REQUIRE(it != e.project.poses.end());
    CHECK((before.camera_from_world.so3().inverse() * it->camera_from_world.so3()).log().norm() <
          1e-3);
  }
  // ... and the new frames agree with the truth as well as a solve of the whole shot would.
  const auto m = evaluate(e.project, scene.truth);
  REQUIRE(m.ok());
  CHECK(m.value().reprojection_rms_px < 0.5);
  CHECK(m.value().abs_rotation_mean_deg < 0.5);

  // Nothing earlier to extend from is an error, not a silent fresh solve.
  CHECK_FALSE(extend_solve(scene.project, SfmOptions{}).ok());
}

TEST_CASE("sfm: orbit and handheld shots with 10% outliers solve", "[sfm][slow]") {
  for (const PathKind path : {PathKind::kOrbit, PathKind::kHandheld}) {
    SceneSpec spec;
    spec.frames = 16;
    spec.points = 120;
    spec.path = path;
    spec.outlier_fraction = 0.1;
    spec.seed = 5;
    const Scene scene = make_scene(spec);
    const auto result = solve_from_tracks(scene.project, SfmOptions{});
    REQUIRE(result.ok());
    CHECK(result.value().unregistered.empty());
    const Metrics m = score(scene, result.value());
    CHECK(m.abs_rotation_mean_deg < 0.5);
    CHECK(m.point_median_error < 0.1);
  }
}

TEST_CASE("sfm: a wrong focal guess is corrected on a shot that constrains it", "[sfm][slow]") {
  // A pure dolly cannot tell focal length from scene depth; an orbit can.
  SceneSpec spec;
  spec.frames = 16;
  spec.points = 120;
  spec.path = PathKind::kOrbit;
  spec.orbit_degrees = 50.0;
  const Scene scene = make_scene(spec);
  Project guess = scene.project;
  guess.camera.fx = guess.camera.fy = 1200.0;  // 20 % off.
  SfmOptions options;
  options.refine_intrinsics = true;
  const auto result = solve_from_tracks(guess, options);
  REQUIRE(result.ok());
  CHECK(std::abs(result.value().project.camera.fx - spec.focal_px) / spec.focal_px < 0.03);
}

TEST_CASE("sfm: failures come back as structured diagnostics", "[sfm][slow]") {
  SceneSpec spec;
  spec.frames = 16;
  spec.points = 120;
  spec.path = PathKind::kPan;  // Parallax-free: no usable initial pair.
  spec.pan_degrees = 20.0;
  spec.baseline = 0.0;
  const Scene scene = make_scene(spec);
  const auto result = solve_from_tracks(scene.project, SfmOptions{});
  REQUIRE_FALSE(result.ok());
  CHECK(result.error().message.find("no_initial_pair") != std::string::npos);

  Project empty;
  empty.camera.fx = empty.camera.fy = 1000.0;
  CHECK_FALSE(solve_from_tracks(empty, SfmOptions{}).ok());
  Project no_focal = scene.project;
  no_focal.camera.fx = 0.0;
  CHECK_FALSE(solve_from_tracks(no_focal, SfmOptions{}).ok());
}

TEST_CASE("sfm: a planar scene solves", "[sfm][planar][slow]") {
  for (const PathKind path : {PathKind::kDolly, PathKind::kOrbit}) {
    SceneSpec spec;
    spec.frames = 14;
    spec.points = 100;
    spec.path = path;
    spec.planar = true;
    spec.orbit_degrees = 35.0;
    const Scene scene = make_scene(spec);
    const auto result = solve_from_tracks(scene.project, SfmOptions{});
    if (!result.ok()) {
      FAIL(result.error().message);
    }
    CHECK(result.value().unregistered.empty());
    const Metrics m = score(scene, result.value());
    CHECK(m.abs_rotation_mean_deg < 0.5);
    CHECK(m.rel_translation_rmse < 0.15 * spec.baseline);
  }
}
