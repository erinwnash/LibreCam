// How well the focal length is known, against how well it is said to be known. A camera that slides without turning
// does not measure it at all; one that turns and moves does. The interval has to say which, and hold the truth.

#include "librecam/focal_confidence.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <iostream>

#include "librecam/covariance.hpp"
#include "librecam/problem.hpp"
#include "support/synth_scene.hpp"

using namespace librecam;         // NOLINT(google-build-using-namespace)
using namespace librecam::synth;  // NOLINT(google-build-using-namespace)

namespace {

struct Solved {
  SolveOutput out;
  SolverOptions options;
};

Solved solve_shot_of(PathKind path, double baseline, double orbit, unsigned seed) {
  SceneSpec spec;
  spec.path = path;
  spec.baseline = baseline;
  spec.orbit_degrees = orbit;
  spec.points = 60;
  spec.frames = 12;
  spec.noise_px = 0.3;
  spec.seed = seed;
  Scene s = make_scene(spec);
  for (const auto& [f, pose] : s.truth.poses) {
    s.project.poses.push_back(FramePose{f, pose});
  }
  for (const auto& [id, x] : s.truth.points) {
    s.project.points.push_back(PointEntry{id, x});
  }
  s.project.camera.fx = s.project.camera.fy = 1500.0 * (seed % 2 != 0U ? 1.03 : 0.97);
  auto problem = build_problem(s.project);
  REQUIRE(problem.ok());
  SolveProblem sp = problem.value();
  sp.intrinsics.fix(2);
  sp.intrinsics.fix(3);
  sp.pixel_aspect_sigma = 1e-3;
  Solved r;
  r.options.max_iterations = 60;
  auto out = solve(sp, r.options);
  REQUIRE(out.ok());
  r.out = std::move(out.value());
  return r;
}

}  // namespace

TEST_CASE("focal confidence: a camera that slides without turning does not measure it, and is said not to",
          "[focal-confidence]") {
  int unmeasured = 0;
  int holds_truth = 0;
  for (unsigned seed = 1; seed <= 4; ++seed) {
    const Solved r = solve_shot_of(PathKind::kDolly, 0.6, 0.0, seed);
    const auto c = focal_confidence(r.out, r.options);
    REQUIRE(c.ok());
    const auto cov = compute_covariance(r.out, r.options);
    REQUIRE(cov.ok());
    std::cout << "slide: f " << c.value().focal_px << " interval " << c.value().low_px << ".." << c.value().high_px
              << (c.value().bounded_low ? "" : " (open below)") << (c.value().bounded_high ? "" : " (open above)")
              << ", covariance sigma " << std::sqrt(cov.value().intrinsics(0, 0)) << ", solves " << c.value().solves
              << std::endl;
    unmeasured += c.value().measured() ? 0 : 1;
    holds_truth += c.value().low_px <= 1500.0 && c.value().high_px >= 1500.0 ? 1 : 0;
  }
  CHECK(unmeasured == 4);
  CHECK(holds_truth >= 3);
}

TEST_CASE("focal confidence: a camera that turns and moves measures it, and the interval holds the truth",
          "[focal-confidence]") {
  int holds_truth = 0;
  int narrow = 0;
  for (unsigned seed = 1; seed <= 6; ++seed) {
    const Solved r = solve_shot_of(PathKind::kOrbit, 0.0, 30.0, seed);
    const auto c = focal_confidence(r.out, r.options);
    REQUIRE(c.ok());
    std::cout << "orbit: f " << c.value().focal_px << " interval " << c.value().low_px << ".." << c.value().high_px
              << ", solves " << c.value().solves << std::endl;
    holds_truth += c.value().low_px <= 1500.0 && c.value().high_px >= 1500.0 ? 1 : 0;
    narrow += c.value().measured() ? 1 : 0;
  }
  CHECK(holds_truth >= 5);
  CHECK(narrow >= 5);
}
