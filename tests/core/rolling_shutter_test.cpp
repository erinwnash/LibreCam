// Rolling shutter (chunk 07K): rows exposed at different times, readout known or solved.

#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "librecam/solver.hpp"
#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

SceneSpec fast_pan() {
  SceneSpec spec;
  spec.path = PathKind::kHandheld;
  spec.baseline = 6.0;  // Fast motion: a lot of travel per frame.
  spec.frames = 14;
  spec.points = 80;
  spec.noise_px = 0.1;
  spec.rolling_readout = 0.6;  // Most of a frame period to read the sensor.
  return spec;
}

SolveProblem at_truth(const Scene& scene, bool rolling, double readout, bool solve_readout) {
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
  problem.value().rolling_shutter.enabled = rolling;
  problem.value().rolling_shutter.readout = readout;
  problem.value().rolling_shutter.solve_readout = solve_readout;
  problem.value().rolling_shutter.image_height = scene.spec.height;
  return problem.value();
}

}  // namespace

TEST_CASE("rolling_shutter: modelling it reduces residuals against ignoring it",
          "[rolling_shutter][slow]") {
  const Scene scene = make_scene(fast_pan());
  SolverOptions options;
  options.max_iterations = 60;
  const auto ignored = solve(at_truth(scene, false, 0.0, false), options);
  const auto modelled = solve(at_truth(scene, true, 0.6, false), options);
  REQUIRE(ignored.ok());
  REQUIRE(modelled.ok());
  INFO("ignoring " << ignored.value().summary.rms_px << " px, modelling "
                   << modelled.value().summary.rms_px << " px");
  CHECK(modelled.value().summary.rms_px < 0.5 * ignored.value().summary.rms_px);
  CHECK(modelled.value().summary.rms_px < 0.3);  // About the pixel noise.
}

TEST_CASE("rolling_shutter: the readout time is recovered within 10% on a fast pan",
          "[rolling_shutter][slow]") {
  const Scene scene = make_scene(fast_pan());
  SolverOptions options;
  options.max_iterations = 100;
  const auto solved = solve(at_truth(scene, true, 0.2, true), options);  // Starts at a third.
  REQUIRE(solved.ok());
  const double readout = solved.value().problem.rolling_shutter.readout;
  CHECK(std::abs(readout - 0.6) / 0.6 < 0.1);
}

TEST_CASE("rolling_shutter: a global shutter shot is unchanged by the model at zero readout",
          "[rolling_shutter][slow]") {
  SceneSpec spec = fast_pan();
  spec.rolling_readout = 0.0;
  const Scene scene = make_scene(spec);
  SolverOptions options;
  options.max_iterations = 40;
  const auto plain = solve(at_truth(scene, false, 0.0, false), options);
  const auto with_model = solve(at_truth(scene, true, 0.0, false), options);
  REQUIRE(plain.ok());
  REQUIRE(with_model.ok());
  CHECK(std::abs(plain.value().summary.rms_px - with_model.value().summary.rms_px) < 1e-6);
}
