// Path smoothness priors and spline paths (chunk 07H).

#include "librecam/path_prior.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "librecam/solver.hpp"
#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

// A noisy-track shot: few points and a lot of pixel noise, so unaided poses jitter.
Scene jittery_scene() {
  SceneSpec spec;
  spec.path = PathKind::kDolly;
  spec.frames = 30;
  spec.points = 24;
  spec.noise_px = 2.0;
  spec.seed = 3;
  return make_scene(spec);
}

SolveProblem start_near_truth(const Scene& scene, double perturbation) {
  Project p = scene.project;
  std::mt19937 rng = scene_rng(11);
  std::normal_distribution<double> n(0.0, std::max(perturbation, 1e-12));
  for (const auto& [frame, pose] : scene.truth.poses) {
    p.poses.push_back(FramePose{
        frame, Sophus::SE3d(pose.so3(), pose.translation() + Vec3(n(rng), n(rng), n(rng)))});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{id, x + Vec3(n(rng), n(rng), n(rng))});
  }
  auto problem = build_problem(p);
  REQUIRE(problem.ok());
  for (int i = 0; i < 4; ++i) {
    problem.value().intrinsics.fix(i);
  }
  return problem.value();
}

double centre_error(const Scene& scene, const SolveProblem& solved) {
  Project p = scene.project;
  for (std::size_t i = 0; i < solved.frames.size(); ++i) {
    p.poses.push_back(FramePose{solved.frames[i], solved.cameras[i]});
  }
  for (std::size_t i = 0; i < solved.track_ids.size(); ++i) {
    p.points.push_back(PointEntry{solved.track_ids[i], solved.points[i]});
  }
  const auto m = evaluate(p, scene.truth);
  REQUIRE(m.ok());
  return m.value().abs_translation_rmse;
}

}  // namespace

TEST_CASE("path_prior: smoothness improves pose error on jittery tracks within a deviation budget",
          "[path_prior][slow]") {
  const Scene scene = jittery_scene();
  SolverOptions options;
  options.loss = LossConfig{LossKind::kCauchy, 3.0};
  options.max_iterations = 80;

  const auto plain = solve(start_near_truth(scene, 0.05), options);
  REQUIRE(plain.ok());

  SolveProblem smooth_problem = start_near_truth(scene, 0.05);
  SmoothnessPrior prior;
  prior.position_sigma = Vec3(0.004, 0.004, 0.004);
  prior.rotation_sigma_degrees = Vec3(0.02, 0.02, 0.02);
  add_smoothness_prior(smooth_problem, prior);
  const auto smooth = solve(smooth_problem, options);
  REQUIRE(smooth.ok());

  const double error_plain = centre_error(scene, plain.value().problem);
  const double error_smooth = centre_error(scene, smooth.value().problem);
  INFO("plain " << error_plain << " smooth " << error_smooth);
  CHECK(error_smooth < 0.9 * error_plain);

  // The deviation from the unsmoothed path is reported, and stays within the budget.
  const PathDeviation moved =
      path_deviation(plain.value().problem.cameras, smooth.value().problem.cameras);
  CHECK(moved.position_max > 0.0);
  CHECK(moved.position_rms.maxCoeff() < 0.1);
  CHECK(moved.rotation_rms_degrees < 0.5);
  REQUIRE_FALSE(smooth.value().summary.terms.empty());
  CHECK(smooth.value().summary.terms.front().name == "path smoothness");
}

TEST_CASE("path_prior: strength is per axis and zero switches an axis off", "[path_prior][slow]") {
  const Scene scene = jittery_scene();
  SolveProblem problem = start_near_truth(scene, 0.0);
  SmoothnessPrior prior;
  prior.position_sigma = Vec3(0.001, 0.0, 0.0);  // Only x is constrained.
  add_smoothness_prior(problem, prior);
  const auto solved = solve(problem, SolverOptions{});
  REQUIRE(solved.ok());
  CHECK(solved.value().summary.terms.front().residual_blocks == 28);  // One per interior frame.
  SolveProblem none = start_near_truth(scene, 0.0);
  add_smoothness_prior(none, SmoothnessPrior{});
  CHECK(none.terms.empty());  // No strength, no term: the point-only solve.
}

TEST_CASE("path_prior: a spline path with fewer knots is stiffer and exposes its control points",
          "[path_prior][slow]") {
  const Scene scene = jittery_scene();
  SolveProblem problem = start_near_truth(scene, 0.03);
  const auto term = add_spline_path_prior(problem, SplinePathPrior{10, 0.003});
  SolverOptions options;
  options.loss = LossConfig{LossKind::kCauchy, 3.0};
  options.max_iterations = 80;
  const auto solved = solve(problem, options);
  REQUIRE(solved.ok());
  // 30 frames at one knot per 10 frames: 3 segments, 6 control points.
  CHECK(term->control_points().size() == 6);
  CHECK(solved.value().summary.terms.front().rms < 5.0);
  const auto plain = solve(start_near_truth(scene, 0.03), options);
  REQUIRE(plain.ok());
  CHECK(centre_error(scene, solved.value().problem) < centre_error(scene, plain.value().problem));
}
