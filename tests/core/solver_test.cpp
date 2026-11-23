#include "librecam/solver.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "support/scene.hpp"

using Catch::Approx;
using namespace librecam;
using librecam::testing::make_scene;

namespace {

SolveProblem problem_from(const Project& p) {
  const auto r = build_problem(p);
  REQUIRE(r.ok());
  return r.value();
}

}  // namespace

TEST_CASE("noiseless problem converges to the truth from a perturbed start", "[core][solver]") {
  const auto scene = make_scene(/*frames=*/12, /*points=*/50, /*noise_px=*/0.0,
                                /*pose_noise=*/0.03, /*point_noise=*/0.1);
  const auto out = solve(problem_from(scene.project), SolverOptions{});
  REQUIRE(out.ok());
  const SolveSummary& s = out.value().summary;
  CHECK(s.status == SolveStatus::kConverged);
  CHECK(s.initial_cost > s.final_cost);
  CHECK(s.rms_px < 1e-6);
  CHECK(s.camera_count == 12);
  CHECK(s.residuals_px.size() == 2 * static_cast<std::size_t>(s.observation_count));

  const Project solved = apply_solution(scene.project, out.value());
  const auto m = evaluate(solved, scene.truth);
  REQUIRE(m.ok());
  CHECK(m.value().point_rmse < 1e-5);
  CHECK(m.value().abs_translation_rmse < 1e-5);
  CHECK(m.value().abs_rotation_mean_deg < 1e-4);
  CHECK(solved.camera.source == ParamSource::kSolved);
  CHECK(solved.camera.fx == Approx(1200.0).epsilon(1e-6));
}

TEST_CASE("noisy problem reaches residuals near the noise level", "[core][solver]") {
  const auto scene = make_scene(12, 80, /*noise_px=*/0.5, 0.03, 0.1, /*seed=*/3);
  const auto out = solve(problem_from(scene.project), SolverOptions{});
  REQUIRE(out.ok());
  const double rms = out.value().summary.rms_px;
  // sqrt(2 * 0.5^2 / 2): each of u,v has std 0.5, so per-component RMS is about 0.5 (a bit less
  // after fitting parameters).
  CHECK(rms > 0.40);
  CHECK(rms < 0.55);
}

TEST_CASE("results are reproducible with one thread", "[core][solver]") {
  const auto scene = make_scene(8, 40, 0.3, 0.03, 0.1, 5);
  const SolveProblem sp = problem_from(scene.project);
  const auto a = solve(sp, SolverOptions{});
  const auto b = solve(sp, SolverOptions{});
  REQUIRE(a.ok());
  REQUIRE(b.ok());
  CHECK(a.value().summary.rms_px == b.value().summary.rms_px);
  CHECK(a.value().summary.final_cost == b.value().summary.final_cost);
  CHECK(a.value().problem.points[3] == b.value().problem.points[3]);
}

TEST_CASE("fixed intrinsics stay exactly where they were", "[core][solver]") {
  auto scene = make_scene(10, 50, 0.2, 0.02, 0.05, 7);
  scene.project.camera.fx = 1190.0;  // slightly wrong but fixed
  SolveProblem sp = problem_from(scene.project);
  sp.intrinsics.fix(0);
  const auto out = solve(sp, SolverOptions{});
  REQUIRE(out.ok());
  CHECK(out.value().problem.intrinsics.values[0] == 1190.0);
  // The other parameters were free to move.
  CHECK(out.value().problem.intrinsics.values[1] != sp.intrinsics.values[1]);
}

TEST_CASE("the gauge keeps camera 0 exactly in place", "[core][solver]") {
  const auto scene = make_scene(8, 40, 0.3, 0.03, 0.1, 9);
  const SolveProblem sp = problem_from(scene.project);
  const auto out = solve(sp, SolverOptions{});
  REQUIRE(out.ok());
  CHECK((out.value().problem.cameras[0].matrix() - sp.cameras[0].matrix()).norm() < 1e-12);
}

TEST_CASE("robust loss survives gross outliers where L2 does not", "[core][solver]") {
  auto scene = make_scene(12, 80, 0.2, 0.02, 0.05, 11);
  // Corrupt 10% of observations by hundreds of pixels.
  int n = 0;
  for (Track& t : scene.project.tracks) {
    for (Observation& o : t.observations) {
      if (++n % 10 == 0) {
        o.uv += Vec2(200.0, -150.0);
      }
    }
  }
  const SolveProblem sp = problem_from(scene.project);

  SolverOptions l2;
  SolverOptions huber;
  huber.loss = LossConfig{LossKind::kCauchy, 2.0};
  const auto a = solve(sp, l2);
  const auto b = solve(sp, huber);
  REQUIRE(a.ok());
  REQUIRE(b.ok());
  const auto ma = evaluate(apply_solution(scene.project, a.value()), scene.truth);
  const auto mb = evaluate(apply_solution(scene.project, b.value()), scene.truth);
  REQUIRE(ma.ok());
  REQUIRE(mb.ok());
  CHECK(mb.value().point_rmse < 0.2 * ma.value().point_rmse);
}

TEST_CASE("too little data is a clear error", "[core][solver]") {
  SolveProblem empty;
  CHECK_FALSE(solve(empty, SolverOptions{}).ok());
}

TEST_CASE("an observation that cannot be evaluated at the start is left out, not a failed solve", "[core][solver]") {
  // One point starts behind the first camera (a bad initial guess, or a wide lens at the edge of its valid field):
  // Ceres cannot evaluate that residual and refused to solve at all. Now it is left out and counted.
  const auto scene = make_scene(/*frames=*/12, /*points=*/50, /*noise_px=*/0.0,
                                /*pose_noise=*/0.01, /*point_noise=*/0.02);
  SolveProblem sp = problem_from(scene.project);
  const Sophus::SE3d& first = sp.cameras.front();
  const Vec3 centre = first.inverse().translation();
  const Vec3 forward = first.so3().inverse() * Vec3::UnitZ();
  int observed_by_first = -1;
  for (const ProblemObservation& o : sp.observations) {
    if (o.camera_index == 0) {
      observed_by_first = o.point_index;
      break;
    }
  }
  REQUIRE(observed_by_first >= 0);
  sp.points[static_cast<std::size_t>(observed_by_first)] = centre - 2.0 * forward;  // behind it
  const auto out = solve(sp, SolverOptions{});
  INFO(std::string(out.ok() ? "" : out.error().message));
  REQUIRE(out.ok());
  CHECK(out.value().summary.dropped_observations >= 1);
  CHECK(out.value().problem.observations.size() + static_cast<std::size_t>(out.value().summary.dropped_observations) ==
        sp.observations.size());
  CHECK(out.value().summary.residuals_px.size() == 2 * out.value().problem.observations.size());
  CHECK(out.value().summary.rms_px < 0.01);  // the rest solve as before
}
