// Gravity/IMU soft priors (chunk 07N): hints, never overrides.

#include "librecam/gravity.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "librecam/solver.hpp"
#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

struct Setup {
  Scene scene;
  SolveProblem problem;
};

Setup make_setup() {
  SceneSpec spec;
  spec.path = PathKind::kHandheld;
  spec.frames = 12;
  spec.points = 60;
  spec.noise_px = 0.3;
  Setup s;
  s.scene = make_scene(spec);
  Project p = s.scene.project;
  for (const auto& [frame, pose] : s.scene.truth.poses) {
    p.poses.push_back(FramePose{frame, pose});
  }
  for (const auto& [id, x] : s.scene.truth.points) {
    p.points.push_back(PointEntry{id, x});
  }
  auto problem = build_problem(p);
  REQUIRE(problem.ok());
  for (int i = 0; i < 4; ++i) {
    problem.value().intrinsics.fix(i);
  }
  s.problem = problem.value();
  return s;
}

// Gravity priors as a phone would record them: down in the camera frame, with an error.
PriorMap measured_gravity(const Scene& scene, const Sophus::SO3d& error, double sigma) {
  PriorMap out;
  for (const auto& [frame, pose] : scene.truth.poses) {
    const Vec3 g = error * (pose.so3() * Vec3::UnitY());
    Prior prior;
    prior.value = g;
    prior.covariance = Eigen::MatrixXd::Identity(3, 3) * sigma * sigma;
    out["gravity_" + std::to_string(frame)] = prior;
  }
  return out;
}

double worst_rotation_error_deg(const Scene& scene, const SolveProblem& solved) {
  double worst = 0.0;
  for (std::size_t i = 0; i < solved.frames.size(); ++i) {
    worst = std::max(worst, (solved.cameras[i].so3().inverse() * scene.truth.poses.at(solved.frames[i]).so3())
                                    .log().norm() * 180.0 / 3.14159265358979);
  }
  return worst;
}

}  // namespace

TEST_CASE("gravity: a wrong gravity prior never overrides the track evidence", "[gravity]") {
  Setup setup = make_setup();
  SolverOptions options;
  options.max_iterations = 60;
  const auto without = solve(setup.problem, options);
  REQUIRE(without.ok());
  const double base = worst_rotation_error_deg(setup.scene, without.value().problem);

  // 20 degrees of roll in every measurement: wildly wrong.
  SolveProblem biased = setup.problem;
  const int added = add_gravity_prior(
      biased, measured_gravity(setup.scene, Sophus::SO3d::exp(Vec3(0.0, 0.0, 0.35)), 0.05));
  CHECK(added == 12);
  const auto with_bad = solve(biased, options);
  REQUIRE(with_bad.ok());
  const double moved = worst_rotation_error_deg(setup.scene, with_bad.value().problem);
  INFO("without " << base << " deg, with a wrong prior " << moved << " deg");
  CHECK(moved < base + 0.1);  // The tracks win.
  // The default weight is small.
  CHECK(GravityOptions{}.weight <= 0.1);
}

TEST_CASE("gravity: an accurate prior is no worse than none", "[gravity]") {
  Setup setup = make_setup();
  SolverOptions options;
  options.max_iterations = 60;
  const auto without = solve(setup.problem, options);
  SolveProblem aided = setup.problem;
  add_gravity_prior(aided, measured_gravity(setup.scene, Sophus::SO3d(), 0.02));
  const auto with_good = solve(aided, options);
  REQUIRE(without.ok());
  REQUIRE(with_good.ok());
  CHECK(worst_rotation_error_deg(setup.scene, with_good.value().problem) <=
        worst_rotation_error_deg(setup.scene, without.value().problem) + 0.02);
  CHECK(with_good.value().summary.terms.size() == 12);
  CHECK(with_good.value().summary.terms.front().name.rfind("gravity ", 0) == 0);
}

TEST_CASE("gravity: unusable priors and zero weight add nothing", "[gravity]") {
  Setup setup = make_setup();
  PriorMap odd;
  odd["focal_length_px"] = Prior{};
  odd["gravity_x"] = Prior{};
  odd["gravity_9999"] = measured_gravity(setup.scene, Sophus::SO3d(), 0.05).begin()->second;
  CHECK(add_gravity_prior(setup.problem, odd) == 0);
  GravityOptions off;
  off.weight = 0.0;
  CHECK(add_gravity_prior(setup.problem, measured_gravity(setup.scene, Sophus::SO3d(), 0.05), off) == 0);
  CHECK(setup.problem.terms.empty());
}
