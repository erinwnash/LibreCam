// Solve profiles (chunk 07T): fast, standard, thorough.

#include "librecam/solve_profile.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

// An orbit whose initial focal length is 12 % short and whose poses and points start off the
// truth: fast cannot fix the focal length, the others can.
struct Case {
  Scene scene;
  SolveProblem start;
};

Case make_case(unsigned seed) {
  SceneSpec spec;
  spec.path = PathKind::kOrbit;
  spec.orbit_degrees = 45.0;
  spec.frames = 10;
  spec.points = 70;
  spec.noise_px = 0.3;
  spec.seed = seed;
  Case c;
  c.scene = make_scene(spec);
  Project p = c.scene.project;
  p.camera.fx = p.camera.fy = 0.88 * spec.focal_px;
  std::mt19937 rng = scene_rng(seed + 9);
  std::normal_distribution<double> n(0.0, 0.03);
  for (const auto& [frame, pose] : c.scene.truth.poses) {
    p.poses.push_back(FramePose{
        frame, Sophus::SE3d(pose.so3(), pose.translation() + Vec3(n(rng), n(rng), n(rng)))});
  }
  for (const auto& [id, x] : c.scene.truth.points) {
    p.points.push_back(PointEntry{id, x + Vec3(n(rng), n(rng), n(rng))});
  }
  auto problem = build_problem(p);
  REQUIRE(problem.ok());
  problem.value().pixel_aspect_sigma = 1e-3;
  problem.value().intrinsics.fix(2);
  problem.value().intrinsics.fix(3);
  c.start = problem.value();
  return c;
}

double focal_error(const Case& c, const SolveOutput& o) {
  return std::abs(o.problem.intrinsics.values[0] - c.scene.spec.focal_px) / c.scene.spec.focal_px;
}

}  // namespace

TEST_CASE("solve_profile: profiles serialise into the project and round-trip", "[solve_profile]") {
  Project project;
  for (const SolveProfile& p : built_in_solve_profiles()) {
    set_solve_profile(project, p);
    const auto loaded = parse_project(serialize_project(project));
    REQUIRE(loaded.ok());
    const auto back = solve_profile_of(loaded.value());
    REQUIRE(back.ok());
    CHECK(back.value().name == p.name);
    CHECK(back.value().kind == p.kind);
    CHECK(back.value().restarts == p.restarts);
    CHECK(back.value().try_smooth_warp == p.try_smooth_warp);
    CHECK(back.value().loss.scale_px == p.loss.scale_px);
  }
  nlohmann::json bad = solve_profile_to_json(fast_solve_profile());
  bad["kind"] = "ludicrous";
  CHECK_FALSE(solve_profile_from_json(bad).ok());
  bad["kind"] = "fast";
  bad["restarts"] = 0;
  CHECK_FALSE(solve_profile_from_json(bad).ok());
  CHECK_FALSE(solve_profile_of(Project{}).ok());
}

TEST_CASE("solve_profile: the three profiles differ in what they ask for", "[solve_profile]") {
  const SolveProfile fast = fast_solve_profile();
  const SolveProfile standard = standard_solve_profile();
  const SolveProfile thorough = thorough_solve_profile();
  CHECK(fast.restarts == 1);
  CHECK_FALSE(fast.lens_model_selection);
  CHECK(standard.lens_model_selection);
  CHECK(standard.identifiability);
  CHECK(thorough.restarts > 1);
  CHECK(thorough.try_smooth_warp);
  CHECK(thorough.covariance);
  CHECK(thorough.reweighting_rounds > 0);
}

TEST_CASE("solve_profile: fast is much faster than thorough and error falls from fast to thorough",
          "[solve_profile][slow]") {
  const Case c = make_case(11);
  const auto fast = run_solve_profile(c.start, fast_solve_profile());
  const auto standard = run_solve_profile(c.start, standard_solve_profile());
  const auto thorough = run_solve_profile(c.start, thorough_solve_profile());
  REQUIRE(fast.ok());
  REQUIRE(standard.ok());
  REQUIRE(thorough.ok());

  INFO("seconds fast " << fast.value().report.seconds << " standard "
                       << standard.value().report.seconds << " thorough "
                       << thorough.value().report.seconds);
  // The cost is judged by the work done, not by the clock: on a fast machine both finish in a fraction
  // of a second and the ratio of the two wall times says nothing.
  CHECK(thorough.value().report.solves >= 2 * fast.value().report.solves);

  const double e_fast = focal_error(c, fast.value().output);
  const double e_standard = focal_error(c, standard.value().output);
  const double e_thorough = focal_error(c, thorough.value().output);
  INFO("focal error fast " << e_fast << " standard " << e_standard << " thorough " << e_thorough);
  CHECK(e_fast > 0.1);                            // Held at the wrong value.
  CHECK(e_standard < 0.25 * e_fast);              // Released and solved.
  CHECK(e_thorough <= e_standard * 1.05 + 1e-4);  // Never worse.

  // Each reports what it did and what it cost.
  CHECK(fast.value().report.solves == 1);
  CHECK(thorough.value().report.solves > standard.value().report.solves);
  CHECK_FALSE(standard.value().report.steps.empty());
  CHECK(thorough.value().report.covariance_computed);
  CHECK(fast.value().report.final_cost > thorough.value().report.final_cost);
}

TEST_CASE("solve_profile: a run without a usable start is an error", "[solve_profile]") {
  SolveProblem empty;
  CHECK_FALSE(run_solve_profile(empty, fast_solve_profile()).ok());
}
