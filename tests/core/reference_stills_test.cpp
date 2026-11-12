// Reference still frames (chunk 07F): other cameras, own intrinsics, depth for a nodal shot.

#include "librecam/reference_stills.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

constexpr int kStillWidth = 1600;
constexpr int kStillHeight = 900;

// A photograph of the scene from another position with another lens.
ReferenceStill photograph(const Scene& scene, int frame, const Intrinsics& k,
                          const Sophus::SE3d& pose, unsigned seed) {
  std::mt19937 rng = scene_rng(seed);
  std::normal_distribution<double> noise(0.0, 0.2);
  ReferenceStill still;
  still.frame = frame;
  still.intrinsics = k;
  for (const auto& [id, x] : scene.truth.points) {
    const auto uv = project(Pose{pose}, k, x);
    if (uv && uv->x() > 5 && uv->y() > 5 && uv->x() < kStillWidth - 5 &&
        uv->y() < kStillHeight - 5) {
      still.observations.emplace_back(id, *uv + Vec2(noise(rng), noise(rng)));
    }
  }
  return still;
}

SolveProblem problem_at_truth(const Scene& scene, bool nodal_start) {
  Project p = scene.project;
  for (const auto& [frame, pose] : scene.truth.poses) {
    p.poses.push_back(FramePose{frame, pose});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{id, nodal_start ? Vec3(8.0 * x.normalized()) : x});
  }
  auto problem = build_problem(p);
  REQUIRE(problem.ok());
  for (int i = 0; i < 4; ++i) {
    problem.value().intrinsics.fix(i);
  }
  return problem.value();
}

Sophus::SE3d other_position(double x, double yaw) {
  return Sophus::SE3d(Sophus::SO3d(Eigen::AngleAxisd(yaw, Vec3::UnitY()).toRotationMatrix()),
                      Vec3(-x, 0.0, 0.3));
}

}  // namespace

TEST_CASE("reference_stills: separate intrinsics per still are solved",
          "[reference_stills][slow]") {
  SceneSpec spec;
  spec.frames = 8;
  spec.points = 60;
  const Scene scene = make_scene(spec);
  const Intrinsics lens{1200.0, 1200.0, 0.5 * kStillWidth, 0.5 * kStillHeight};
  Intrinsics guess = lens;
  guess.fx = guess.fy = 1000.0;  // 17 % short.
  const std::vector<ReferenceStill> stills = {
      photograph(scene, 1000, guess, other_position(0.8, -0.05), 1),
      photograph(scene, 1001, guess, other_position(-0.9, 0.06), 2)};
  // The stills' true camera is `lens`; the observations were made with it.
  std::vector<ReferenceStill> real = stills;
  for (std::size_t i = 0; i < real.size(); ++i) {
    real[i] = photograph(scene, 1000 + static_cast<int>(i), lens,
                         i == 0 ? other_position(0.8, -0.05) : other_position(-0.9, 0.06), 1 + i);
    real[i].intrinsics = guess;
  }
  const SolveProblem problem = problem_at_truth(scene, false);
  ReferenceSolveOptions options;
  options.solver.loss = LossConfig{LossKind::kCauchy, 2.0};
  options.solver.max_iterations = 100;
  const auto solved = solve_with_reference_stills(problem, real, options);
  REQUIRE(solved.ok());
  const SolveProblem& out = solved.value().problem;
  REQUIRE(out.extra_intrinsics.size() == 2);
  for (const ParamBlock& block : out.extra_intrinsics) {
    CHECK(std::abs(block.values[0] - lens.fx) / lens.fx < 0.03);
  }
  // The shot's own intrinsics were not touched.
  CHECK(out.intrinsics.values[0] == problem.intrinsics.values[0]);
  CHECK(solved.value().summary.rms_px < 1.0);
}

TEST_CASE("reference_stills: too few shared points is a clear message",
          "[reference_stills][slow]") {
  SceneSpec spec;
  spec.frames = 6;
  spec.points = 30;
  const Scene scene = make_scene(spec);
  const SolveProblem problem = problem_at_truth(scene, false);
  ReferenceStill thin =
      photograph(scene, 1000, Intrinsics{1200, 1200, 800, 450}, other_position(0.5, 0.0), 3);
  thin.observations.resize(3);
  const ReferenceDataCheck check = check_reference_data(problem, {thin});
  CHECK_FALSE(check.ok);
  CHECK(check.message.find("1000") != std::string::npos);
  CHECK(check.message.find("at least 6") != std::string::npos);
  CHECK_FALSE(check_reference_data(problem, {}).ok);
  CHECK_FALSE(solve_with_reference_stills(problem, {thin}, ReferenceSolveOptions{}).ok());
  ReferenceStill clash =
      photograph(scene, 0, Intrinsics{1200, 1200, 800, 450}, other_position(0.5, 0.0), 3);
  CHECK_FALSE(solve_with_reference_stills(problem, {clash}, ReferenceSolveOptions{}).ok());
}

TEST_CASE("reference_stills: stills give a nodal shot its depth", "[reference_stills][slow]") {
  SceneSpec spec;
  spec.path = PathKind::kPan;
  spec.pan_degrees = 20.0;
  spec.frames = 8;
  spec.points = 60;
  const Scene scene = make_scene(spec);
  const Intrinsics lens{1200.0, 1200.0, 0.5 * kStillWidth, 0.5 * kStillHeight};
  const std::vector<ReferenceStill> stills = {
      photograph(scene, 1000, lens, other_position(0.8, -0.05), 1),
      photograph(scene, 1001, lens, other_position(-0.9, 0.06), 2)};
  // The pan alone knows directions only: points start on a sphere at a guessed 8 units.
  const SolveProblem problem = problem_at_truth(scene, true);
  ReferenceSolveOptions options;
  options.hold_sequence_translation = true;
  options.refine_still_intrinsics = false;  // Known lenses: depth would be ambiguous otherwise.
  options.solver.loss = LossConfig{LossKind::kCauchy, 2.0};
  options.solver.max_iterations = 200;
  const auto solved = solve_with_reference_stills(problem, stills, options);
  REQUIRE(solved.ok());
  const SolveProblem& out = solved.value().problem;
  // Depth is recovered up to one global scale: every point's distance has the same ratio to truth.
  std::vector<double> ratios;
  for (std::size_t i = 0; i < out.track_ids.size(); ++i) {
    ratios.push_back(out.points[i].norm() / scene.truth.points.at(out.track_ids[i]).norm());
  }
  std::sort(ratios.begin(), ratios.end());
  const double median = ratios[ratios.size() / 2];
  CHECK(ratios.front() / median > 0.93);
  CHECK(ratios.back() / median < 1.07);
  // Directions are untouched by the depth: the sequence cameras stayed at the origin.
  for (std::size_t i = 0; i < 8; ++i) {
    CHECK(out.cameras[i].translation().norm() < 1e-9);
  }
}
