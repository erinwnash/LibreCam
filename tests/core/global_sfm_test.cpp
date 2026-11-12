// Global strategy and strategy selection (chunk 07C).

#include "librecam/global_sfm.hpp"

#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstdio>

#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

Scene long_shot(int frames, unsigned seed = 3) {
  SceneSpec spec;
  spec.path = PathKind::kHandheld;
  spec.frames = frames;
  spec.points = 140;
  spec.baseline = 6.0;
  spec.noise_px = 0.25;
  spec.seed = seed;
  return make_scene(spec);
}

Metrics score(const Scene& scene, const SfmResult& r) {
  const auto m = evaluate(r.project, scene.truth);
  if (!m.ok()) {
    FAIL(m.error().message);
  }
  return m.value();
}

}  // namespace

TEST_CASE("global_sfm: rotation and translation averaging solve a long shot",
          "[global_sfm][slow]") {
  const Scene scene = long_shot(36);
  GlobalSfmOptions options;
  const auto solved = solve_global(scene.project, options);
  if (!solved.ok()) {
    FAIL(solved.error().message);
  }
  CHECK(solved.value().unregistered.empty());
  const Metrics m = score(scene, solved.value());
  CHECK(m.abs_rotation_mean_deg < 0.3);
  CHECK(m.point_median_error < 0.1);
}

TEST_CASE("global_sfm: the strategy is selectable and auto can be overridden",
          "[global_sfm][slow]") {
  const Scene scene = long_shot(24);
  SolveStrategy used = SolveStrategy::kAuto;
  StrategyOptions options;
  options.strategy = SolveStrategy::kIncremental;
  REQUIRE(solve_shot(scene.project, options, &used).ok());
  CHECK(used == SolveStrategy::kIncremental);
  options.strategy = SolveStrategy::kGlobal;
  REQUIRE(solve_shot(scene.project, options, &used).ok());
  CHECK(used == SolveStrategy::kGlobal);
  options.strategy = SolveStrategy::kAuto;  // 24 frames: under the threshold, so incremental.
  REQUIRE(solve_shot(scene.project, options, &used).ok());
  CHECK(used == SolveStrategy::kIncremental);
  options.auto_global_min_frames = 10;  // Lower the threshold: auto now goes global.
  REQUIRE(solve_shot(scene.project, options, &used).ok());
  CHECK(used == SolveStrategy::kGlobal);
  CHECK(std::string(to_string(SolveStrategy::kGlobal)) == "global");
}

TEST_CASE("global_sfm: unusable input is an error", "[global_sfm][slow]") {
  Project empty;
  empty.camera.fx = empty.camera.fy = 1000.0;
  CHECK_FALSE(solve_global(empty, GlobalSfmOptions{}).ok());
  CHECK_FALSE(solve_shot(empty, StrategyOptions{}).ok());
}

// Not a pass/fail test: prints the timing and accuracy of both strategies for docs/perf. Run with
//   librecam_tests "[bench]"
TEST_CASE("global_sfm: strategy benchmark on long shots", "[bench][.]") {
  for (const int frames : {30, 60, 90}) {
    const Scene scene = long_shot(frames, 5);
    for (const SolveStrategy strategy : {SolveStrategy::kIncremental, SolveStrategy::kGlobal}) {
      StrategyOptions options;
      options.strategy = strategy;
      const auto t0 = std::chrono::steady_clock::now();
      const auto solved = solve_shot(scene.project, options);
      const double seconds =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      if (solved.ok()) {
        const Metrics m = score(scene, solved.value());
        std::printf(
            "BENCH frames %3d %-11s %7.2f s  rot %.4f deg  point median %.4f  registered %zu/%d\n",
            frames, to_string(strategy), seconds, m.abs_rotation_mean_deg, m.point_median_error,
            solved.value().registered.size(), frames);
      } else {
        std::printf("BENCH frames %3d %-11s failed: %s\n", frames, to_string(strategy),
                    solved.error().message.c_str());
      }
    }
  }
}
