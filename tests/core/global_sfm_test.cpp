// Global strategy and strategy selection (chunk 07C).

#include "librecam/global_sfm.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstdio>
#include <limits>
#include <set>
#include <vector>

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

TEST_CASE("global_sfm: a slow, steady move is paired by parallax, not only by stride", "[global_sfm][slow]") {
  // 120 frames along a short dolly: a few hundredths of a degree between neighbours, a fraction of one at stride 21.
  SceneSpec spec;
  spec.path = PathKind::kDolly;
  spec.frames = 120;
  spec.points = 160;
  spec.baseline = 1.2;
  spec.noise_px = 0.2;
  spec.seed = 11;
  const Scene scene = make_scene(spec);

  GlobalSfmOptions strides_only;
  strides_only.parallax_partners = false;
  const auto before = solve_global(scene.project, strides_only);
  const std::size_t placed_before = before.ok() ? before.value().registered.size() : 0;

  const auto after = solve_global(scene.project, GlobalSfmOptions{});
  if (!after.ok()) {
    FAIL(after.error().message);
  }
  CHECK(after.value().registered.size() >= placed_before);
  CHECK(after.value().registered.size() >= static_cast<std::size_t>(0.9 * spec.frames));
  const Metrics m = score(scene, after.value());
  CHECK(m.abs_rotation_mean_deg < 0.3);
}

TEST_CASE("global_sfm: unusable input is an error", "[global_sfm][slow]") {
  Project empty;
  empty.camera.fx = empty.camera.fy = 1000.0;
  CHECK_FALSE(solve_global(empty, GlobalSfmOptions{}).ok());
  CHECK_FALSE(solve_shot(empty, StrategyOptions{}).ok());
}

TEST_CASE("global_sfm: a first frame that connects to nothing is left out, not a crash",
          "[global_sfm][slow]") {
  // A slate, or a locked-off start: the first frame with observations shares no track with any
  // other frame. The chain of frame relations used to start from it alone, found nothing to
  // average and ran an SVD on an empty matrix.
  Scene scene = long_shot(24);
  int first = std::numeric_limits<int>::max();
  for (const Track& t : scene.project.tracks) {
    for (const Observation& o : t.observations) {
      first = std::min(first, o.frame);
    }
  }
  for (Track& t : scene.project.tracks) {
    std::erase_if(t.observations, [&](const Observation& o) { return o.frame == first; });
  }
  std::erase_if(scene.project.tracks, [](const Track& t) { return t.observations.size() < 2; });
  std::set<int> real_frames;
  for (const Track& t : scene.project.tracks) {
    for (const Observation& o : t.observations) {
      real_frames.insert(o.frame);
    }
  }
  for (int i = 0; i < 30; ++i) {
    Track lone;
    lone.id = 100000 + i;
    lone.observations.push_back(Observation{first, Vec2(60.0 + 11.0 * (i % 10), 80.0 + 17.0 * (i / 10))});
    scene.project.tracks.push_back(lone);
  }

  const auto solved = solve_global(scene.project, GlobalSfmOptions{});
  if (!solved.ok()) {
    FAIL(solved.error().message);
  }
  CHECK(solved.value().unregistered == std::vector<int>{first});
  CHECK(solved.value().registered.size() == real_frames.size());
  CHECK(solved.value().rms_px < 1.5);
}

TEST_CASE("global_sfm: nothing to average is a clear error, not a crash", "[global_sfm][slow]") {
  // Every frame has observations but no track spans two frames: there is no pair to relate.
  Scene scene = long_shot(12);
  for (Track& t : scene.project.tracks) {
    t.observations.resize(1);
  }
  const auto solved = solve_global(scene.project, GlobalSfmOptions{});
  CHECK_FALSE(solved.ok());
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
