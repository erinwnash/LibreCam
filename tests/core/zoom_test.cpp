// Zoom curves and focus breathing (chunk 07J).

#include "librecam/zoom.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "librecam/solver.hpp"
#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

ZoomCurve ramp(int n, double from, double to) {
  ZoomCurve c;
  for (int i = 0; i < n; ++i) {
    c.frames.push_back(i);
    c.focal.push_back(from + (to - from) * i / (n - 1));
  }
  return c;
}

}  // namespace

TEST_CASE(
    "zoom: filtering a noisy curve moves it towards the truth and zero strength is idempotent",
    "[zoom]") {
  const ZoomCurve truth = ramp(40, 1200.0, 1800.0);
  ZoomCurve noisy = truth;
  std::mt19937 rng = scene_rng(4);
  std::normal_distribution<double> n(0.0, 8.0);
  for (double& f : noisy.focal) {
    f += n(rng);
  }
  const ZoomCurve same = noisy.filtered(0.0);
  CHECK(same.focal == noisy.focal);
  const ZoomCurve smooth = noisy.filtered(0.3);
  double before = 0.0;
  double after = 0.0;
  for (std::size_t i = 0; i < truth.focal.size(); ++i) {
    before += std::pow(noisy.focal[i] - truth.focal[i], 2);
    after += std::pow(smooth.focal[i] - truth.focal[i], 2);
  }
  CHECK(after < 0.5 * before);
  // The ends do not sag: a ramp filtered with odd reflection stays a ramp there.
  // Judged on a noise-free ramp: with noise, how far an end lands from the truth is one draw of the
  // noise (the check was a coin toss against the generator of the platform), while a sag is a bias
  // the filter itself puts there and shows on the clean ramp.
  const ZoomCurve clean = truth.filtered(0.3);
  CHECK(std::abs(clean.focal.front() - truth.focal.front()) < 0.5);
  CHECK(std::abs(clean.focal.back() - truth.focal.back()) < 0.5);
}

TEST_CASE("zoom: editing sets the value and fades out smoothly", "[zoom]") {
  const ZoomCurve base = ramp(30, 1000.0, 1000.0);
  const ZoomCurve edited = base.edited(15, 1200.0, 6);
  CHECK(std::abs(edited.at(15) - 1200.0) < 1e-9);
  CHECK(std::abs(edited.at(21) - 1000.0) < 1e-9);  // Untouched beyond the falloff.
  CHECK(edited.at(18) > 1000.0);
  CHECK(edited.at(18) < 1200.0);
  CHECK(base.at(-5) == 1000.0);  // Held beyond the ends.
}

TEST_CASE("zoom: a moving zoom on an orbit solves with per-frame focal", "[zoom]") {
  SceneSpec spec;
  spec.path = PathKind::kOrbit;
  spec.orbit_degrees = 50.0;
  spec.frames = 12;
  spec.points = 60;
  spec.noise_px = 0.15;
  spec.focal_end_px = 1900.0;
  const Scene scene = make_scene(spec);

  Project p = scene.project;
  for (const auto& [frame, pose] : scene.truth.poses) {
    p.poses.push_back(FramePose{frame, pose});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{id, x});
  }
  p.camera.fx = p.camera.fy = 1500.0;  // Same guess for every frame.
  auto problem = build_problem(p);
  REQUIRE(problem.ok());
  give_each_camera_own_focal(problem.value());
  add_focal_smoothness(problem.value(), 2.0);
  SolverOptions options;
  options.max_iterations = 120;
  const auto solved = solve(problem.value(), options);
  REQUIRE(solved.ok());
  const ZoomCurve curve = zoom_curve_of(solved.value().problem);
  REQUIRE(curve.focal.size() == scene.focal_per_frame.size());
  for (std::size_t i = 0; i < curve.focal.size(); ++i) {
    CHECK(std::abs(curve.focal[i] - scene.focal_per_frame[i]) / scene.focal_per_frame[i] < 0.02);
  }
  CHECK(solved.value().summary.terms.front().name == "focal smoothness");
}

TEST_CASE("zoom: focus breathing is recovered from focal and focus distance", "[zoom]") {
  const std::vector<double> distance = {0.8, 1.0, 1.5, 2.5, 4.0, 8.0, 20.0};
  ZoomCurve curve;
  const double f_ref = 1500.0;
  const double c = 0.12;  // Metres.
  for (std::size_t i = 0; i < distance.size(); ++i) {
    curve.frames.push_back(static_cast<int>(i));
    curve.focal.push_back(f_ref * (1.0 + c * (1.0 / distance[i] - 1.0 / 20.0)));
  }
  const FocusBreathing fit = fit_focus_breathing(curve, distance);
  CHECK(std::abs(fit.coefficient - c) < 1e-6);
  CHECK(std::abs(fit.reference_focal - f_ref) < 1e-6);
  CHECK(fit.rms_px < 1e-6);
  CHECK(fit_focus_breathing(ramp(2, 1000, 1100), {1.0, 2.0}).coefficient ==
        0.0);  // Too few frames.
}
