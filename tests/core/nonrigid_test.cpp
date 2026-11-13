#include "librecam/nonrigid.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <optional>
#include <random>
#include <vector>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;

namespace {

constexpr int kFrames = 30;

Intrinsics lens() {
  return Intrinsics{.fx = 800.0, .fy = 800.0, .cx = 320.0, .cy = 240.0};
}

/// A marker moving on a smooth curve.
Vec3 truth(double t, double phase = 0.0) {
  return {0.6 * std::sin(0.3 * t + phase), 0.3 * std::cos(0.25 * t + phase),
          5.0 + 0.5 * std::sin(0.2 * t)};
}

Sophus::SE3d left_pose() {
  return {};
}

Sophus::SE3d right_pose() {
  return {Sophus::SO3d(), Vec3(-0.5, 0.0, 0.0)};  // 0.5 to the right of the left camera
}

std::optional<Vec2> project_to(const Sophus::SE3d& pose, const Vec3& x) {
  const Vec3 c = pose * x;
  if (c.z() < 0.1) {
    return std::nullopt;
  }
  return Vec2(lens().fx * c.x() / c.z() + lens().cx, lens().fy * c.y() / c.z() + lens().cy);
}

struct Shot {
  std::vector<NonRigidCamera> cameras;
  std::vector<NonRigidObservation> observations;
};

struct Spec {
  bool both = true;               ///< Both cameras, or only the left.
  double right_shift = 0.0;       ///< The right camera sees each frame this much later (frames).
  bool tell_solver_shift = true;  ///< Give the solver the true time of the right camera.
  std::vector<int> missing;       ///< Frames with no observation at all.
  double noise_px = 0.2;
  int marker = 7;
  double phase = 0.0;
};

void add_marker(Shot& shot, const Spec& spec, std::mt19937& rng) {
  std::normal_distribution<double> noise(0.0, spec.noise_px);
  for (int f = 0; f < kFrames; ++f) {
    if (std::ranges::count(spec.missing, f) > 0) {
      continue;
    }
    const auto add = [&](const Sophus::SE3d& pose, double seen_at, double told_time) {
      const auto uv = project_to(pose, truth(seen_at, spec.phase));
      REQUIRE(uv.has_value());
      shot.cameras.push_back(
          NonRigidCamera{.camera_from_world = pose, .intrinsics = lens(), .time = told_time});
      shot.observations.push_back(
          NonRigidObservation{.camera = static_cast<int>(shot.cameras.size()) - 1,
                              .point = spec.marker,
                              .uv = *uv + Vec2(noise(rng), noise(rng))});
    };
    add(left_pose(), f, f);
    if (spec.both) {
      add(right_pose(), f + spec.right_shift, spec.tell_solver_shift ? f + spec.right_shift : f);
    }
  }
}

Shot make_shot(const Spec& spec) {
  std::mt19937 rng(11);  // NOLINT(bugprone-random-generator-seed): deterministic on purpose
  Shot shot;
  add_marker(shot, spec, rng);
  return shot;
}

NonRigidOptions on() {
  NonRigidOptions o;
  o.enabled = true;
  return o;
}

/// RMS 3D error of a trajectory against the truth over `frames`.
double rms_error(const NonRigidTrajectory& t, double phase = 0.0, int from = 0,
                 int to = kFrames - 1) {
  double sum = 0.0;
  int n = 0;
  for (std::size_t i = 0; i < t.frames.size(); ++i) {
    if (t.frames[i] < from || t.frames[i] > to) {
      continue;
    }
    sum += (t.positions[i] - truth(t.frames[i], phase)).squaredNorm();
    ++n;
  }
  return std::sqrt(sum / std::max(n, 1));
}

}  // namespace

TEST_CASE("nonrigid: it is off unless asked for", "[nonrigid]") {
  const Shot shot = make_shot(Spec{});
  const auto refused = solve_nonrigid(shot.cameras, shot.observations, NonRigidOptions{});
  REQUIRE_FALSE(refused.ok());
  CHECK(refused.error().message.find("experimental") != std::string::npos);
  CHECK_FALSE(NonRigidOptions{}.enabled);
}

TEST_CASE("nonrigid: two cameras recover a moving point frame by frame", "[nonrigid]") {
  const Shot shot = make_shot(Spec{});
  const auto sol = solve_nonrigid(shot.cameras, shot.observations, on());
  REQUIRE(sol.ok());
  REQUIRE(sol.value().trajectories.size() == 1);
  const NonRigidTrajectory& t = sol.value().trajectories[0];
  CHECK(t.point == 7);
  CHECK(t.frames.size() == static_cast<std::size_t>(kFrames));
  CHECK(t.frames.front() == 0);
  CHECK(t.frames.back() == kFrames - 1);
  CHECK(rms_error(t) < 0.02);
  CHECK(std::ranges::all_of(t.well_determined, [](bool b) { return b; }));
  CHECK(t.ray_angle_deg[10] == Approx(std::atan(0.5 / 5.0) * 180.0 / 3.14159265).margin(1.0));
  CHECK(sol.value().rms_px < 0.35);
}

TEST_CASE("nonrigid: smoothness averages the noise down", "[nonrigid]") {
  const Shot shot = make_shot(Spec{});
  NonRigidOptions loose = on();
  loose.smoothness = 0.0;
  NonRigidOptions smooth = on();
  smooth.smoothness = 20.0;
  const auto a = solve_nonrigid(shot.cameras, shot.observations, loose);
  const auto b = solve_nonrigid(shot.cameras, shot.observations, smooth);
  REQUIRE(a.ok());
  REQUIRE(b.ok());
  CHECK(rms_error(b.value().trajectories[0]) < rms_error(a.value().trajectories[0]));
}

TEST_CASE("nonrigid: a gap in the observations is bridged by smooth motion", "[nonrigid]") {
  Spec spec;
  spec.missing = {11, 12, 13};
  const Shot shot = make_shot(spec);
  NonRigidOptions o = on();
  o.smoothness = 20.0;
  const auto sol = solve_nonrigid(shot.cameras, shot.observations, o);
  REQUIRE(sol.ok());
  const NonRigidTrajectory& t = sol.value().trajectories[0];
  CHECK(t.frames.size() == static_cast<std::size_t>(kFrames));  // the gap is inside the grid
  CHECK(rms_error(t, 0.0, 11, 13) < 0.1);                       // plausible through the gap
  CHECK_FALSE(t.well_determined[12]);                           // but not claimed as measured
  CHECK(t.ray_angle_deg[12] == 0.0);
  CHECK(t.well_determined[5]);
}

TEST_CASE("nonrigid: a subframe time shift is modelled, not smeared", "[nonrigid]") {
  Spec shifted;
  shifted.right_shift = 0.4;
  Spec ignored = shifted;
  ignored.tell_solver_shift = false;  // the solver is told the frames were simultaneous
  NonRigidOptions o = on();
  o.smoothness = 2.0;
  const auto right = solve_nonrigid(make_shot(shifted).cameras, make_shot(shifted).observations, o);
  const auto wrong = solve_nonrigid(make_shot(ignored).cameras, make_shot(ignored).observations, o);
  REQUIRE(right.ok());
  REQUIRE(wrong.ok());
  const double with_shift = rms_error(right.value().trajectories[0], 0.0, 2, kFrames - 3);
  const double without = rms_error(wrong.value().trajectories[0], 0.0, 2, kFrames - 3);
  // Interleaved frames couple neighbouring depths, so the noise is amplified a little (about 0.05
  // against 0.02 when simultaneous); ignoring the shift costs ten times that.
  CHECK(with_shift < 0.07);
  CHECK(without > 5.0 * with_shift);
}

TEST_CASE("nonrigid: one static camera cannot measure depth and says so", "[nonrigid]") {
  Spec spec;
  spec.both = false;
  const Shot shot = make_shot(spec);
  const auto sol = solve_nonrigid(shot.cameras, shot.observations, on());
  REQUIRE(sol.ok());
  const NonRigidTrajectory& t = sol.value().trajectories[0];
  CHECK(std::ranges::none_of(t.well_determined, [](bool b) { return b; }));
  CHECK(std::ranges::all_of(t.ray_angle_deg, [](double a) { return a == 0.0; }));
  // The image position still fits: only the depth along each ray is a guess.
  CHECK(sol.value().rms_px < 0.5);
}

TEST_CASE("nonrigid: markers are solved independently and reported by id", "[nonrigid]") {
  std::mt19937 rng(3);  // NOLINT(bugprone-random-generator-seed): deterministic on purpose
  Shot shot;
  Spec a;
  a.marker = 42;
  a.phase = 0.0;
  Spec b;
  b.marker = 5;
  b.phase = 1.3;
  add_marker(shot, a, rng);
  add_marker(shot, b, rng);
  const auto sol = solve_nonrigid(shot.cameras, shot.observations, on());
  REQUIRE(sol.ok());
  REQUIRE(sol.value().trajectories.size() == 2);
  CHECK(sol.value().trajectories[0].point == 5);  // ascending id
  CHECK(sol.value().trajectories[1].point == 42);
  CHECK(rms_error(sol.value().trajectories[0], 1.3) < 0.02);
  CHECK(rms_error(sol.value().trajectories[1], 0.0) < 0.02);
}

TEST_CASE("nonrigid: bad input is an error", "[nonrigid]") {
  const Shot good = make_shot(Spec{});
  CHECK_FALSE(solve_nonrigid({}, good.observations, on()).ok());
  CHECK_FALSE(solve_nonrigid(good.cameras, {}, on()).ok());
  auto bad = good.observations;
  bad[0].camera = 9999;
  CHECK_FALSE(solve_nonrigid(good.cameras, bad, on()).ok());
  auto nan_uv = good.observations;
  nan_uv[0].uv = Vec2(std::nan(""), 1.0);
  CHECK_FALSE(solve_nonrigid(good.cameras, nan_uv, on()).ok());
  auto cams = good.cameras;
  cams[0].intrinsics.fx = 0.0;
  CHECK_FALSE(solve_nonrigid(cams, good.observations, on()).ok());
  cams = good.cameras;
  cams[0].time = std::nan("");
  CHECK_FALSE(solve_nonrigid(cams, good.observations, on()).ok());
  NonRigidOptions o = on();
  o.smoothness = -1.0;
  CHECK_FALSE(solve_nonrigid(good.cameras, good.observations, o).ok());
  o = on();
  o.initial_depth = 0.0;
  CHECK_FALSE(solve_nonrigid(good.cameras, good.observations, o).ok());
}

TEST_CASE("nonrigid: the same input gives the same answer", "[nonrigid]") {
  const Shot shot = make_shot(Spec{});
  const auto a = solve_nonrigid(shot.cameras, shot.observations, on());
  const auto b = solve_nonrigid(shot.cameras, shot.observations, on());
  REQUIRE(a.ok());
  REQUIRE(b.ok());
  CHECK(a.value().rms_px == b.value().rms_px);
  CHECK(a.value().trajectories[0].positions[12] == b.value().trajectories[0].positions[12]);
}
