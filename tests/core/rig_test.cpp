#include "librecam/rig.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <Eigen/Geometry>
#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <functional>
#include <numbers>
#include <optional>
#include <random>
#include <vector>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;

namespace {

constexpr int kFrames = 20;
constexpr int kPoints = 120;
constexpr double kBaseline = 0.12;

/// A smooth reference camera path: a slow dolly with a drifting pan, as camera_from_world.
Sophus::SE3d rig_pose_at(double t) {
  const Vec3 centre(0.04 * t, 0.03 * std::sin(0.25 * t), 0.05 * t);
  const double yaw = 0.015 * t + 0.02 * std::sin(0.3 * t);
  const double pitch = 0.01 * std::sin(0.2 * t);
  const Eigen::Quaterniond q =
      Eigen::AngleAxisd(yaw, Vec3::UnitY()) * Eigen::AngleAxisd(pitch, Vec3::UnitX());
  return Sophus::SE3d(q, centre).inverse();  // camera_from_world
}

Sophus::SE3d second_camera_from_rig() {
  // 12 cm to the right of the reference, toed in by 1 degree.
  const Eigen::Quaterniond toe(Eigen::AngleAxisd(-1.0 * std::numbers::pi / 180.0, Vec3::UnitY()));
  return {toe, Vec3(-kBaseline, 0.0, 0.0)};
}

Intrinsics lens_a() {
  return Intrinsics{.fx = 1000.0, .fy = 1000.0, .cx = 640.0, .cy = 360.0};
}

std::optional<Vec2> project_pixel(const Sophus::SE3d& camera_from_world, const Intrinsics& k,
                                  const Vec3& x) {
  const Vec3 c = camera_from_world * x;
  if (c.z() < 0.5) {
    return std::nullopt;
  }
  const Vec2 uv(k.fx * c.x() / c.z() + k.cx, k.fy * c.y() / c.z() + k.cy);
  if (uv.x() < 0 || uv.x() > 1280 || uv.y() < 0 || uv.y() > 720) {
    return std::nullopt;
  }
  return uv;
}

struct World {
  std::vector<Vec3> truth_points;
  std::mt19937 rng{12345};  // NOLINT(bugprone-random-generator-seed): deterministic on purpose
};

World make_world() {
  World w;
  std::uniform_real_distribution<double> ux(-4.0, 4.0);
  std::uniform_real_distribution<double> uy(-2.5, 2.5);
  std::uniform_real_distribution<double> uz(6.0, 14.0);
  for (int i = 0; i < kPoints; ++i) {
    w.truth_points.emplace_back(ux(w.rng), uy(w.rng), uz(w.rng));
  }
  return w;
}

struct Spec {
  double sync = 0.0;  ///< Truth offset of the second camera.
  Intrinsics second_lens = lens_a();
  double noise_px = 0.2;
};

/// Two cameras, observations from both, initial values deliberately off.
RigProblem make_problem(World& w, const Spec& spec, bool share_lens = true) {
  RigProblem p;
  RigCameraSpec ref;
  ref.name = "left";
  RigCameraSpec second;
  second.name = "right";
  second.camera_from_rig = second_camera_from_rig();
  second.lens = share_lens ? 0 : 1;
  p.cameras = {ref, second};
  p.lenses = {RigLens{.intrinsics = lens_a(), .solve = false}};
  if (!share_lens) {
    p.lenses.push_back(RigLens{.intrinsics = spec.second_lens, .solve = false});
  }
  std::normal_distribution<double> noise(0.0, spec.noise_px);
  std::normal_distribution<double> wobble(0.0, 1.0);
  for (int f = 0; f < kFrames; ++f) {
    p.times.push_back(f);
    p.rig_from_world.push_back(rig_pose_at(f));
  }
  for (const Vec3& x : w.truth_points) {
    p.points.emplace_back(x + 0.03 * Vec3(wobble(w.rng), wobble(w.rng), wobble(w.rng)));
  }
  for (int f = 0; f < kFrames; ++f) {
    for (std::size_t i = 0; i < w.truth_points.size(); ++i) {
      const Vec3& x = w.truth_points[i];
      if (auto uv = project_pixel(rig_pose_at(f), lens_a(), x)) {
        p.observations.push_back(RigObservation{.camera = 0,
                                                .frame = f,
                                                .point = static_cast<int>(i),
                                                .uv = *uv + Vec2(noise(w.rng), noise(w.rng))});
      }
      const Sophus::SE3d second_pose = second_camera_from_rig() * rig_pose_at(f + spec.sync);
      if (auto uv = project_pixel(second_pose, spec.second_lens, x)) {
        p.observations.push_back(RigObservation{.camera = 1,
                                                .frame = f,
                                                .point = static_cast<int>(i),
                                                .uv = *uv + Vec2(noise(w.rng), noise(w.rng))});
      }
    }
  }
  const Vec3 a = rig_pose_at(0).inverse().translation();
  const Vec3 b = rig_pose_at(kFrames - 1).inverse().translation();
  p.scale_length = (b - a).norm();
  return p;
}

/// Perturb what the solver should find: the second camera's pose.
void spoil_relative(RigProblem& p, double baseline_scale, double yaw_deg) {
  Sophus::SE3d& r = p.cameras[1].camera_from_rig;
  const Eigen::Quaterniond extra(
      Eigen::AngleAxisd(yaw_deg * std::numbers::pi / 180.0, Vec3::UnitY()));
  r = Sophus::SE3d(extra * r.unit_quaternion(), r.translation() * baseline_scale);
}

}  // namespace

TEST_CASE("rig: a stereo rig recovers its baseline within 0.5 percent", "[rig]") {
  World w = make_world();
  RigProblem p = make_problem(w, Spec{});
  spoil_relative(p, 1.08, 1.5);  // start 8 percent long and 1.5 degrees off
  p.cameras[1].fix_relative = false;
  const auto sol = solve_rig(p);
  REQUIRE(sol.ok());
  CHECK(sol.value().converged);
  CHECK(sol.value().baseline(1) == Approx(kBaseline).epsilon(0.005));
  const double angle = sol.value().camera_from_rig[1].unit_quaternion().angularDistance(
                           second_camera_from_rig().unit_quaternion()) *
                       180.0 / std::numbers::pi;
  CHECK(angle < 0.1);
  CHECK(sol.value().rms_px < 0.35);  // noise is 0.2 px per axis
  CHECK(sol.value().baseline(0) == Approx(0.0).margin(1e-12));
}

TEST_CASE("rig: a sync offset between the cameras is recovered to a tenth of a frame", "[rig]") {
  World w = make_world();
  Spec spec;
  spec.sync = 0.35;
  RigProblem p = make_problem(w, spec);
  p.cameras[1].camera_from_rig = second_camera_from_rig();  // the rig is known
  p.cameras[1].fix_relative = true;
  p.cameras[1].solve_sync = true;
  p.cameras[1].sync_offset = 0.0;  // start in step
  const auto sol = solve_rig(p);
  REQUIRE(sol.ok());
  CHECK(sol.value().sync_offsets[1] == Approx(0.35).margin(0.1));
  CHECK(sol.value().sync_offsets[0] == 0.0);
}

TEST_CASE("rig: sync and baseline can be solved together", "[rig]") {
  World w = make_world();
  Spec spec;
  spec.sync = -0.25;
  RigProblem p = make_problem(w, spec);
  spoil_relative(p, 0.95, -1.0);
  p.cameras[1].solve_sync = true;
  const auto sol = solve_rig(p);
  REQUIRE(sol.ok());
  CHECK(sol.value().sync_offsets[1] == Approx(-0.25).margin(0.1));
  CHECK(sol.value().baseline(1) == Approx(kBaseline).epsilon(0.01));
}

TEST_CASE("rig: a fixed relative pose is held exactly", "[rig]") {
  World w = make_world();
  RigProblem p = make_problem(w, Spec{});
  spoil_relative(p, 1.2, 3.0);
  const Sophus::SE3d held = p.cameras[1].camera_from_rig;
  p.cameras[1].fix_relative = true;
  const auto sol = solve_rig(p);
  REQUIRE(sol.ok());
  CHECK((sol.value().camera_from_rig[1].matrix() - held.matrix()).norm() < 1e-12);
  CHECK(sol.value().rms_px > 0.5);  // a wrong rig cannot fit the data
}

TEST_CASE("rig: independent lenses are solved, shared lenses share one set", "[rig]") {
  World w = make_world();
  Spec spec;
  spec.second_lens = Intrinsics{.fx = 1200.0, .fy = 1200.0, .cx = 650.0, .cy = 355.0};
  RigProblem p = make_problem(w, spec, /*share_lens=*/false);
  p.lenses[1].intrinsics = Intrinsics{.fx = 1100.0, .fy = 1100.0, .cx = 640.0, .cy = 360.0};
  p.lenses[1].solve = true;
  const auto sol = solve_rig(p);
  REQUIRE(sol.ok());
  CHECK(sol.value().lenses[1].fx == Approx(1200.0).epsilon(0.01));
  CHECK(sol.value().lenses[0].fx == 1000.0);  // the held lens did not move
  CHECK(sol.value().baseline(1) == Approx(kBaseline).epsilon(0.01));

  World w2 = make_world();
  RigProblem shared = make_problem(w2, Spec{}, /*share_lens=*/true);
  shared.lenses[0].intrinsics.fx = 950.0;
  shared.lenses[0].intrinsics.fy = 950.0;
  shared.lenses[0].solve = true;
  const auto both = solve_rig(shared);
  REQUIRE(both.ok());
  REQUIRE(both.value().lenses.size() == 1);
  CHECK(both.value().lenses[0].fx == Approx(1000.0).epsilon(0.01));  // both cameras inform it
}

TEST_CASE("rig: a single camera is an ordinary solve", "[rig]") {
  World w = make_world();
  RigProblem p = make_problem(w, Spec{});
  p.cameras.pop_back();
  std::erase_if(p.observations, [](const RigObservation& o) { return o.camera == 1; });
  const auto sol = solve_rig(p);
  REQUIRE(sol.ok());
  CHECK(sol.value().camera_from_rig.size() == 1);
  CHECK(sol.value().rms_px < 0.35);
}

TEST_CASE("rig: the same problem gives the same answer", "[rig]") {
  World a = make_world();
  World b = make_world();
  RigProblem pa = make_problem(a, Spec{});
  RigProblem pb = make_problem(b, Spec{});
  spoil_relative(pa, 1.05, 1.0);
  spoil_relative(pb, 1.05, 1.0);
  const auto sa = solve_rig(pa);
  const auto sb = solve_rig(pb);
  REQUIRE(sa.ok());
  REQUIRE(sb.ok());
  CHECK(sa.value().baseline(1) == sb.value().baseline(1));
  CHECK(sa.value().rms_px == sb.value().rms_px);
}

TEST_CASE("rig: bad problems are errors", "[rig]") {
  World w = make_world();
  const RigProblem good = make_problem(w, Spec{});
  const auto refuses = [&](const std::function<void(RigProblem&)>& mutate, const char* word) {
    RigProblem p = good;
    mutate(p);
    const auto r = solve_rig(p);
    INFO(word);
    REQUIRE_FALSE(r.ok());
    CHECK(r.error().message.find(word) != std::string::npos);
  };
  refuses([](RigProblem& p) { p.cameras.clear(); }, "camera");
  refuses([](RigProblem& p) { p.lenses.clear(); }, "lens");
  refuses([](RigProblem& p) { p.cameras[1].lens = 7; }, "lens");
  refuses(
      [](RigProblem& p) {
        p.times = {0};
        p.rig_from_world.resize(1);
      },
      "times");
  refuses([](RigProblem& p) { std::swap(p.times[2], p.times[3]); }, "ascending");
  refuses([](RigProblem& p) { p.rig_from_world.pop_back(); }, "pose");
  refuses([](RigProblem& p) { p.observations.clear(); }, "observation");
  refuses([](RigProblem& p) { p.observations[0].camera = 5; }, "camera");
  refuses([](RigProblem& p) { p.observations[0].point = 100000; }, "point");
  refuses([](RigProblem& p) { p.cameras[0].camera_from_rig = second_camera_from_rig(); },
          "reference");
  refuses([](RigProblem& p) { p.cameras[0].solve_sync = true; }, "reference");
  refuses([](RigProblem& p) { p.scale_length = -1.0; }, "scale");
  refuses([](RigProblem& p) { p.lenses[0].intrinsics.fx = 0.0; }, "intrinsics");
}
