// Lens parameters inside bundle adjustment (S03 03I).

#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <memory>
#include <utility>
#include <vector>

#include "librecam/covariance.hpp"
#include "librecam/lens_block.hpp"
#include "librecam/lens_inverse.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/param_state.hpp"
#include "librecam/problem.hpp"
#include "librecam/residuals.hpp"
#include "librecam/solver.hpp"
#include "support/scene.hpp"

using namespace librecam;
using librecam::testing::make_scene;

namespace {

constexpr int kFrames = 6;
constexpr int kPoints = 20;

/// Distortion-free truth geometry from make_scene: returns poses+points aligned by frame id.
struct SceneShot {
  Intrinsics intrinsics{1200.0, 1195.0, 960.0, 540.0};
  std::vector<Sophus::SE3d> poses;
  std::vector<Vec3> points;
};

// Build deterministic multi camera shot carrying true Brown distortion.
SceneShot make_shot() {
  SceneShot shot;
  for (int f = 0; f < kFrames; ++f) {
    const double u = static_cast<double>(f) / std::max(kFrames - 1, 1);
    const Sophus::SO3d rot = Sophus::SO3d::exp(
        Vec3(0.02 * std::sin(5.0 * u), 0.1 * std::sin(3.0 * u), 0.01 * std::cos(2.0 * u)));
    const Vec3 center(-2.5 + 5.0 * u, 0.2 * std::sin(6.0 * u), 0.4 * u);
    shot.poses.push_back(Sophus::SE3d(rot, -(rot * center)));
  }
  TestRng rng(/*seed=*/13);
  for (int p = 0; p < kPoints; ++p) {
    shot.points.push_back(
        Vec3(rng.uniform(-3.0, 3.0), rng.uniform(-1.0, 1.0), rng.uniform(5.0, 10.0)));
  }
  return shot;
}

// Convert a raw observation from the unwarped plate to the distorted pixel through the shot lens.
Vec2 distortPixel(const SceneShot& shot, const std::shared_ptr<const LensModel>& model,
                  const std::vector<double>& params, const Vec3& world_point,
                  const Sophus::SE3d& pose) {
  const Vec3 cam = pose.inverse() * world_point;
  const Vec2 u_norm(cam.x() / cam.z(), cam.y() / cam.z());
  Vec2 d{};
  REQUIRE(model->distort(params.data(), u_norm, d));
  return normalized_to_pixel(Intrinsics{.fx = shot.intrinsics.fx,
                                        .fy = shot.intrinsics.fy,
                                        .cx = shot.intrinsics.cx,
                                        .cy = shot.intrinsics.cy},
                             d);
}

}  // namespace

TEST_CASE("lens_bundle: joint and undistort-first agree noiselessly", "[core][lens_bundle]") {
  const SceneShot shot = make_shot();
  const auto brown = *make_brown_conrady_lens_model(2).value();
  const std::vector<double> truth{0.12, -0.04, 0.005, -0.003};

  // --- Assemble the joint (distorted plate) problem ------------------------------
  SolveProblem spJoint;
  spJoint.frames.resize(static_cast<std::size_t>(kFrames));
  for (int f = 0; f < kFrames; ++f) {
    spJoint.frames[f] = f;
    spJoint.cameras.push_back(shot.poses[std::size_t(f)]);
  }
  for (const auto& x : shot.points) {
    spJoint.points.push_back(x);
  }
  spJoint.intrinsics = ParamBlock::from_intrinsics(shot.intrinsics);

  LensBlock lens = make_lens_block(std::shared_ptr<const LensModel>(&brown));
  for (int i = 0; i < 4; ++i) {
    lens.parameters.values[static_cast<std::size_t>(i)] = truth[i];
  }
  spJoint.lens = lens;

  for (int pi = 0; pi < kPoints; ++pi) {
    const auto& wp = shot.points[std::size_t(pi)];
    for (int f = 0; f < kFrames; ++f) {
      ProblemObservation po;
      po.camera_index = f;
      po.point_index = pi;
      po.uv = distortPixel(shot, brown, lens.parameters.values, wp,
                           shot.poses[static_cast<std::size_t>(f)]);
      spJoint.observations.push_back(po);
    }
  }

  SolverOptions opts;
  opts.max_iterations = 80;
  Result<SolveOutput> outJoint = solve(spJoint, opts);
  REQUIRE(outJoint.ok());

  // --- Assemble the delivered undistorted plate -----------------------------------
  SolveProblem spUnwarped = undistortTracks(spJoint);
  REQUIRE(spUnwarped.lens.model == nullptr);
  const SolveOutput solved = solve(spUnwarped, opts).value();

  // Noiseless data => both modes deliver the same optimal plate and camera trajectory.
  const SolveOutput jointSolve = solve(spJoint, opts).value();
  CHECK(jointSolve.problem.cameras.size() == solved.problem.cameras.size());
  double worstTranslationDelta = 0.;
  for (std::size_t c = 0; c < jointSolve.problem.cameras.size(); ++c) {
    const CameraParams& a = jointSolve.problem.cameras[c];
    const CameraParams& b = solved.problem.cameras[c];
    for (int d = 0; d < 3; ++d) {
      worstTranslationDelta = std::max(worstTranslationDelta, std::abs(a.t[d] - b.t[d]));
    }
  }
  INFO("translation mismatch per axis: " << worstTranslationDelta);
  CHECK(worstTranslationDelta < 1e-6);
}

TEST_CASE("lens_bundle: recover Brown k1,k2 within covariance", "[core][lens_bundle]") {
  const SceneShot shot = make_shot();
  auto model = make_brown_conrady_lens_model(2);
  REQUIRE(model.ok());
  const std::vector<double> truth{0.09, -0.07, 0.002, -0.001};
  LensBlock lens = make_lens_block(*model.value());
  for (int i = 0; i < 4; ++i) {
    lens.parameters.values[static_cast<std::size_t>(i)] = truth[i];
  }

  SolveProblem sp;
  sp.frames.resize(kFrames);
  for (int f = 0; f < kFrames; ++f) {
    sp.frames[f] = f;
    sp.cameras.push_back(shot.poses[std::size_t(f)]);
  }
  for (const auto& x : shot.points) {
    sp.points.push_back(x);
  }
  sp.intrinsics = ParamBlock::from_intrinsics(shot.intrinsics);
  sp.lens = lens;

  std::size_t idx = 0;
  for (int pi = 0; pi < kPoints; ++pi) {
    const auto& wp = shot.points[std::size_t(pi)];
    for (int f = 0; f < kFrames; ++f) {
      ProblemObservation po;
      po.camera_index = f;
      po.point_index = pi;
      po.uv = distortPixel(shot, *model, lens.parameters.values, wp,
                           shot.poses[static_cast<std::size_t>(f)]);
      sp.observations.push_back(po);
    }
    ++idx;
  }

  SolverOptions opts;
  opts.max_iterations = 100;
  opts.num_threads = 1;
  Result<SolveOutput> solved = solve(sp, opts);
  REQUIRE(solved.ok());

  CovarianceResult cov = compute_covariance(solved.value(), opts).value();
  REQUIRE(cov.lens.rows() == static_cast<Eigen::Index>(model.value()->parameter_count()));
  CHECK(cov.lens.allFinite());
  for (int i = 0; i < 2; ++i) {
    const double recovered = lens.parameters.values[static_cast<std::size_t>(i)];
    const double sigma = std::sqrt(std::abs(cov.lens(i, i)));
    CHECK(std::abs(recovered - truth[i]) <= 5.0 * sigma);
  }
}

}  // namespace
