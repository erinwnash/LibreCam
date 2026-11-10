// Lens parameters inside bundle adjustment (S03 chunk 03I).

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <memory>
#include <utility>
#include <vector>

#include "lens/brown_conrady.hpp"
#include "librecam/covariance.hpp"
#include "librecam/lens_block.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/lens_residual.hpp"
#include "librecam/solver.hpp"
#include "support/scene.hpp"

using namespace librecam;
using librecam::testing::TestRng;

namespace {

const Intrinsics kK{1200.0, 1195.0, 960.0, 540.0};

std::shared_ptr<const LensModel> brown() {
  auto m = make_brown_conrady_lens_model(2);
  REQUIRE(m);
  return std::shared_ptr<const LensModel>(std::move(m.value()));
}

int param_index(const LensModel& m, const char* name) {
  for (int i = 0; i < m.parameter_count(); ++i) {
    if (m.parameter_name(i) == name) return i;
  }
  FAIL("lens model has no parameter " << name);
  return -1;
}

struct Shot {
  std::vector<Sophus::SE3d> poses;  // camera_from_world
  std::vector<Vec3> points;
};

Shot make_shot(int frames, int points) {
  Shot shot;
  for (int f = 0; f < frames; ++f) {
    const double u = static_cast<double>(f) / std::max(frames - 1, 1);
    const Sophus::SO3d rot = Sophus::SO3d::exp(
        Vec3(0.02 * std::sin(5.0 * u), 0.1 * std::sin(3.0 * u), 0.01 * std::cos(2.0 * u)));
    const Vec3 center(-2.5 + 5.0 * u, 0.2 * std::sin(6.0 * u), 0.4 * u);
    shot.poses.emplace_back(rot, -(rot * center));
  }
  TestRng rng(13);
  for (int p = 0; p < points; ++p) {
    shot.points.emplace_back(rng.uniform(-3.0, 3.0), rng.uniform(-1.0, 1.0),
                             rng.uniform(5.0, 10.0));
  }
  return shot;
}

// Observations of the truth through the lens, with optional Gaussian pixel noise.
SolveProblem make_problem(const Shot& shot, const std::shared_ptr<const LensModel>& model,
                          const std::vector<double>& truth_lens, double noise_px,
                          std::uint64_t seed, double pose_offset, double point_offset) {
  SolveProblem sp;
  TestRng noise(seed);
  for (std::size_t f = 0; f < shot.poses.size(); ++f) {
    sp.frames.push_back(static_cast<int>(f));
    // Perturb the starting point of the optimisation, not the data.
    const Sophus::SE3d start(
        shot.poses[f].so3() * Sophus::SO3d::exp(Vec3(1, -1, 0.5) * pose_offset * 0.1),
        shot.poses[f].translation() + Vec3(0.5, 0.3, -0.2) * pose_offset);
    sp.cameras.push_back(f == 0 ? shot.poses[f] : start);
  }
  for (const Vec3& x : shot.points) sp.points.push_back(x + Vec3(1, -1, 1) * point_offset);
  sp.intrinsics = ParamBlock::from_intrinsics(kK);
  for (int i = 0; i < 4; ++i) sp.intrinsics.fix(i);
  sp.lens = make_lens_block(model);
  sp.lens.parameters.values = truth_lens;

  for (std::size_t p = 0; p < shot.points.size(); ++p) {
    for (std::size_t f = 0; f < shot.poses.size(); ++f) {
      const Vec3 cam = shot.poses[f] * shot.points[p];
      Vec2 d;
      REQUIRE(model->distort(truth_lens.data(), Vec2(cam.x() / cam.z(), cam.y() / cam.z()), d));
      ProblemObservation o;
      o.camera_index = static_cast<int>(f);
      o.point_index = static_cast<int>(p);
      o.uv = normalized_to_pixel(kK, d) + noise_px * Vec2(noise.normal(), noise.normal());
      sp.observations.push_back(o);
    }
  }
  return sp;
}

}  // namespace

TEST_CASE("lens_bundle: analytic Jacobians match numeric differentiation", "[lens_bundle]") {
  const auto model = brown();
  std::vector<double> lens = model->default_parameters();
  lens[static_cast<std::size_t>(param_index(*model, "k1"))] = 0.1;
  lens[static_cast<std::size_t>(param_index(*model, "k2"))] = -0.03;
  lens[static_cast<std::size_t>(param_index(*model, "p1"))] = 0.004;
  lens[static_cast<std::size_t>(param_index(*model, "p2"))] = -0.002;  // non-zero: relative steps

  const Eigen::Quaterniond q = Eigen::Quaterniond(0.9, 0.1, -0.2, 0.05).normalized();
  double rotation[4] = {q.x(), q.y(), q.z(), q.w()};
  double translation[3] = {0.3, -0.2, 0.5};
  double point[3] = {0.8, -0.4, 6.0};
  double intrinsics[4] = {kK.fx, kK.fy, kK.cx, kK.cy};
  std::vector<double*> blocks{rotation, translation, point, intrinsics, lens.data()};

  LensReprojectionCost cost(model, Vec2(1000.0, 500.0), 1.7);
  const std::vector<int> sizes{4, 3, 3, 4, model->parameter_count()};
  std::vector<std::vector<double>> jac(5);
  std::vector<double*> jac_ptrs;
  for (std::size_t b = 0; b < 5; ++b) {
    jac[b].assign(2 * static_cast<std::size_t>(sizes[b]), 0.0);
    jac_ptrs.push_back(jac[b].data());
  }
  auto eval = [&](double* r, double** j) {
    std::vector<const double*> cb(blocks.begin(), blocks.end());
    return cost.Evaluate(cb.data(), r, j);
  };
  double r0[2];
  REQUIRE(eval(r0, jac_ptrs.data()));

  // The rotation derivative is taken with respect to the raw quaternion coefficients (the Ceres
  // manifold maps tangent steps onto these), so central differences on the coefficients apply.
  for (std::size_t b = 0; b < 5; ++b) {
    for (int i = 0; i < sizes[b]; ++i) {
      const double h = 1e-6 * std::max(1.0, std::abs(blocks[b][i]));
      const double saved = blocks[b][i];
      double rp[2], rm[2];
      blocks[b][i] = saved + h;
      REQUIRE(eval(rp, nullptr));
      blocks[b][i] = saved - h;
      REQUIRE(eval(rm, nullptr));
      blocks[b][i] = saved;
      for (int row = 0; row < 2; ++row) {
        const double numeric = (rp[row] - rm[row]) / (2.0 * h);
        const double analytic =
            jac[b][static_cast<std::size_t>(row) * static_cast<std::size_t>(sizes[b]) +
                   static_cast<std::size_t>(i)];
        INFO("block " << b << " param " << i << " row " << row);
        CHECK(std::abs(numeric - analytic) <= 1e-5 * std::max(1.0, std::abs(analytic)));
      }
    }
  }
}

TEST_CASE("lens_bundle: joint and undistort-first agree on noiseless data", "[lens_bundle]") {
  const auto model = brown();
  std::vector<double> truth = model->default_parameters();
  truth[static_cast<std::size_t>(param_index(*model, "k1"))] = 0.12;
  truth[static_cast<std::size_t>(param_index(*model, "k2"))] = -0.04;
  truth[static_cast<std::size_t>(param_index(*model, "p1"))] = 0.003;
  const Shot shot = make_shot(6, 24);
  SolveProblem joint = make_problem(shot, model, truth, 0.0, 1, 0.02, 0.05);
  for (int i = 0; i < model->parameter_count(); ++i) joint.lens.fix(i);  // lens known

  SolverOptions opts;
  opts.max_iterations = 200;
  const Result<SolveOutput> a = solve(joint, opts);
  REQUIRE(a.ok());
  CHECK(a.value().summary.rms_px < 1e-6);

  const Result<SolveProblem> flat = undistort_observations(joint);
  REQUIRE(flat.ok());
  CHECK(flat.value().lens.model == nullptr);
  const Result<SolveOutput> b = solve(flat.value(), opts);
  REQUIRE(b.ok());
  CHECK(b.value().summary.rms_px < 1e-6);

  // Same data, same gauge => the same cameras and points.
  double worst = 0.0;
  for (std::size_t c = 0; c < joint.cameras.size(); ++c) {
    worst = std::max(worst, (a.value().problem.cameras[c].translation() -
                             b.value().problem.cameras[c].translation())
                                .norm());
  }
  for (std::size_t p = 0; p < joint.points.size(); ++p) {
    worst = std::max(worst, (a.value().problem.points[p] - b.value().problem.points[p]).norm());
  }
  INFO("worst camera/point disagreement: " << worst);
  CHECK(worst < 1e-5);
}

TEST_CASE("lens_bundle: Brown k1, k2 are recovered within their reported covariance",
          "[lens_bundle]") {
  const auto model = brown();
  const auto i_k1 = static_cast<std::size_t>(param_index(*model, "k1"));
  const auto i_k2 = static_cast<std::size_t>(param_index(*model, "k2"));
  std::vector<double> truth = model->default_parameters();
  truth[i_k1] = 0.09;
  truth[i_k2] = -0.07;
  constexpr double kNoise = 0.3;
  const Shot shot = make_shot(10, 60);
  SolveProblem sp = make_problem(shot, model, truth, kNoise, 7, 0.01, 0.02);
  // Free: k1, k2. Everything else in the lens is known to be zero.
  for (int i = 0; i < model->parameter_count(); ++i) {
    if (static_cast<std::size_t>(i) != i_k1 && static_cast<std::size_t>(i) != i_k2) sp.lens.fix(i);
  }
  sp.lens.parameters.values[i_k1] = 0.0;  // start from the ideal lens
  sp.lens.parameters.values[i_k2] = 0.0;

  SolverOptions opts;
  opts.max_iterations = 200;
  const Result<SolveOutput> solved = solve(sp, opts);
  REQUIRE(solved.ok());
  const Result<CovarianceResult> cov = compute_covariance(solved.value(), opts, kNoise);
  REQUIRE(cov.ok());
  const std::vector<double>& est = solved.value().problem.lens.parameters.values;
  REQUIRE(cov.value().lens.rows() == model->parameter_count());
  for (const std::size_t i : {i_k1, i_k2}) {
    const double sigma =
        std::sqrt(cov.value().lens(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(i)));
    INFO("param " << i << " est " << est[i] << " truth " << truth[i] << " sigma " << sigma);
    REQUIRE(sigma > 0.0);
    CHECK(std::abs(est[i] - truth[i]) <= 4.0 * sigma);
  }
  // Fixed parameters stay exactly where they were and carry no covariance.
  for (int i = 0; i < model->parameter_count(); ++i) {
    if (static_cast<std::size_t>(i) == i_k1 || static_cast<std::size_t>(i) == i_k2) continue;
    CHECK(est[static_cast<std::size_t>(i)] == 0.0);
    CHECK(cov.value().lens(i, i) == 0.0);
  }
}
