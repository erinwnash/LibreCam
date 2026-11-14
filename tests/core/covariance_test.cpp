#include "solver_internal.hpp"  // Ceres and glog first: Catch2 must define CHECK after them

#include "librecam/covariance.hpp"

#include <Eigen/Eigenvalues>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <vector>

#include "support/scene.hpp"

using Catch::Approx;
using namespace librecam;
using librecam::testing::make_scene;

namespace {

SolveOutput solve_scene(const librecam::testing::Scene& scene) {
  const auto sp = build_problem(scene.project);
  REQUIRE(sp.ok());
  const auto out = solve(sp.value(), SolverOptions{});
  REQUIRE(out.ok());
  return out.value();
}

}  // namespace

TEST_CASE("covariance is symmetric positive semidefinite with finite entries",
          "[core][covariance]") {
  const auto scene = make_scene(8, 40, 0.5, 0.02, 0.05, 2);
  const SolveOutput solved = solve_scene(scene);
  const auto cov = compute_covariance(solved, SolverOptions{});
  REQUIRE(cov.ok());
  const Eigen::Matrix4d& k = cov.value().intrinsics;
  CHECK((k - k.transpose()).norm() < 1e-9 * (1.0 + k.norm()));
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> es(k);
  CHECK(es.eigenvalues().minCoeff() > -1e-9);
  CHECK(k.allFinite());
  REQUIRE(cov.value().points.size() == solved.problem.points.size());
  for (const Eigen::Matrix3d& p : cov.value().points) {
    CHECK(p.allFinite());
    CHECK(p.trace() > 0.0);
  }
  CHECK_FALSE(cov.value().rank_deficient);
}

TEST_CASE("estimated noise sigma is close to the true pixel noise", "[core][covariance]") {
  const auto scene = make_scene(10, 60, 0.5, 0.02, 0.05, 6);
  const auto cov = compute_covariance(solve_scene(scene), SolverOptions{});
  REQUIRE(cov.ok());
  CHECK(cov.value().noise_sigma_px == Approx(0.5).epsilon(0.15));
}

TEST_CASE("fixed intrinsics have zero covariance rows", "[core][covariance]") {
  const auto scene = make_scene(8, 40, 0.5, 0.02, 0.05, 3);
  auto sp = build_problem(scene.project);
  REQUIRE(sp.ok());
  sp.value().intrinsics.fix(2);
  sp.value().intrinsics.fix(3);
  const auto out = solve(sp.value(), SolverOptions{});
  REQUIRE(out.ok());
  const auto cov = compute_covariance(out.value(), SolverOptions{});
  REQUIRE(cov.ok());
  CHECK(cov.value().intrinsics.row(2).norm() == 0.0);
  CHECK(cov.value().intrinsics.col(3).norm() == 0.0);
  CHECK(cov.value().intrinsics(0, 0) > 0.0);
}

TEST_CASE("reported intrinsics variance matches Monte Carlo over noise draws",
          "[core][covariance]") {
  // Fixed geometry, varying observation noise; compare empirical variance of fx and fy with the
  // covariance reported at one of the draws (Gauss-Newton is exact enough at 0.5 px noise).
  constexpr int kDraws = 80;
  std::vector<double> fx, fy;
  double reported_fx = 0.0, reported_fy = 0.0;
  for (int d = 0; d < kDraws; ++d) {
    const auto scene = make_scene(8, 30, 0.5, 0.0, 0.0, /*seed=*/12, /*noise_seed=*/100 + d);
    const SolveOutput solved = solve_scene(scene);
    fx.push_back(solved.problem.intrinsics.values[0]);
    fy.push_back(solved.problem.intrinsics.values[1]);
    if (d == 0) {
      const auto cov = compute_covariance(solved, SolverOptions{}, /*noise_sigma_px=*/0.5);
      REQUIRE(cov.ok());
      reported_fx = cov.value().intrinsics(0, 0);
      reported_fy = cov.value().intrinsics(1, 1);
    }
  }
  auto variance = [](const std::vector<double>& v) {
    double mean = 0.0;
    for (double x : v) mean += x;
    mean /= static_cast<double>(v.size());
    double s = 0.0;
    for (double x : v) s += (x - mean) * (x - mean);
    return s / static_cast<double>(v.size() - 1);
  };
  const double emp_fx = variance(fx);
  const double emp_fy = variance(fy);
  INFO("fx empirical " << emp_fx << " reported " << reported_fx);
  INFO("fy empirical " << emp_fy << " reported " << reported_fy);
  // 80 draws give about +-16% relative error on a variance estimate; allow two sigma plus slack.
  CHECK(emp_fx / reported_fx == Approx(1.0).margin(0.4));
  CHECK(emp_fy / reported_fy == Approx(1.0).margin(0.4));
}

TEST_CASE("the marginalised covariance equals the general one", "[core][covariance][marginal]") {
  for (const bool fix_corner : {false, true}) {
    const auto scene = make_scene(10, 50, 0.5, 0.02, 0.05, 11);
    auto sp = build_problem(scene.project);
    REQUIRE(sp.ok());
    if (fix_corner) {
      sp.value().intrinsics.fix(2);
      sp.value().intrinsics.fix(3);
    }
    const auto solved = solve(sp.value(), SolverOptions{});
    REQUIRE(solved.ok());
    const auto fast = detail::try_marginal_covariance(solved.value(), SolverOptions{}, -1.0);
    REQUIRE(fast.has_value());  // the fast path really ran, it did not fall back
    const auto general = detail::compute_covariance_ceres(solved.value(), SolverOptions{}, -1.0);
    REQUIRE(general.ok());
    const CovarianceResult& a = fast.value_or(CovarianceResult{});
    const CovarianceResult& b = general.value();
    CHECK(a.noise_sigma_px == Approx(b.noise_sigma_px));
    CHECK((a.intrinsics - b.intrinsics).norm() <= 1e-6 * (1.0 + b.intrinsics.norm()));
    REQUIRE(a.points.size() == b.points.size());
    double worst = 0.0;
    for (std::size_t i = 0; i < a.points.size(); ++i) {
      worst = std::max(worst, (a.points[i] - b.points[i]).norm() / (b.points[i].norm() + 1e-30));
    }
    CHECK(worst < 1e-6);
    // Threads change how the points are split, not the answer.
    SolverOptions threaded;
    threaded.num_threads = 4;
    const auto many = detail::try_marginal_covariance(solved.value(), threaded, -1.0);
    REQUIRE(many.has_value());
    const CovarianceResult& c = many.value_or(CovarianceResult{});
    REQUIRE(c.points.size() == a.points.size());
    for (std::size_t i = 0; i < a.points.size(); ++i) {
      CHECK((a.points[i] - c.points[i]).norm() <= 1e-12 * (1.0 + a.points[i].norm()));
    }
  }
}
