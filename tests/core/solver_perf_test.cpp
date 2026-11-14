// Solver performance (chunk 13F): the choice of linear solver by measured coupling, agreement of
// the two solvers, and, in the slow set, the 2,000-frame budget of ADR 0002.
#include "solver_internal.hpp"  // pulls in Ceres and glog, whose CHECK Catch2 must override

#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstddef>

#include "librecam/covariance.hpp"
#include "librecam/problem.hpp"
#include "librecam/solver.hpp"
#include "support/scene.hpp"

using namespace librecam;
using Catch::Approx;

namespace {

// Only the structure matters to the choice: which cameras see which points.
SolveProblem structure(int cameras, int points, int window) {
  SolveProblem sp;
  sp.cameras.resize(static_cast<std::size_t>(cameras));
  sp.points.resize(static_cast<std::size_t>(points));
  for (int p = 0; p < points; ++p) {
    const int centre = points > 1 ? p * (cameras - 1) / (points - 1) : 0;
    for (int c = std::max(0, centre - window); c <= std::min(cameras - 1, centre + window); ++c) {
      sp.observations.push_back(ProblemObservation{c, p, Vec2::Zero(), 1.0});
    }
  }
  return sp;
}

}  // namespace

TEST_CASE("solver_perf: coupling density is the fraction of camera pairs sharing a point",
          "[core][solver_perf]") {
  CHECK(detail::camera_coupling_density(structure(1, 4, 0)) == 0.0);
  // Everyone sees every point: every pair is coupled.
  CHECK(detail::camera_coupling_density(structure(20, 5, 100)) == Approx(1.0));
  // A window of +-2 frames: each camera couples with at most 4 neighbours on each side.
  const double banded = detail::camera_coupling_density(structure(100, 100, 2));
  CHECK(banded > 0.0);
  CHECK(banded < 0.15);
}

TEST_CASE("solver_perf: a long banded shot gets the sparse solver and a dense-coupled one the dense",
          "[core][solver_perf]") {
  CHECK(detail::choose_linear_solver(structure(60, 60, 3), LinearSolver::kAuto) == ceres::DENSE_SCHUR);  // small
  CHECK(detail::choose_linear_solver(structure(600, 600, 20), LinearSolver::kAuto) == ceres::SPARSE_SCHUR);
  CHECK(detail::choose_linear_solver(structure(300, 20, 1000), LinearSolver::kAuto) == ceres::DENSE_SCHUR);
  // The caller's explicit choice wins.
  CHECK(detail::choose_linear_solver(structure(600, 600, 20), LinearSolver::kDenseSchur) == ceres::DENSE_SCHUR);
  CHECK(detail::choose_linear_solver(structure(300, 20, 1000), LinearSolver::kSparseSchur) == ceres::SPARSE_SCHUR);
}

TEST_CASE("solver_perf: dense and sparse Schur solve to the same answer", "[core][solver_perf]") {
  const auto scene = testing::make_scene(40, 60, 0.5, 0.02, 0.05, 5, 0, 4.0);
  auto sp = build_problem(scene.project);
  REQUIRE(sp.ok());
  SolverOptions dense;
  dense.linear_solver = LinearSolver::kDenseSchur;
  SolverOptions sparse;
  sparse.linear_solver = LinearSolver::kSparseSchur;
  const auto a = solve(sp.value(), dense);
  const auto b = solve(sp.value(), sparse);
  REQUIRE(a.ok());
  REQUIRE(b.ok());
  CHECK(a.value().summary.rms_px == Approx(b.value().summary.rms_px).epsilon(1e-6));
  for (std::size_t i = 0; i < a.value().problem.points.size(); ++i) {
    CHECK((a.value().problem.points[i] - b.value().problem.points[i]).norm() < 1e-5);
  }
}

// The budget in ADR 0002: a 2,000-frame solve finishes within a minute (8 threads, Release), and
// the covariance of its lens and points within two minutes (measured 77 s, 8 threads). Release only: run `ctest --preset linux-slow`.
TEST_CASE("solver_perf: a 2,000-frame banded solve and its covariance stay inside the budget",
          "[core][solver_perf][slow]") {
  const auto scene = testing::make_scene(2000, 2000, 0.5, 0.02, 0.05, 7, 0, 200.0);
  auto sp = build_problem(scene.project);
  REQUIRE(sp.ok());
  for (int i = 0; i < 4; ++i) {
    sp.value().intrinsics.fix(i);
  }
  SolverOptions options;
  options.num_threads = 8;
  options.max_iterations = 30;
  options.loss = LossConfig{LossKind::kCauchy, 2.0};
  const auto t0 = std::chrono::steady_clock::now();
  const auto solved = solve(sp.value(), options);
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  REQUIRE(solved.ok());
  CHECK(seconds < 60.0);
  CHECK(solved.value().summary.rms_px < 0.7);

  const auto c0 = std::chrono::steady_clock::now();
  const auto cov = compute_covariance(solved.value(), options);
  const double cov_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - c0).count();
  REQUIRE(cov.ok());
  CHECK(cov_seconds < 120.0);
  CHECK(cov.value().points.size() == 2000);
}
