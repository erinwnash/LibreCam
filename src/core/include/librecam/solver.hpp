#pragma once

#include <atomic>
#include <functional>
#include <string>
#include <vector>

#include "librecam/gauge.hpp"
#include "librecam/loss.hpp"
#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Linear solver for the reduced camera system. kAuto uses a dense Schur solve when the system is
/// small or densely coupled (most points seen by most cameras) and a sparse Schur solve otherwise.
enum class LinearSolver { kAuto, kDenseSchur, kSparseSchur };

struct SolverOptions {
  LinearSolver linear_solver = LinearSolver::kAuto;
  LossConfig loss;
  GaugeConfig gauge;
  int max_iterations = 100;
  int num_threads = 1;  ///< 1 keeps results bit-for-bit reproducible.
  double function_tolerance = 1e-12;
  double gradient_tolerance = 1e-14;
  double parameter_tolerance = 1e-12;
  bool verbose = false;
  /// Polled between iterations; when it turns true the solve stops and returns a cancelled error.
  const std::atomic<bool>* cancel = nullptr;
  /// Called after each iteration with its number and max_iterations, for progress. Changes nothing in the solve.
  std::function<void(int, int)> on_iteration;
};

enum class SolveStatus { kConverged, kNoConvergence, kFailed };

const char* to_string(SolveStatus s);

struct IterationRecord {
  int iteration = 0;
  double cost = 0.0;
  double gradient_norm = 0.0;
  double step_norm = 0.0;
};

/// What one extra term contributed at the solution.
struct TermSummary {
  std::string name;
  int residual_blocks = 0;
  double cost = 0.0;  ///< Half the sum of squared residuals of the term's blocks.
  double rms = 0.0;   ///< Root mean square of the term's residuals (unit-less: sigma-scaled).
};

struct SolveSummary {
  SolveStatus status = SolveStatus::kFailed;
  std::string message;
  int iterations = 0;
  double initial_cost = 0.0;  ///< Ceres cost (half the sum of squared, loss-weighted residuals).
  double final_cost = 0.0;
  double seconds = 0.0;
  double rms_px = 0.0;                 ///< Root mean square of raw pixel residuals at the solution.
  std::vector<double> residuals_px;    ///< 2 per observation (u, v), problem observation order.
  std::vector<IterationRecord> trace;  ///< One entry per optimiser iteration.
  int camera_count = 0;
  int point_count = 0;
  int observation_count = 0;
  std::vector<TermSummary> terms;  ///< One per extra term, in the order given.
  /// Observations left out because they could not be evaluated at the start (the point behind the camera, or
  /// outside where the lens model is defined). The output problem holds the others; residuals follow it.
  int dropped_observations = 0;
};

struct SolveOutput {
  SolveProblem problem;  ///< Problem with cameras, points and intrinsics replaced by the solution.
  SolveSummary summary;
};

/// Bundle adjustment over camera poses, 3D points and pinhole intrinsics (Schur-complement LM).
/// Starts from the initial values in `problem`; does not initialise from scratch.
Result<SolveOutput> solve(const SolveProblem& problem, const SolverOptions& options);

/// Delivered-undistorted workflow: map every observation through the inverse of the lens at its
/// current parameter values and return the equivalent problem with an ideal (lens-free) plate.
/// Observations outside the lens validity domain are dropped. Requires the intrinsics to be set.
Result<SolveProblem> undistort_observations(const SolveProblem& problem);

/// Copy a solution back into a project: poses, points and camera intrinsics (source = solved).
Project apply_solution(const Project& base, const SolveOutput& output);

}  // namespace librecam
