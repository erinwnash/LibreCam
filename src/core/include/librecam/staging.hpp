#pragma once

#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "librecam/problem.hpp"
#include "librecam/result.hpp"
#include "librecam/solver.hpp"

namespace librecam {

/// One step of a self-calibration schedule. Releases are cumulative: a parameter released by a
/// stage stays released in every later stage.
struct Stage {
  std::string name;
  /// Parameters let go at this stage: pinhole intrinsics ("fx", "fy", "cx", "cy") or parameter
  /// names of the problem's lens model. Names the problem does not have are an error.
  std::vector<std::string> release;
};

/// Declarative schedule. Poses and points are optimised in every stage. An intrinsic or lens
/// parameter the problem leaves adjustable (free or prior) is held at its starting value until a
/// stage releases it; one no stage releases stays held. Parameters the problem fixes stay fixed.
struct StageSchedule {
  std::vector<Stage> stages;
  /// Sigma of the Gaussian regulariser pulling each released free lens parameter towards its
  /// neutral (model default) value. Not positive disables it. Parameters that already carry a
  /// prior keep that prior instead.
  double lens_regularisation_sigma = 1.0;
  /// A stage after the first is kept only when it lowers the cost by at least this fraction of
  /// the previous stage's cost; otherwise it is rolled back and the schedule stops.
  double min_relative_improvement = 1e-3;
};

struct StageRecord {
  std::string name;
  std::vector<std::string> released;  ///< Parameters actually released (adjustable in the input).
  double initial_cost = 0.0;
  double final_cost = 0.0;
  double relative_improvement = 0.0;  ///< Against the previous accepted stage; 0 for the first.
  int iterations = 0;
  SolveStatus status = SolveStatus::kFailed;
  bool accepted = false;
};

struct StagedOutput {
  /// Solution of the last accepted stage. Parameter states are those of the input problem.
  SolveOutput output;
  std::vector<StageRecord> log;  ///< One record per stage that ran, in order.
  bool stopped_early = false;    ///< True when a stage was rolled back for lack of improvement.
};

/// Focal first, then lens parameters one at a time in model order, then the principal point.
/// Only parameters the problem leaves adjustable are scheduled.
StageSchedule default_stage_schedule(const SolveProblem& problem);

/// Run the schedule from the initial values in `problem`.
Result<StagedOutput> solve_staged(const SolveProblem& problem, const StageSchedule& schedule,
                                  const SolverOptions& options);

nlohmann::json stage_log_to_json(const std::vector<StageRecord>& log);

}  // namespace librecam
