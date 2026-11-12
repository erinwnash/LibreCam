// Solve profiles (chunk 07T): how much work a solve does. Point tracks are the only required
// input; metadata, priors, surfaces and the lens database refine the result when present.
//
//   fast      one robust bundle adjustment from the initialisation, intrinsics and lens held.
//   standard  staged release of the intrinsics and lens parameters, lens model selection, and an
//             identifiability report.
//   thorough  several initialisations, reweighting rounds, the lens candidates including the smooth
//             warp, covariance and identifiability. Slow by design, for difficult work.

#pragma once

#include <string>
#include <vector>

#include "librecam/identifiability.hpp"
#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/solver.hpp"

namespace librecam {

enum class SolveProfileKind { kFast, kStandard, kThorough };

[[nodiscard]] const char* to_string(SolveProfileKind kind);
[[nodiscard]] Result<SolveProfileKind> parse_solve_profile_kind(const std::string& text);

struct SolveProfile {
  std::string name;
  SolveProfileKind kind = SolveProfileKind::kStandard;
  LossConfig loss{LossKind::kCauchy, 2.0};
  int max_iterations = 60;
  int restarts = 1;  ///< Initialisations tried (the given one plus perturbed ones).
  double restart_perturbation = 0.02;  ///< Relative size of the perturbation of poses and points.
  int reweighting_rounds = 0;          ///< Extra solves with a shrinking robust-loss scale.
  bool lens_model_selection = false;
  bool try_smooth_warp = false;  ///< Also fit the generic smooth-warp lens and keep it if better.
  bool covariance = false;
  bool identifiability = false;
  unsigned seed = 1;
  nlohmann::json extra = nlohmann::json::object();
};

[[nodiscard]] SolveProfile fast_solve_profile();
[[nodiscard]] SolveProfile standard_solve_profile();
[[nodiscard]] SolveProfile thorough_solve_profile();
[[nodiscard]] std::vector<SolveProfile> built_in_solve_profiles();

[[nodiscard]] nlohmann::json solve_profile_to_json(const SolveProfile& profile);
[[nodiscard]] Result<SolveProfile> solve_profile_from_json(const nlohmann::json& json);

/// Profiles live in the project (`extra["solve_profile"]`) so a shot remembers how it was solved.
void set_solve_profile(Project& project, const SolveProfile& profile);
[[nodiscard]] Result<SolveProfile> solve_profile_of(const Project& project);

/// What a profile run did and what it cost.
struct SolveProfileReport {
  std::string profile;
  double seconds = 0.0;
  double final_cost = 0.0;
  double rms_px = 0.0;
  int solves = 0;                  ///< Bundle adjustments run.
  std::vector<std::string> steps;  ///< What was done, in order.
  std::vector<IdentifiabilityWarning> warnings;
  bool covariance_computed = false;
  bool covariance_rank_deficient = false;
};

struct SolveProfileRun {
  SolveOutput output;
  SolveProfileReport report;
};

/// Run a profile from the initialisation in `problem` (poses and points present).
[[nodiscard]] Result<SolveProfileRun> run_solve_profile(const SolveProblem& problem,
                                                        const SolveProfile& profile);

}  // namespace librecam
