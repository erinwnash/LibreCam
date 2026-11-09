#pragma once

#include <filesystem>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>

#include "librecam/problem.hpp"
#include "librecam/result.hpp"
#include "librecam/solver.hpp"
#include "librecam/version.hpp"

namespace librecam {

/// Lower-case hex SHA-256 of a byte string.
std::string sha256_hex(std::string_view data);

/// Lossless JSON for a solve problem (doubles keep their exact value) and its inverse.
nlohmann::json problem_to_json(const SolveProblem& problem);
Result<SolveProblem> problem_from_json(const nlohmann::json& j);

/// SHA-256 of the compact JSON of the problem: identifies the exact solver input.
std::string hash_problem(const SolveProblem& problem);

nlohmann::json options_to_json(const SolverOptions& options);
Result<SolverOptions> options_from_json(const nlohmann::json& j);

/// Write a self-contained log of one solve. The input problem is large, so it goes to a sidecar
/// file `problem-<hash prefix>.json` in `sidecar_dir`, referenced from the log by hash.
Result<nlohmann::json> write_solve_log(const SolveProblem& input, const SolverOptions& options,
                                       const SolveOutput& output,
                                       const std::filesystem::path& sidecar_dir);

struct ReplayResult {
  SolveOutput output;
  bool identical_to_log = false;  ///< The replayed solution hashes to the logged output hash.
};

/// Re-run the logged solve from its sidecar and compare with the logged result. On the same
/// machine and thread count the replay is bit-for-bit identical.
Result<ReplayResult> replay_solve(const nlohmann::json& log,
                                  const std::filesystem::path& sidecar_dir);

}  // namespace librecam
