#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "librecam/problem.hpp"
#include "librecam/result.hpp"
#include "librecam/solver.hpp"

namespace librecam {

/// One lens parameterisation to consider: the lens parameters (names of the problem's lens model,
/// for example radial or anamorphic terms) it lets the optimiser move. Every other lens parameter
/// is held at its value in the problem.
struct ModelCandidate {
  std::string name;
  std::vector<std::string> lens_parameters;
};

enum class InformationCriterion : std::uint8_t {
  kBic,  ///< n ln(RSS / n) + k ln(n): the conservative default.
  kAic,  ///< n ln(RSS / n) + 2 k.
};

struct ModelSelectOptions {
  InformationCriterion criterion = InformationCriterion::kBic;
  /// A larger candidate is accepted only if the parameters it adds to the current choice are
  /// jointly significant: sqrt(d^T C^-1 d / m) >= this, for their change d, covariance C and count
  /// m. For one added parameter that is its change in standard deviations.
  double min_significance = 3.0;
};

struct CandidateScore {
  std::string name;
  int lens_parameter_count = 0;  ///< Lens parameters the candidate actually frees.
  double rss_px2 = 0.0;          ///< Sum of squared raw pixel residuals at the solution.
  double criterion = 0.0;        ///< Lower is better; comparable between candidates only.
  /// Joint significance of the parameters added to the current choice. Zero for the first
  /// candidate and when it was not evaluated (criterion did not improve) or not identifiable.
  double min_significance = 0.0;
  bool accepted = false;
};

struct ModelSelection {
  std::size_t selected = 0;            ///< Index into the candidates.
  std::vector<CandidateScore> scores;  ///< One per candidate tried, in order.
  SolveOutput output;                  ///< Solution of the selected candidate.
};

/// Forward selection over nested candidates, simplest first: each candidate must free every lens
/// parameter of the one before it. A candidate replaces the current choice when it lowers the
/// information criterion and the parameters it adds are significant. Every candidate is tried, so
/// terms that only matter together (k1 with k2) are still found. Only adjustable (not fixed) lens
/// parameters can be freed, and the returned problem carries the selected candidate's states.
Result<ModelSelection> select_lens_model(const SolveProblem& problem,
                                         const std::vector<ModelCandidate>& candidates,
                                         const SolverOptions& options,
                                         const ModelSelectOptions& select = {});

}  // namespace librecam
