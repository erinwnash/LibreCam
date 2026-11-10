#include "librecam/model_select.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "librecam/covariance.hpp"

namespace librecam {

namespace {

// Per-parameter flags for the lens parameters a candidate frees.
Result<std::vector<bool>> free_mask(const SolveProblem& problem, const ModelCandidate& candidate) {
  const std::size_t count = problem.lens.parameters.states.size();
  std::vector<bool> mask(count, false);
  for (const std::string& name : candidate.lens_parameters) {
    bool found = false;
    for (std::size_t i = 0; problem.lens.model && i < count; ++i) {
      if (name == problem.lens.model->parameter_name(static_cast<int>(i))) {
        mask[i] = problem.lens.parameters.states[i].state != ParamState::kFixed;
        found = true;
        break;
      }
    }
    if (!found) {
      return Error{"candidate \"" + candidate.name + "\" names unknown lens parameter \"" + name +
                   "\""};
    }
  }
  return mask;
}

double criterion_of(double rss, int observations, int parameters, InformationCriterion kind) {
  const double n = 2.0 * static_cast<double>(observations);
  const double fit = n * std::log(std::max(rss, std::numeric_limits<double>::min()) / n);
  const double k = static_cast<double>(parameters);
  return fit + (kind == InformationCriterion::kBic ? k * std::log(n) : 2.0 * k);
}

double sum_of_squares(const std::vector<double>& residuals) {
  double sum = 0.0;
  for (const double r : residuals) {
    sum += r * r;
  }
  return sum;
}

// Joint significance of the newly freed parameters: sqrt(d^T C^-1 d / m) for their change d,
// covariance C and count m (|d| / sigma for a single parameter). 0 when not identifiable.
double added_significance(const SolveOutput& solved, const SolverOptions& options,
                          const std::vector<double>& previous_values,
                          const std::vector<bool>& added) {
  const Result<CovarianceResult> covariance = compute_covariance(solved, options);
  if (!covariance.ok() || covariance.value().rank_deficient ||
      std::cmp_not_equal(covariance.value().lens.rows(), added.size())) {
    return 0.0;
  }
  std::vector<Eigen::Index> index;
  for (std::size_t i = 0; i < added.size(); ++i) {
    if (added[i]) {
      index.push_back(static_cast<Eigen::Index>(i));
    }
  }
  if (index.empty()) {
    return 0.0;
  }
  const auto m = static_cast<Eigen::Index>(index.size());
  Eigen::MatrixXd block(m, m);
  Eigen::VectorXd change(m);
  for (Eigen::Index r = 0; r < m; ++r) {
    const auto at = static_cast<std::size_t>(index[static_cast<std::size_t>(r)]);
    change(r) = solved.problem.lens.parameters.values[at] - previous_values[at];
    for (Eigen::Index c = 0; c < m; ++c) {
      block(r, c) = covariance.value().lens(index[static_cast<std::size_t>(r)],
                                            index[static_cast<std::size_t>(c)]);
    }
  }
  const Eigen::LLT<Eigen::MatrixXd> llt(block);
  if (llt.info() != Eigen::Success) {
    return 0.0;
  }
  const double wald = change.dot(llt.solve(change));
  return std::isfinite(wald) && wald > 0.0 ? std::sqrt(wald / static_cast<double>(m)) : 0.0;
}

}  // namespace

Result<ModelSelection> select_lens_model(const SolveProblem& problem,
                                         const std::vector<ModelCandidate>& candidates,
                                         const SolverOptions& options,
                                         const ModelSelectOptions& select) {
  if (candidates.empty()) {
    return Error{"model selection needs at least one candidate"};
  }
  if (problem.lens.parameters.states.size() != problem.lens.parameters.values.size()) {
    return Error{"lens parameter values and states differ in length"};
  }

  ModelSelection selection;
  SolveProblem current = problem;   // Values of the selected candidate so far.
  std::vector<bool> current_mask;   // Of the selected candidate.
  std::vector<bool> previous_mask;  // Of the candidate before this one in the list.
  double current_criterion = 0.0;

  for (std::size_t c = 0; c < candidates.size(); ++c) {
    const ModelCandidate& candidate = candidates[c];
    Result<std::vector<bool>> mask = free_mask(problem, candidate);
    if (!mask.ok()) {
      return mask.error();
    }
    std::vector<bool> added = mask.value();
    for (std::size_t i = 0; c > 0 && i < added.size(); ++i) {
      if (previous_mask[i] && !mask.value()[i]) {
        return Error{"candidate \"" + candidate.name + "\" does not contain the parameters of \"" +
                     candidates[c - 1].name + "\""};
      }
      added[i] = mask.value()[i] && !current_mask[i];
    }
    previous_mask = mask.value();

    SolveProblem trial = current;
    trial.lens.parameters.states = problem.lens.parameters.states;
    for (std::size_t i = 0; i < mask.value().size(); ++i) {
      if (!mask.value()[i]) {
        trial.lens.parameters.states[i].state = ParamState::kFixed;
      }
    }
    Result<SolveOutput> solved = solve(trial, options);
    if (!solved.ok()) {
      return Error{"candidate \"" + candidate.name + "\": " + solved.error().message};
    }

    CandidateScore score;
    score.name = candidate.name;
    score.lens_parameter_count =
        static_cast<int>(std::count(mask.value().begin(), mask.value().end(), true));
    score.rss_px2 = sum_of_squares(solved.value().summary.residuals_px);
    score.criterion = criterion_of(score.rss_px2, solved.value().summary.observation_count,
                                   score.lens_parameter_count, select.criterion);
    if (c == 0) {
      score.accepted = true;
    } else if (score.criterion < current_criterion) {
      score.min_significance =
          added_significance(solved.value(), options, current.lens.parameters.values, added);
      score.accepted = score.min_significance >= select.min_significance;
    }
    selection.scores.push_back(score);
    if (!score.accepted) {
      continue;
    }
    selection.selected = c;
    current = solved.value().problem;
    current_mask = std::move(mask.value());
    current_criterion = score.criterion;
    selection.output = std::move(solved.value());
  }
  return selection;
}

}  // namespace librecam
