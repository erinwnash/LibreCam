#include "librecam/prior_resolve.hpp"

#include <sstream>

namespace librecam {
namespace {

// The provenance recorded when the chain picked a given level for a block.
[[nodiscard]] Provenance tier_to_provenance(PriorTier tier) {
  switch (tier) {
    case PriorTier::kMeasured:
      return Provenance::kMeasured;
    case PriorTier::kCommunity:
      return Provenance::kCommunity;
    case PriorTier::kFamily:
      return Provenance::kFamily;
    case PriorTier::kGeneric:
      return Provenance::kGeneric;
    case PriorTier::kUnknown:
      return Provenance::kEstimated;
  }
  return Provenance::kEstimated;
}

// Builds the neutral belief of an empty mind over `dim` parameters: all zeros, unit covariance
// and confidence one under the provenance nobody claims (kEstimated).
Prior make_unknown_prior(std::size_t dim) {
  const std::size_t n = dim == 0 ? 1u : dim;
  Prior prior;
  prior.value = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(n));
  prior.covariance =
      Eigen::MatrixXd::Identity(static_cast<Eigen::Index>(n), static_cast<Eigen::Index>(n));
  prior.confidence = 1.0;
  prior.provenance = Provenance::kEstimated;
  return prior;
}

std::string join_reasons(const std::vector<PriorResolutionStep>& steps) {
  std::ostringstream out;
  for (std::size_t i = 0; i < steps.size(); ++i) {
    if (i != 0) {
      out << "; ";
    }
    out << steps[i].source << ": " << steps[i].reason;
  }
  return out.str();
}

}  // namespace

ResolvedPrior resolve_prior(const std::string& block, const ShotPriors& sources) {
  ResolvedPrior result;

  const std::vector<std::pair<PriorTier, const PriorMap*>> levels = {
      {PriorTier::kMeasured, &sources.measured},
      {PriorTier::kCommunity, &sources.community},
      {PriorTier::kFamily, &sources.family},
      {PriorTier::kGeneric, &sources.generic},
  };

  std::vector<PriorResolutionStep> steps;

  for (const auto& level : levels) {
    PriorResolutionStep step;
    step.source = tier_to_string(level.first);

    const PriorMap& map = *level.second;
    const auto it = map.find(block);
    if (it == map.end()) {
      step.reason = std::string("no ") + step.source + " prior for block \"" + block +
                    "\"; walking to the next level of the chain";
      steps.push_back(step);
      continue;
    }

    Prior candidate = it->second;
    if (const Status status = validate_prior(candidate); !status.ok()) {
      step.reason = std::string(step.source) + " had a malformed prior for \"" + block + "\" (" +
                    status.error().message + "); skipping this level";
      steps.push_back(step);
      continue;
    }

    // The first level holding the block owns the resolution: later levels are simply ignored.
    result.prior = std::move(candidate);
    result.tier = level.first;
    result.provenance = tier_to_provenance(level.first);
    step.used = true;
    step.reason = std::string("chosen from ") + step.source + ": a block named \"" + block +
                  "\" is available there";
    result.reason = step.reason;
    steps.push_back(step);
    result.steps = std::move(steps);
    return result;
  }

  // Nothing at any of the typed levels supplies the block: always hand back the unknown prior so
  // this fallback can never leave the caller without a finite Gaussian belief.
  result.prior = make_unknown_prior(1);
  result.tier = PriorTier::kUnknown;
  result.provenance = Provenance::kEstimated;
  result.reason = "fully unknown: no measured, community, family or generic prior exists for \"" +
                  block + "\", so a kEstimated prior is returned instead";
  PriorResolutionStep trailing;
  trailing.source = tier_to_string(PriorTier::kUnknown);
  trailing.reason =
      std::string("the last resort: every higher level was empty for block \"") + block + "\"";
  steps.push_back(trailing);
  result.steps = std::move(steps);
  return result;
}

std::string prior_resolution_explanation(const ResolvedPrior& resolved) {
  std::ostringstream out;
  out << "provenance " << to_string(resolved.provenance) << ", tier '"
      << tier_to_string(resolved.tier) << "': " << resolved.reason;
  if (!resolved.steps.empty()) {
    out << " [chain walked: " << join_reasons(resolved.steps) << "]";
  }
  return out.str();
}

Prior unknown_prior(std::size_t dimensions) {
  return make_unknown_prior(dimensions);
}

}  // namespace librecam
