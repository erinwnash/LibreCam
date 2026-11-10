#pragma once

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "librecam/prior.hpp"
#include "librecam/provenance.hpp"

namespace librecam {

/// Where a shot looks for one parameter block's prior, in the order the chain is walked.
/// The index of this enum is also the index of the tier inside every explanation log entry.
enum class PriorTier {
  kMeasured = 0,  ///< measured for this copy of the lens (the shot's own numbers)
  kCommunity,     ///< contributed by another user or tool
  kFamily,        ///< inherited from a built-in family template
  kGeneric,       ///< generic fallback for the camera class this shot is typed as
  kUnknown,       ///< nothing: the prior that nobody has any numbers for
};

inline constexpr std::size_t kTierCount = static_cast<std::size_t>(PriorTier::kUnknown) + 1;

/// Spelling of a tier name, matching the provenance spellings used in the rest of the library.
[[nodiscard]] inline const char* tier_to_string(PriorTier tier) {
  switch (tier) {
    case PriorTier::kMeasured:
      return "measured";
    case PriorTier::kCommunity:
      return "community";
    case PriorTier::kFamily:
      return "family";
    case PriorTier::kGeneric:
      return "generic";
    case PriorTier::kUnknown:
      return "unknown";
  }
  return "unknown";
}

/// Named beliefs offered by one level of the chain for a single shot.
struct ShotPriors {
  PriorMap measured{};   ///< as measured on this copy of the lens
  PriorMap community{};  ///< contributed from another user or tool
  PriorMap family{};     ///< inherited from a built-in family template
  PriorMap generic{};    ///< generic fallback for the camera class of this type
};

/// One step recorded in the explanation log: what happened at a tier and why.
struct PriorResolutionStep {
  const char* source = "";
  std::string reason;
  bool used = false;
};

/// What a chain walk leaves behind for a single named parameter block.
struct ResolvedPrior {
  Prior prior;  ///< the belief passed to the solver; never the empty guess
  PriorTier tier = PriorTier::kUnknown;
  Provenance provenance = Provenance::kEstimated;
  std::string reason;  ///< UI-ready text explaining the choice of this step
  std::vector<PriorResolutionStep> steps;
};

/// Walks the chain for `block`: measured -> community -> family -> generic by type ->
/// fully unknown. Never fails: when none of the levels carries a belief it returns an
/// unknown kEstimated prior so the caller always has something finite to work with.
[[nodiscard]] ResolvedPrior resolve_prior(const std::string& block, const ShotPriors& sources);

/// One human readable sentence summarising the chain walk of a single block; ready to drop
/// into a UI status line or tooltip without further formatting.
[[nodiscard]] std::string prior_resolution_explanation(const ResolvedPrior& resolved);

/// The neutral prior of an empty mind over the given number of parameters: all zeros,
/// unit covariance, provenance kEstimated (the "fully unknown" end of the chain).
[[nodiscard]] Prior unknown_prior(std::size_t dimensions);

}  // namespace librecam
