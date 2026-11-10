#pragma once

#include <cstdint>
#include <string_view>

#include "librecam/result.hpp"

namespace librecam {

/// Where the value of a parameter or prior came from. The provenance is recorded in profiles and
/// projects and stays honest: kEstimated values are guesses and must stay flagged.
enum class Provenance : std::uint8_t {
  kMeasured,   ///< physically measured for this copy of the lens
  kCommunity,  ///< contributed from another user or tool
  kFamily,     ///< inherited from a built-in family template
  kGeneric,    ///< generic fallback for the camera class
  kSolved,     ///< obtained as the solution of a solve
  kEstimated   ///< neutral guess, default for an unknown source
};

[[nodiscard]] const char* to_string(Provenance provenance);

/// Parses one of the six canonical provenance spellings; fails otherwise.
[[nodiscard]] Result<Provenance> parse_provenance(std::string_view text);

}  // namespace librecam
