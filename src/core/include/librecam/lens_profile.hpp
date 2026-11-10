#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/lens_model.hpp"
#include "librecam/result.hpp"

namespace librecam {

inline constexpr int kProfileSchemaMajor = 0;
inline constexpr int kProfileSchemaMinor = 1;

/// Where the value of a lens parameter came from. The provenance is recorded in the profile and
/// stays honest: kEstimated values are guesses and must stay flagged.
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

/// Standalone, versioned JSON file for a lens model plus parameters, covariance and provenance.
/// Fields that are not part of the known set land in `extra` and are reproduced on save so that a
/// round trip preserves unknown data instead of dropping it (see
/// `docs/schema/lens_profile.v0.schema.json`).
struct LensProfile {
  std::string schema_version = "0.1";

  /// Registry identifier of the used model formulation, e.g. "brown_conrady".
  std::string model_id;
  int model_version = 1;

  /// Parameter vector in model order, length == parameter count of the resolved model when known.
  std::vector<double> parameters;

  /// Symmetric covariance matrix of the parameters (pixels^2 etc.), may be empty when unknown.
  std::vector<std::vector<double>> covariance;
  Provenance provenance = Provenance::kEstimated;

  nlohmann::json extra = nlohmann::json::object();  ///< Unknown top-level fields, preserved.
};

/// Builds a default profile seeded from the neutral parameters of `model` and the given provenance.
[[nodiscard]] LensProfile make_lens_profile(const std::shared_ptr<const LensModel>& model,
                                            Provenance provenance = Provenance::kEstimated);

/// Parse and validate the JSON form of a lens profile (load path). Fails with a clear message for
/// malformed input, an unsupported schema major version, a missing or invalid field or a provenance
/// outside the enum of measured, community, family, generic, solved, estimated.
[[nodiscard]] Result<LensProfile> parse_lens_profile(std::string_view json_text);

/// Serialise a profile back into the versioned JSON layout with the extras restored verbatim.
[[nodiscard]] std::string serialize_lens_profile(const LensProfile& profile);

/// Loads the profile file at `path` and parses it.
[[nodiscard]] Result<LensProfile> load_lens_profile(const std::filesystem::path& path);

/// Writes the profile atomically to `path` (temporary file then rename).
Status save_lens_profile(const std::filesystem::path& path, const LensProfile& profile);

}  // namespace librecam
