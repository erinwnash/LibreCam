#pragma once

#include <filesystem>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/lens_profile.hpp"
#include "librecam/result.hpp"

namespace librecam {

inline constexpr int kCalibrationProfileSchemaMajor = 0;
inline constexpr int kCalibrationProfileSchemaMinor = 1;

/// Standalone, shareable calibration: a lens profile plus what it was measured on and how
/// (`docs/schema/calibration_profile.v0.schema.json`). Unknown fields are kept in `extra` and
/// written back, so a round trip loses nothing.
struct CalibrationProfile {
  std::string lens_maker;
  std::string lens_model;
  std::string lens_mount;
  std::string lens_serial;  ///< Identifies one physical lens, and so its owner.

  std::optional<double> focal_mm;  ///< Lens state the profile was measured at.
  std::optional<double> focus_m;
  std::optional<double> aperture;
  double squeeze = 1.0;

  std::string camera_body;
  std::optional<double> filmback_width_mm;
  std::optional<double> filmback_height_mm;

  LensProfile profile;

  std::string created;                    ///< Timestamp, free form.
  std::string author;                     ///< User name.
  std::string host;                       ///< Machine name.
  std::string software;                   ///< Program and version that wrote the file.
  std::vector<std::string> source_files;  ///< Paths of the footage or stills used.
  std::string notes;

  bool anonymised = false;
  nlohmann::json extra = nlohmann::json::object();
};

[[nodiscard]] Result<CalibrationProfile> parse_calibration_profile(std::string_view json_text);
[[nodiscard]] std::string serialize_calibration_profile(const CalibrationProfile& profile);
[[nodiscard]] Result<CalibrationProfile> load_calibration_profile(
    const std::filesystem::path& path);
/// Writes atomically (temporary file then rename).
Status save_calibration_profile(const std::filesystem::path& path,
                                const CalibrationProfile& profile);

/// Copy fit for community submission. Opt-in: nothing calls this implicitly. Removes the creation
/// time, author, host, source file paths and the lens serial; drops every unknown field (their
/// content cannot be vetted), including those of the embedded lens profile; and in the remaining
/// free text replaces file paths, the author and the host by "[removed]". The optics (maker,
/// model, mount, setting, squeeze, camera body, filmback, parameters, covariance, provenance,
/// priors) and the software version are kept. Sets `anonymised`.
[[nodiscard]] CalibrationProfile anonymise(const CalibrationProfile& profile);

}  // namespace librecam
