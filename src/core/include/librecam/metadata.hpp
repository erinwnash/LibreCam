#pragma once

#include <filesystem>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/image_source.hpp"
#include "librecam/prior.hpp"
#include "librecam/result.hpp"

namespace librecam {

enum class MetadataSource { kFile, kSidecar };

const char* to_string(MetadataSource source);

/// A value that may be missing, with where it came from and how far to trust it (0..1).
/// A missing field has no value and zero confidence; it is never an error.
template <typename T>
struct MetadataField {
  std::optional<T> value;
  MetadataSource source = MetadataSource::kFile;
  double confidence = 0.0;

  [[nodiscard]] bool has_value() const {
    return value.has_value();
  }
};

/// One reading of the device's motion sensors for a frame.
struct DeviceMotionSample {
  int frame = 0;
  Vec3 gravity = Vec3::Zero();        ///< Camera frame, m/s^2 or unit length.
  std::optional<Vec3> rotation_rate;  ///< Camera frame, rad/s.
};

/// What is known about a plate's camera, from file headers and a sidecar. Any field may be missing.
struct CameraMetadata {
  MetadataField<std::string> camera_make;
  MetadataField<std::string> camera_model;
  MetadataField<std::string> lens_model;
  MetadataField<std::string> timecode;
  MetadataField<double> focal_length_mm;
  MetadataField<double> aperture_f_number;
  MetadataField<double> focus_distance_m;
  MetadataField<double> exposure_time_s;
  MetadataField<double> iso;
  std::vector<DeviceMotionSample> device_motion;  ///< Sorted by frame.

  [[nodiscard]] nlohmann::json to_json() const;
};

/// Confidence given to a value read from an image header, and from a sidecar the user supplied.
/// A header's subject distance is a rough guess in most files and is trusted less.
inline constexpr double kHeaderConfidence = 0.8;
inline constexpr double kHeaderFocusConfidence = 0.4;
inline constexpr double kSidecarConfidence = 1.0;

/// Reads whatever the frame's header carries (EXIF and the fields `ImageFrame` already picked out).
[[nodiscard]] CameraMetadata metadata_from_frame(const ImageFrame& frame);

/// The sidecar that goes with `plate` (an image file or a directory): `<file>.json` next to an
/// image, `camera.json` in a directory. Empty when there is none.
[[nodiscard]] std::optional<std::filesystem::path> find_sidecar(const std::filesystem::path& plate);

/// Parses a sidecar: {camera_make, camera_model, lens_model, timecode, focal_length_mm,
/// aperture_f_number, focus_distance_m, exposure_time_s, iso, device_motion:[{frame, gravity:[3],
/// rotation_rate:[3]}]}. Unknown and missing keys are fine; JSON that does not parse is an error.
[[nodiscard]] Result<CameraMetadata> read_sidecar(const std::filesystem::path& path);

/// The sidecar wins field by field where it has a value, because it was supplied on purpose.
[[nodiscard]] CameraMetadata merge_metadata(const CameraMetadata& file,
                                            const CameraMetadata& sidecar);

/// Soft gravity direction priors, one per sample, named "gravity_<frame>": a unit vector in the
/// camera frame with covariance `sigma_rad^2` per axis (a direction uncertainty). They describe
/// the plate; the solver does not use them yet.
[[nodiscard]] PriorMap gravity_priors(const CameraMetadata& metadata, double sigma_rad = 0.05);

}  // namespace librecam
