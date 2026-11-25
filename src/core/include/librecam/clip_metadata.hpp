#pragma once

// The camera a clip says it was shot with: focal length, its 35 mm equivalent, make, model and lens, read from the
// file's own metadata. A phone writes these: an iPhone movie (QuickTime keys com.apple.quicktime.camera.*), a still or
// a DNG (EXIF). From the focal length and its 35 mm equivalent comes the size of the picture on the sensor, including
// the video crop, which no spec sheet gives. Reading only; nothing is written.

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

#include "librecam/filmback.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct ClipCameraMetadata {
  std::optional<std::string> make;        ///< "Apple", "samsung"
  std::optional<std::string> model;       ///< "iPhone 15 Pro"
  std::optional<std::string> lens_model;  ///< "iPhone 15 Pro back triple camera 6.765mm f/1.78"
  std::optional<double> focal_length_mm;  ///< The real focal length
  std::optional<double> focal_length_35mm_equivalent;
  std::optional<double> f_number;
  std::string read_from;  ///< "QuickTime metadata" or "EXIF"

  [[nodiscard]] bool has_focal_pair() const {
    return focal_length_mm && focal_length_35mm_equivalent && *focal_length_mm > 0.0 &&
           *focal_length_35mm_equivalent > 0.0;
  }
  /// The size of a `width` x `height` picture on the sensor, from the two focal lengths (the 35 mm equivalent is
  /// over the full-frame diagonal). Estimated: the equivalent is rounded. Nothing without both focal lengths.
  [[nodiscard]] std::optional<Filmback> filmback(int width, int height) const;
};

/// Reads the camera metadata of a movie (.mov, .mp4, .m4v: QuickTime metadata keys, without reading the media) or an
/// image (EXIF, through the image reader). An error when the file cannot be read; empty fields when it says nothing.
[[nodiscard]] Result<ClipCameraMetadata> read_clip_camera_metadata(const std::filesystem::path& path);

/// The QuickTime part, on a whole file's bytes (or its moov box): for tests and for callers that hold the bytes.
[[nodiscard]] ClipCameraMetadata parse_quicktime_camera_metadata(std::string_view bytes);

/// "... 6.765mm f/1.78" -> 6.765 and 1.78 (Apple's lens model text). Leaves the fields unset when absent.
void parse_lens_model_text(std::string_view text, ClipCameraMetadata& out);

}  // namespace librecam
