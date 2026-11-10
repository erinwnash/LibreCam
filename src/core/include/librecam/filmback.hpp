#pragma once

#include <cstdint>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/prior.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// How much a filmback (sensor active area) value can be trusted.
enum class FilmbackState : std::uint8_t {
  kKnown,  ///< Stated by reliable data for this camera (metadata sensor size, a database entry).
  kEstimated,  ///< Guessed from resolution, aspect or indirect metadata. The default.
  kUser,       ///< Typed in by the user.
};

[[nodiscard]] const char* to_string(FilmbackState state);
/// Parses "known", "estimated" or "user"; fails otherwise.
[[nodiscard]] Result<FilmbackState> parse_filmback_state(std::string_view text);

/// Active sensor area in millimetres. The state is private so that nothing can turn a guess into
/// a known value by assignment: a guess stays `estimated` through every edit except the two
/// explicit, recorded transitions below.
class Filmback {
 public:
  Filmback() = default;  ///< 0 x 0 mm, estimated.

  [[nodiscard]] static Filmback known(double width_mm, double height_mm, std::string source);
  [[nodiscard]] static Filmback estimated(double width_mm, double height_mm, std::string source);
  [[nodiscard]] static Filmback user(double width_mm, double height_mm);

  [[nodiscard]] double width_mm() const {
    return width_mm_;
  }
  [[nodiscard]] double height_mm() const {
    return height_mm_;
  }
  [[nodiscard]] FilmbackState state() const {
    return state_;
  }
  /// Where the value came from, in plain words (for example "35 mm equivalent focal length").
  [[nodiscard]] const std::string& source() const {
    return source_;
  }

  /// New size, same state and source: refining a guess does not make it known.
  [[nodiscard]] Filmback resized(double width_mm, double height_mm) const;

  /// The only way from estimated or user to known: an explicit confirmation naming the evidence.
  /// Fails when `evidence` is empty.
  [[nodiscard]] Result<Filmback> confirmed_known(std::string evidence) const;

 private:
  double width_mm_ = 0.0;
  double height_mm_ = 0.0;
  FilmbackState state_ = FilmbackState::kEstimated;
  std::string source_;
};

/// JSON object {width_mm, height_mm, state, source}; the state is always written.
[[nodiscard]] nlohmann::json filmback_to_json(const Filmback& filmback);
/// A missing `state` reads as estimated; an unrecognised one is an error (never known by default).
[[nodiscard]] Result<Filmback> filmback_from_json(const nlohmann::json& json);

/// What a clip tells us about its sensor. Only the image size is required: the stored image, before
/// any desqueeze (photosites are square, so the stored aspect is the aspect of the active area).
struct FilmbackHints {
  int image_width = 0;
  int image_height = 0;
  std::optional<double> sensor_width_mm;               ///< Metadata: physical active width.
  std::optional<double> sensor_height_mm;              ///< Metadata: physical active height.
  std::optional<double> focal_length_mm;               ///< Metadata: lens focal length.
  std::optional<double> focal_length_35mm_equivalent;  ///< Metadata: 35 mm equivalent focal.
  std::optional<double> focal_plane_pixels_per_mm;     ///< Metadata: horizontal sample density.
};

struct FilmbackCandidate {
  Filmback filmback;
  double score = 0.0;  ///< Relative plausibility, 0 to 1; candidates are sorted best first.
  std::string reason;  ///< Plain-language explanation for the user.
};

/// Candidate filmbacks, best first. Metadata that states the sensor size gives a `known`
/// candidate; everything else (indirect metadata, common sensor formats cropped to the image
/// aspect) is `estimated`. Fails when the image size is missing or a hint is not positive.
[[nodiscard]] Result<std::vector<FilmbackCandidate>> candidate_filmbacks(
    const FilmbackHints& hints);

/// Prior on the filmback width (one value, millimetres) for prior resolution: tight and
/// `measured` when known, loose and `estimated` otherwise. Fails for a non-positive width.
[[nodiscard]] Result<Prior> filmback_width_prior(const Filmback& filmback);

}  // namespace librecam
