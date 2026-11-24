#pragma once

// What a problem report says about a tracker on one frame, without one pixel of the plate.
//
// A score map is the match score of the tracker's pattern at every whole-pixel offset of its search box: the surface
// the matcher picks its peak from. It shows why a peak won (a second peak close to the first, a flat ridge, a weak
// match), and nothing of what the plate shows: a correlation surface keeps no phase, so the image cannot be rebuilt
// from it. Patch statistics are a handful of numbers about the pattern (contrast, noise, sharpness, clipping).
// See docs/report/README.md.

#include <optional>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/track/zncc.hpp"

namespace librecam::report {

struct Peak {
  int dx = 0;  ///< Offset from the map's centre, whole pixels.
  int dy = 0;
  double score = -1.0;
};

struct ScoreMap {
  int centre_x = 0;  ///< The whole pixel the map is centred on, in the tracking image.
  int centre_y = 0;
  int half_width = 0;  ///< The map is (2 * half + 1) values each way.
  int half_height = 0;
  /// ZNCC at each offset, row by row, from (-half_width, -half_height). -1 where the pattern leaves the image.
  std::vector<float> scores;
  Peak best;
  /// The best score at least `kPeakSeparation` pixels from the best one: how close another place came to winning.
  Peak second;
  /// How sharply the best peak falls off: 1 minus the mean of its four neighbours' scores over its own. Near 0 is a
  /// flat ridge the matcher can slide along.
  double sharpness = 0.0;
};

inline constexpr int kPeakSeparation = 3;

/// The map of the pattern around `reference_centre` in `reference` (half sizes `pattern_half_*`) over the search box
/// around `target_centre` in `target` (half sizes `search_half_*`). Nothing when the pattern is not whole inside the
/// reference image or has no contrast.
[[nodiscard]] std::optional<ScoreMap> score_map(const track::GrayImage& reference, const Vec2& reference_centre,
                                                const track::GrayImage& target, const Vec2& target_centre,
                                                int pattern_half_width, int pattern_half_height, int search_half_width,
                                                int search_half_height);

struct PatchStats {
  double mean = 0.0;      ///< Mean level of the patch.
  double contrast = 0.0;  ///< Standard deviation of the levels.
  /// Noise estimate: the median absolute Laplacian, scaled to one sigma of white noise.
  double noise = 0.0;
  double gradient = 0.0;   ///< Mean gradient magnitude.
  double sharpness = 0.0;  ///< Gradient over contrast: low for a soft (blurred, defocused, smeared) patch.
  double clipped = 0.0;    ///< Fraction of pixels sitting at the patch's minimum or maximum level, in runs.
};

/// Statistics of the patch around `centre`. Nothing when it is not whole inside the image.
[[nodiscard]] std::optional<PatchStats> patch_stats(const track::GrayImage& image, const Vec2& centre, int half_width,
                                                    int half_height);

}  // namespace librecam::report
