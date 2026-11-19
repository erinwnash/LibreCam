#pragma once

#include <vector>

#include "librecam/geometry.hpp"

namespace librecam::track {

/// Single-channel float image, row-major. Pixel (x, y) is centred on coordinate (x, y).
struct GrayImage {
  int width = 0;
  int height = 0;
  std::vector<float> pixels;

  GrayImage() = default;
  GrayImage(int w, int h, float fill = 0.0F);

  [[nodiscard]] float at(int x, int y) const;
  float& at(int x, int y);
};

/// Catmull-Rom bicubic sample. Coordinates outside the image use the nearest edge pixel.
[[nodiscard]] double sample(const GrayImage& image, double x, double y);

struct ZnccOptions {
  int pattern_half_width = 8;  ///< Pattern is (2 * half + 1) pixels each way.
  int pattern_half_height = 8;
  int search_half_width = 16;  ///< Whole-pixel offsets tried around the predicted position.
  int search_half_height = 16;
  double min_score = 0.5;  ///< A best score below this is reported as not found.
  int max_refine_iterations = 30;
  double refine_tolerance_px = 1e-4;  ///< Refinement stops when a step is smaller than this.
  /// Scan the whole search window every time. By default a clear match within a few pixels of the
  /// prediction is taken without scanning the rest, which is faster but can pick a different peak
  /// than the full scan when the pattern repeats. The batch (CPU twin and GPU) kernels always scan
  /// the whole window, so parity with them is defined against this setting.
  bool exhaustive = false;
};

struct ZnccMatch {
  bool found = false;
  Vec2 position = Vec2::Zero();  ///< Sub-pixel pattern centre in the target image.
  double score = -1.0;           ///< ZNCC at `position`, in [-1, 1].
  int refine_iterations = 0;
  bool refined = false;  ///< False when refinement did not converge; whole-pixel peak kept.
};

/// Zero-normalised cross-correlation of the pattern centred on `reference_centre` with the
/// window centred on `target_centre`, both sampled at sub-pixel positions. Unchanged by a gain
/// and offset applied to either image. Returns -1 when either window leaves its image or has no
/// contrast.
[[nodiscard]] double zncc_score(const GrayImage& reference, const Vec2& reference_centre,
                                const GrayImage& target, const Vec2& target_centre, int half_width,
                                int half_height);

/// Find the pattern around `reference_centre` in `target` near `predicted`: exhaustive
/// whole-pixel ZNCC search, then a gain-and-offset-compensated Gauss-Newton refinement of the
/// translation. CPU reference implementation; deterministic.
[[nodiscard]] ZnccMatch match_zncc(const GrayImage& reference, const Vec2& reference_centre,
                                   const GrayImage& target, const Vec2& predicted,
                                   const ZnccOptions& options = {});

/// The zero-mean, unit-norm pattern around `centre` (row order), as the matcher scans with. False
/// when the window leaves the image, is smaller than 3x3 or has no contrast.
[[nodiscard]] bool normalised_zncc_pattern(const GrayImage& image, const Vec2& centre,
                                           int half_width, int half_height,
                                           std::vector<float>& out);

/// The part of `match_zncc` after the whole-pixel scan: given the best whole-pixel `peak` and its
/// ZNCC score, apply the minimum score and refine to sub-pixel. Lets another device (the GPU)
/// supply the scan and share this refinement, so both return the same match.
[[nodiscard]] ZnccMatch refine_zncc_peak(const GrayImage& reference, const Vec2& reference_centre,
                                         const GrayImage& target, const Vec2& peak,
                                         double peak_score, const ZnccOptions& options = {});

}  // namespace librecam::track
