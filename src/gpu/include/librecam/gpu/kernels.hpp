// Plain-data descriptions of the batch operations a Device can run, and their CPU twins.
//
// Nothing here names a backend type. Every operation has a CPU twin that is the reference: the
// GPU result is accepted when it matches the twin (see the parity tests).
#pragma once

#include <cstdint>
#include <vector>

namespace librecam::gpu {

/// Whole-pixel ZNCC scan of many patterns against one target image. All trackers in a batch share
/// one size class (pattern and search half sizes). The scan finds, for each tracker, the best
/// ZNCC over the whole-pixel candidates around `centres`, skipping candidates whose window leaves
/// the image or has no contrast; ties keep the first candidate in row-major scan order.
struct ZnccScanBatch {
  const float* image = nullptr;  ///< Target image, row-major, width * height floats.
  int width = 0;
  int height = 0;
  int half_w = 0;  ///< Pattern half sizes; the pattern is (2 * half + 1) pixels each way.
  int half_h = 0;
  int search_w = 0;  ///< Whole-pixel offsets tried either side of the centre.
  int search_h = 0;
  /// Per tracker, (2 * half_h + 1) * (2 * half_w + 1) floats: zero mean, unit norm.
  std::vector<float> patterns;
  /// Per tracker, the integer pixel the search is centred on (x, y interleaved).
  std::vector<std::int32_t> centres;

  [[nodiscard]] std::size_t count() const {
    return centres.size() / 2;
  }
};

struct ZnccScanResult {
  bool valid = false;  ///< False when no candidate window was usable.
  float score = -1.0F;
  std::int32_t x = 0;  ///< Best candidate centre in the target image.
  std::int32_t y = 0;
};

/// The largest pattern half size the batch kernels support (the pattern lives in fast memory).
inline constexpr int kMaxBatchHalfSize = 16;

/// CPU twin of Device::zncc_scan.
bool cpu_zncc_scan(const ZnccScanBatch& batch, std::vector<ZnccScanResult>& out);

/// Affine inverse-compositional KLT of many patterns against one target image (the iteration part
/// of track_klt; the per-pattern template is computed on the host). All trackers share one size
/// class and one set of iteration limits. The warp is (a00 a01 tx; a10 a11 ty; 0 0 1).
struct KltBatch {
  const float* image = nullptr;  ///< Target image, row-major.
  int width = 0;
  int height = 0;
  int half_w = 0;
  int half_h = 0;
  int max_iterations = 50;
  float tolerance_px = 1e-3F;
  float max_scale = 4.0F;
  float unit = 1.0F;  ///< Pattern offsets are divided by this when the increment is solved.
  /// Per tracker: the zero-mean pattern (pixels), the steepest-descent images (pixels x 6,
  /// row-major), the inverse Hessian (6 x 6, row-major) and the initial warp (6).
  std::vector<float> patterns;
  std::vector<float> descent;
  std::vector<float> hessian_inverse;
  std::vector<float> initial;

  [[nodiscard]] std::size_t count() const {
    return initial.size() / 6;
  }
};

struct KltBatchResult {
  bool converged = false;
  float warp[6] = {1.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F};  ///< a00 a01 a10 a11 tx ty.
  std::int32_t iterations = 0;
  float residual_rms = 0.0F;
  float score = -1.0F;
};

/// CPU twin of Device::klt_batch.
bool cpu_klt_batch(const KltBatch& batch, std::vector<KltBatchResult>& out);

enum class WarpFilter : std::int32_t { kBicubic = 0, kLanczos3 = 1 };

/// Resample an image through a sample-position map (the STMap convention: normalised U, V of the
/// sampled image, the centre of pixel (i, j) at ((i + 0.5) / width, (j + 0.5) / height)). Entries
/// that are NaN give zero in every channel. Edges clamp. Bicubic is Catmull-Rom (the reference
/// matcher's `sample`); Lanczos3 weights are normalised per sample.
struct WarpJob {
  const float* image = nullptr;  ///< Interleaved channels, row-major.
  int width = 0;
  int height = 0;
  int channels = 1;            ///< 1 to 4.
  const float* map = nullptr;  ///< out_width * out_height * 2 floats (U, V).
  int out_width = 0;
  int out_height = 0;
  WarpFilter filter = WarpFilter::kBicubic;
};

/// CPU twin of Device::warp_image. `out` gets out_width * out_height * channels floats.
bool cpu_warp_image(const WarpJob& job, std::vector<float>& out);

}  // namespace librecam::gpu
