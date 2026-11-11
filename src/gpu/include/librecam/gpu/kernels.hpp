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

}  // namespace librecam::gpu
