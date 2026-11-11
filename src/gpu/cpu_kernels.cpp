#include <cmath>
#include <cstddef>

#include "librecam/gpu/kernels.hpp"

namespace librecam::gpu {

bool cpu_zncc_scan(const ZnccScanBatch& batch, std::vector<ZnccScanResult>& out) {
  const int hw = batch.half_w;
  const int hh = batch.half_h;
  if (batch.image == nullptr || hw < 1 || hh < 1 || batch.search_w < 0 || batch.search_h < 0) {
    return false;
  }
  const std::size_t pixels = std::size_t{2U * static_cast<unsigned>(hw) + 1U} *
                             std::size_t{2U * static_cast<unsigned>(hh) + 1U};
  const std::size_t n = batch.count();
  if (batch.patterns.size() != n * pixels) {
    return false;
  }
  const auto width = static_cast<std::ptrdiff_t>(batch.width);
  out.assign(n, ZnccScanResult{});
  for (std::size_t t = 0; t < n; ++t) {
    const float* pattern = &batch.patterns[t * pixels];
    double best_score = -2.0;
    ZnccScanResult& result = out[t];
    for (int dy = -batch.search_h; dy <= batch.search_h; ++dy) {
      for (int dx = -batch.search_w; dx <= batch.search_w; ++dx) {
        const int cx = batch.centres[2 * t] + dx;
        const int cy = batch.centres[2 * t + 1] + dy;
        if (cx - hw < 0 || cy - hh < 0 || cx + hw > batch.width - 1 || cy + hh > batch.height - 1) {
          continue;
        }
        double sum = 0.0;
        for (int y = -hh; y <= hh; ++y) {
          const float* row = batch.image + (cy + y) * width + (cx - hw);
          for (int x = 0; x <= 2 * hw; ++x) {
            sum += static_cast<double>(row[x]);
          }
        }
        const double mean = sum / static_cast<double>(pixels);
        double centred = 0.0;
        double dot = 0.0;
        std::size_t k = 0;
        for (int y = -hh; y <= hh; ++y) {
          const float* row = batch.image + (cy + y) * width + (cx - hw);
          for (int x = 0; x <= 2 * hw; ++x, ++k) {
            const double v = static_cast<double>(row[x]) - mean;
            centred += v * v;
            dot += v * static_cast<double>(pattern[k]);
          }
        }
        const double norm = std::sqrt(centred);
        if (!(norm > 1e-12)) {
          continue;
        }
        const double score = dot / norm;
        if (score > best_score) {
          best_score = score;
          result.valid = true;
          result.score = static_cast<float>(score);
          result.x = cx;
          result.y = cy;
        }
      }
    }
  }
  return true;
}

}  // namespace librecam::gpu
