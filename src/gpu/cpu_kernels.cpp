#include <algorithm>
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

namespace librecam::gpu {

namespace {

// Catmull-Rom weights, as track::sample uses.
void cubic_weights(double t, double* w) {
  const double t2 = t * t;
  const double t3 = t2 * t;
  w[0] = 0.5 * (-t3 + 2.0 * t2 - t);
  w[1] = 0.5 * (3.0 * t3 - 5.0 * t2 + 2.0);
  w[2] = 0.5 * (-3.0 * t3 + 4.0 * t2 + t);
  w[3] = 0.5 * (t3 - t2);
}

double bicubic(const KltBatch& b, double x, double y) {
  const double fx = std::floor(x);
  const double fy = std::floor(y);
  const int ix = static_cast<int>(fx);
  const int iy = static_cast<int>(fy);
  double wx[4];
  double wy[4];
  cubic_weights(x - fx, wx);
  cubic_weights(y - fy, wy);
  double value = 0.0;
  for (int j = 0; j < 4; ++j) {
    const int yy = std::min(std::max(iy + j - 1, 0), b.height - 1);
    double row = 0.0;
    for (int i = 0; i < 4; ++i) {
      const int xx = std::min(std::max(ix + i - 1, 0), b.width - 1);
      row += wx[i] * static_cast<double>(b.image[std::ptrdiff_t{yy} * b.width + xx]);
    }
    value += wy[j] * row;
  }
  return value;
}

}  // namespace

bool cpu_klt_batch(const KltBatch& b, std::vector<KltBatchResult>& out) {
  const int hw = b.half_w;
  const int hh = b.half_h;
  if (b.image == nullptr || hw < 1 || hh < 1 || b.max_iterations < 1) {
    return false;
  }
  const int pw = 2 * hw + 1;
  const std::size_t npix =
      std::size_t{static_cast<unsigned>(pw)} * std::size_t{static_cast<unsigned>(2 * hh + 1)};
  const std::size_t n = b.count();
  if (b.patterns.size() != n * npix || b.descent.size() != n * npix * 6 ||
      b.hessian_inverse.size() != n * 36) {
    return false;
  }
  const double unit = b.unit;
  const double max_det = static_cast<double>(b.max_scale) * static_cast<double>(b.max_scale);
  out.assign(n, KltBatchResult{});
  std::vector<double> values(npix);
  for (std::size_t t = 0; t < n; ++t) {
    KltBatchResult& result = out[t];
    const float* pattern = &b.patterns[t * npix];
    const float* descent = &b.descent[t * npix * 6];
    const float* hinv = &b.hessian_inverse[t * 36];
    double pattern_norm2 = 0.0;
    for (std::size_t i = 0; i < npix; ++i) {
      pattern_norm2 += static_cast<double>(pattern[i]) * static_cast<double>(pattern[i]);
    }
    // h = [a b tx; c d ty; 0 0 1]
    double a = b.initial[6 * t];
    double bb = b.initial[6 * t + 1];
    double c = b.initial[6 * t + 2];
    double d = b.initial[6 * t + 3];
    double tx = b.initial[6 * t + 4];
    double ty = b.initial[6 * t + 5];
    const auto store = [&] {
      result.warp[0] = static_cast<float>(a);
      result.warp[1] = static_cast<float>(bb);
      result.warp[2] = static_cast<float>(c);
      result.warp[3] = static_cast<float>(d);
      result.warp[4] = static_cast<float>(tx);
      result.warp[5] = static_cast<float>(ty);
    };
    store();
    for (int it = 0; it < b.max_iterations; ++it) {
      const double det = a * d - bb * c;
      bool inside = std::isfinite(det) && det >= 1.0 / max_det && det <= max_det;
      for (int sx = -1; sx <= 1 && inside; sx += 2) {
        for (int sy = -1; sy <= 1 && inside; sy += 2) {
          const double px = a * sx * hw + bb * sy * hh + tx;
          const double py = c * sx * hw + d * sy * hh + ty;
          inside = px >= 1.0 && py >= 1.0 && px <= b.width - 2.0 && py <= b.height - 2.0;
        }
      }
      if (!inside) {
        break;
      }
      double mean = 0.0;
      std::size_t k = 0;
      for (int dy = -hh; dy <= hh; ++dy) {
        for (int dx = -hw; dx <= hw; ++dx, ++k) {
          values[k] = bicubic(b, a * dx + bb * dy + tx, c * dx + d * dy + ty);
          mean += values[k];
        }
      }
      mean /= static_cast<double>(npix);
      double variance = 0.0;
      double dot = 0.0;
      for (std::size_t i = 0; i < npix; ++i) {
        values[i] -= mean;
        variance += values[i] * values[i];
        dot += values[i] * static_cast<double>(pattern[i]);
      }
      if (!(variance > 1e-12)) {
        break;
      }
      const double gain = dot / variance;
      double sums[6] = {0, 0, 0, 0, 0, 0};
      double error2 = 0.0;
      for (std::size_t i = 0; i < npix; ++i) {
        const double e = gain * values[i] - static_cast<double>(pattern[i]);
        error2 += e * e;
        for (int j = 0; j < 6; ++j) {
          sums[j] += static_cast<double>(descent[i * 6 + static_cast<std::size_t>(j)]) * e;
        }
      }
      store();
      result.iterations = it + 1;
      result.residual_rms = static_cast<float>(std::sqrt(error2 / static_cast<double>(npix)));
      result.score = static_cast<float>(
          std::min(1.0, std::max(-1.0, dot / std::sqrt(variance * pattern_norm2))));

      double dp[6];
      bool finite = true;
      for (int r = 0; r < 6; ++r) {
        double v = 0.0;
        for (int j = 0; j < 6; ++j) {
          v += static_cast<double>(hinv[r * 6 + j]) * sums[j];
        }
        dp[r] = v;
        finite = finite && std::isfinite(v);
      }
      if (!finite) {
        break;
      }
      // delta = [1+dp2 dp4 dp0; dp3 1+dp5 dp1; 0 0 1]
      const double da = 1.0 + dp[2];
      const double db = dp[4];
      const double dc = dp[3];
      const double dd = 1.0 + dp[5];
      const double ddet = da * dd - db * dc;
      if (std::abs(ddet) < 1e-6) {
        break;
      }
      // inverse of delta
      const double ia = dd / ddet;
      const double ib = -db / ddet;
      const double ic = -dc / ddet;
      const double id = da / ddet;
      const double itx = -(ia * dp[0] + ib * dp[1]);
      const double ity = -(ic * dp[0] + id * dp[1]);
      // h <- h * diag(unit,unit,1) * inv(delta) * diag(1/unit,1/unit,1)
      // Inverse delta on pattern offsets: linear part unchanged by the scaling, translation scaled.
      const double sa = ia;
      const double sb = ib;
      const double sc = ic;
      const double sd = id;
      const double stx = itx * unit;
      const double sty = ity * unit;
      const double na = a * sa + bb * sc;
      const double nb = a * sb + bb * sd;
      const double nc = c * sa + d * sc;
      const double nd = c * sb + d * sd;
      const double ntx = a * stx + bb * sty + tx;
      const double nty = c * stx + d * sty + ty;
      a = na;
      bb = nb;
      c = nc;
      d = nd;
      tx = ntx;
      ty = nty;

      double moved = 0.0;
      for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
          const double cx = sx * hw / unit;
          const double cy = sy * hh / unit;
          const double ex = (da * cx + db * cy + dp[0]) - cx;
          const double ey = (dc * cx + dd * cy + dp[1]) - cy;
          moved = std::max(moved, unit * std::hypot(ex, ey));
        }
      }
      if (moved < static_cast<double>(b.tolerance_px)) {
        store();
        result.converged = true;
        break;
      }
    }
  }
  return true;
}

}  // namespace librecam::gpu

namespace librecam::gpu {

namespace {

constexpr double kPi = 3.14159265358979323846;

double lanczos3(double x) {
  const double ax = std::abs(x);
  if (ax < 1e-9) {
    return 1.0;
  }
  if (ax >= 3.0) {
    return 0.0;
  }
  return 3.0 * std::sin(kPi * ax) * std::sin(kPi * ax / 3.0) / (kPi * kPi * ax * ax);
}

}  // namespace

bool cpu_warp_image(const WarpJob& job, std::vector<float>& out) {
  const int channels = job.channels;
  if (job.image == nullptr || job.map == nullptr || job.width < 1 || job.height < 1 ||
      job.out_width < 1 || job.out_height < 1 || channels < 1 || channels > 4) {
    return false;
  }
  const std::size_t pixels = std::size_t{static_cast<unsigned>(job.out_width)} *
                             std::size_t{static_cast<unsigned>(job.out_height)};
  out.assign(pixels * static_cast<std::size_t>(channels), 0.0F);
  const bool lanczos = job.filter == WarpFilter::kLanczos3;
  const int taps = lanczos ? 6 : 4;
  const int first = lanczos ? -2 : -1;
  for (std::size_t p = 0; p < pixels; ++p) {
    const double u = static_cast<double>(job.map[2 * p]);
    const double v = static_cast<double>(job.map[2 * p + 1]);
    if (!std::isfinite(u) || !std::isfinite(v)) {
      continue;
    }
    const double x = u * job.width - 0.5;
    const double y = v * job.height - 0.5;
    const double fx = std::floor(x);
    const double fy = std::floor(y);
    const int ix = static_cast<int>(fx);
    const int iy = static_cast<int>(fy);
    double wx[6];
    double wy[6];
    if (lanczos) {
      double sx = 0.0;
      double sy = 0.0;
      for (int i = 0; i < 6; ++i) {
        wx[i] = lanczos3(x - fx - (first + i));
        wy[i] = lanczos3(y - fy - (first + i));
        sx += wx[i];
        sy += wy[i];
      }
      for (int i = 0; i < 6; ++i) {
        wx[i] /= sx;
        wy[i] /= sy;
      }
    } else {
      for (int axis = 0; axis < 2; ++axis) {
        const double t = axis == 0 ? x - fx : y - fy;
        double* w = axis == 0 ? wx : wy;
        const double t2 = t * t;
        const double t3 = t2 * t;
        w[0] = 0.5 * (-t3 + 2.0 * t2 - t);
        w[1] = 0.5 * (3.0 * t3 - 5.0 * t2 + 2.0);
        w[2] = 0.5 * (-3.0 * t3 + 4.0 * t2 + t);
        w[3] = 0.5 * (t3 - t2);
      }
    }
    for (int c = 0; c < channels; ++c) {
      double value = 0.0;
      for (int j = 0; j < taps; ++j) {
        const int yy = std::min(std::max(iy + first + j, 0), job.height - 1);
        double row = 0.0;
        for (int i = 0; i < taps; ++i) {
          const int xx = std::min(std::max(ix + first + i, 0), job.width - 1);
          row += wx[i] * static_cast<double>(
                             job.image[(std::ptrdiff_t{yy} * job.width + xx) * channels + c]);
        }
        value += wy[j] * row;
      }
      out[p * static_cast<std::size_t>(channels) + static_cast<std::size_t>(c)] =
          static_cast<float>(value);
    }
  }
  return true;
}

}  // namespace librecam::gpu
