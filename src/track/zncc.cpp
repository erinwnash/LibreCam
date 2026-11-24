#include "librecam/track/zncc.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace librecam::track {

namespace {

// Catmull-Rom weights for the four taps around a fractional offset t in [0, 1).
void cubic_weights(double t, double* w) {
  const double t2 = t * t;
  const double t3 = t2 * t;
  w[0] = 0.5 * (-t3 + 2.0 * t2 - t);
  w[1] = 0.5 * (3.0 * t3 - 5.0 * t2 + 2.0);
  w[2] = 0.5 * (-3.0 * t3 + 4.0 * t2 + t);
  w[3] = 0.5 * (t3 - t2);
}

bool window_inside(const GrayImage& image, const Vec2& centre, int half_width, int half_height) {
  return centre.x() - half_width >= 0.0 && centre.y() - half_height >= 0.0 &&
         centre.x() + half_width <= image.width - 1.0 &&
         centre.y() + half_height <= image.height - 1.0;
}

// Window samples in row order.
Eigen::VectorXd window(const GrayImage& image, const Vec2& centre, int half_width,
                       int half_height) {
  const int w = 2 * half_width + 1;
  const int h = 2 * half_height + 1;
  Eigen::VectorXd out(static_cast<Eigen::Index>(w) * h);
  Eigen::Index i = 0;
  for (int dy = -half_height; dy <= half_height; ++dy) {
    for (int dx = -half_width; dx <= half_width; ++dx) {
      out(i++) = sample(image, centre.x() + dx, centre.y() + dy);
    }
  }
  return out;
}

// Window on whole-pixel coordinates: plain pixel reads, no interpolation.
Eigen::VectorXd window_whole(const GrayImage& image, int cx, int cy, int half_width,
                             int half_height) {
  const int w = 2 * half_width + 1;
  const int h = 2 * half_height + 1;
  Eigen::VectorXd out(static_cast<Eigen::Index>(w) * h);
  Eigen::Index i = 0;
  for (int dy = -half_height; dy <= half_height; ++dy) {
    for (int dx = -half_width; dx <= half_width; ++dx) {
      out(i++) = static_cast<double>(image.at(cx + dx, cy + dy));
    }
  }
  return out;
}

// Subtract the mean and scale to unit length. False when the window has no contrast.
bool normalise(Eigen::VectorXd& v) {
  v.array() -= v.mean();
  const double norm = v.norm();
  if (!(norm > 1e-12)) {
    return false;
  }
  v /= norm;
  return true;
}

}  // namespace

GrayImage::GrayImage(int w, int h, float fill)
    : width(w),
      height(h),
      pixels(static_cast<std::size_t>(w) * static_cast<std::size_t>(h), fill) {}

float GrayImage::at(int x, int y) const {
  return pixels[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                static_cast<std::size_t>(x)];
}

float& GrayImage::at(int x, int y) {
  return pixels[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                static_cast<std::size_t>(x)];
}

double sample(const GrayImage& image, double x, double y) {
  if (image.width <= 0 || image.height <= 0) {
    return 0.0;
  }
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
    const int yy = std::clamp(iy + j - 1, 0, image.height - 1);
    double row = 0.0;
    for (int i = 0; i < 4; ++i) {
      const int xx = std::clamp(ix + i - 1, 0, image.width - 1);
      row += wx[i] * static_cast<double>(image.at(xx, yy));
    }
    value += wy[j] * row;
  }
  return value;
}

double zncc_score(const GrayImage& reference, const Vec2& reference_centre, const GrayImage& target,
                  const Vec2& target_centre, int half_width, int half_height) {
  if (half_width < 0 || half_height < 0 ||
      !window_inside(reference, reference_centre, half_width, half_height) ||
      !window_inside(target, target_centre, half_width, half_height)) {
    return -1.0;
  }
  Eigen::VectorXd a = window(reference, reference_centre, half_width, half_height);
  Eigen::VectorXd b = window(target, target_centre, half_width, half_height);
  if (!normalise(a) || !normalise(b)) {
    return -1.0;
  }
  return std::clamp(a.dot(b), -1.0, 1.0);
}

bool normalised_zncc_pattern(const GrayImage& image, const Vec2& centre, int half_width,
                             int half_height, std::vector<float>& out) {
  if (half_width < 1 || half_height < 1 || !window_inside(image, centre, half_width, half_height)) {
    return false;
  }
  Eigen::VectorXd pattern = window(image, centre, half_width, half_height);
  if (!normalise(pattern)) {
    return false;
  }
  out.assign(pattern.data(), pattern.data() + pattern.size());
  return true;
}

ZnccMatch match_zncc(const GrayImage& reference, const Vec2& reference_centre,
                     const GrayImage& target, const Vec2& predicted, const ZnccOptions& options) {
  ZnccMatch match;
  const int hw = options.pattern_half_width;
  const int hh = options.pattern_half_height;
  if (hw < 1 || hh < 1 || !window_inside(reference, reference_centre, hw, hh)) {
    return match;
  }
  Eigen::VectorXd pattern = window(reference, reference_centre, hw, hh);
  if (!normalise(pattern)) {
    return match;
  }

  // Whole-pixel search around the pixel nearest the prediction. Ties keep the first candidate
  // in scan order, so the result is fixed.
  const int base_x = static_cast<int>(std::lround(predicted.x()));
  const int base_y = static_cast<int>(std::lround(predicted.y()));
  Vec2 best(base_x, base_y);
  double best_score = -1.0;
  // The pattern has zero mean and unit length, so a window's score is the dot product of the
  // pattern with the raw window divided by the window's spread about its own mean; no copy, no
  // normalising pass per candidate. The spread comes from integral images of the pixels and their
  // squares over the part of the frame the search reaches.
  const int x_lo = std::max(0, base_x - options.search_half_width - hw);
  const int x_hi = std::min(target.width - 1, base_x + options.search_half_width + hw);
  const int y_lo = std::max(0, base_y - options.search_half_height - hh);
  const int y_hi = std::min(target.height - 1, base_y + options.search_half_height + hh);
  if (x_hi >= x_lo && y_hi >= y_lo) {
    const int rw = x_hi - x_lo + 1;
    const int rh = y_hi - y_lo + 1;
    const std::size_t stride = static_cast<std::size_t>(rw) + 1;
    std::vector<double> sum(stride * (static_cast<std::size_t>(rh) + 1), 0.0);
    std::vector<double> sum_sq(sum.size(), 0.0);
    for (int y = 0; y < rh; ++y) {
      double row = 0.0;
      double row_sq = 0.0;
      for (int x = 0; x < rw; ++x) {
        const double v = static_cast<double>(target.at(x_lo + x, y_lo + y));
        row += v;
        row_sq += v * v;
        const std::size_t i = (static_cast<std::size_t>(y) + 1) * stride + static_cast<std::size_t>(x) + 1;
        sum[i] = sum[i - stride] + row;
        sum_sq[i] = sum_sq[i - stride] + row_sq;
      }
    }
    const int w = 2 * hw + 1;
    const int h = 2 * hh + 1;
    const double n = static_cast<double>(w) * static_cast<double>(h);
    std::vector<float> weights(static_cast<std::size_t>(pattern.size()));
    for (Eigen::Index i = 0; i < pattern.size(); ++i) {
      weights[static_cast<std::size_t>(i)] = static_cast<float>(pattern(i));
    }
    const auto box = [&](const std::vector<double>& table, int x0, int y0) {
      // Sum over the w x h window whose top-left pixel is (x0, y0) in frame coordinates.
      const std::size_t a = static_cast<std::size_t>(y0 - y_lo) * stride + static_cast<std::size_t>(x0 - x_lo);
      const std::size_t b = a + static_cast<std::size_t>(h) * stride;
      return table[b + static_cast<std::size_t>(w)] - table[b] - table[a + static_cast<std::size_t>(w)] + table[a];
    };
    const auto scan = [&](int half_w, int half_h) {
    for (int dy = -half_h; dy <= half_h; ++dy) {
      for (int dx = -half_w; dx <= half_w; ++dx) {
        const int cx = base_x + dx;
        const int cy = base_y + dy;
        if (cx - hw < 0 || cy - hh < 0 || cx + hw > target.width - 1 || cy + hh > target.height - 1) {
          continue;
        }
        const double s = box(sum, cx - hw, cy - hh);
        const double spread = box(sum_sq, cx - hw, cy - hh) - s * s / n;
        if (!(spread > 1e-9)) {
          continue;  // no contrast: nothing to match against
        }
        double dot = 0.0;
        const float* w_row = weights.data();
        for (int y = 0; y < h; ++y, w_row += w) {
          const float* t_row = &target.pixels[static_cast<std::size_t>(cy - hh + y) *
                                                  static_cast<std::size_t>(target.width) +
                                              static_cast<std::size_t>(cx - hw)];
          float row = 0.0F;
          for (int x = 0; x < w; ++x) {
            row += w_row[x] * t_row[x];
          }
          dot += static_cast<double>(row);
        }
        const double score = dot / std::sqrt(spread);
        if (score > best_score) {
          best_score = score;
          best = Vec2(cx, cy);
        }
      }
    }
    };
    // The prediction is usually within a pixel or two: look there first, and take the result when it
    // is a clear match that sits inside that window (so it is a peak, not the edge of a slope). Only
    // otherwise is the whole search window scanned.
    constexpr int kNear = 3;
    constexpr double kClear = 0.9;
    const int near_w = options.exhaustive ? options.search_half_width : std::min(kNear, options.search_half_width);
    const int near_h = options.exhaustive ? options.search_half_height : std::min(kNear, options.search_half_height);
    scan(near_w, near_h);
    const bool inside = std::abs(best.x() - base_x) < near_w && std::abs(best.y() - base_y) < near_h;
    if (!(best_score >= kClear && inside) && (near_w < options.search_half_width || near_h < options.search_half_height)) {
      best_score = -1.0;
      best = Vec2(base_x, base_y);
      scan(options.search_half_width, options.search_half_height);
    }
  }
  return refine_zncc_peak(reference, reference_centre, target, best, best_score, options);
}

ZnccMatch refine_zncc_peak(const GrayImage& reference, const Vec2& reference_centre,
                           const GrayImage& target, const Vec2& peak, double peak_score,
                           const ZnccOptions& options) {
  const Vec2 best = peak;
  const double best_score = peak_score;
  const int hw = options.pattern_half_width;
  const int hh = options.pattern_half_height;
  ZnccMatch match;
  if (best_score < options.min_score) {
    match.score = best_score;
    return match;
  }

  // Refinement: minimise | gain * target(p + d) + offset - pattern | over (d, gain, offset).
  // At the optimum of gain and offset this is the ZNCC maximum, so the fit is unchanged by
  // brightness and contrast. The step may wander at most two and a half pixels from the peak: on a soft pattern the
  // whole-pixel peak can sit a pixel and a half off (seen on a real plate), and a tighter limit left such a match on
  // whole pixels. A refined result is still kept only if it scores at least as well as the peak.
  const Eigen::VectorXd raw_pattern = window(reference, reference_centre, hw, hh);
  const Eigen::Index n = raw_pattern.size();
  Vec2 p = best;
  double last_step = std::numeric_limits<double>::infinity();
  bool wandered = false;
  constexpr double kGradientStep = 0.5;
  constexpr double kMaxWander = 2.5;
  for (int it = 0; it < options.max_refine_iterations; ++it) {
    const Vec2 gx(kGradientStep, 0.0);
    const Vec2 gy(0.0, kGradientStep);
    if (!window_inside(target, p, hw + 1, hh + 1)) {
      break;
    }
    const Eigen::VectorXd values = window(target, p, hw, hh);
    const Eigen::VectorXd ix =
        (window(target, p + gx, hw, hh) - window(target, p - gx, hw, hh)) / (2.0 * kGradientStep);
    const Eigen::VectorXd iy =
        (window(target, p + gy, hw, hh) - window(target, p - gy, hw, hh)) / (2.0 * kGradientStep);

    // Gain and offset in closed form for the current position.
    const double mean_i = values.mean();
    const double mean_t = raw_pattern.mean();
    const Eigen::VectorXd ci = values.array() - mean_i;
    const Eigen::VectorXd ct = raw_pattern.array() - mean_t;
    const double var_i = ci.squaredNorm();
    if (!(var_i > 1e-12)) {
      break;
    }
    const double gain = ci.dot(ct) / var_i;
    const double offset = mean_t - gain * mean_i;

    Eigen::Matrix<double, Eigen::Dynamic, 4> jacobian(n, 4);
    jacobian.col(0) = gain * ix;
    jacobian.col(1) = gain * iy;
    jacobian.col(2) = values;
    jacobian.col(3).setOnes();
    const Eigen::VectorXd residual = (gain * values).array() + offset - raw_pattern.array();
    const Eigen::Matrix4d normal = jacobian.transpose() * jacobian;
    const Eigen::LDLT<Eigen::Matrix4d> ldlt(normal);
    if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {
      break;
    }
    const Eigen::Vector4d step = ldlt.solve(-(jacobian.transpose() * residual));
    if (!step.allFinite()) {
      break;
    }
    p += step.head<2>();
    match.refine_iterations = it + 1;
    last_step = step.head<2>().norm();
    if ((p - best).cwiseAbs().maxCoeff() > kMaxWander) {
      wandered = true;
      break;
    }
    if (step.head<2>().norm() < options.refine_tolerance_px) {
      match.refined = true;
      break;
    }
  }

  // Out of iterations but settled: the steps are approximate (finite-difference gradients), so they can creep
  // towards the tolerance for longer than the loop runs. A position that moves by less than a hundredth of a pixel is
  // far finer than any track is measured, and is taken; falling back to the whole pixel would throw it away.
  constexpr double kSettledPx = 1e-2;
  if (!match.refined && !wandered && match.refine_iterations == options.max_refine_iterations &&
      last_step < kSettledPx) {
    match.refined = true;
  }
  match.position = best;
  match.score = best_score;
  if (match.refined) {
    const double refined_score = zncc_score(reference, reference_centre, target, p, hw, hh);
    if (refined_score >= best_score) {
      match.position = p;
      match.score = refined_score;
    } else {
      match.refined = false;
    }
  }
  match.found = true;
  return match;
}

}  // namespace librecam::track
