#include "librecam/report/score_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace librecam::report {

namespace {

bool whole_inside(const track::GrayImage& image, int cx, int cy, int hw, int hh) {
  return cx - hw >= 0 && cy - hh >= 0 && cx + hw < image.width && cy + hh < image.height;
}

}  // namespace

std::optional<ScoreMap> score_map(const track::GrayImage& reference, const Vec2& reference_centre,
                                  const track::GrayImage& target, const Vec2& target_centre, int pattern_half_width,
                                  int pattern_half_height, int search_half_width, int search_half_height) {
  if (pattern_half_width < 1 || pattern_half_height < 1 || search_half_width < 0 || search_half_height < 0) {
    return std::nullopt;
  }
  std::vector<float> pattern;
  if (!track::normalised_zncc_pattern(reference, reference_centre, pattern_half_width, pattern_half_height, pattern)) {
    return std::nullopt;
  }
  ScoreMap map;
  map.centre_x = static_cast<int>(std::lround(target_centre.x()));
  map.centre_y = static_cast<int>(std::lround(target_centre.y()));
  map.half_width = search_half_width;
  map.half_height = search_half_height;
  const int w = 2 * search_half_width + 1;
  const int h = 2 * search_half_height + 1;
  map.scores.assign(static_cast<std::size_t>(w) * static_cast<std::size_t>(h), -1.0F);

  const int pw = 2 * pattern_half_width + 1;
  const int ph = 2 * pattern_half_height + 1;
  const auto n = static_cast<double>(pw) * ph;
  for (int oy = -search_half_height; oy <= search_half_height; ++oy) {
    for (int ox = -search_half_width; ox <= search_half_width; ++ox) {
      const int cx = map.centre_x + ox;
      const int cy = map.centre_y + oy;
      if (!whole_inside(target, cx, cy, pattern_half_width, pattern_half_height)) {
        continue;
      }
      double sum = 0.0;
      double sum2 = 0.0;
      double dot = 0.0;
      std::size_t i = 0;
      for (int dy = -pattern_half_height; dy <= pattern_half_height; ++dy) {
        for (int dx = -pattern_half_width; dx <= pattern_half_width; ++dx) {
          const double v = target.at(cx + dx, cy + dy);
          sum += v;
          sum2 += v * v;
          dot += v * pattern[i++];  // the pattern has zero mean, so the target's mean drops out of the dot product
        }
      }
      const double variance = sum2 - sum * sum / n;
      if (!(variance > 1e-24)) {
        continue;
      }
      const double score = std::clamp(dot / std::sqrt(variance), -1.0, 1.0);
      map.scores[static_cast<std::size_t>(oy + search_half_height) * static_cast<std::size_t>(w) +
                 static_cast<std::size_t>(ox + search_half_width)] = static_cast<float>(score);
    }
  }

  const auto at = [&](int ox, int oy) {
    return static_cast<double>(map.scores[static_cast<std::size_t>(oy + search_half_height) * static_cast<std::size_t>(w) +
                                          static_cast<std::size_t>(ox + search_half_width)]);
  };
  for (int oy = -search_half_height; oy <= search_half_height; ++oy) {
    for (int ox = -search_half_width; ox <= search_half_width; ++ox) {
      if (at(ox, oy) > map.best.score) {
        map.best = {ox, oy, at(ox, oy)};
      }
    }
  }
  for (int oy = -search_half_height; oy <= search_half_height; ++oy) {
    for (int ox = -search_half_width; ox <= search_half_width; ++ox) {
      if (std::max(std::abs(ox - map.best.dx), std::abs(oy - map.best.dy)) >= kPeakSeparation &&
          at(ox, oy) > map.second.score) {
        map.second = {ox, oy, at(ox, oy)};
      }
    }
  }
  if (map.best.score > 0.0) {
    double around = 0.0;
    int count = 0;
    for (const auto& [ox, oy] : {std::pair{-1, 0}, std::pair{1, 0}, std::pair{0, -1}, std::pair{0, 1}}) {
      const int x = map.best.dx + ox;
      const int y = map.best.dy + oy;
      if (std::abs(x) <= search_half_width && std::abs(y) <= search_half_height) {
        around += at(x, y);
        ++count;
      }
    }
    if (count > 0) {
      map.sharpness = 1.0 - (around / count) / map.best.score;
    }
  }
  return map;
}

std::optional<PatchStats> patch_stats(const track::GrayImage& image, const Vec2& centre, int half_width,
                                      int half_height) {
  const int cx = static_cast<int>(std::lround(centre.x()));
  const int cy = static_cast<int>(std::lround(centre.y()));
  if (half_width < 2 || half_height < 2 || !whole_inside(image, cx, cy, half_width, half_height)) {
    return std::nullopt;
  }
  PatchStats stats;
  const int w = 2 * half_width + 1;
  const int h = 2 * half_height + 1;
  const auto n = static_cast<double>(w) * h;
  double sum = 0.0;
  double sum2 = 0.0;
  float lo = image.at(cx - half_width, cy - half_height);
  float hi = lo;
  for (int dy = -half_height; dy <= half_height; ++dy) {
    for (int dx = -half_width; dx <= half_width; ++dx) {
      const float v = image.at(cx + dx, cy + dy);
      sum += v;
      sum2 += static_cast<double>(v) * v;
      lo = std::min(lo, v);
      hi = std::max(hi, v);
    }
  }
  stats.mean = sum / n;
  stats.contrast = std::sqrt(std::max(0.0, sum2 / n - stats.mean * stats.mean));

  std::vector<double> laplacian;
  double gradient = 0.0;
  int gradients = 0;
  int clipped = 0;
  for (int dy = -half_height + 1; dy <= half_height - 1; ++dy) {
    for (int dx = -half_width + 1; dx <= half_width - 1; ++dx) {
      const int x = cx + dx;
      const int y = cy + dy;
      const double c = image.at(x, y);
      const double l = image.at(x - 1, y);
      const double r = image.at(x + 1, y);
      const double u = image.at(x, y - 1);
      const double d = image.at(x, y + 1);
      laplacian.push_back(std::abs(l + r + u + d - 4.0 * c));
      gradient += std::hypot(0.5 * (r - l), 0.5 * (d - u));
      ++gradients;
      // A pixel at the extreme level with a neighbour at the same level: a flat run, as clipping leaves.
      const bool at_extreme = (c == hi || c == lo) && hi > lo;
      if (at_extreme && (l == c || r == c || u == c || d == c)) {
        ++clipped;
      }
    }
  }
  if (!laplacian.empty()) {
    const auto mid = laplacian.begin() + static_cast<std::ptrdiff_t>(laplacian.size() / 2);
    std::nth_element(laplacian.begin(), mid, laplacian.end());
    // For white noise of sigma s the Laplacian has sigma s * sqrt(20); the median of |N(0, 1)| is 0.6745.
    stats.noise = *mid / (0.6745 * std::sqrt(20.0));
    stats.gradient = gradient / gradients;
    stats.clipped = static_cast<double>(clipped) / gradients;
  }
  stats.sharpness = stats.contrast > 1e-12 ? stats.gradient / stats.contrast : 0.0;
  return stats;
}

}  // namespace librecam::report
