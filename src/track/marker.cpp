#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <numbers>
#include <vector>

#include "librecam/track/modes.hpp"

namespace librecam::track {

namespace {

bool inside(const GrayImage& image, const Vec2& centre, int half_width, int half_height) {
  return centre.x() - half_width >= 0.0 && centre.y() - half_height >= 0.0 &&
         centre.x() + half_width <= image.width - 1.0 &&
         centre.y() + half_height <= image.height - 1.0;
}

// Whole-pixel start: the 3 x 3 mean that differs most from the mean of the whole search area.
// `polarity` is +1 for a light spot and -1 for a dark one.
bool coarse_spot(const GrayImage& image, const Vec2& predicted, const ModeOptions& options,
                 Vec2& centre, double& polarity) {
  const int cx = static_cast<int>(std::lround(predicted.x()));
  const int cy = static_cast<int>(std::lround(predicted.y()));
  const int x0 = std::max(1, cx - options.search_half_width);
  const int x1 = std::min(image.width - 2, cx + options.search_half_width);
  const int y0 = std::max(1, cy - options.search_half_height);
  const int y1 = std::min(image.height - 2, cy + options.search_half_height);
  if (x0 > x1 || y0 > y1) {
    return false;
  }
  const int bx0 = std::max(0, cx - options.search_half_width - options.half_width);
  const int bx1 = std::min(image.width - 1, cx + options.search_half_width + options.half_width);
  const int by0 = std::max(0, cy - options.search_half_height - options.half_height);
  const int by1 = std::min(image.height - 1, cy + options.search_half_height + options.half_height);
  double surround = 0.0;
  for (int y = by0; y <= by1; ++y) {
    for (int x = bx0; x <= bx1; ++x) {
      surround += image.at(x, y);
    }
  }
  surround /= static_cast<double>(bx1 - bx0 + 1) * static_cast<double>(by1 - by0 + 1);
  double best = -1.0;
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      double mean = 0.0;
      for (int j = -1; j <= 1; ++j) {
        for (int i = -1; i <= 1; ++i) {
          mean += image.at(x + i, y + j);
        }
      }
      const double difference = mean / 9.0 - surround;
      if (std::abs(difference) > best) {
        best = std::abs(difference);
        polarity = difference >= 0.0 ? 1.0 : -1.0;
        centre = Vec2(x, y);
      }
    }
  }
  return best > 0.0;
}

double symmetry_score(const GrayImage& image, const Vec2& centre, int half_width, int half_height) {
  double mean = 0.0;
  int count = 0;
  for (int j = -half_height; j <= half_height; ++j) {
    for (int i = -half_width; i <= half_width; ++i) {
      mean += sample(image, centre.x() + i, centre.y() + j);
      ++count;
    }
  }
  mean /= count;
  double cross = 0.0;
  double energy = 0.0;
  for (int j = -half_height; j <= half_height; ++j) {
    for (int i = -half_width; i <= half_width; ++i) {
      const double a = sample(image, centre.x() + i, centre.y() + j) - mean;
      const double b = sample(image, centre.x() - i, centre.y() - j) - mean;
      cross += a * b;
      energy += a * a;
    }
  }
  return energy > 0.0 ? cross / energy : 0.0;
}

}  // namespace

FeatureLocation locate_marker(const GrayImage& image, const Vec2& predicted,
                              const ModeOptions& options) {
  FeatureLocation out;
  out.position = predicted;
  if (options.half_width < 2 || options.half_height < 2 || image.width < 3 || image.height < 3) {
    return out;
  }
  Vec2 centre = predicted;
  double polarity = 1.0;
  if (!coarse_spot(image, predicted, options, centre, polarity)) {
    return out;
  }
  // Centroid of the spot's excess over its surround, weighted linearly (a threshold would bias
  // it at the partly covered edge pixels) inside a soft-edged disc just larger than the spot.
  // The disc is re-centred on the result until it stops moving: at the fixed point it is
  // symmetric about the centroid. Pixels are read whole; nothing is resampled.
  const int hw = options.half_width;
  const int hh = options.half_height;
  std::vector<double> excess(static_cast<std::size_t>(2 * hw + 1) *
                             static_cast<std::size_t>(2 * hh + 1));
  std::vector<double> sorted;
  double contrast = 0.0;
  bool converged = false;
  Vec2 before = centre;  // the centre one step ago
  for (int iteration = 0; iteration < options.max_iterations && !converged; ++iteration) {
    before = centre;
    const int cx = static_cast<int>(std::lround(centre.x()));
    const int cy = static_cast<int>(std::lround(centre.y()));
    if (!inside(image, Vec2(cx, cy), hw, hh)) {
      return out;
    }
    // The surround as a plane through the window's outermost ring, so a lighting slope across
    // the window does not pull the centroid.
    double ring_sum = 0.0;
    double ring_x = 0.0;
    double ring_y = 0.0;
    double ring_xx = 0.0;
    double ring_yy = 0.0;
    int ring_count = 0;
    for (int j = -hh; j <= hh; ++j) {
      for (int i = -hw; i <= hw; ++i) {
        if (std::abs(i) == hw || std::abs(j) == hh) {
          const double v = image.at(cx + i, cy + j);
          ring_sum += v;
          ring_x += v * i;
          ring_y += v * j;
          ring_xx += static_cast<double>(i) * i;
          ring_yy += static_cast<double>(j) * j;
          ++ring_count;
        }
      }
    }
    const double level = ring_sum / ring_count;
    const double slope_x = ring_x / ring_xx;
    const double slope_y = ring_y / ring_yy;
    std::size_t k = 0;
    for (int j = -hh; j <= hh; ++j) {
      for (int i = -hw; i <= hw; ++i) {
        excess[k++] = polarity * (image.at(cx + i, cy + j) - (level + slope_x * i + slope_y * j));
      }
    }
    // Peak as the mean of the five strongest pixels, then the spot's radius from its area.
    sorted = excess;
    std::partial_sort(sorted.begin(), sorted.begin() + 5, sorted.end(), std::greater<>());
    const double peak = (sorted[0] + sorted[1] + sorted[2] + sorted[3] + sorted[4]) / 5.0;
    contrast = peak;
    if (peak <= 0.0) {
      return out;
    }
    double area = 0.0;
    for (const double e : excess) {
      area += e > 0.25 * peak ? e / peak : 0.0;
    }
    const double radius =
        std::min(std::sqrt(area / std::numbers::pi) + 1.5, std::min(hw, hh) - 1.0);
    double weight = 0.0;
    Vec2 moment = Vec2::Zero();
    k = 0;
    for (int j = -hh; j <= hh; ++j) {
      for (int i = -hw; i <= hw; ++i) {
        const Vec2 offset(cx + i - centre.x(), cy + j - centre.y());
        const double w = std::clamp(radius + 0.5 - offset.norm(), 0.0, 1.0) * excess[k++];
        weight += w;
        moment += w * offset;
      }
    }
    if (weight <= 0.0) {
      return out;
    }
    const Vec2 step = moment / weight;
    centre += step;
    out.iterations = iteration + 1;
    converged = step.norm() < options.tolerance_px;
  }
  // The window sits on whole pixels, so a spot centred on a half pixel can flip between two windows
  // and never settle. Two answers that agree to a few hundredths of a pixel are one answer: take
  // the middle.
  if (!converged && (centre - before).norm() < 0.05) {
    centre = 0.5 * (centre + before);
    converged = true;
  }
  const bool in_search = std::abs(centre.x() - predicted.x()) <= options.search_half_width + 1.0 &&
                         std::abs(centre.y() - predicted.y()) <= options.search_half_height + 1.0;
  if (!converged || !in_search || !inside(image, centre, options.half_width, options.half_height)) {
    return out;
  }
  out.position = centre;
  out.score = symmetry_score(image, centre, options.half_width, options.half_height);
  out.found = contrast >= options.min_contrast && out.score >= options.min_score;
  return out;
}

ModeOptions mode_options_for(const Tracker& tracker) {
  ModeOptions options;
  options.half_width = std::max(2, static_cast<int>(std::lround(tracker.pattern.half_width)));
  options.half_height = std::max(2, static_cast<int>(std::lround(tracker.pattern.half_height)));
  options.search_half_width = std::max(1, static_cast<int>(std::lround(tracker.search.half_width)));
  options.search_half_height =
      std::max(1, static_cast<int>(std::lround(tracker.search.half_height)));
  return options;
}

FeatureLocation locate_feature(const Tracker& tracker, const GrayImage& image,
                               const Vec2& predicted) {
  switch (tracker.mode) {
    case TrackerMode::kMarker:
      return locate_marker(image, predicted, mode_options_for(tracker));
    case TrackerMode::kCorner:
      return locate_corner(image, predicted, mode_options_for(tracker));
    case TrackerMode::kPattern:
      break;
  }
  FeatureLocation out;
  out.position = predicted;
  return out;
}

}  // namespace librecam::track
