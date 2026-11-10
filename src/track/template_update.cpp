#include "librecam/track/template_update.hpp"

#include <cmath>
#include <cstddef>
#include <limits>

namespace librecam::track {

namespace {

// Where a pattern comes from; re-extracted when the blur changes.
struct PatternSource {
  int frame = 0;
  Vec2 position = Vec2::Zero();
};

}  // namespace

GrayImage extract_pattern(const GrayImage& image, const Vec2& centre, int half_width,
                          int half_height, const Vec2& blur) {
  const double reach_x = half_width + 0.5 * std::abs(blur.x());
  const double reach_y = half_height + 0.5 * std::abs(blur.y());
  if (half_width < 1 || half_height < 1 || centre.x() - reach_x < 0.0 ||
      centre.y() - reach_y < 0.0 || centre.x() + reach_x > image.width - 1.0 ||
      centre.y() + reach_y > image.height - 1.0) {
    return {};
  }
  // Two taps per pixel of blur, at least one.
  const int taps = blur.norm() < 0.25 ? 1 : 2 * static_cast<int>(std::ceil(blur.norm())) + 1;
  GrayImage out(2 * half_width + 1, 2 * half_height + 1);
  for (int dy = -half_height; dy <= half_height; ++dy) {
    for (int dx = -half_width; dx <= half_width; ++dx) {
      double sum = 0.0;
      for (int k = 0; k < taps; ++k) {
        const double t = taps == 1 ? 0.0 : static_cast<double>(k) / (taps - 1) - 0.5;
        sum += sample(image, centre.x() + dx + t * blur.x(), centre.y() + dy + t * blur.y());
      }
      out.at(dx + half_width, dy + half_height) = static_cast<float>(sum / taps);
    }
  }
  return out;
}

std::vector<SequenceFrame> track_sequence(std::span<const GrayImage> frames, int first, int last,
                                          const Vec2& start, const SequenceOptions& options) {
  std::vector<SequenceFrame> out;
  const int count = static_cast<int>(frames.size());
  if (first < 0 || first >= count || last < 0 || last >= count) {
    return out;
  }
  const int hw = options.matcher.pattern_half_width;
  const int hh = options.matcher.pattern_half_height;
  const Vec2 pattern_centre(hw, hh);
  const auto frame_at = [&](int f) -> const GrayImage& {
    return frames[static_cast<std::size_t>(f)];
  };
  const auto pattern_of = [&](const PatternSource& source, const Vec2& blur) {
    return extract_pattern(frame_at(source.frame), source.position, hw, hh, blur);
  };

  const PatternSource original{.frame = first, .position = start};
  if (pattern_of(original, Vec2::Zero()).width == 0) {
    return out;
  }
  out.push_back(SequenceFrame{.frame = first,
                              .found = true,
                              .position = start,
                              .score = 1.0,
                              .forward_backward_px = 0.0,
                              .template_updated = false});

  ZnccOptions confirm_options = options.matcher;
  confirm_options.search_half_width = options.confirm_search;
  confirm_options.search_half_height = options.confirm_search;

  PatternSource latest = original;
  Vec2 previous = start;
  Vec2 velocity = options.initial_velocity;
  const int step = last >= first ? 1 : -1;
  int since_update = 0;
  for (int f = first + step; f != last + step; f += step) {
    SequenceFrame result;
    result.frame = f;
    const Vec2 blur = options.motion_blur ? Vec2(velocity * options.shutter) : Vec2(0.0, 0.0);
    const GrayImage pattern = pattern_of(latest, blur);
    const ZnccMatch match = pattern.width == 0 ? ZnccMatch{}
                                               : match_zncc(pattern, pattern_centre, frame_at(f),
                                                            previous + velocity, options.matcher);
    result.score = match.score;
    if (!match.found) {
      out.push_back(result);
      break;
    }
    result.found = true;
    result.position = match.position;
    ++since_update;

    switch (options.update) {
      case TemplateUpdate::kNone:
        break;
      case TemplateUpdate::kPeriodic:
        if (options.update_period > 0 && since_update >= options.update_period) {
          result.template_updated = true;
        }
        break;
      case TemplateUpdate::kDriftBounded: {
        const GrayImage first_pattern = pattern_of(original, blur);
        if (first_pattern.width == 0) {
          break;
        }
        const ZnccMatch confirm =
            match_zncc(first_pattern, pattern_centre, frame_at(f), match.position, confirm_options);
        if (confirm.found && (confirm.position - match.position).norm() <= options.drift_bound_px) {
          result.position = confirm.position;
          result.score = confirm.score;
          result.template_updated = true;
        }
        break;
      }
    }
    if (result.template_updated) {
      latest = PatternSource{.frame = f, .position = result.position};
      since_update = 0;
    }

    if (options.forward_backward) {
      const GrayImage here = extract_pattern(frame_at(f), result.position, hw, hh);
      const ZnccMatch back = here.width == 0
                                 ? ZnccMatch{}
                                 : match_zncc(here, pattern_centre, frame_at(f - step),
                                              result.position - velocity, options.matcher);
      result.forward_backward_px =
          back.found ? (back.position - previous).norm() : std::numeric_limits<double>::infinity();
    }

    velocity = result.position - previous;
    previous = result.position;
    out.push_back(result);
  }
  return out;
}

}  // namespace librecam::track
