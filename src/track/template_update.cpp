#include "librecam/track/template_update.hpp"

#include <algorithm>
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

static std::vector<SequenceFrame> track_core(std::span<const GrayImage> frames, int first, int last,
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
                              .template_updated = false,
                              .warp_refined = false,
                              .warp = PatternWarp{.linear = Eigen::Matrix2d::Identity(),
                                                  .translation = start,
                                                  .perspective = Vec2::Zero()}});

  ZnccOptions confirm_options = options.matcher;
  confirm_options.search_half_width = options.confirm_search;
  confirm_options.search_half_height = options.confirm_search;

  KltOptions klt_options;
  klt_options.half_width = hw;
  klt_options.half_height = hh;
  klt_options.model = options.warp;
  klt_options.max_iterations = options.warp_max_iterations;
  klt_options.robust = options.robust;
  PatternWarp warp = out.front().warp;

  PatternSource latest = original;
  Vec2 previous = start;
  Vec2 velocity = options.initial_velocity;
  const int step = last >= first ? 1 : -1;
  int since_update = 0;
  for (int f = first + step; f != last + step; f += step) {
    if (options.cancel != nullptr && options.cancel->load()) {
      break;
    }
    if (options.before_frame) {
      options.before_frame(f);
    }
    SequenceFrame result;
    result.frame = f;
    const bool blurred = options.motion_blur || (options.blur_aware && velocity.norm() > options.blur_above_px);
    const Vec2 blur = blurred ? Vec2(velocity * options.shutter) : Vec2(0.0, 0.0);
    const GrayImage pattern = pattern_of(latest, blur);
    // Where the box is: on the last position, or, following extreme motion, on the prediction.
    const bool extreme = options.follow_motion && (std::abs(velocity.x()) > 0.5 * options.matcher.search_half_width ||
                                                   std::abs(velocity.y()) > 0.5 * options.matcher.search_half_height);
    const Vec2 box_centre = (extreme ? Vec2(previous + velocity) : previous) + options.search_offset;
    const auto inside_box = [&](const Vec2& p) {
      return std::abs(p.x() - box_centre.x()) <= options.matcher.search_half_width &&
             std::abs(p.y() - box_centre.y()) <= options.matcher.search_half_height;
    };
    const ZnccMatch match = pattern.width == 0 ? ZnccMatch{}
                                               : match_zncc(pattern, pattern_centre, frame_at(f), box_centre, options.matcher);
    result.score = match.score;
    if (!match.found) {
      out.push_back(result);
      if (options.on_frame) {
        options.on_frame(result);
      }
      break;
    }
    result.found = true;
    result.position = match.position;
    ++since_update;

    // Warp refinement against the pattern the track is anchored to: the first frame's, or for
    // periodic updates the latest one's. The plain match is biased once the surface has scaled
    // or sheared, so the refined position is taken whenever it explains the frame at least as
    // well and has not wandered off the feature.
    // The warp is measured against the latest pattern when the pattern is replaced on a schedule or
    // where the match weakens, and against the first frame's otherwise.
    const bool periodic =
        options.update == TemplateUpdate::kPeriodic || options.update == TemplateUpdate::kOnWeakMatch;
    if (options.warp != WarpModel::kTranslation && blur.norm() <= 1.0) {
      const PatternSource& anchor = periodic ? latest : original;
      PatternWarp initial = warp;
      initial.translation = match.position;
      const KltResult refined =
          track_klt(frame_at(anchor.frame), anchor.position, frame_at(f), initial, klt_options);
      if (refined.converged && refined.score >= options.matcher.min_score &&
          refined.score >= match.score - 1e-3 &&
          (refined.warp.translation - match.position).norm() <= 0.5 * std::min(hw, hh)) {
        warp = refined.warp;
        result.position = refined.warp.translation;
        result.score = refined.score;
        result.warp_refined = true;
        result.sigma_px = refined.position_sigma_px;
      }
    }
    // The search box is drawn on the point and a track must never leave it (refinement can add a little to the
    // match): a result outside it is a lost feature, not a move.
    if (!inside_box(result.position)) {
      result.found = false;
      out.push_back(result);
      if (options.on_frame) {
        options.on_frame(result);
      }
      break;
    }
    if (!match.refined && !result.warp_refined) {
      // Only a whole-pixel position (typically the pattern has reached the frame edge): that is
      // not a measurement worth keeping.
      result.found = false;
      out.push_back(result);
      if (options.on_frame) {
        options.on_frame(result);
      }
      break;
    }
    warp.translation = result.position;
    result.warp = warp;

    switch (options.update) {
      case TemplateUpdate::kNone:
        break;
      case TemplateUpdate::kPeriodic:
        if (options.update_period > 0 && since_update >= options.update_period) {
          result.template_updated = true;
        }
        break;
      case TemplateUpdate::kOnWeakMatch:
        if (result.score < options.regrab_below) {
          result.template_updated = true;
        }
        break;
      case TemplateUpdate::kDriftBounded: {
        if (result.warp_refined) {
          result.template_updated = true;  // Confirmed by the first frame's pattern already.
          break;
        }
        const GrayImage first_pattern = pattern_of(original, blur);
        if (first_pattern.width == 0) {
          break;
        }
        const ZnccMatch confirm =
            match_zncc(first_pattern, pattern_centre, frame_at(f), match.position, confirm_options);
        if (confirm.found && (confirm.position - match.position).norm() <= options.drift_bound_px &&
            inside_box(confirm.position)) {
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
      if (periodic) {
        // The warp is measured from the new pattern from here on.
        warp.linear = Eigen::Matrix2d::Identity();
        warp.perspective = Vec2::Zero();
      }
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

    if (!(result.sigma_px > 0.0)) {
      // No curvature to read it from (a plain correlation match): an estimate, from how well the
      // pattern matched. A clean match is good to about a tenth of a pixel, a poor one far worse.
      result.sigma_px = 0.12 + 2.5 * std::max(0.0, 1.0 - result.score);
    }
    velocity = result.position - previous;
    previous = result.position;
    out.push_back(result);
    if (options.on_frame) {
      options.on_frame(result);
    }
  }
  return out;
}

std::vector<SequenceFrame> track_sequence(std::span<const GrayImage> frames, int first, int last,
                                          const Vec2& start, const SequenceOptions& options) {
  const Vec2 offset = options.pattern_offset;
  if (offset.x() == 0.0 && offset.y() == 0.0) {
    return track_core(frames, first, last, start, options);
  }
  // The pattern sits `offset` from the point: follow the pattern's own centre, and report the
  // point as that centre minus the offset.
  const auto to_point = [&](SequenceFrame f) {
    f.position -= offset;
    f.warp.translation -= offset;
    return f;
  };
  SequenceOptions inner = options;
  inner.pattern_offset = Vec2::Zero();
  if (options.on_frame) {
    inner.on_frame = [&](const SequenceFrame& f) { options.on_frame(to_point(f)); };
  }
  std::vector<SequenceFrame> out = track_core(frames, first, last, start + offset, inner);
  for (SequenceFrame& f : out) {
    f = to_point(f);
  }
  return out;
}

}  // namespace librecam::track
