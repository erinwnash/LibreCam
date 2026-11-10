#pragma once

#include <span>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/track/zncc.hpp"

namespace librecam::track {

/// When the pattern a tracker matches against is replaced by a newer one.
enum class TemplateUpdate {
  kNone,          ///< Always the pattern of the first frame: no drift, least tolerant of change.
  kPeriodic,      ///< Replaced every `update_period` frames: tolerant, drifts a little each time.
  kDriftBounded,  ///< Replaced only while the first frame's pattern confirms the position.
};

struct SequenceOptions {
  ZnccOptions matcher;
  TemplateUpdate update = TemplateUpdate::kDriftBounded;
  int update_period = 10;
  /// Drift-bounded: the latest pattern's match is re-matched against the first frame's pattern
  /// within `confirm_search` pixels. When the two agree to within this bound the first-frame
  /// result is kept (so drift cannot build up) and the pattern is replaced; otherwise the
  /// latest pattern's result is kept and the pattern is held.
  double drift_bound_px = 0.5;
  int confirm_search = 2;
  /// Blur the pattern along the expected motion over the exposure before matching.
  bool motion_blur = false;
  double shutter = 0.5;                  ///< Exposure as a fraction of the frame interval.
  Vec2 initial_velocity = Vec2::Zero();  ///< Pixels per step, used to predict the first match.
  /// Match each result back into the previous frame and report the distance to where it came
  /// from.
  bool forward_backward = true;
};

struct SequenceFrame {
  int frame = 0;
  bool found = false;
  Vec2 position = Vec2::Zero();
  double score = -1.0;
  /// Forward-backward error in pixels; -1 when not computed, infinity when the way back failed.
  double forward_backward_px = -1.0;
  bool template_updated = false;
};

/// The pattern around `centre` as its own image, centred on (half_width, half_height), averaged
/// along `blur` (a full blur extent in pixels, centred). Empty when the window leaves the image.
[[nodiscard]] GrayImage extract_pattern(const GrayImage& image, const Vec2& centre, int half_width,
                                        int half_height, const Vec2& blur = Vec2::Zero());

/// Track from frame `first` (at `start`) to frame `last` inclusive, in either direction; `frames`
/// is indexed by frame number. The result starts with `first` and ends with the last frame
/// reached: tracking stops at the first frame with no match, which is reported as not found.
[[nodiscard]] std::vector<SequenceFrame> track_sequence(std::span<const GrayImage> frames,
                                                        int first, int last, const Vec2& start,
                                                        const SequenceOptions& options = {});

}  // namespace librecam::track
