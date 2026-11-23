#pragma once

#include <atomic>
#include <functional>
#include <span>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/track/klt.hpp"
#include "librecam/track/zncc.hpp"

namespace librecam::track {

/// When the pattern a tracker matches against is replaced by a newer one.
enum class TemplateUpdate {
  kNone,          ///< Always the pattern of the first frame: no drift, least tolerant of change.
  kPeriodic,      ///< Replaced every `update_period` frames: tolerant, drifts a little each time.
  kDriftBounded,  ///< Replaced only while the first frame's pattern confirms the position.
  kOnWeakMatch,   ///< Replaced where the match weakens (below `regrab_below`): a new pattern at the point
                  ///< the error starts to grow, and otherwise the same pattern is kept.
};

struct SequenceFrame;

struct SequenceOptions {
  ZnccOptions matcher;
  TemplateUpdate update = TemplateUpdate::kDriftBounded;
  int update_period = 10;
  /// kOnWeakMatch: a frame matched with a score under this (still above the stopping limit) takes a
  /// new pattern from the position found there.
  double regrab_below = 0.9;
  /// Drift-bounded: the latest pattern's match is re-matched against the first frame's pattern
  /// within `confirm_search` pixels. When the two agree to within this bound the first-frame
  /// result is kept (so drift cannot build up) and the pattern is replaced; otherwise the
  /// latest pattern's result is kept and the pattern is held.
  double drift_bound_px = 0.5;
  int confirm_search = 2;
  /// Shape change the tracker follows. A translation-only match of a pattern that has scaled or
  /// rolled is biased (most of a pixel at 10 % scale), so each match is refined by KLT with this
  /// warp, carried from frame to frame, against the pattern the track is anchored to: the first
  /// frame's for kNone and kDriftBounded, the latest one's for kPeriodic. The refined position
  /// is taken when it converges, scores at least `matcher.min_score` and no worse than the
  /// match, and lies within half a pattern half-size of it; for kDriftBounded it then stands in
  /// for the confirmation above. kTranslation turns the refinement off. Skipped on frames
  /// matched with more than a pixel of motion blur. A frame with neither a sub-pixel match nor
  /// a refinement (the pattern has reached the frame edge) ends the track as not found.
  WarpModel warp = WarpModel::kAffine;
  int warp_max_iterations = 50;
  /// Blur the pattern along the expected motion over the exposure before matching.
  bool motion_blur = false;
  double shutter = 0.5;                  ///< Exposure as a fraction of the frame interval.
  Vec2 initial_velocity = Vec2::Zero();  ///< Pixels per step, used to predict the first match.
  /// The pattern is taken and matched this far from the tracked point (the point is what is
  /// reported). Lets a track follow a feature that is not the point itself, e.g. an edge beside it.
  Vec2 pattern_offset = Vec2::Zero();
  /// The search box is centred this far from the point.
  Vec2 search_offset = Vec2::Zero();
  /// The search box is drawn on the point's last position and, by default, a track never leaves it: a feature that
  /// is not inside it is lost, not followed. With `follow_motion` (the auto-tracker's own features) a track may go
  /// further, but only with extreme motion: when the predicted move (the last move) is more than half the box, the
  /// box is centred on the prediction instead and the match must sit inside it.
  bool follow_motion = false;
  /// Match each result back into the previous frame and report the distance to where it came
  /// from.
  bool forward_backward = true;
  /// Robust (Huber) refinement: see KltOptions::robust.
  bool robust = false;
  /// Blur the pattern along the motion on frames where it moves more than `blur_above_px` per
  /// frame, and not on the slow ones (`motion_blur` forces it on every frame).
  bool blur_aware = false;
  double blur_above_px = 1.5;
  /// Called with each frame the moment it has been matched (found or not), so a person can watch
  /// the track grow. Called on the tracking thread.
  std::function<void(const SequenceFrame&)> on_frame;
  /// Polled once per frame; true ends the sequence at the frames reached so far.
  const std::atomic<bool>* cancel = nullptr;
  /// Called on the tracking thread just before a frame is first matched against, so the frame can be
  /// read then (and the track watched as it reads) rather than all of them up front. The frame must
  /// be in `frames` when it returns, or the track stops there.
  std::function<void(int frame)> before_frame;
};

struct SequenceFrame {
  int frame = 0;
  bool found = false;
  Vec2 position = Vec2::Zero();
  double score = -1.0;
  /// Forward-backward error in pixels; -1 when not computed, infinity when the way back failed.
  double forward_backward_px = -1.0;
  bool template_updated = false;
  bool warp_refined = false;  ///< Position comes from the warp refinement.
  /// One-sigma uncertainty of the position in pixels; from the refinement's curvature when there
  /// was one, else an estimate from the match score. -1 when the frame was not found.
  double sigma_px = -1.0;
  /// Warp of the anchor pattern onto this frame, when refined (else the last one known).
  PatternWarp warp;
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
