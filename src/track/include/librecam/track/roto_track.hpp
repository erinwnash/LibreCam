#pragma once

// Tracks a roto mask to the object under it. Corners inside the mask are followed from frame to frame (ZNCC
// search, sub-pixel refinement); each step fits one motion to them robustly (RANSAC, then a least-squares fit to
// the inliers) and carries every control point and handle of the mask by it. Features that slip are dropped and
// new ones are found inside the moved mask as needed. Each tracked frame keys every point of the shape, so the
// user can then correct any point on any frame by hand.

#include <atomic>
#include <functional>
#include <string>

#include "librecam/result.hpp"
#include "librecam/roto.hpp"
#include "librecam/track/zncc.hpp"

namespace librecam::track {

/// The grey frame for a frame number; null when there is none (the run stops there).
using FrameFetch = std::function<const GrayImage*(int frame)>;

enum class RotoMotion {
  kTranslation,  ///< The shape only slides.
  kAffine,       ///< Slides, turns, scales and shears.
  kPerspective,  ///< A plane seen in perspective (falls back to affine on a step with few features).
};

struct RotoTrackOptions {
  RotoMotion motion = RotoMotion::kPerspective;
  int max_features = 80;      ///< Corners followed at once.
  int pattern_half = 7;       ///< Pattern half size, pixels.
  int search_half = 24;       ///< How far a corner may move between frames beyond the predicted motion.
  double min_score = 0.75;    ///< A match below this ZNCC is not used.
  double inlier_px = 1.5;     ///< A corner further than this from the fitted motion is an outlier.
  int min_inliers = 6;        ///< A step with fewer agreeing corners stops the run.
  int ransac_iterations = 300;
  unsigned seed = 0;          ///< Makes the robust fit repeatable.
};

struct RotoTrackRun {
  int frames_tracked = 0;   ///< Frames keyed (not counting the start).
  int last_frame = 0;       ///< The last frame the shape was placed on (the start when none were tracked).
  std::string stop_reason;  ///< Why it stopped before `to`; empty when it got there.
};

/// Tracks `shape` from frame `from` (where it is as keyed or interpolated now) towards `to`, either direction, keying
/// every point on `from` and on each frame reached. Stops early, with the reason, when the frames run out, the
/// object is lost or `cancel` is set. An error (and nothing keyed) when the shape has fewer than three points, the
/// first frame cannot be read, or there is too little texture inside the shape to follow.
[[nodiscard]] Result<RotoTrackRun> track_roto_shape(RotoShape& shape, int from, int to, const FrameFetch& frames,
                                                   const RotoTrackOptions& options = {},
                                                   const std::atomic<bool>* cancel = nullptr,
                                                   const std::function<void(int frame)>& progress = {});

}  // namespace librecam::track
