#pragma once

#include <map>
#include <optional>
#include <span>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/tracker.hpp"

namespace librecam::track {

/// What is known about a track on one frame. Anything not measured is left empty and does not
/// count against the frame.
struct FrameMeasure {
  int frame = 0;
  Vec2 position = Vec2::Zero();
  std::optional<double> correlation;          ///< Matcher score, [-1, 1].
  std::optional<double> forward_backward_px;  ///< Forward-backward error.
  /// Reprojection error of the track's solved 3-D point: small only while the 2-D track moves
  /// the way a fixed point seen with the solved parallax would.
  std::optional<double> residual_px;
};

struct QualityOptions {
  double correlation_floor = 0.5;          ///< Correlation at or below this scores 0.
  double forward_backward_scale_px = 1.0;  ///< Error at which that term is one half.
  double residual_scale_px = 1.0;          ///< Residual at which that term is one half.
  /// Motion: how far a position may sit from the midpoint of its two neighbours, in robust
  /// standard deviations of that distance along the track, before the term drops to one half.
  double jump_sigmas = 6.0;
  double min_jump_px = 0.5;  ///< The allowance is never smaller than this.
  double flag_below = 0.5;   ///< Frames scoring under this are flagged.
};

/// Each term is in [0, 1], 1 when unmeasured; `score` is their product.
struct FrameQuality {
  int frame = 0;
  double correlation = 1.0;
  double forward_backward = 1.0;
  double residual = 1.0;
  double motion = 1.0;
  double score = 1.0;
  bool flagged = false;
};

/// Score every frame of one track. `measures` must be in ascending frame order. The motion term
/// needs both neighbouring frames, so a jump between frames k - 1 and k marks both.
[[nodiscard]] std::vector<FrameQuality> score_track(std::span<const FrameMeasure> measures,
                                                    const QualityOptions& options = {});

/// Reprojection error, per observed frame, of track `track_id` against the project's solved
/// camera, poses and point. Empty when the track has no solved point.
[[nodiscard]] std::map<int, double> solved_residuals(const Project& project, int track_id);

/// Keep the scores with the tracker (replacing any it holds) so they are saved with the project.
void store_quality(Tracker& tracker, std::span<const FrameQuality> quality);

}  // namespace librecam::track
