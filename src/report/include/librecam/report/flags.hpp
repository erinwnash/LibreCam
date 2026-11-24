#pragma once

// The frames of a tracker a problem report looks at closely: where it most likely went wrong. Found from the
// tracker's own samples and scores (and the solve's errors when there is a solve), no pixels needed.

#include <map>
#include <string>
#include <vector>

#include "librecam/tracker.hpp"

namespace librecam::report {

/// Why a frame was flagged, most telling first (the order flags are kept in when there are too many).
enum class FlagReason {
  kOutsideBox,  ///< The step from the last good frame is larger than the search box allows.
  kSpike,       ///< The position sits away from the line through its neighbours: a one-frame jump.
  kHighError,   ///< The solved point lands far from the track on this frame.
  kLost,        ///< The last good frame before the track stops or turns invalid.
  kReacquired,  ///< The first good frame after a gap: the track was picked up again here.
  kRepaired,    ///< A key the user placed between tracked frames: a frame the tracker got wrong and a person fixed.
  kLowScore,    ///< The match score is low.
};

const char* to_string(FlagReason reason);

struct FlagOptions {
  double low_score = 0.8;
  double spike_px = 1.5;           ///< Distance from the neighbours' midpoint that counts as a spike...
  double spike_over_motion = 4.0;  ///< ...and that many times the tracker's median step.
  double high_error_px = 2.0;      ///< Error that counts as high...
  double high_error_over_median = 4.0;  ///< ...and that many times the tracker's median error.
  int max_per_tracker = 12;
};

struct Flag {
  int tracker = 0;
  int frame = 0;
  std::vector<FlagReason> reasons;  ///< Most telling first.
  double score = -1.0;              ///< The tracker's score on the frame, -1 when it has none.
  double error_px = -1.0;           ///< The solve's error on the frame, -1 when there is none.
};

/// True when the tracker holds a position on the frame that tracking (or a person) put there: any state but invalid.
/// Frames switched off by hand still count: switching off is a decision about the solve, not a tracking failure.
[[nodiscard]] bool holds_position(const Tracker& tracker, int frame);

/// The flagged frames of one tracker, the most telling first, at most `max_per_tracker`. `errors` maps frame to the
/// solve's reprojection error in pixels (empty without a solve).
[[nodiscard]] std::vector<Flag> find_flags(const Tracker& tracker, const std::map<int, double>& errors = {},
                                           const FlagOptions& options = {});

}  // namespace librecam::report
