// Editing whole tracker curves: merge several into one, split a stretch off, shift in time, swap two,
// and fill the frames between keys with a smooth curve. Pure functions on trackers: the session wraps
// them in undoable steps.

#pragma once

#include <vector>

#include "librecam/result.hpp"
#include "librecam/tracker.hpp"

namespace librecam {

/// Joins the curves of several trackers into one tracker `id`, set up (name, boxes, mode, channel,
/// group) like the first. On a frame more than one covers, a key beats an engine result, a usable
/// result beats a lost one, and otherwise the earlier tracker in `sources` wins. Only the first frame
/// may stay a start and only the last an end; inner starts and ends become keys. Match quality,
/// uncertainty and switched-off frames come with the samples they belong to. Needs two trackers.
[[nodiscard]] Result<Tracker> merge_trackers(const std::vector<Tracker>& sources, int id);

struct SplitResult {
  Tracker kept;   ///< The source without the stretch (same id).
  Tracker taken;  ///< The stretch as a tracker of its own, starting and ending there.
};

/// Moves the samples of `source` inside `range` into a new tracker `new_id` with the same settings.
/// Refused when the range holds none of its samples or all of them.
[[nodiscard]] Result<SplitResult> split_tracker(const Tracker& source, FrameRange range, int new_id);

/// The same tracker `delta` frames later (earlier when negative): samples, scores, uncertainties
/// and switched-off ranges all move.
[[nodiscard]] Tracker shift_tracker(const Tracker& source, int delta);

/// Exchanges the curves (samples, scores, uncertainties, switched-off ranges) of two trackers; each
/// keeps its id, name and settings.
void swap_curves(Tracker& a, Tracker& b);

/// Replaces every frame inside `range` that lies between two keys (start, key or end) and is not a
/// key itself with a smooth curve through the keys (cubic, with slopes from the neighbouring keys),
/// marked filled in. Frames before the first key or after the last are left alone. Returns how many
/// frames were filled.
int fill_between_keys(Tracker& tracker, FrameRange range);

}  // namespace librecam
