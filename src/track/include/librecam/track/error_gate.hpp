#pragma once

#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <vector>

#include "librecam/bad_tracks.hpp"
#include "librecam/geometry.hpp"
#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/track/quality.hpp"

namespace librecam::track {

/// How strict the flagging of a frame off a track is when judging its solved residuals.
/// The band may be one value for every tracker or one entered under the id of the specific tracker.
struct GateThresholds {
  /// Global band in px: an observed frame is flagged when its absolute residual exceeds this.
  double threshold_px = 3.0;
  /// Per tracker bands that replace the global value for the named id.
  std::map<int, double> per_tracker{};
};

/// Consecutive frames of one tracker whose errors exceed the relevant threshold.
struct GateProposal {
  int track_id = 0;                  ///< The tracker these ranges belong to.
  std::vector<FrameRange> ranges{};  ///< Proposed gates; they disable nothing until applied.
};

/// One part of a proposal turned into a gate by an application run.
struct AppliedGate {
  int track_id = 0;
  FrameRange range{};
};

/// State of trackers before a proposal batch so the exact original can be restored on undo.
struct GateChangeSet {
  std::vector<Tracker> original_trackers;  ///< Copies of every touched tracker pre application.
  std::vector<AppliedGate> applied{};      ///< Ranges that became disabled by this call.
  [[nodiscard]] bool empty() const {
    return applied.empty();
  }
};

/// Flag ranges of `solved` (after solving) whose reproj residual is over `thresholds`: the global
/// band or one keyed by the id of the owning tracker. Pure observation - trackers untouched while
/// the proposals carry no state on their own.
[[nodiscard]] std::vector<GateProposal> propose_gates(const Project& solved,
                                                      const GateThresholds& thresholds = {});

/// Turn every proposal into a gate on its named tracker with Tracker::disable: samples survive
/// gated frames and neighbouring frames still count. Returns what was disabled so it can be put
/// back with undo_proposals.
[[nodiscard]] Result<GateChangeSet> apply_proposals(std::vector<Tracker>& trackers,
                                                    const std::vector<GateProposal>& proposals);

/// Restore the trackers to the state held by a matching apply_proposals result verbatim.
[[nodiscard]] Status undo_proposals(std::vector<Tracker>& trackers, const GateChangeSet& changes);

/// Inclusive runs of the distinct integer frames.
std::vector<FrameRange> framesToRanges(const std::set<int>& frames);

}  // namespace librecam::track

namespace librecam {

/// What the explicit operator gets when dropping whole bad tracks at once: removal changes plus
/// the verdicts those removals were made from (05M pattern carried into this gate step).
struct ClearBadTracksOutput {
  SolveProblem problem{};              ///< Shot without the dropped tracks.
  TrackChangeSet changes;              ///< Undo with restore_tracks on this matched problem.
  std::vector<TrackVerdict> judged{};  ///< Verdicts the whole removal was chosen from.
};

/// Remove the tracks the passed judgements mark as bad: an explicit act of the person working
/// the shot. Any caller pretending to be a pipeline step passes userAction false on purpose; this
/// rejects it so pipelines, CLI and autotrack never prune tracks without asking the user.
[[nodiscard]] Result<ClearBadTracksOutput> clear_bad_tracks(
    const SolveProblem& problem, const std::vector<TrackVerdict>& verdicts,
    const bool userAction = true);

}  // namespace librecam
