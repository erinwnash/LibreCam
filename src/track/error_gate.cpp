#include "librecam/track/error_gate.hpp"

#include <algorithm>
#include <iterator>
#include <set>
#include <utility>
#include <vector>

#include "librecam/bad_tracks.hpp"

namespace librecam::track {

namespace {

std::vector<FrameRange> mergeRanges(std::vector<FrameRange> input) {
  if (input.empty()) {
    return {};
  }
  std::sort(input.begin(), input.end(),
            [](const FrameRange& a, const FrameRange& b) { return a.first < b.first; });
  std::vector<FrameRange> merged;
  for (const FrameRange& range : input) {
    if (!merged.empty() && range.first <= merged.back().last + 1) {
      merged.back().last = std::max(merged.back().last, range.last);
    } else {
      merged.push_back(range);
    }
  }
  return merged;
}

std::vector<FrameRange> unionOf(const std::vector<FrameRange>& a,
                                const std::vector<FrameRange>& b) {
  std::vector<FrameRange> combined = a;
  combined.insert(combined.end(), b.begin(), b.end());
  return mergeRanges(std::move(combined));
}

// Surviving pieces of [L,R] after all excluded intervals have been cut out.
std::vector<FrameRange> subtract(const FrameRange& base, const std::vector<FrameRange>& excluded) {
  std::vector<FrameRange> pieces;
  int cursor = base.first;
  for (const FrameRange& exclusion : excluded) {
    if (exclusion.last < cursor || cursor > base.last) {
      continue;
    }
    const int windowEnd = std::min(base.last, exclusion.last);
    const int cutFrom = std::max(cursor, exclusion.first);
    if (cutFrom <= windowEnd) {
      if (cursor < cutFrom) {
        pieces.push_back(FrameRange{.first = cursor, .last = cutFrom - 1});
      }
      cursor = windowEnd + 1;
      if (cursor > base.last) {
        break;
      }
    }
  }
  if (cursor <= base.last) {
    pieces.push_back(FrameRange{.first = cursor, .last = base.last});
  }
  return pieces;
}

Tracker* trackerWith(std::vector<Tracker>& trackers, int trackId) {
  for (Tracker& tracker : trackers) {
    if (tracker.id == trackId) {
      return &tracker;
    }
  }
  return nullptr;
}

const Tracker* trackerWith(const std::vector<Tracker>& trackers, int trackId) {
  for (const Tracker& tracker : trackers) {
    if (tracker.id == trackId) {
      return &tracker;
    }
  }
  return nullptr;
}

}  // namespace

std::vector<FrameRange> framesToRanges(const std::set<int>& frames) {
  std::vector<FrameRange> ranges;
  bool open = false;
  int firstFrame = 0;
  int previousFrame = 0;
  for (const int frame : frames) {
    if (!open) {
      firstFrame = frame;
      previousFrame = frame;
      open = true;
    } else if (frame != previousFrame + 1) {
      ranges.push_back(FrameRange{.first = firstFrame, .last = previousFrame});
      firstFrame = frame;
      previousFrame = frame;
    } else {
      previousFrame = frame;
    }
  }
  if (open) {
    ranges.push_back(FrameRange{.first = firstFrame, .last = previousFrame});
  }
  return ranges;
}

std::vector<GateProposal> propose_gates(const Project& solved, const GateThresholds& thresholds) {
  std::vector<GateProposal> proposals;
  const std::vector<Tracker>& trackers = solved.trackers;
  proposals.reserve(trackers.size());

  for (const Tracker& tracker : trackers) {
    const std::map<int, double> residuals = solved_residuals(solved, tracker.id);
    const auto bandIt = thresholds.per_tracker.find(tracker.id);
    const double band =
        bandIt != thresholds.per_tracker.end() ? bandIt->second : thresholds.threshold_px;

    std::set<int> flaggedFrames;
    for (const auto& entry : residuals) {
      const std::optional<TrackerSample> sample = tracker.sample(entry.first);
      if (!sample.has_value() || sample->state == TrackerState::kInvalid) {
        continue;
      }
      if (std::abs(entry.second) > band) {
        flaggedFrames.insert(entry.first);
      }
    }

    const std::vector<FrameRange> ranges = framesToRanges(flaggedFrames);
    if (!ranges.empty()) {
      proposals.push_back(GateProposal{.track_id = tracker.id, .ranges = ranges});
    }
  }
  return proposals;
}

Result<GateChangeSet> apply_proposals(std::vector<Tracker>& trackers,
                                      const std::vector<GateProposal>& proposals) {
  GateChangeSet change;
  change.original_trackers = trackers;

  for (const GateProposal& proposal : proposals) {
    Tracker* tracker = trackerWith(trackers, proposal.track_id);
    if (tracker == nullptr) {
      return Error{"no tracker with id " + std::to_string(proposal.track_id)};
    }

    const std::vector<FrameRange> forceOff =
        unionOf({tracker->disabled()}, {tracker->forced_disabled()});
    const std::vector<FrameRange> exclusions =
        mergeRanges(unionOf(forceOff, {tracker->forced_enabled()}));

    for (const FrameRange& candidate : proposal.ranges) {
      for (const FrameRange& net : subtract(candidate, exclusions)) {
        tracker->disable(net);
        change.applied.push_back(AppliedGate{.track_id = proposal.track_id, .range = net});
      }
    }
  }
  return Result<GateChangeSet>{std::move(change)};
}

Status undo_proposals(std::vector<Tracker>& trackers, const GateChangeSet& changes) {
  if (changes.original_trackers.size() != trackers.size()) {
    return Error{"undo needs a change set produced by applying to this batch of trackers"};
  }
  trackers = std::move(changes.original_trackers);
  return ok_status();
}

}  // namespace librecam::track

namespace librecam {

Result<ClearBadTracksOutput> clear_bad_tracks(const SolveProblem& problem,
                                              const std::vector<TrackVerdict>& verdicts,
                                              const bool userAction) {
  if (!userAction) {
    return Error{"clear_bad_tracks is only ever an explicit action of a person"};
  }

  std::set<int> doomedIds{};
  std::vector<int> doomed{};
  std::vector<TrackVerdict> judged{};
  for (const TrackVerdict& verdict : verdicts) {
    if (verdict.bad && doomedIds.insert(verdict.track_id).second) {
      doomed.push_back(verdict.track_id);
      judged.push_back(verdict);
    }
  }
  if (doomed.empty()) {
    return Error{"there is nothing bad to clear: no judgement marks a track as bad"};
  }

  auto pair = remove_tracks(problem, doomed);
  ClearBadTracksOutput out;
  out.problem = std::move(pair.first);
  out.changes = std::move(pair.second);
  out.judged = std::move(judged);
  return out;
}

}  // namespace librecam
