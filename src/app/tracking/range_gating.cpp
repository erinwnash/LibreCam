#include "tracking/range_gating.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace librecam {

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

std::vector<FrameRange> subtractRanges(const FrameRange& base,
                                       const std::vector<FrameRange>& excluded) {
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

LibreCam::DrawCommand makeLine(LibreCam::Point2 a, LibreCam::Point2 b, std::string colour) {
  LibreCam::DrawCommand cmd;
  cmd.kind = LibreCam::DrawKind::kLine;
  cmd.a = a;
  cmd.b = b;
  cmd.colour = std::move(colour);
  return cmd;
}

LibreCam::DrawCommand makeRect(LibreCam::Point2 a, LibreCam::Point2 b, std::string colour) {
  LibreCam::DrawCommand cmd;
  cmd.kind = LibreCam::DrawKind::kRect;
  cmd.a = a;
  cmd.b = b;
  cmd.colour = std::move(colour);
  return cmd;
}

LibreCam::DrawCommand makeLabel(LibreCam::Point2 pos, std::string text, std::string colour) {
  LibreCam::DrawCommand cmd;
  cmd.kind = LibreCam::DrawKind::kLabel;
  cmd.a = pos;
  cmd.text = std::move(text);
  cmd.colour = std::move(colour);
  return cmd;
}

double ptDistance(const LibreCam::Point2& a, const LibreCam::Point2& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace

const char* to_string(ProposalState state) noexcept {
  switch (state) {
    case ProposalState::kSuggested:
      return "suggested";
    case ProposalState::kAccepted:
      return "accepted";
    case ProposalState::kEdited:
      return "edited";
    case ProposalState::kIgnored:
      return "ignored";
  }
  return "unknown";
}

const char* to_string(OverrideKind kind) noexcept {
  switch (kind) {
    case OverrideKind::kForcedEnable:
      return "force_enable";
    case OverrideKind::kForcedDisable:
      return "force_disable";
  }
  return "unknown";
}

const ErrorPoint* ErrorCurve::point_at_frame(int frame) const noexcept {
  for (const auto& pt : points) {
    if (pt.frame == frame) {
      return &pt;
    }
  }
  return nullptr;
}

double ErrorCurve::error_at_frame(int frame) const noexcept {
  const auto* pt = point_at_frame(frame);
  return pt ? pt->error_px : 0.0;
}

bool ErrorCurve::is_frame_flagged(int frame) const noexcept {
  const auto* pt = point_at_frame(frame);
  return pt ? pt->flagged : false;
}

ErrorCurve compute_error_curve(const Project& project, int track_id, double threshold_px) {
  ErrorCurve curve;
  curve.track_id = track_id;
  curve.threshold_px = threshold_px;

  const std::map<int, double> residuals = track::solved_residuals(project, track_id);
  if (!residuals.empty()) {
    curve.points.reserve(residuals.size());
    double sum_sq = 0.0;
    double max_err = 0.0;

    for (const auto& [frame, res_val] : residuals) {
      const double abs_err = std::abs(res_val);
      const bool flagged = abs_err > threshold_px;
      curve.points.push_back(ErrorPoint{.frame = frame, .error_px = abs_err, .flagged = flagged});
      sum_sq += abs_err * abs_err;
      if (abs_err > max_err) {
        max_err = abs_err;
      }
    }
    curve.max_error_px = max_err;
    curve.rms_error_px = std::sqrt(sum_sq / static_cast<double>(residuals.size()));
    return curve;
  }

  // Fallback if no 3D solved residuals exist yet: inspect tracker samples and quality scores
  const auto tracker_it = std::find_if(project.trackers.begin(), project.trackers.end(),
                                       [track_id](const Tracker& t) { return t.id == track_id; });
  if (tracker_it != project.trackers.end()) {
    const Tracker& tracker = *tracker_it;
    if (!tracker.quality.empty()) {
      curve.points.reserve(tracker.quality.size());
      double sum_sq = 0.0;
      double max_err = 0.0;
      for (const auto& [frame, score] : tracker.quality) {
        // Map [0.0, 1.0] quality score to error: 1.0 score -> 0.0 px, 0.0 score -> 5.0 px
        const double err = std::max(0.0, (1.0 - score) * 5.0);
        const bool flagged = err > threshold_px;
        curve.points.push_back(ErrorPoint{.frame = frame, .error_px = err, .flagged = flagged});
        sum_sq += err * err;
        if (err > max_err) {
          max_err = err;
        }
      }
      curve.max_error_px = max_err;
      curve.rms_error_px = std::sqrt(sum_sq / static_cast<double>(tracker.quality.size()));
    } else {
      // Use raw samples
      for (const auto& [frame, sample] : tracker.samples()) {
        const double err = sample.state == TrackerState::kInvalid ? (threshold_px + 1.0) : 0.0;
        curve.points.push_back(
            ErrorPoint{.frame = frame, .error_px = err, .flagged = err > threshold_px});
      }
    }
  }

  return curve;
}

std::vector<ErrorCurve> compute_all_error_curves(const Project& project, double threshold_px) {
  std::vector<ErrorCurve> curves;
  curves.reserve(project.trackers.size());
  for (const auto& tracker : project.trackers) {
    curves.push_back(compute_error_curve(project, tracker.id, threshold_px));
  }
  return curves;
}

// ---- ClearBadTracksCommand (Undoable) ----

ClearBadTracksCommand::ClearBadTracksCommand(const Project& current_project,
                                             std::vector<int> doomed_track_ids,
                                             SelectionModel* selection)
    : Command(Kind::kTrackDrag),
      doomed_track_ids_(std::move(doomed_track_ids)),
      selection_(selection) {
  const std::set<int> doomed_set(doomed_track_ids_.begin(), doomed_track_ids_.end());

  for (std::size_t i = 0; i < current_project.trackers.size(); ++i) {
    if (doomed_set.count(current_project.trackers[i].id)) {
      removed_trackers_.emplace_back(i, current_project.trackers[i]);
    }
  }

  for (std::size_t i = 0; i < current_project.tracks.size(); ++i) {
    if (doomed_set.count(current_project.tracks[i].id)) {
      removed_tracks_.emplace_back(i, current_project.tracks[i]);
    }
  }

  for (std::size_t i = 0; i < current_project.points.size(); ++i) {
    if (doomed_set.count(current_project.points[i].track_id)) {
      removed_points_.emplace_back(i, current_project.points[i]);
    }
  }

  if (selection_ != nullptr && selection_->selected_track().has_value() &&
      doomed_set.count(*selection_->selected_track()) > 0) {
    was_selected_ = selection_->selected_track();
  }
}

void ClearBadTracksCommand::do_edit(Project& project) const {
  const std::set<int> doomed_set(doomed_track_ids_.begin(), doomed_track_ids_.end());

  project.trackers.erase(
      std::remove_if(project.trackers.begin(), project.trackers.end(),
                     [&](const Tracker& t) { return doomed_set.count(t.id) > 0; }),
      project.trackers.end());

  project.tracks.erase(std::remove_if(project.tracks.begin(), project.tracks.end(),
                                      [&](const Track& t) { return doomed_set.count(t.id) > 0; }),
                       project.tracks.end());

  project.points.erase(
      std::remove_if(project.points.begin(), project.points.end(),
                     [&](const PointEntry& p) { return doomed_set.count(p.track_id) > 0; }),
      project.points.end());

  if (selection_ != nullptr && was_selected_.has_value()) {
    selection_->clear();
  }
}

void ClearBadTracksCommand::undid_on(Project& project) const {
  // Restore trackers
  for (const auto& [idx, tracker] : removed_trackers_) {
    if (idx <= project.trackers.size()) {
      project.trackers.insert(project.trackers.begin() + static_cast<std::ptrdiff_t>(idx), tracker);
    } else {
      project.trackers.push_back(tracker);
    }
  }

  // Restore tracks
  for (const auto& [idx, track] : removed_tracks_) {
    if (idx <= project.tracks.size()) {
      project.tracks.insert(project.tracks.begin() + static_cast<std::ptrdiff_t>(idx), track);
    } else {
      project.tracks.push_back(track);
    }
  }

  // Restore points
  for (const auto& [idx, point] : removed_points_) {
    if (idx <= project.points.size()) {
      project.points.insert(project.points.begin() + static_cast<std::ptrdiff_t>(idx), point);
    } else {
      project.points.push_back(point);
    }
  }

  if (selection_ != nullptr && was_selected_.has_value()) {
    selection_->select_track(*was_selected_);
  }
}

// ---- ApplyGateCommand (Undoable) ----

ApplyGateCommand::ApplyGateCommand(std::vector<TrackerGateDiff> diffs, std::string description)
    : Command(Kind::kTrackDrag), diffs_(std::move(diffs)), description_(std::move(description)) {}

void ApplyGateCommand::do_edit(Project& project) const {
  for (const auto& diff : diffs_) {
    auto it = std::find_if(project.trackers.begin(), project.trackers.end(),
                           [&](const Tracker& t) { return t.id == diff.track_id; });
    if (it != project.trackers.end()) {
      *it = diff.after;
    }
  }
}

void ApplyGateCommand::undid_on(Project& project) const {
  for (const auto& diff : diffs_) {
    auto it = std::find_if(project.trackers.begin(), project.trackers.end(),
                           [&](const Tracker& t) { return t.id == diff.track_id; });
    if (it != project.trackers.end()) {
      *it = diff.before;
    }
  }
}

// ---- RangeGatingManager ----

RangeGatingManager::RangeGatingManager(Project& project, EditStack* edit_stack,
                                       SelectionModel* selection)
    : project_(project), edit_stack_(edit_stack), selection_(selection) {}

Tracker* RangeGatingManager::find_tracker_mut(int track_id) {
  for (auto& t : project_.trackers) {
    if (t.id == track_id) {
      return &t;
    }
  }
  return nullptr;
}

const Tracker* RangeGatingManager::find_tracker(int track_id) const {
  for (const auto& t : project_.trackers) {
    if (t.id == track_id) {
      return &t;
    }
  }
  return nullptr;
}

GatingProposal* RangeGatingManager::find_proposal_mut(int proposal_id) {
  for (auto& p : proposals_) {
    if (p.id == proposal_id) {
      return &p;
    }
  }
  return nullptr;
}

const GatingProposal* RangeGatingManager::find_proposal(int proposal_id) const {
  for (const auto& p : proposals_) {
    if (p.id == proposal_id) {
      return &p;
    }
  }
  return nullptr;
}

ErrorCurve RangeGatingManager::get_error_curve(int track_id, double threshold_px) const {
  return compute_error_curve(project_, track_id, threshold_px);
}

std::vector<ErrorCurve> RangeGatingManager::get_all_error_curves(double threshold_px) const {
  return compute_all_error_curves(project_, threshold_px);
}

void RangeGatingManager::refresh_proposals(const track::GateThresholds& thresholds) {
  proposals_.clear();
  const std::vector<track::GateProposal> raw = track::propose_gates(project_, thresholds);

  for (const auto& gate_prop : raw) {
    const Tracker* tracker = find_tracker(gate_prop.track_id);
    const ErrorCurve curve = get_error_curve(gate_prop.track_id, thresholds.threshold_px);

    for (const auto& range : gate_prop.ranges) {
      GatingProposal prop;
      prop.id = next_proposal_id_++;
      prop.track_id = gate_prop.track_id;
      prop.original_range = range;
      prop.active_range = range;
      prop.state = ProposalState::kSuggested;

      // Check if range touches manual overrides
      if (tracker != nullptr) {
        for (int f = range.first; f <= range.last; ++f) {
          if (tracker->is_forced_enabled(f) || tracker->is_forced_disabled(f)) {
            prop.has_manual_override = true;
            break;
          }
        }
      }

      // Compute statistics over range
      double max_err = 0.0;
      double sum_err = 0.0;
      int count = 0;
      for (int f = range.first; f <= range.last; ++f) {
        const double err = curve.error_at_frame(f);
        if (err > max_err) {
          max_err = err;
        }
        sum_err += err;
        ++count;
      }
      prop.max_error_px = max_err;
      prop.avg_error_px = count > 0 ? (sum_err / count) : 0.0;

      proposals_.push_back(prop);
    }
  }
}

std::vector<GatingProposal> RangeGatingManager::proposals_for_track(int track_id) const {
  std::vector<GatingProposal> out;
  for (const auto& p : proposals_) {
    if (p.track_id == track_id) {
      out.push_back(p);
    }
  }
  return out;
}

void RangeGatingManager::apply_gate_to_tracker(Tracker& tracker, FrameRange range) {
  // Requirement 2: Manual overrides always win!
  // Subtract any forced_enabled ranges from the range to disable
  const std::vector<FrameRange> exclusions =
      mergeRanges(unionOf(tracker.disabled(), tracker.forced_enabled()));
  const std::vector<FrameRange> net_ranges = subtractRanges(range, exclusions);

  for (const auto& net : net_ranges) {
    tracker.disable(net);
  }
}

bool RangeGatingManager::accept_proposal(int proposal_id) {
  GatingProposal* prop = find_proposal_mut(proposal_id);
  if (prop == nullptr || prop->state == ProposalState::kIgnored) {
    return false;
  }

  Tracker* tracker = find_tracker_mut(prop->track_id);
  if (tracker == nullptr) {
    return false;
  }

  Tracker before = *tracker;
  apply_gate_to_tracker(*tracker, prop->active_range);
  Tracker after = *tracker;

  prop->state = ProposalState::kAccepted;

  if (edit_stack_ != nullptr) {
    std::vector<ApplyGateCommand::TrackerGateDiff> diffs;
    diffs.push_back({prop->track_id, std::move(before), std::move(after)});
    edit_stack_->record(
        project_, std::make_unique<ApplyGateCommand>(std::move(diffs), "Accept Gate Proposal"));
  }

  return true;
}

std::size_t RangeGatingManager::accept_all_proposals() {
  std::vector<ApplyGateCommand::TrackerGateDiff> diffs;
  std::size_t accepted_count = 0;

  for (auto& prop : proposals_) {
    if (prop.state == ProposalState::kSuggested || prop.state == ProposalState::kEdited) {
      Tracker* tracker = find_tracker_mut(prop.track_id);
      if (tracker != nullptr) {
        Tracker before = *tracker;
        apply_gate_to_tracker(*tracker, prop.active_range);
        Tracker after = *tracker;

        prop.state = ProposalState::kAccepted;
        diffs.push_back({prop.track_id, std::move(before), std::move(after)});
        ++accepted_count;
      }
    }
  }

  if (accepted_count > 0 && edit_stack_ != nullptr) {
    edit_stack_->record(project_, std::make_unique<ApplyGateCommand>(std::move(diffs),
                                                                     "Accept All Gate Proposals"));
  }

  return accepted_count;
}

bool RangeGatingManager::edit_proposal(int proposal_id, FrameRange new_range) {
  GatingProposal* prop = find_proposal_mut(proposal_id);
  if (prop == nullptr) {
    return false;
  }

  if (new_range.first > new_range.last) {
    std::swap(new_range.first, new_range.last);
  }

  prop->active_range = new_range;
  prop->state = ProposalState::kEdited;

  // Recompute error stats
  const ErrorCurve curve = get_error_curve(prop->track_id);
  double max_err = 0.0;
  double sum_err = 0.0;
  int count = 0;
  for (int f = prop->active_range.first; f <= prop->active_range.last; ++f) {
    const double err = curve.error_at_frame(f);
    if (err > max_err) {
      max_err = err;
    }
    sum_err += err;
    ++count;
  }
  prop->max_error_px = max_err;
  prop->avg_error_px = count > 0 ? (sum_err / count) : 0.0;

  return true;
}

bool RangeGatingManager::ignore_proposal(int proposal_id) {
  GatingProposal* prop = find_proposal_mut(proposal_id);
  if (prop == nullptr) {
    return false;
  }
  prop->state = ProposalState::kIgnored;
  return true;
}

std::size_t RangeGatingManager::ignore_all_proposals() {
  std::size_t count = 0;
  for (auto& prop : proposals_) {
    if (prop.state != ProposalState::kIgnored) {
      prop.state = ProposalState::kIgnored;
      ++count;
    }
  }
  return count;
}

bool RangeGatingManager::reset_proposal(int proposal_id) {
  GatingProposal* prop = find_proposal_mut(proposal_id);
  if (prop == nullptr) {
    return false;
  }
  prop->active_range = prop->original_range;
  prop->state = ProposalState::kSuggested;
  return true;
}

bool RangeGatingManager::drag_gate_handle(int proposal_id, GateHandleKind kind, int target_frame) {
  GatingProposal* prop = find_proposal_mut(proposal_id);
  if (prop == nullptr) {
    return false;
  }

  FrameRange new_range = prop->active_range;
  if (kind == GateHandleKind::kStart) {
    new_range.first = std::min(target_frame, new_range.last);
  } else {
    new_range.last = std::max(target_frame, new_range.first);
  }

  return edit_proposal(proposal_id, new_range);
}

// ---- Manual Overrides ----

bool RangeGatingManager::force_enable_range(int track_id, FrameRange range) {
  Tracker* tracker = find_tracker_mut(track_id);
  if (tracker == nullptr) {
    return false;
  }

  if (range.first > range.last) {
    std::swap(range.first, range.last);
  }

  Tracker before = *tracker;
  tracker->force_enable(range);
  tracker->enable(range);  // Ensure the forced range is active in tracker
  Tracker after = *tracker;

  if (edit_stack_ != nullptr) {
    std::vector<ApplyGateCommand::TrackerGateDiff> diffs;
    diffs.push_back({track_id, std::move(before), std::move(after)});
    edit_stack_->record(project_,
                        std::make_unique<ApplyGateCommand>(std::move(diffs), "Force Enable Range"));
  }

  return true;
}

bool RangeGatingManager::force_disable_range(int track_id, FrameRange range) {
  Tracker* tracker = find_tracker_mut(track_id);
  if (tracker == nullptr) {
    return false;
  }

  if (range.first > range.last) {
    std::swap(range.first, range.last);
  }

  Tracker before = *tracker;
  tracker->force_disable(range);
  tracker->disable(range);
  Tracker after = *tracker;

  if (edit_stack_ != nullptr) {
    std::vector<ApplyGateCommand::TrackerGateDiff> diffs;
    diffs.push_back({track_id, std::move(before), std::move(after)});
    edit_stack_->record(
        project_, std::make_unique<ApplyGateCommand>(std::move(diffs), "Force Disable Range"));
  }

  return true;
}

bool RangeGatingManager::clear_manual_overrides(int track_id) {
  Tracker* tracker = find_tracker_mut(track_id);
  if (tracker == nullptr) {
    return false;
  }

  Tracker before = *tracker;
  tracker->clear_overrides();
  Tracker after = *tracker;

  if (edit_stack_ != nullptr) {
    std::vector<ApplyGateCommand::TrackerGateDiff> diffs;
    diffs.push_back({track_id, std::move(before), std::move(after)});
    edit_stack_->record(
        project_, std::make_unique<ApplyGateCommand>(std::move(diffs), "Clear Manual Overrides"));
  }

  return true;
}

bool RangeGatingManager::is_forced_enabled(int track_id, int frame) const {
  const Tracker* tracker = find_tracker(track_id);
  return tracker ? tracker->is_forced_enabled(frame) : false;
}

bool RangeGatingManager::is_forced_disabled(int track_id, int frame) const {
  const Tracker* tracker = find_tracker(track_id);
  return tracker ? tracker->is_forced_disabled(frame) : false;
}

bool RangeGatingManager::is_frame_gated(int track_id, int frame) const {
  const Tracker* tracker = find_tracker(track_id);
  if (!tracker) {
    return false;
  }
  // Forced enabled always wins
  if (tracker->is_forced_enabled(frame)) {
    return false;
  }
  if (tracker->is_forced_disabled(frame)) {
    return true;
  }
  return !tracker->is_enabled(frame);
}

std::vector<ManualOverrideInfo> RangeGatingManager::manual_overrides(int track_id) const {
  std::vector<ManualOverrideInfo> out;
  const Tracker* tracker = find_tracker(track_id);
  if (tracker == nullptr) {
    return out;
  }

  for (const auto& r : tracker->forced_enabled()) {
    out.push_back(ManualOverrideInfo{
        .track_id = track_id,
        .range = r,
        .kind = OverrideKind::kForcedEnable,
        .token = "tracked",
        .description =
            "Force Enabled [" + std::to_string(r.first) + ".." + std::to_string(r.last) + "]",
    });
  }

  for (const auto& r : tracker->forced_disabled()) {
    out.push_back(ManualOverrideInfo{
        .track_id = track_id,
        .range = r,
        .kind = OverrideKind::kForcedDisable,
        .token = "error",
        .description =
            "Force Disabled [" + std::to_string(r.first) + ".." + std::to_string(r.last) + "]",
    });
  }

  return out;
}

std::vector<ManualOverrideInfo> RangeGatingManager::all_manual_overrides() const {
  std::vector<ManualOverrideInfo> all;
  for (const auto& tracker : project_.trackers) {
    const auto list = manual_overrides(tracker.id);
    all.insert(all.end(), list.begin(), list.end());
  }
  return all;
}

// ---- Clear All Bad Tracks ----

void RangeGatingManager::set_bad_track_verdicts(std::vector<TrackVerdict> verdicts) {
  custom_verdicts_ = std::move(verdicts);
}

std::vector<int> RangeGatingManager::compute_doomed_ids(double threshold_px) const {
  std::vector<int> doomed;

  if (!custom_verdicts_.empty()) {
    for (const auto& verdict : custom_verdicts_) {
      if (verdict.bad) {
        doomed.push_back(verdict.track_id);
      }
    }
    return doomed;
  }

  // Derive from error curves if project has solved residuals
  for (const auto& tracker : project_.trackers) {
    const ErrorCurve curve = get_error_curve(tracker.id, threshold_px);
    if (curve.empty()) {
      continue;
    }
    std::size_t flagged_count = 0;
    for (const auto& pt : curve.points) {
      if (pt.flagged) {
        ++flagged_count;
      }
    }
    const bool majority_bad = flagged_count * 2 > curve.points.size();
    if (majority_bad) {
      doomed.push_back(tracker.id);
    }
  }

  return doomed;
}

ClearConfirmation RangeGatingManager::prepare_clear_bad_tracks(double threshold_px) const {
  const std::vector<int> doomed = compute_doomed_ids(threshold_px);
  ClearConfirmation conf;
  conf.confirmed = false;
  conf.doomed_count = doomed.size();
  conf.doomed_track_ids = doomed;
  conf.message = "Clear " + std::to_string(doomed.size()) +
                 " bad track(s)? This action will remove them from the project and can be undone.";
  return conf;
}

ClearConfirmation RangeGatingManager::prepare_clear_bad_tracks(
    const std::vector<TrackVerdict>& verdicts) const {
  std::vector<int> doomed;
  for (const auto& v : verdicts) {
    if (v.bad) {
      doomed.push_back(v.track_id);
    }
  }
  ClearConfirmation conf;
  conf.confirmed = false;
  conf.doomed_count = doomed.size();
  conf.doomed_track_ids = doomed;
  conf.message = "Clear " + std::to_string(doomed.size()) +
                 " bad track(s)? This action will remove them from the project and can be undone.";
  return conf;
}

Result<std::size_t> RangeGatingManager::execute_clear_bad_tracks(bool confirmed,
                                                                 double threshold_px) {
  if (!confirmed) {
    return Error{"Clear bad tracks cancelled: user confirmation is required"};
  }

  const std::vector<int> doomed = compute_doomed_ids(threshold_px);
  if (doomed.empty()) {
    return Error{"No bad tracks found to clear"};
  }

  auto cmd = std::make_unique<ClearBadTracksCommand>(project_, doomed, selection_);
  const std::size_t count = doomed.size();

  if (edit_stack_ != nullptr) {
    edit_stack_->record(project_, std::move(cmd));
  } else {
    cmd->do_edit(project_);
  }

  return count;
}

Result<std::size_t> RangeGatingManager::execute_clear_bad_tracks(
    bool confirmed, const std::vector<TrackVerdict>& verdicts) {
  if (!confirmed) {
    return Error{"Clear bad tracks cancelled: user confirmation is required"};
  }

  std::vector<int> doomed;
  for (const auto& v : verdicts) {
    if (v.bad) {
      doomed.push_back(v.track_id);
    }
  }

  if (doomed.empty()) {
    return Error{"No bad tracks found in verdicts to clear"};
  }

  auto cmd = std::make_unique<ClearBadTracksCommand>(project_, doomed, selection_);
  const std::size_t count = doomed.size();

  if (edit_stack_ != nullptr) {
    edit_stack_->record(project_, std::move(cmd));
  } else {
    cmd->do_edit(project_);
  }

  return count;
}

// ---- Python Scripting Helpers (Requirement 4) ----

std::string RangeGatingManager::list_proposals_json() const {
  nlohmann::json arr = nlohmann::json::array();
  for (const auto& p : proposals_) {
    nlohmann::json obj;
    obj["id"] = p.id;
    obj["track_id"] = p.track_id;
    obj["first"] = p.active_range.first;
    obj["last"] = p.active_range.last;
    obj["orig_first"] = p.original_range.first;
    obj["orig_last"] = p.original_range.last;
    obj["state"] = to_string(p.state);
    obj["max_error_px"] = p.max_error_px;
    obj["avg_error_px"] = p.avg_error_px;
    obj["has_manual_override"] = p.has_manual_override;
    arr.push_back(std::move(obj));
  }
  return arr.dump();
}

std::string RangeGatingManager::get_error_curves_json(std::optional<int> track_id) const {
  nlohmann::json arr = nlohmann::json::array();
  const auto serialize_curve = [](const ErrorCurve& c) {
    nlohmann::json obj;
    obj["track_id"] = c.track_id;
    obj["max_error_px"] = c.max_error_px;
    obj["rms_error_px"] = c.rms_error_px;
    obj["threshold_px"] = c.threshold_px;
    nlohmann::json pts = nlohmann::json::array();
    for (const auto& pt : c.points) {
      pts.push_back(
          nlohmann::json{{"frame", pt.frame}, {"error_px", pt.error_px}, {"flagged", pt.flagged}});
    }
    obj["points"] = std::move(pts);
    return obj;
  };

  if (track_id.has_value()) {
    arr.push_back(serialize_curve(get_error_curve(*track_id)));
  } else {
    for (const auto& tracker : project_.trackers) {
      arr.push_back(serialize_curve(get_error_curve(tracker.id)));
    }
  }
  return arr.dump();
}

std::string RangeGatingManager::get_manual_overrides_json(std::optional<int> track_id) const {
  nlohmann::json arr = nlohmann::json::array();
  const auto list = track_id.has_value() ? manual_overrides(*track_id) : all_manual_overrides();
  for (const auto& o : list) {
    nlohmann::json obj;
    obj["track_id"] = o.track_id;
    obj["first"] = o.range.first;
    obj["last"] = o.range.last;
    obj["kind"] = to_string(o.kind);
    obj["token"] = o.token;
    obj["description"] = o.description;
    arr.push_back(std::move(obj));
  }
  return arr.dump();
}

std::string RangeGatingManager::prepare_clear_bad_tracks_json(double threshold_px) const {
  const ClearConfirmation conf = prepare_clear_bad_tracks(threshold_px);
  nlohmann::json obj;
  obj["confirmed"] = conf.confirmed;
  obj["doomed_count"] = conf.doomed_count;
  obj["doomed_track_ids"] = conf.doomed_track_ids;
  obj["message"] = conf.message;
  return obj.dump();
}

bool RangeGatingManager::accept_proposal_json(const std::string& json_spec) {
  try {
    const auto parsed = nlohmann::json::parse(json_spec);
    if (parsed.contains("proposal_id")) {
      return accept_proposal(parsed["proposal_id"].get<int>());
    }
    if (parsed.contains("id")) {
      return accept_proposal(parsed["id"].get<int>());
    }
  } catch (...) {
    return false;
  }
  return false;
}

bool RangeGatingManager::accept_all_proposals_json(const std::string& /*json_spec*/) {
  return accept_all_proposals() > 0;
}

bool RangeGatingManager::edit_proposal_json(const std::string& json_spec) {
  try {
    const auto parsed = nlohmann::json::parse(json_spec);
    const int pid = parsed.value("proposal_id", parsed.value("id", -1));
    if (pid < 0) {
      return false;
    }
    const int first = parsed.at("first").get<int>();
    const int last = parsed.at("last").get<int>();
    return edit_proposal(pid, FrameRange{.first = first, .last = last});
  } catch (...) {
    return false;
  }
}

bool RangeGatingManager::ignore_proposal_json(const std::string& json_spec) {
  try {
    const auto parsed = nlohmann::json::parse(json_spec);
    const int pid = parsed.value("proposal_id", parsed.value("id", -1));
    return pid >= 0 && ignore_proposal(pid);
  } catch (...) {
    return false;
  }
}

bool RangeGatingManager::ignore_all_proposals_json(const std::string& /*json_spec*/) {
  return ignore_all_proposals() > 0;
}

bool RangeGatingManager::drag_gate_handle_json(const std::string& json_spec) {
  try {
    const auto parsed = nlohmann::json::parse(json_spec);
    const int pid = parsed.value("proposal_id", parsed.value("id", -1));
    if (pid < 0) {
      return false;
    }
    const std::string handle_str = parsed.value("handle", "start");
    const GateHandleKind kind = handle_str == "end" ? GateHandleKind::kEnd : GateHandleKind::kStart;
    const int frame = parsed.at("frame").get<int>();
    return drag_gate_handle(pid, kind, frame);
  } catch (...) {
    return false;
  }
}

bool RangeGatingManager::set_manual_override_json(const std::string& json_spec) {
  try {
    const auto parsed = nlohmann::json::parse(json_spec);
    const int track_id = parsed.at("track_id").get<int>();
    const int first = parsed.at("first").get<int>();
    const int last = parsed.at("last").get<int>();
    const FrameRange range{.first = first, .last = last};

    const bool force_enable = parsed.value("force_enable", false) ||
                              parsed.value("kind", "") == "force_enable" ||
                              parsed.value("kind", "") == "forced_enable";

    if (force_enable) {
      return force_enable_range(track_id, range);
    }
    return force_disable_range(track_id, range);
  } catch (...) {
    return false;
  }
}

bool RangeGatingManager::clear_manual_overrides_json(const std::string& json_spec) {
  try {
    const auto parsed = nlohmann::json::parse(json_spec);
    const int track_id = parsed.at("track_id").get<int>();
    return clear_manual_overrides(track_id);
  } catch (...) {
    return false;
  }
}

bool RangeGatingManager::clear_bad_tracks_json(const std::string& json_spec) {
  try {
    const auto parsed = nlohmann::json::parse(json_spec);
    const bool confirmed = parsed.value("confirmed", parsed.value("confirm", false));
    const double threshold_px = parsed.value("threshold_px", 3.0);
    const auto result = execute_clear_bad_tracks(confirmed, threshold_px);
    return result.ok();
  } catch (...) {
    return false;
  }
}

std::string RangeGatingManager::execute_script_action(const std::string& action,
                                                      const std::string& json_args) {
  nlohmann::json res;
  if (action == "list_proposals") {
    return list_proposals_json();
  }
  if (action == "get_error_curves") {
    return get_error_curves_json();
  }
  if (action == "get_manual_overrides") {
    return get_manual_overrides_json();
  }
  if (action == "prepare_clear_bad_tracks") {
    return prepare_clear_bad_tracks_json();
  }
  if (action == "accept_proposal") {
    res["success"] = accept_proposal_json(json_args);
    return res.dump();
  }
  if (action == "accept_all_proposals") {
    res["success"] = accept_all_proposals_json(json_args);
    return res.dump();
  }
  if (action == "edit_proposal") {
    res["success"] = edit_proposal_json(json_args);
    return res.dump();
  }
  if (action == "ignore_proposal") {
    res["success"] = ignore_proposal_json(json_args);
    return res.dump();
  }
  if (action == "ignore_all_proposals") {
    res["success"] = ignore_all_proposals_json(json_args);
    return res.dump();
  }
  if (action == "drag_gate_handle") {
    res["success"] = drag_gate_handle_json(json_args);
    return res.dump();
  }
  if (action == "set_manual_override") {
    res["success"] = set_manual_override_json(json_args);
    return res.dump();
  }
  if (action == "clear_manual_overrides") {
    res["success"] = clear_manual_overrides_json(json_args);
    return res.dump();
  }
  if (action == "clear_bad_tracks") {
    res["success"] = clear_bad_tracks_json(json_args);
    return res.dump();
  }
  res["error"] = "Unknown script action: " + action;
  return res.dump();
}

bool RangeGatingManager::has_command(const std::string& command_name) const {
  return command_name == "track.clear_bad_tracks" || command_name == "track.gate.accept_all" ||
         command_name == "track.gate.ignore_all" || command_name == "track.gate.refresh";
}

std::vector<std::string> RangeGatingManager::supported_commands() const {
  return {
      "track.clear_bad_tracks",
      "track.gate.accept_all",
      "track.gate.ignore_all",
      "track.gate.refresh",
  };
}

bool RangeGatingManager::execute_command(const std::string& command_name) {
  if (command_name == "track.clear_bad_tracks") {
    return execute_clear_bad_tracks(true).ok();
  }
  if (command_name == "track.gate.accept_all") {
    return accept_all_proposals() > 0;
  }
  if (command_name == "track.gate.ignore_all") {
    return ignore_all_proposals() > 0;
  }
  if (command_name == "track.gate.refresh") {
    refresh_proposals();
    return true;
  }
  return false;
}

// ---- RangeGatingOverlay ----

RangeGatingOverlay::RangeGatingOverlay(RangeGatingManager& manager) : manager_(manager) {}

int RangeGatingOverlay::x_to_frame(double x, int min_frame, int max_frame) const {
  if (max_frame <= min_frame || vp_width_ <= 0.0) {
    return min_frame;
  }
  const double norm = std::clamp((x - vp_left_) / vp_width_, 0.0, 1.0);
  return min_frame + static_cast<int>(std::round(norm * (max_frame - min_frame)));
}

double RangeGatingOverlay::frame_to_x(int frame, int min_frame, int max_frame) const {
  if (max_frame <= min_frame) {
    return vp_left_;
  }
  const double norm =
      static_cast<double>(frame - min_frame) / static_cast<double>(max_frame - min_frame);
  return vp_left_ + norm * vp_width_;
}

void RangeGatingOverlay::draw(const LibreCam::OverlayContext& /*context*/,
                              std::vector<LibreCam::DrawCommand>& out) const {
  const auto& project = manager_.project();
  if (project.trackers.empty()) {
    return;
  }

  // Determine active track id
  int track_id = 0;
  if (selected_track_id_.has_value()) {
    track_id = selected_track_id_.value();
  } else if (manager_.selection() != nullptr) {
    const auto sel = manager_.selection()->selected_track();
    if (sel.has_value()) {
      track_id = sel.value();
    } else {
      track_id = project.trackers.front().id;
    }
  } else {
    track_id = project.trackers.front().id;
  }

  const ErrorCurve curve = manager_.get_error_curve(track_id);
  if (curve.empty()) {
    return;
  }

  const int min_frame = curve.points.front().frame;
  const int max_frame = curve.points.back().frame;
  const double max_val = std::max(curve.max_error_px, curve.threshold_px * 1.5);
  const double base_y = vp_top_ + vp_height_;

  // 1. Draw boundary and baseline
  out.push_back(
      makeRect({vp_left_, vp_top_}, {vp_left_ + vp_width_, vp_top_ + vp_height_}, "muted"));
  out.push_back(makeLine({vp_left_, base_y}, {vp_left_ + vp_width_, base_y}, "muted"));

  // 2. Draw threshold line
  const double thresh_norm = max_val > 0.0 ? (curve.threshold_px / max_val) : 0.0;
  const double thresh_y = base_y - thresh_norm * vp_height_;
  out.push_back(makeLine({vp_left_, thresh_y}, {vp_left_ + vp_width_, thresh_y}, "warning"));
  out.push_back(makeLabel({vp_left_ + 4.0, thresh_y - 2.0},
                          "Threshold: " + std::to_string(curve.threshold_px) + "px", "warning"));

  // 3. Draw error curve polyline
  for (std::size_t i = 1; i < curve.points.size(); ++i) {
    const auto& p0 = curve.points[i - 1];
    const auto& p1 = curve.points[i];
    const double x0 = frame_to_x(p0.frame, min_frame, max_frame);
    const double y0 = base_y - (max_val > 0.0 ? (p0.error_px / max_val) * vp_height_ : 0.0);
    const double x1 = frame_to_x(p1.frame, min_frame, max_frame);
    const double y1 = base_y - (max_val > 0.0 ? (p1.error_px / max_val) * vp_height_ : 0.0);
    const std::string colour = p1.flagged ? "error" : "tracked";
    out.push_back(makeLine({x0, y0}, {x1, y1}, colour));
  }

  // 4. Draw proposals (suggestions in amber/warning, accepted in vermillion/error)
  const auto proposals = manager_.proposals_for_track(track_id);
  for (const auto& prop : proposals) {
    if (prop.state == ProposalState::kIgnored) {
      continue;
    }
    const double gx0 = frame_to_x(prop.active_range.first, min_frame, max_frame);
    const double gx1 = frame_to_x(prop.active_range.last, min_frame, max_frame);
    const std::string color_token = prop.state == ProposalState::kAccepted ? "error" : "warning";

    // Gate shaded interval
    out.push_back(makeRect({gx0, vp_top_}, {gx1, base_y}, color_token));

    // Gate handles at start and end
    out.push_back(makeLine({gx0, vp_top_ - 5.0}, {gx0, base_y + 5.0}, color_token));
    out.push_back(makeLine({gx1, vp_top_ - 5.0}, {gx1, base_y + 5.0}, color_token));

    const std::string label =
        "Proposal #" + std::to_string(prop.id) + " [" + std::to_string(prop.active_range.first) +
        ".." + std::to_string(prop.active_range.last) + "] (" + to_string(prop.state) + ")";
    out.push_back(makeLabel({gx0 + 2.0, vp_top_ + 14.0}, label, color_token));
  }

  // 5. Draw manual overrides (distinctly visible: forced_enabled in green, forced_disabled in red)
  const auto overrides = manager_.manual_overrides(track_id);
  for (const auto& ov : overrides) {
    const double ox0 = frame_to_x(ov.range.first, min_frame, max_frame);
    const double ox1 = frame_to_x(ov.range.last, min_frame, max_frame);
    const std::string color_token = ov.kind == OverrideKind::kForcedEnable ? "tracked" : "error";

    // Distinct border and label
    out.push_back(makeRect({ox0, vp_top_ + 20.0}, {ox1, base_y - 10.0}, color_token));
    out.push_back(
        makeLabel({ox0 + 2.0, base_y - 14.0}, "OVERRIDE: " + ov.description, color_token));
  }
}

std::vector<LibreCam::Handle> RangeGatingOverlay::handlesOf(const std::string& itemId) const {
  std::vector<LibreCam::Handle> handles;
  int proposal_id = -1;

  if (itemId.rfind("proposal_", 0) == 0) {
    proposal_id = std::stoi(itemId.substr(9));
  } else if (itemId.rfind("gate_", 0) == 0) {
    proposal_id = std::stoi(itemId.substr(5));
  }

  const auto* prop = manager_.find_proposal(proposal_id);
  if (prop == nullptr) {
    return handles;
  }

  const ErrorCurve curve = manager_.get_error_curve(prop->track_id);
  if (curve.empty()) {
    return handles;
  }

  const int min_frame = curve.points.front().frame;
  const int max_frame = curve.points.back().frame;
  const double base_y = vp_top_ + vp_height_ / 2.0;

  LibreCam::Handle h_start;
  h_start.id = "handle_start_" + std::to_string(proposal_id);
  h_start.kind = LibreCam::HandleKind::kResize;
  h_start.position = {frame_to_x(prop->active_range.first, min_frame, max_frame), base_y};
  handles.push_back(h_start);

  LibreCam::Handle h_end;
  h_end.id = "handle_end_" + std::to_string(proposal_id);
  h_end.kind = LibreCam::HandleKind::kResize;
  h_end.position = {frame_to_x(prop->active_range.last, min_frame, max_frame), base_y};
  handles.push_back(h_end);

  return handles;
}

bool RangeGatingOverlay::dragHandle(const std::string& itemId, const std::string& handleId,
                                    const LibreCam::Point2& to) {
  int proposal_id = -1;
  if (itemId.rfind("proposal_", 0) == 0) {
    proposal_id = std::stoi(itemId.substr(9));
  } else if (itemId.rfind("gate_", 0) == 0) {
    proposal_id = std::stoi(itemId.substr(5));
  } else if (handleId.rfind("handle_start_", 0) == 0) {
    proposal_id = std::stoi(handleId.substr(13));
  } else if (handleId.rfind("handle_end_", 0) == 0) {
    proposal_id = std::stoi(handleId.substr(11));
  }

  const auto* prop = manager_.find_proposal(proposal_id);
  if (prop == nullptr) {
    return false;
  }

  const ErrorCurve curve = manager_.get_error_curve(prop->track_id);
  if (curve.empty()) {
    return false;
  }

  const int min_frame = curve.points.front().frame;
  const int max_frame = curve.points.back().frame;
  const int target_frame = x_to_frame(to.x, min_frame, max_frame);

  const GateHandleKind kind =
      handleId.find("start") != std::string::npos ? GateHandleKind::kStart : GateHandleKind::kEnd;

  return manager_.drag_gate_handle(proposal_id, kind, target_frame);
}

std::optional<LibreCam::Hit> RangeGatingOverlay::hitTest(
    const LibreCam::Point2& point, double tolerancePx,
    const LibreCam::OverlayContext& /*context*/) const {
  // Test each proposal's handles and bounding box
  for (const auto& prop : manager_.proposals()) {
    if (prop.state == ProposalState::kIgnored) {
      continue;
    }
    const std::string item_id = "proposal_" + std::to_string(prop.id);
    const auto handles = handlesOf(item_id);

    // 1. Handles beat body
    for (const auto& h : handles) {
      const double dist = ptDistance(point, h.position);
      if (dist <= tolerancePx) {
        return LibreCam::Hit{
            .overlayId = id(),
            .itemId = item_id,
            .handleId = h.id,
            .distancePx = dist,
        };
      }
    }

    // 2. Body hit
    const ErrorCurve curve = manager_.get_error_curve(prop.track_id);
    if (!curve.empty()) {
      const int min_f = curve.points.front().frame;
      const int max_f = curve.points.back().frame;
      const double x0 = frame_to_x(prop.active_range.first, min_f, max_f);
      const double x1 = frame_to_x(prop.active_range.last, min_f, max_f);
      if (point.x >= x0 - tolerancePx && point.x <= x1 + tolerancePx &&
          point.y >= vp_top_ - tolerancePx && point.y <= vp_top_ + vp_height_ + tolerancePx) {
        return LibreCam::Hit{
            .overlayId = id(),
            .itemId = item_id,
            .handleId = "",
            .distancePx = 0.0,
        };
      }
    }
  }

  return std::nullopt;
}

}  // namespace librecam
