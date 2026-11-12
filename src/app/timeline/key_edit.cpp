#include "timeline/key_edit.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

#include "tracking/track_actions.hpp"

namespace librecam {

namespace {

bool is_anchor_state(TrackerState state) noexcept {
  return state == TrackerState::kStart || state == TrackerState::kUserKey ||
         state == TrackerState::kEnd;
}

FrameRange normalise_range(FrameRange range) noexcept {
  if (range.first > range.last) {
    std::swap(range.first, range.last);
  }
  return range;
}

}  // namespace

// ---- TimelineEditCommand -----------------------------------------------------

TimelineEditCommand::TimelineEditCommand(std::vector<TrackerDiff> diffs, SelectionModel* selection,
                                         std::string description)
    : Command(Kind::kTrackDrag),
      diffs_(std::move(diffs)),
      selection_(selection),
      description_(std::move(description)) {}

void TimelineEditCommand::do_edit(Project& project) const {
  for (const auto& diff : diffs_) {
    for (Tracker& t : project.trackers) {
      if (t.id == diff.id) {
        t = diff.after;
        break;
      }
    }
  }
  if (selection_ != nullptr && !diffs_.empty()) {
    selection_->select_track(diffs_.front().id);
  }
}

void TimelineEditCommand::undid_on(Project& project) const {
  for (const auto& diff : diffs_) {
    for (Tracker& t : project.trackers) {
      if (t.id == diff.id) {
        t = diff.before;
        break;
      }
    }
  }
  if (selection_ != nullptr && !diffs_.empty()) {
    selection_->select_track(diffs_.front().id);
  }
}

bool TimelineEditCommand::mergeable_with(const Command& other) const {
  if (other.kind() != kind()) {
    return false;
  }
  const auto* typed = dynamic_cast<const TimelineEditCommand*>(&other);
  if (typed == nullptr || typed->diffs_.size() != diffs_.size()) {
    return false;
  }
  for (std::size_t i = 0; i < diffs_.size(); ++i) {
    if (diffs_[i].id != typed->diffs_[i].id) {
      return false;
    }
  }
  return true;
}

void TimelineEditCommand::absorb(const Command& other) {
  const auto* typed = dynamic_cast<const TimelineEditCommand*>(&other);
  if (typed != nullptr && typed->diffs_.size() == diffs_.size()) {
    for (std::size_t i = 0; i < diffs_.size(); ++i) {
      diffs_[i].after = typed->diffs_[i].after;
    }
  }
}

// ---- KeyEdit -----------------------------------------------------------------

KeyEdit::KeyEdit(Project& project, EditStack* edit_stack, SelectionModel* selection,
                 TrackActions* track_actions)
    : project_(project),
      edit_stack_(edit_stack),
      selection_(selection),
      track_actions_(track_actions) {}

KeyEdit::KeyEdit(Project& project, EditStack& edit_stack, SelectionModel& selection)
    : project_(project), edit_stack_(&edit_stack), selection_(&selection) {}

Tracker* KeyEdit::find_tracker_mut(int id) {
  for (Tracker& t : project_.trackers) {
    if (t.id == id) {
      return &t;
    }
  }
  return nullptr;
}

const Tracker* KeyEdit::find_tracker_const(int id) const {
  for (const Tracker& t : project_.trackers) {
    if (t.id == id) {
      return &t;
    }
  }
  return nullptr;
}

std::span<const track::GrayImage> KeyEdit::active_frames() const {
  if (!frames_.empty()) {
    return frames_;
  }
  if (track_actions_ != nullptr) {
    return track_actions_->frames();
  }
  return {};
}

std::vector<int> KeyEdit::resolve_tracker_ids(std::span<const int> tracker_ids) const {
  if (!tracker_ids.empty()) {
    return {tracker_ids.begin(), tracker_ids.end()};
  }
  if (selection_ != nullptr) {
    const auto sel = selection_->selected_track();
    if (sel.has_value()) {
      return {*sel};
    }
  }
  return {};
}

void KeyEdit::apply_diffs(std::vector<TimelineEditCommand::TrackerDiff> diffs,
                          const std::string& description) {
  if (diffs.empty()) {
    return;
  }
  if (edit_stack_ != nullptr) {
    edit_stack_->record(
        project_, std::make_unique<TimelineEditCommand>(std::move(diffs), selection_, description));
  }
}

int KeyEdit::retrack_neighbours_impl(Tracker& tracker, int frame,
                                     const track::DriverOptions& options) {
  const auto frames = active_frames();
  if (frames.empty()) {
    return 0;
  }

  std::vector<std::pair<int, Vec2>> anchors;
  for (const auto& [f, sample] : tracker.samples()) {
    if (is_anchor_state(sample.state)) {
      anchors.emplace_back(f, sample.position);
    }
  }

  if (anchors.empty()) {
    return 0;
  }

  std::vector<std::pair<std::pair<int, Vec2>, std::pair<int, Vec2>>> segments_to_track;

  const auto it =
      std::ranges::find_if(anchors, [frame](const auto& a) { return a.first == frame; });

  if (it != anchors.end()) {
    const auto idx = static_cast<std::size_t>(std::distance(anchors.begin(), it));
    if (idx > 0) {
      segments_to_track.emplace_back(anchors[idx - 1], anchors[idx]);
    }
    if (idx + 1 < anchors.size()) {
      segments_to_track.emplace_back(anchors[idx], anchors[idx + 1]);
    }
  } else {
    int prev_idx = -1;
    int next_idx = -1;
    for (std::size_t i = 0; i < anchors.size(); ++i) {
      if (anchors[i].first < frame) {
        prev_idx = static_cast<int>(i);
      } else if (anchors[i].first > frame && next_idx == -1) {
        next_idx = static_cast<int>(i);
        break;
      }
    }
    if (prev_idx != -1 && next_idx != -1) {
      segments_to_track.emplace_back(anchors[static_cast<std::size_t>(prev_idx)],
                                     anchors[static_cast<std::size_t>(next_idx)]);
    }
  }

  int total_retracked = 0;
  for (const auto& [anchor_a, anchor_b] : segments_to_track) {
    const int fa = anchor_a.first;
    const int fb = anchor_b.first;
    if (fb - fa < 2) {
      continue;
    }

    Tracker sub;
    sub.id = tracker.id;
    sub.name = tracker.name;
    sub.pattern = tracker.pattern;
    sub.search = tracker.search;
    sub.channel = tracker.channel;
    sub.mode = tracker.mode;
    sub.set_start(fa, anchor_a.second);
    sub.set_end(fb, anchor_b.second);

    const auto report = track::run_tracker(sub, frames, options);
    if (!report.ok()) {
      continue;
    }

    for (int f = fa + 1; f < fb; ++f) {
      const auto samp = sub.sample(f);
      if (samp.has_value()) {
        if (samp->state == TrackerState::kTracked) {
          tracker.set_tracked(f, samp->position);
          ++total_retracked;
        } else if (samp->state == TrackerState::kInterpolated) {
          tracker.set_interpolated(f, samp->position);
          ++total_retracked;
        } else if (samp->state == TrackerState::kInvalid) {
          tracker.set_tracked(f, samp->position);
          tracker.invalidate(f);
        }
        if (sub.quality.contains(f)) {
          tracker.quality[f] = sub.quality[f];
        }
      }
    }
  }

  return total_retracked;
}

Result<KeyEditResult> KeyEdit::insert_key(int tracker_id, int frame, std::optional<Vec2> position,
                                          bool retrack) {
  Tracker* tracker = find_tracker_mut(tracker_id);
  if (tracker == nullptr) {
    return Error{"tracker " + std::to_string(tracker_id) + " not found"};
  }

  const Tracker before = *tracker;
  Vec2 pos = Vec2::Zero();

  if (position.has_value()) {
    pos = *position;
  } else {
    const auto samp = tracker->sample(frame);
    if (samp.has_value()) {
      pos = samp->position;
    } else if (!tracker->samples().empty()) {
      const auto upper = tracker->samples().upper_bound(frame);
      if (upper == tracker->samples().begin()) {
        pos = upper->second.position;
      } else if (upper == tracker->samples().end()) {
        pos = std::prev(upper)->second.position;
      } else {
        const auto lower = std::prev(upper);
        const auto span = static_cast<double>(upper->first - lower->first);
        const double t = static_cast<double>(frame - lower->first) / span;
        pos = (1.0 - t) * lower->second.position + t * upper->second.position;
      }
    }
  }

  if (tracker->samples().empty() || frame < tracker->samples().begin()->first) {
    tracker->set_start(frame, pos);
  } else if (frame > tracker->samples().rbegin()->first &&
             tracker->samples().rbegin()->second.state == TrackerState::kEnd) {
    tracker->set_end(frame, pos);
  } else {
    tracker->set_key(frame, pos);
  }

  int retracked = 0;
  if (retrack) {
    retracked = retrack_neighbours_impl(*tracker, frame, driver_options_);
  }

  const Tracker after = *tracker;
  apply_diffs(
      {TimelineEditCommand::TrackerDiff{.id = tracker_id, .before = before, .after = after}},
      "Insert keyframe");

  if (selection_ != nullptr) {
    selection_->select_frame(frame);
    selection_->select_track(tracker_id);
  }

  return KeyEditResult{
      .ok = true, .keys_affected = 1, .trackers_affected = 1, .frames_retracked = retracked};
}

Result<KeyEditResult> KeyEdit::move_key(int tracker_id, int from_frame, int to_frame,
                                        std::optional<Vec2> new_position, bool retrack) {
  Tracker* tracker = find_tracker_mut(tracker_id);
  if (tracker == nullptr) {
    return Error{"tracker " + std::to_string(tracker_id) + " not found"};
  }

  const auto samp = tracker->sample(from_frame);
  if (!samp.has_value() || !is_anchor_state(samp->state)) {
    return Error{"no key or anchor at frame " + std::to_string(from_frame)};
  }

  const Tracker before = *tracker;
  const Vec2 pos = new_position.value_or(samp->position);

  if (from_frame == to_frame) {
    tracker->set_key(to_frame, pos);
  } else {
    const TrackerState prev_state = samp->state;
    if (prev_state == TrackerState::kStart) {
      tracker->set_start(to_frame, pos);
    } else if (prev_state == TrackerState::kEnd) {
      tracker->set_end(to_frame, pos);
    } else {
      tracker->remove_key(from_frame);
      tracker->set_key(to_frame, pos);
    }
  }

  int retracked = 0;
  if (retrack) {
    retracked += retrack_neighbours_impl(*tracker, from_frame, driver_options_);
    if (from_frame != to_frame) {
      retracked += retrack_neighbours_impl(*tracker, to_frame, driver_options_);
    }
  }

  const Tracker after = *tracker;
  apply_diffs(
      {TimelineEditCommand::TrackerDiff{.id = tracker_id, .before = before, .after = after}},
      "Move keyframe");

  if (selection_ != nullptr) {
    selection_->select_frame(to_frame);
    selection_->select_track(tracker_id);
  }

  return KeyEditResult{
      .ok = true, .keys_affected = 1, .trackers_affected = 1, .frames_retracked = retracked};
}

Result<KeyEditResult> KeyEdit::delete_key(int tracker_id, int frame, bool retrack) {
  Tracker* tracker = find_tracker_mut(tracker_id);
  if (tracker == nullptr) {
    return Error{"tracker " + std::to_string(tracker_id) + " not found"};
  }

  const auto samp = tracker->sample(frame);
  if (!samp.has_value() || !is_anchor_state(samp->state)) {
    return Error{"no key at frame " + std::to_string(frame)};
  }

  const Tracker before = *tracker;
  int retracked = 0;

  if (samp->state == TrackerState::kUserKey) {
    tracker->remove_key(frame);
    if (retrack) {
      retracked = retrack_neighbours_impl(*tracker, frame, driver_options_);
    }
  } else if (samp->state == TrackerState::kStart) {
    // Start anchor deleted: advance start to next anchor if present
    const auto it = tracker->samples().upper_bound(frame);
    std::optional<std::pair<int, Vec2>> next_anchor;
    for (auto cur = it; cur != tracker->samples().end(); ++cur) {
      if (is_anchor_state(cur->second.state)) {
        next_anchor = {cur->first, cur->second.position};
        break;
      }
    }
    if (next_anchor.has_value()) {
      tracker->set_start(next_anchor->first, next_anchor->second);
      if (retrack) {
        retracked = retrack_neighbours_impl(*tracker, next_anchor->first, driver_options_);
      }
    } else {
      tracker->remove_key(frame);
    }
  } else if (samp->state == TrackerState::kEnd) {
    // End anchor deleted: retreat end to previous anchor if present
    const auto it = tracker->samples().lower_bound(frame);
    std::optional<std::pair<int, Vec2>> prev_anchor;
    for (auto cur = it; cur != tracker->samples().begin();) {
      --cur;
      if (is_anchor_state(cur->second.state)) {
        prev_anchor = {cur->first, cur->second.position};
        break;
      }
    }
    if (prev_anchor.has_value()) {
      tracker->set_end(prev_anchor->first, prev_anchor->second);
      if (retrack) {
        retracked = retrack_neighbours_impl(*tracker, prev_anchor->first, driver_options_);
      }
    } else {
      tracker->remove_key(frame);
    }
  }

  const Tracker after = *tracker;
  apply_diffs(
      {TimelineEditCommand::TrackerDiff{.id = tracker_id, .before = before, .after = after}},
      "Delete keyframe");

  return KeyEditResult{
      .ok = true, .keys_affected = 1, .trackers_affected = 1, .frames_retracked = retracked};
}

Result<KeyEditResult> KeyEdit::insert_key(std::span<const int> tracker_ids, int frame,
                                          bool retrack) {
  const std::vector<int> targets = resolve_tracker_ids(tracker_ids);
  if (targets.empty()) {
    return Error{"no tracker specified or selected"};
  }

  std::vector<TimelineEditCommand::TrackerDiff> diffs;
  int retracked = 0;
  int affected = 0;

  for (const int tid : targets) {
    Tracker* tracker = find_tracker_mut(tid);
    if (tracker == nullptr) {
      continue;
    }
    const Tracker before = *tracker;
    Vec2 pos = Vec2::Zero();
    const auto samp = tracker->sample(frame);
    if (samp.has_value()) {
      pos = samp->position;
    } else if (!tracker->samples().empty()) {
      const auto upper = tracker->samples().upper_bound(frame);
      if (upper == tracker->samples().begin()) {
        pos = upper->second.position;
      } else if (upper == tracker->samples().end()) {
        pos = std::prev(upper)->second.position;
      } else {
        const auto lower = std::prev(upper);
        const auto span = static_cast<double>(upper->first - lower->first);
        const double t = static_cast<double>(frame - lower->first) / span;
        pos = (1.0 - t) * lower->second.position + t * upper->second.position;
      }
    }

    if (tracker->samples().empty() || frame < tracker->samples().begin()->first) {
      tracker->set_start(frame, pos);
    } else if (frame > tracker->samples().rbegin()->first &&
               tracker->samples().rbegin()->second.state == TrackerState::kEnd) {
      tracker->set_end(frame, pos);
    } else {
      tracker->set_key(frame, pos);
    }

    if (retrack) {
      retracked += retrack_neighbours_impl(*tracker, frame, driver_options_);
    }

    diffs.push_back(
        TimelineEditCommand::TrackerDiff{.id = tid, .before = before, .after = *tracker});
    ++affected;
  }

  apply_diffs(std::move(diffs), "Insert keyframe across trackers");

  if (selection_ != nullptr) {
    selection_->select_frame(frame);
  }

  return KeyEditResult{.ok = true,
                       .keys_affected = affected,
                       .trackers_affected = affected,
                       .frames_retracked = retracked};
}

Result<KeyEditResult> KeyEdit::delete_key(std::span<const int> tracker_ids, int frame,
                                          bool retrack) {
  const std::vector<int> targets = resolve_tracker_ids(tracker_ids);
  if (targets.empty()) {
    return Error{"no tracker specified or selected"};
  }

  std::vector<TimelineEditCommand::TrackerDiff> diffs;
  int retracked = 0;
  int affected = 0;

  for (const int tid : targets) {
    Tracker* tracker = find_tracker_mut(tid);
    if (tracker == nullptr) {
      continue;
    }
    const auto samp = tracker->sample(frame);
    if (!samp.has_value() || !is_anchor_state(samp->state)) {
      continue;
    }

    const Tracker before = *tracker;
    if (samp->state == TrackerState::kUserKey) {
      tracker->remove_key(frame);
      if (retrack) {
        retracked += retrack_neighbours_impl(*tracker, frame, driver_options_);
      }
    } else if (samp->state == TrackerState::kStart) {
      const auto it = tracker->samples().upper_bound(frame);
      std::optional<std::pair<int, Vec2>> next_anchor;
      for (auto cur = it; cur != tracker->samples().end(); ++cur) {
        if (is_anchor_state(cur->second.state)) {
          next_anchor = {cur->first, cur->second.position};
          break;
        }
      }
      if (next_anchor.has_value()) {
        tracker->set_start(next_anchor->first, next_anchor->second);
        if (retrack) {
          retracked += retrack_neighbours_impl(*tracker, next_anchor->first, driver_options_);
        }
      } else {
        tracker->remove_key(frame);
      }
    } else if (samp->state == TrackerState::kEnd) {
      const auto it = tracker->samples().lower_bound(frame);
      std::optional<std::pair<int, Vec2>> prev_anchor;
      for (auto cur = it; cur != tracker->samples().begin();) {
        --cur;
        if (is_anchor_state(cur->second.state)) {
          prev_anchor = {cur->first, cur->second.position};
          break;
        }
      }
      if (prev_anchor.has_value()) {
        tracker->set_end(prev_anchor->first, prev_anchor->second);
        if (retrack) {
          retracked += retrack_neighbours_impl(*tracker, prev_anchor->first, driver_options_);
        }
      } else {
        tracker->remove_key(frame);
      }
    }

    diffs.push_back(
        TimelineEditCommand::TrackerDiff{.id = tid, .before = before, .after = *tracker});
    ++affected;
  }

  apply_diffs(std::move(diffs), "Delete keyframe across trackers");

  return KeyEditResult{.ok = true,
                       .keys_affected = affected,
                       .trackers_affected = affected,
                       .frames_retracked = retracked};
}

Result<KeyEditResult> KeyEdit::mark_invalid_range(std::span<const int> tracker_ids,
                                                  FrameRange range) {
  const std::vector<int> targets = resolve_tracker_ids(tracker_ids);
  if (targets.empty()) {
    return Error{"no tracker specified or selected"};
  }

  const FrameRange norm = normalise_range(range);
  std::vector<TimelineEditCommand::TrackerDiff> diffs;
  int affected_trackers = 0;
  int invalidated_samples = 0;

  for (const int tid : targets) {
    Tracker* tracker = find_tracker_mut(tid);
    if (tracker == nullptr) {
      continue;
    }
    const Tracker before = *tracker;
    int count = 0;
    for (int f = norm.first; f <= norm.last; ++f) {
      if (tracker->invalidate(f)) {
        ++count;
      }
    }
    if (count > 0) {
      invalidated_samples += count;
      diffs.push_back(
          TimelineEditCommand::TrackerDiff{.id = tid, .before = before, .after = *tracker});
      ++affected_trackers;
    }
  }

  apply_diffs(std::move(diffs), "Mark invalid range");

  return KeyEditResult{.ok = true,
                       .keys_affected = invalidated_samples,
                       .trackers_affected = affected_trackers,
                       .frames_retracked = 0};
}

Result<KeyEditResult> KeyEdit::mark_invalid_range(int tracker_id, FrameRange range) {
  const std::array<int, 1> ids = {tracker_id};
  return mark_invalid_range(ids, range);
}

Result<KeyEditResult> KeyEdit::disable_range(std::span<const int> tracker_ids, FrameRange range) {
  const std::vector<int> targets = resolve_tracker_ids(tracker_ids);
  if (targets.empty()) {
    return Error{"no tracker specified or selected"};
  }

  const FrameRange norm = normalise_range(range);
  std::vector<TimelineEditCommand::TrackerDiff> diffs;

  for (const int tid : targets) {
    Tracker* tracker = find_tracker_mut(tid);
    if (tracker == nullptr) {
      continue;
    }
    const Tracker before = *tracker;
    tracker->disable(norm);
    diffs.push_back(
        TimelineEditCommand::TrackerDiff{.id = tid, .before = before, .after = *tracker});
  }

  apply_diffs(std::move(diffs), "Disable frame range");

  return KeyEditResult{.ok = true,
                       .keys_affected = 0,
                       .trackers_affected = static_cast<int>(targets.size()),
                       .frames_retracked = 0};
}

Result<KeyEditResult> KeyEdit::disable_range(int tracker_id, FrameRange range) {
  const std::array<int, 1> ids = {tracker_id};
  return disable_range(ids, range);
}

Result<KeyEditResult> KeyEdit::enable_range(std::span<const int> tracker_ids, FrameRange range) {
  const std::vector<int> targets = resolve_tracker_ids(tracker_ids);
  if (targets.empty()) {
    return Error{"no tracker specified or selected"};
  }

  const FrameRange norm = normalise_range(range);
  std::vector<TimelineEditCommand::TrackerDiff> diffs;

  for (const int tid : targets) {
    Tracker* tracker = find_tracker_mut(tid);
    if (tracker == nullptr) {
      continue;
    }
    const Tracker before = *tracker;
    tracker->enable(norm);
    diffs.push_back(
        TimelineEditCommand::TrackerDiff{.id = tid, .before = before, .after = *tracker});
  }

  apply_diffs(std::move(diffs), "Enable frame range");

  return KeyEditResult{.ok = true,
                       .keys_affected = 0,
                       .trackers_affected = static_cast<int>(targets.size()),
                       .frames_retracked = 0};
}

Result<KeyEditResult> KeyEdit::enable_range(int tracker_id, FrameRange range) {
  const std::array<int, 1> ids = {tracker_id};
  return enable_range(ids, range);
}

Result<KeyEditResult> KeyEdit::force_disable_range(std::span<const int> tracker_ids,
                                                   FrameRange range) {
  const std::vector<int> targets = resolve_tracker_ids(tracker_ids);
  if (targets.empty()) {
    return Error{"no tracker specified or selected"};
  }

  const FrameRange norm = normalise_range(range);
  std::vector<TimelineEditCommand::TrackerDiff> diffs;

  for (const int tid : targets) {
    Tracker* tracker = find_tracker_mut(tid);
    if (tracker == nullptr) {
      continue;
    }
    const Tracker before = *tracker;
    tracker->force_disable(norm);
    diffs.push_back(
        TimelineEditCommand::TrackerDiff{.id = tid, .before = before, .after = *tracker});
  }

  apply_diffs(std::move(diffs), "Force disable frame range");

  return KeyEditResult{.ok = true,
                       .keys_affected = 0,
                       .trackers_affected = static_cast<int>(targets.size()),
                       .frames_retracked = 0};
}

Result<KeyEditResult> KeyEdit::force_disable_range(int tracker_id, FrameRange range) {
  const std::array<int, 1> ids = {tracker_id};
  return force_disable_range(ids, range);
}

Result<KeyEditResult> KeyEdit::force_enable_range(std::span<const int> tracker_ids,
                                                  FrameRange range) {
  const std::vector<int> targets = resolve_tracker_ids(tracker_ids);
  if (targets.empty()) {
    return Error{"no tracker specified or selected"};
  }

  const FrameRange norm = normalise_range(range);
  std::vector<TimelineEditCommand::TrackerDiff> diffs;

  for (const int tid : targets) {
    Tracker* tracker = find_tracker_mut(tid);
    if (tracker == nullptr) {
      continue;
    }
    const Tracker before = *tracker;
    tracker->force_enable(norm);
    diffs.push_back(
        TimelineEditCommand::TrackerDiff{.id = tid, .before = before, .after = *tracker});
  }

  apply_diffs(std::move(diffs), "Force enable frame range");

  return KeyEditResult{.ok = true,
                       .keys_affected = 0,
                       .trackers_affected = static_cast<int>(targets.size()),
                       .frames_retracked = 0};
}

Result<KeyEditResult> KeyEdit::force_enable_range(int tracker_id, FrameRange range) {
  const std::array<int, 1> ids = {tracker_id};
  return force_enable_range(ids, range);
}

Result<KeyEditResult> KeyEdit::clear_overrides(std::span<const int> tracker_ids) {
  const std::vector<int> targets = resolve_tracker_ids(tracker_ids);
  if (targets.empty()) {
    return Error{"no tracker specified or selected"};
  }

  std::vector<TimelineEditCommand::TrackerDiff> diffs;

  for (const int tid : targets) {
    Tracker* tracker = find_tracker_mut(tid);
    if (tracker == nullptr) {
      continue;
    }
    const Tracker before = *tracker;
    tracker->clear_overrides();
    diffs.push_back(
        TimelineEditCommand::TrackerDiff{.id = tid, .before = before, .after = *tracker});
  }

  apply_diffs(std::move(diffs), "Clear range overrides");

  return KeyEditResult{.ok = true,
                       .keys_affected = 0,
                       .trackers_affected = static_cast<int>(targets.size()),
                       .frames_retracked = 0};
}

Result<KeyEditResult> KeyEdit::clear_overrides(int tracker_id) {
  const std::array<int, 1> ids = {tracker_id};
  return clear_overrides(ids);
}

Result<KeyEditResult> KeyEdit::delete_keys_in_range(std::span<const int> tracker_ids,
                                                    FrameRange range, bool retrack) {
  const std::vector<int> targets = resolve_tracker_ids(tracker_ids);
  if (targets.empty()) {
    return Error{"no tracker specified or selected"};
  }

  const FrameRange norm = normalise_range(range);
  std::vector<TimelineEditCommand::TrackerDiff> diffs;
  int total_keys = 0;
  int retracked = 0;

  for (const int tid : targets) {
    Tracker* tracker = find_tracker_mut(tid);
    if (tracker == nullptr) {
      continue;
    }

    std::vector<int> keys_in_range;
    for (const auto& [f, s] : tracker->samples()) {
      if (f >= norm.first && f <= norm.last && s.state == TrackerState::kUserKey) {
        keys_in_range.push_back(f);
      }
    }

    if (keys_in_range.empty()) {
      continue;
    }

    const Tracker before = *tracker;
    for (const int k : keys_in_range) {
      tracker->remove_key(k);
      ++total_keys;
      if (retrack) {
        retracked += retrack_neighbours_impl(*tracker, k, driver_options_);
      }
    }

    diffs.push_back(
        TimelineEditCommand::TrackerDiff{.id = tid, .before = before, .after = *tracker});
  }

  const int affected_count = static_cast<int>(diffs.size());
  apply_diffs(std::move(diffs), "Delete keys in range");

  return KeyEditResult{.ok = true,
                       .keys_affected = total_keys,
                       .trackers_affected = affected_count,
                       .frames_retracked = retracked};
}

Result<KeyEditResult> KeyEdit::delete_keys_in_range(int tracker_id, FrameRange range,
                                                    bool retrack) {
  const std::array<int, 1> ids = {tracker_id};
  return delete_keys_in_range(ids, range, retrack);
}

Result<int> KeyEdit::retrack_neighbours(int tracker_id, int frame,
                                        const track::DriverOptions* options) {
  Tracker* tracker = find_tracker_mut(tracker_id);
  if (tracker == nullptr) {
    return Error{"tracker " + std::to_string(tracker_id) + " not found"};
  }

  const Tracker before = *tracker;
  const track::DriverOptions opts = options != nullptr ? *options : driver_options_;
  const int count = retrack_neighbours_impl(*tracker, frame, opts);

  if (count > 0) {
    const Tracker after = *tracker;
    apply_diffs(
        {TimelineEditCommand::TrackerDiff{.id = tracker_id, .before = before, .after = after}},
        "Retrack neighbouring frames");
  }

  return count;
}

Result<int> KeyEdit::retrack_neighbours(std::span<const int> tracker_ids, int frame,
                                        const track::DriverOptions* options) {
  const std::vector<int> targets = resolve_tracker_ids(tracker_ids);
  if (targets.empty()) {
    return Error{"no tracker specified or selected"};
  }

  const track::DriverOptions opts = options != nullptr ? *options : driver_options_;
  std::vector<TimelineEditCommand::TrackerDiff> diffs;
  int total_retracked = 0;

  for (const int tid : targets) {
    Tracker* tracker = find_tracker_mut(tid);
    if (tracker == nullptr) {
      continue;
    }
    const Tracker before = *tracker;
    const int count = retrack_neighbours_impl(*tracker, frame, opts);
    if (count > 0) {
      total_retracked += count;
      diffs.push_back(
          TimelineEditCommand::TrackerDiff{.id = tid, .before = before, .after = *tracker});
    }
  }

  if (!diffs.empty()) {
    apply_diffs(std::move(diffs), "Retrack neighbouring frames across trackers");
  }

  return total_retracked;
}

}  // namespace librecam
