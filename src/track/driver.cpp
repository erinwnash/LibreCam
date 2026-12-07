#include "librecam/track/driver.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <utility>

#include "librecam/track/modes.hpp"
#include "librecam/track/zncc.hpp"

namespace librecam::track {

const char* to_string(StopReason reason) {
  switch (reason) {
    case StopReason::kReachedAnchor:
      return "reached_anchor";
    case StopReason::kEndOfRange:
      return "end_of_range";
    case StopReason::kLost:
      return "lost";
    case StopReason::kLowCorrelation:
      return "low_correlation";
    case StopReason::kForwardBackward:
      return "forward_backward";
    case StopReason::kResidualJump:
      return "residual_jump";
  }
  return "lost";
}

namespace {

struct Anchor {
  int frame = 0;
  Vec2 position = Vec2::Zero();
};

// One pass from `from` towards `to`. `to` is an anchor frame (never written) or the last frame
// of the range (written).
struct PassPlan {
  Anchor from;
  int to = 0;
  std::optional<Vec2> to_anchor;
};

using Positions = std::map<int, Vec2>;

// What a pass saw of a frame it wrote: the match score and the position's uncertainty.
struct FrameNote {
  double score = 1.0;
  double sigma_px = -1.0;
};
using Notes = std::map<int, FrameNote>;

const GrayImage& image_at(std::span<const GrayImage> frames, int frame) {
  return frames[static_cast<std::size_t>(frame)];
}

// What stops the pass at a frame with this score, or nullopt to carry on.
std::optional<StopReason> error_stop(bool found, double score, double forward_backward_px,
                                     std::optional<double> previous_score,
                                     const DriverOptions& options) {
  if (!found) {
    return StopReason::kLost;
  }
  if (score < options.min_correlation) {
    return StopReason::kLowCorrelation;
  }
  if (forward_backward_px > options.max_forward_backward_px) {
    return StopReason::kForwardBackward;
  }
  if (previous_score && *previous_score - score > options.max_residual_jump) {
    return StopReason::kResidualJump;
  }
  return std::nullopt;
}

class Pass {
 public:
  Pass(const Tracker& tracker, std::span<const GrayImage> frames, const DriverOptions& options,
       const PassPlan& plan)
      : tracker_(tracker),
        frames_(frames),
        options_(options),
        plan_(plan),
        step_(plan.to >= plan.from.frame ? 1 : -1),
        last_good_(plan.from) {
    sequence_ = options.sequence;
    sequence_.before_frame = options.before_frame;
    // The boxes in force where this pass starts: a key may carry its own, offset or reshaped.
    Tracker shape;
    shape.pattern = tracker.pattern_at(plan.from.frame);
    shape.search = tracker.search_at(plan.from.frame);
    const ModeOptions sizes = mode_options_for(shape);
    sequence_.matcher.pattern_half_width = sizes.half_width;
    sequence_.matcher.pattern_half_height = sizes.half_height;
    sequence_.matcher.search_half_width = sizes.search_half_width;
    sequence_.matcher.search_half_height = sizes.search_half_height;
    sequence_.pattern_offset = Vec2(shape.pattern.offset_x, shape.pattern.offset_y);
    sequence_.search_offset = Vec2(shape.search.offset_x, shape.search.offset_y);
    sequence_.follow_motion = options.follow_motion;
    search_half_ = Vec2(sizes.search_half_width, sizes.search_half_height);
  }

  void run(std::vector<StopEvent>& stops) {
    Anchor origin = plan_.from;
    while (true) {
      StopEvent stop =
          tracker_.mode == TrackerMode::kPattern ? run_pattern(origin) : run_located(origin);
      const bool error =
          stop.reason != StopReason::kReachedAnchor && stop.reason != StopReason::kEndOfRange;
      std::optional<Anchor> again;
      if (error && options_.reacquire) {
        again = reacquire(stop.frame);
      }
      if (again) {
        stop.reacquired_frame = again->frame;
      }
      const std::optional<Suspect> suspect = std::exchange(suspect_, std::nullopt);
      if (again && suspect && keep_suspect(*suspect, stop.frame, *again)) {
        // Only the way back disagreed, on one frame, and the frames on both sides put the feature where the match
        // did: the frame is kept, and the pass carries on as if it had not stopped.
        positions_[suspect->frame] = suspect->position;
        notes_[suspect->frame] = suspect->note;
        if (options_.on_frame) {
          options_.on_frame(tracker_.id, suspect->frame, suspect->position);
        }
      } else {
        stops.push_back(stop);
      }
      if (!again) {
        drop_spikes();
        return;
      }
      positions_[again->frame] = again->position;
      velocity_ = Vec2::Zero();
      last_good_ = *again;
      origin = *again;
      if (again->frame == last_writable()) {
        stops.push_back(finish(again->frame));
        drop_spikes();
        return;
      }
    }
  }

  [[nodiscard]] const Positions& positions() const {
    return positions_;
  }
  [[nodiscard]] const Notes& notes() const {
    return notes_;
  }

 private:
  // The last frame this pass may write: the frame before an anchor, else the range end.
  [[nodiscard]] int last_writable() const {
    return plan_.to_anchor ? plan_.to - step_ : plan_.to;
  }

  [[nodiscard]] StopEvent event(int frame, StopReason reason) const {
    return StopEvent{
        .anchor_frame = plan_.from.frame, .forward = step_ > 0, .frame = frame, .reason = reason};
  }

  // The pass has written `frame`, its last writable frame.
  [[nodiscard]] StopEvent finish(int frame) const {
    return plan_.to_anchor ? event(plan_.to, StopReason::kReachedAnchor)
                           : event(frame, StopReason::kEndOfRange);
  }

  void accept(int frame, const Vec2& position, bool notify = true) {
    velocity_ = (position - last_good_.position) / std::abs(frame - last_good_.frame);
    last_good_ = Anchor{.frame = frame, .position = position};
    positions_[frame] = position;
    if (notify && options_.on_frame) {
      options_.on_frame(tracker_.id, frame, position);
    }
  }

  StopEvent run_pattern(const Anchor& origin) {
    SequenceOptions sequence = sequence_;
    sequence.initial_velocity = velocity_;
    sequence.cancel = options_.cancel;
    if (options_.on_frame || options_.on_sample) {
      // Watched as it goes: each frame is reported when it is matched, not when the pass is done.
      sequence.on_frame = [this](const SequenceFrame& f) {
        if (f.found && options_.on_frame) {
          options_.on_frame(tracker_.id, f.frame, f.position);
        }
        if (options_.on_sample) {
          // A frame that was not matched has no position of its own (it is zero): the mark stays where
          // the feature was last held, shown as a failed match.
          options_.on_sample(tracker_.id, f.frame, f.found ? f.position : last_good_.position,
                             f.found ? f.score : 0.0, f.forward_backward_px);
        }
      };
    }
    const std::vector<SequenceFrame> track =
        track_sequence(frames_, origin.frame, plan_.to, origin.position, sequence);
    std::optional<double> previous_score;
    for (std::size_t i = 1; i < track.size(); ++i) {
      const SequenceFrame& f = track[i];
      if (const auto reason =
              error_stop(f.found, f.score, f.forward_backward_px, previous_score, options_)) {
        if (*reason == StopReason::kForwardBackward) {
          suspect_ = Suspect{.frame = f.frame, .position = f.position, .note = FrameNote{f.score, f.sigma_px}};
        }
        return event(f.frame, *reason);
      }
      previous_score = f.score;
      notes_[f.frame] = FrameNote{f.score, f.sigma_px};
      if (plan_.to_anchor && f.frame == plan_.to) {
        StopEvent stop = event(f.frame, StopReason::kReachedAnchor);
        stop.closure_px = (f.position - *plan_.to_anchor).norm();
        return stop;
      }
      accept(f.frame, f.position, false);  // already reported while it was matched
    }
    if (last_good_.frame == last_writable()) {
      return finish(last_good_.frame);
    }
    // track_sequence stopped short without a not-found frame: the origin itself was unusable.
    return event(last_good_.frame + step_, StopReason::kLost);
  }

  StopEvent run_located(const Anchor& origin) {
    // Marker and corner scores (symmetry, edge structure) are not correlations: the locator already
    // decides `found` against its own minimum, so the pattern limits (a correlation floor and a
    // jump in the residual between frames) do not apply to them.
    DriverOptions located = options_;
    located.min_correlation = 0.0;
    located.max_residual_jump = 2.0;
    std::optional<double> previous_score;
    for (int frame = origin.frame + step_; frame != last_writable() + step_; frame += step_) {
      if (options_.cancel != nullptr && options_.cancel->load()) {
        return event(frame, StopReason::kLost);
      }
      const Vec2 predicted = box_centre(frame) - sequence_.search_offset;
      if (options_.before_frame) {
        options_.before_frame(frame);
      }
      FeatureLocation found = locate_feature(tracker_, image_at(frames_, frame), predicted);
      found.found = found.found && inside_box(frame, found.position);  // never out of its search box
      if (const auto reason =
              error_stop(found.found, found.score, -1.0, previous_score, located)) {
        return event(frame, *reason);
      }
      previous_score = found.score;
      accept(frame, found.position);
      if (options_.on_sample) {
        options_.on_sample(tracker_.id, frame, found.position, found.score, -1.0);
      }
    }
    return finish(last_writable());
  }

  // Look for the feature in the frames after a stop at `stopped`.
  std::optional<Anchor> reacquire(int stopped) {
    // In two stages: the search box 20 % larger, which finds a feature that was only covered for a while (crossing
    // behind something); then, only when that finds nothing in the frames searched (the feature is truly lost, not
    // just obscured), 50 % larger again. Never beyond: a look-alike further away is not the feature.
    for (const double scale : {1.2, 1.8}) {
      if (const auto found = reacquire_within(stopped, scale)) {
        return found;
      }
    }
    return std::nullopt;
  }

  std::optional<Anchor> reacquire_within(int stopped, double scale) {
    ZnccOptions matcher = sequence_.matcher;
    matcher.search_half_width = static_cast<int>(std::ceil(sequence_.matcher.search_half_width * scale));
    matcher.search_half_height = static_cast<int>(std::ceil(sequence_.matcher.search_half_height * scale));
    for (int gap = 1; gap <= options_.reacquire_max_gap; ++gap) {
      if (options_.cancel != nullptr && options_.cancel->load()) {
        break;
      }
      const int frame = stopped + gap * step_;
      if ((frame - last_writable()) * step_ > 0) {
        break;
      }
      // Picked up again only inside the (enlarged) search box, on the last good position, or with extreme motion on
      // the prediction; or, given a predictor (a rigid object's solved motion), on what it predicts.
      const Vec2 centre = reacquire_centre(frame);
      if (options_.before_frame) {
        options_.before_frame(frame);
      }
      if (tracker_.mode == TrackerMode::kPattern) {
        // The pattern sits `pattern_offset` from the point; the match is of the pattern.
        const Vec2 pattern = sequence_.pattern_offset;
        const ZnccMatch match = match_zncc(image_at(frames_, last_good_.frame), last_good_.position + pattern,
                                           image_at(frames_, frame), centre + pattern, matcher);
        // A match against the edge of the box is the best of what the box shows, not the feature (its peak is
        // further out): only one inside it, a pixel clear of the edge, is taken.
        if (match.found && match.score >= options_.reacquire_min_correlation &&
            inside_box_at(centre, match.position - pattern, scale, 1.0)) {
          return Anchor{.frame = frame, .position = match.position - pattern};
        }
      } else {
        const FeatureLocation found =
            locate_feature(tracker_, image_at(frames_, frame), centre - sequence_.search_offset);
        if (found.found && inside_box_at(centre, found.position, scale, 1.0)) {
          return Anchor{.frame = frame, .position = found.position};
        }
      }
    }
    return std::nullopt;
  }

  // A frame that jumps away and comes straight back while its neighbours agree is a false match, not a move: it is
  // dropped (left to be filled or repaired) rather than kept as a bad position. The start of the pass counts as a
  // neighbour.
  void drop_spikes() {
    Positions all = positions_;
    all[plan_.from.frame] = plan_.from.position;
    const double limit = std::max(2.5, 0.15 * std::min(search_half_.x(), search_half_.y()));
    // The nearest position on each side, at most two frames away (a jump is often followed by one frame lost).
    const auto near = [&](int frame, int side) -> const std::pair<const int, Vec2>* {
      for (int d = 1; d <= 2; ++d) {
        if (const auto it = all.find(frame + side * d); it != all.end()) {
          return &*it;
        }
      }
      return nullptr;
    };
    std::vector<int> spikes;
    for (const auto& [frame, p] : all) {
      const auto* before = near(frame, -1);
      const auto* after = near(frame, +1);
      if (before == nullptr || after == nullptr || frame == plan_.from.frame) {
        continue;
      }
      const double t = static_cast<double>(frame - before->first) / (after->first - before->first);
      const Vec2 line = (1.0 - t) * before->second + t * after->second;
      const double off = (p - line).norm();
      const bool reverses = (p - before->second).dot(after->second - p) < 0.0;
      if (off > limit && reverses && (after->second - before->second).norm() < off) {
        spikes.push_back(frame);
      }
    }
    for (const int frame : spikes) {
      positions_.erase(frame);
      notes_.erase(frame);
    }
  }

  // Where the search box is for `frame`: on the last good position, or, following extreme motion (auto-track's own
  // features), on the prediction. Every result must fall inside it.
  [[nodiscard]] Vec2 box_centre(int frame) const {
    // Extreme is fast per frame: a slow feature's move extrapolated over a long gap is not a reason to look elsewhere.
    const double gap = std::abs(frame - last_good_.frame);
    const bool extreme = options_.follow_motion && (std::abs(velocity_.x()) > 0.5 * search_half_.x() ||
                                                    std::abs(velocity_.y()) > 0.5 * search_half_.y());
    return (extreme ? Vec2(last_good_.position + velocity_ * gap) : last_good_.position) + sequence_.search_offset;
  }
  // The centre of the box a lost feature is looked for in on `frame`: the predictor's answer when there is one (a
  // rigid object's motion knows where the feature went while it was covered), else the usual box.
  [[nodiscard]] Vec2 reacquire_centre(int frame) const {
    if (options_.predict) {
      if (const std::optional<Vec2> predicted = options_.predict(tracker_.id, frame);
          predicted && predicted->allFinite()) {
        return *predicted + sequence_.search_offset;
      }
    }
    return box_centre(frame);
  }
  [[nodiscard]] bool inside_box(int frame, const Vec2& position, double scale = 1.0, double margin = 0.0) const {
    return inside_box_at(box_centre(frame), position, scale, margin);
  }
  [[nodiscard]] bool inside_box_at(const Vec2& centre, const Vec2& position, double scale = 1.0,
                                   double margin = 0.0) const {
    return std::abs(position.x() - centre.x()) <= scale * search_half_.x() - margin &&
           std::abs(position.y() - centre.y()) <= scale * search_half_.y() - margin;
  }

  const Tracker& tracker_;
  std::span<const GrayImage> frames_;
  const DriverOptions& options_;
  PassPlan plan_;
  int step_;
  SequenceOptions sequence_;
  // The match on a frame the pass stopped at because only the way back disagreed (kForwardBackward).
  struct Suspect {
    int frame = 0;
    Vec2 position = Vec2::Zero();
    FrameNote note;
  };
  std::optional<Suspect> suspect_;

  // The way back can land on a neighbouring texture while the way forward found the feature: the match is kept when
  // the feature was picked up again on the very next frame and the match sits on the line between the frames either
  // side, within the forward-backward limit itself.
  [[nodiscard]] bool keep_suspect(const Suspect& suspect, int stopped, const Anchor& again) const {
    if (suspect.frame != stopped || again.frame != stopped + step_ || last_good_.frame != stopped - step_) {
      return false;
    }
    const Vec2 line = 0.5 * (last_good_.position + again.position);
    return (suspect.position - line).norm() <= options_.max_forward_backward_px;
  }

  Anchor last_good_;
  Vec2 velocity_ = Vec2::Zero();
  Vec2 search_half_ = Vec2::Zero();
  Positions positions_;
  Notes notes_;
};

bool is_anchor_state(TrackerState state) {
  return state == TrackerState::kStart || state == TrackerState::kUserKey ||
         state == TrackerState::kEnd;
}

void add_invalid(std::vector<FrameRange>& ranges, int frame) {
  if (!ranges.empty() && ranges.back().last + 1 == frame) {
    ranges.back().last = frame;
  } else {
    ranges.push_back(FrameRange{.first = frame, .last = frame});
  }
}

}  // namespace

Result<DriverReport> run_tracker(Tracker& tracker, std::span<const GrayImage> frames,
                                 const DriverOptions& options) {
  if (frames.empty()) {
    return Error{"no frames to track through"};
  }
  const int frame_count = static_cast<int>(frames.size());
  std::vector<Anchor> anchors;
  bool has_start = false;
  bool has_end = false;
  for (const auto& [frame, sample] : tracker.samples()) {
    if (!is_anchor_state(sample.state)) {
      continue;
    }
    if (frame < 0 || frame >= frame_count) {
      return Error{"tracker " + std::to_string(tracker.id) + " has an anchor on frame " +
                   std::to_string(frame) + ", outside the " + std::to_string(frame_count) +
                   " frames given"};
    }
    has_start = has_start || sample.state == TrackerState::kStart;
    has_end = has_end || sample.state == TrackerState::kEnd;
    anchors.push_back(Anchor{.frame = frame, .position = sample.position});
  }
  if (anchors.empty()) {
    return Error{"tracker " + std::to_string(tracker.id) +
                 " has no start, key or end to track from"};
  }
  const bool forward = options.direction != TrackDirection::kBackward;
  const bool backward = options.direction != TrackDirection::kForward;

  DriverReport report;
  // Blend, write and mark one stretch of frames strictly between `first` and `last` anchors (or
  // up to and including a range end when that side has no anchor).
  const auto write = [&](int lo, int hi, const Anchor* before, const Anchor* after,
                         const Positions& from_before, const Positions& from_after) {
    std::vector<int> holes;
    for (int frame = lo; frame <= hi; ++frame) {
      const auto f = from_before.find(frame);
      const auto b = from_after.find(frame);
      if (f != from_before.end() && b != from_after.end()) {
        const double span = after->frame - before->frame;
        const double w = (after->frame - frame) / span;
        report.max_pass_disagreement_px =
            std::max(report.max_pass_disagreement_px, (f->second - b->second).norm());
        tracker.set_tracked(frame, w * f->second + (1.0 - w) * b->second);
        ++report.tracked;
      } else if (f != from_before.end() || b != from_after.end()) {
        tracker.set_tracked(frame, f != from_before.end() ? f->second : b->second);
        ++report.tracked;
      } else {
        // Keep a straight-line guess as the hint an invalid sample carries.
        Vec2 hint = before != nullptr ? before->position : after->position;
        if (before != nullptr && after != nullptr) {
          const double t =
              static_cast<double>(frame - before->frame) / (after->frame - before->frame);
          hint = (1.0 - t) * before->position + t * after->position;
        }
        tracker.set_tracked(frame, hint);
        tracker.invalidate(frame);
        add_invalid(report.invalid, frame);
        holes.push_back(frame);
      }
    }
    // A frame lost between results is shown between them, not on the line between the anchors: with a start and no
    // end that line is the start itself, and the mark would jump there and back.
    for (const int frame : holes) {
      if (const auto between = tracker.between_results(frame)) {
        tracker.set_tracked(frame, *between);
        tracker.invalidate(frame);
      }
    }
  };
  Notes all_notes;
  const auto run = [&](const PassPlan& plan) {
    Pass pass(tracker, frames, options, plan);
    pass.run(report.stops);
    for (const auto& [frame, note] : pass.notes()) {
      // Where two passes saw a frame, the worse view is the one kept.
      const auto have = all_notes.find(frame);
      if (have == all_notes.end() || note.score < have->second.score) {
        all_notes[frame] = note;
      }
    }
    return pass.positions();
  };

  if (!has_start && backward && anchors.front().frame > 0) {
    const Positions back = run(PassPlan{.from = anchors.front(), .to = 0, .to_anchor = {}});
    write(0, anchors.front().frame - 1, nullptr, &anchors.front(), {}, back);
  }
  for (std::size_t i = 0; i + 1 < anchors.size(); ++i) {
    const Anchor& a = anchors[i];
    const Anchor& b = anchors[i + 1];
    if (b.frame - a.frame < 2) {
      continue;
    }
    Positions ahead;
    Positions back;
    if (forward) {
      ahead = run(PassPlan{.from = a, .to = b.frame, .to_anchor = b.position});
    }
    if (backward) {
      back = run(PassPlan{.from = b, .to = a.frame, .to_anchor = a.position});
    }
    write(a.frame + 1, b.frame - 1, &a, &b, ahead, back);
  }
  if (!has_end && forward && anchors.back().frame < frame_count - 1) {
    const Positions ahead =
        run(PassPlan{.from = anchors.back(), .to = frame_count - 1, .to_anchor = {}});
    write(anchors.back().frame + 1, frame_count - 1, &anchors.back(), nullptr, ahead, {});
  }
  for (const auto& [frame, note] : all_notes) {
    const auto sample = tracker.sample(frame);
    if (sample.has_value() && sample->state == TrackerState::kTracked && tracker.usable(frame)) {
      tracker.quality[frame] = std::clamp(note.score, 0.0, 1.0);
      if (note.sigma_px > 0.0) {
        tracker.sigma_px[frame] = note.sigma_px;
      }
    }
  }
  return report;
}

namespace {

/// A bare tracker with the boxes in force on `frame` (the key's own when it carries them).
Tracker probe_like(const Tracker& tracker, int frame) {
  Tracker probe;
  probe.id = tracker.id;
  probe.pattern = tracker.pattern_at(frame);
  probe.search = tracker.search_at(frame);
  probe.mode = tracker.mode;
  probe.channel = tracker.channel;
  return probe;
}

}  // namespace

Result<StepResult> step_tracker(const Tracker& tracker, int from, bool forward,
                                std::span<const GrayImage> frames, const DriverOptions& options) {
  const auto here = tracker.sample(from);
  if (!here.has_value() || here->state == TrackerState::kInvalid) {
    return Error{"tracker " + std::to_string(tracker.id) + " has no position on frame " +
                 std::to_string(from) + " to step from"};
  }
  const int to = from + (forward ? 1 : -1);
  if (from < 0 || from >= static_cast<int>(frames.size()) || to < 0 || to >= static_cast<int>(frames.size())) {
    return Error{std::string("there is no frame to step ") + (forward ? "forward" : "back") + " to"};
  }
  Tracker probe = probe_like(tracker, from);
  if (forward) {
    probe.set_start(from, here->position);
  } else {
    probe.set_end(from, here->position);
  }
  // The pass is stopped by the flag as soon as the frame asked for has been matched, so frames that
  // are read beyond it are not matched.
  std::atomic<bool> done{false};
  StepResult result;
  DriverOptions step = options;
  step.direction = forward ? TrackDirection::kForward : TrackDirection::kBackward;
  step.reacquire = false;
  step.cancel = &done;
  step.on_sample = [&](int id, int frame, const Vec2& position, double score, double fb) {
    if (options.on_sample) {
      options.on_sample(id, frame, position, score, fb);
    }
    if (frame == to) {
      result.score = score;
      done = true;
    }
  };
  auto run = run_tracker(probe, forward ? frames.first(static_cast<std::size_t>(to) + 1)
                                        : frames.first(static_cast<std::size_t>(from) + 1),
                         step);
  if (!run.ok()) {
    return run.error();
  }
  const auto found = probe.sample(to);
  if (found.has_value() && found->state == TrackerState::kTracked) {
    result.found = true;
    result.position = found->position;
  }
  // Validate against the good frame ahead: match its pattern into this frame, near where the step put
  // it. Two matches that agree are averaged (by score); two that do not are not a measurement of this
  // frame, and the step is refused instead of leaving a bump.
  if (result.found && tracker.mode == TrackerMode::kPattern) {
    if (const auto ahead = validation_frame(tracker, to, forward);
        ahead.has_value() && *ahead >= 0 && *ahead < static_cast<int>(frames.size()) &&
        to < static_cast<int>(frames.size()) && frames[static_cast<std::size_t>(*ahead)].width > 0) {
      const Vec2 anchor_position = tracker.sample(*ahead)->position;
      const TrackerRegion pattern_box = tracker.pattern_at(from);
      const Vec2 offset(pattern_box.offset_x, pattern_box.offset_y);
      ZnccOptions z;
      z.pattern_half_width = std::max(2, static_cast<int>(std::lround(pattern_box.half_width)));
      z.pattern_half_height = std::max(2, static_cast<int>(std::lround(pattern_box.half_height)));
      z.search_half_width = 3;
      z.search_half_height = 3;
      z.min_score = 0.8;  // a frame far away looks different: only a clear match counts as a check
      const ZnccMatch other =
          match_zncc(frames[static_cast<std::size_t>(*ahead)], anchor_position + offset,
                     frames[static_cast<std::size_t>(to)], result.position + offset, z);
      if (other.found) {
        const Vec2 there = other.position - offset;
        result.validated_against = *ahead;
        result.disagreement_px = (there - result.position).norm();
        constexpr double kAgree = 1.0;
        if (result.disagreement_px <= kAgree) {
          const double a = std::max(result.score, 1e-3);
          const double b = std::max(other.score, 1e-3);
          result.position = (a * result.position + b * there) / (a + b);
        } else {
          result.found = false;
          result.validated = false;
        }
      }
    }
  }
  return result;
}

Result<int> extend_tracker_backward(Tracker& tracker, std::span<const GrayImage> frames,
                                    const DriverOptions& options) {
  if (tracker.samples().empty() || frames.empty()) {
    return 0;
  }
  const int count = static_cast<int>(frames.size());
  // From the start anchor towards the first frame. The probe has only an end anchor, so the driver
  // tracks it "to the first frame". Every match found is kept, also those beyond a gap where the
  // feature was hidden and picked up again (nothing is made up for the gap itself).
  const auto& [start_frame, start] = *tracker.samples().begin();
  const int from = start_frame;
  if ((start.state != TrackerState::kStart && start.state != TrackerState::kUserKey) || from <= 0 ||
      from >= count) {
    return 0;
  }
  Tracker probe = probe_like(tracker, from);
  probe.set_end(from, start.position);
  DriverOptions backward = options;
  backward.direction = TrackDirection::kBackward;
  auto run = run_tracker(probe, frames.first(static_cast<std::size_t>(from) + 1), backward);
  if (!run.ok()) {
    return run.error();
  }
  std::vector<std::pair<int, Vec2>> found;  // from the lowest frame up
  for (int f = 0; f < from; ++f) {
    const auto s = probe.sample(f);
    if (s.has_value() && s->state == TrackerState::kTracked) {
      found.emplace_back(f, s->position);
    }
  }
  if (found.empty()) {
    return 0;
  }
  tracker.set_start(found.front().first, found.front().second);  // the old start becomes a key
  for (std::size_t i = 1; i < found.size(); ++i) {
    tracker.set_tracked(found[i].first, found[i].second);
  }
  return static_cast<int>(found.size());
}

Result<ExtendReport> extend_tracker(Tracker& tracker, std::span<const GrayImage> frames,
                                    const DriverOptions& options) {
  ExtendReport report;
  if (tracker.samples().empty() || frames.empty()) {
    return report;
  }
  const auto probe_like = [&tracker](int frame) { return librecam::track::probe_like(tracker, frame); };
  const int count = static_cast<int>(frames.size());

  // Backward: from the start anchor towards the first frame.
  {
    const auto added = extend_tracker_backward(tracker, frames, options);
    if (!added.ok()) {
      return added.error();
    }
    report.added_before = added.value();
  }

  // Forward: from the last result, unless the user ended the tracker there or it was lost.
  {
    const auto& [last_frame, last] = *tracker.samples().rbegin();
    const int from = last_frame;
    const Vec2 position = last.position;
    if (last.state != TrackerState::kEnd && last.state != TrackerState::kInvalid && from + 1 < count) {
      Tracker probe = probe_like(from);
      probe.set_start(from, position);
      DriverOptions forward = options;
      forward.direction = TrackDirection::kForward;
      auto run = run_tracker(probe, frames, forward);
      if (!run.ok()) {
        return run.error();
      }
      for (int f = from + 1; f < count; ++f) {
        const auto s = probe.sample(f);
        if (!s.has_value() || s->state != TrackerState::kTracked) {
          break;
        }
        if (tracker.set_tracked(f, s->position)) {
          ++report.added_after;
        }
      }
    }
  }
  return report;
}

namespace {

/// The dead stretches `fill_dead_frames` looks at: (good frame before, good frame after), each holding at most
/// `max_run` dead frames between them.
std::vector<std::pair<int, int>> dead_runs(const Tracker& tracker, const FillOptions& options) {
  std::vector<std::pair<int, int>> out;
  std::optional<int> good;
  for (const auto& [frame, sample] : tracker.samples()) {
    if (sample.state == TrackerState::kInvalid) {
      continue;
    }
    if (good.has_value() && frame - *good > 1 && frame - *good - 1 <= options.max_run) {
      bool all_dead = true;
      for (int f = *good + 1; f < frame && all_dead; ++f) {
        const auto s = tracker.sample(f);
        all_dead = s.has_value() && s->state == TrackerState::kInvalid && !tracker.is_forced_disabled(f);
      }
      if (all_dead) {
        out.emplace_back(*good, frame);
      }
    }
    good = frame;
  }
  return out;
}

}  // namespace

std::vector<int> dead_frame_needs(const Tracker& tracker, const FillOptions& options) {
  std::vector<int> out;
  for (const auto& [before, after] : dead_runs(tracker, options)) {
    for (int f = before; f <= after; ++f) {
      out.push_back(f);
    }
  }
  return out;
}

FillReport fill_dead_frames(Tracker& tracker, std::span<const GrayImage> frames, const FillOptions& options) {
  FillReport report;
  if (tracker.mode != TrackerMode::kPattern) {
    return report;
  }
  const auto usable_frame = [&](int f) {
    return f >= 0 && f < static_cast<int>(frames.size()) && frames[static_cast<std::size_t>(f)].width > 0;
  };
  for (const auto& [first_good, after] : dead_runs(tracker, options)) {
    int before = first_good;  // moves on as frames are filled, so a stretch is mended from its near end
    for (int f = first_good + 1; f < after; ++f) {
      if (!usable_frame(before) || !usable_frame(after) || !usable_frame(f)) {
        report.left.push_back(f);
        continue;
      }
      const Vec2 p_before = tracker.sample(before)->position;
      const Vec2 p_after = tracker.sample(after)->position;
      const double t = static_cast<double>(f - before) / (after - before);
      const Vec2 guess = (1.0 - t) * p_before + t * p_after;
      const auto match_from = [&](int side, const Vec2& at) {
        const TrackerRegion box = tracker.pattern_at(side);
        const Vec2 offset(box.offset_x, box.offset_y);
        ZnccOptions z;
        z.pattern_half_width = std::max(2, static_cast<int>(std::lround(box.half_width)));
        z.pattern_half_height = std::max(2, static_cast<int>(std::lround(box.half_height)));
        z.search_half_width = options.search_half_px;
        z.search_half_height = options.search_half_px;
        z.min_score = options.min_score;
        z.exhaustive = true;
        ZnccMatch m = match_zncc(frames[static_cast<std::size_t>(side)], at + offset,
                                 frames[static_cast<std::size_t>(f)], guess + offset, z);
        m.position -= offset;
        return m;
      };
      const ZnccMatch a = match_from(before, p_before);
      const ZnccMatch b = match_from(after, p_after);
      // Both sides must have found a sub-pixel peak inside the area looked at (not its edge), and the same one.
      const auto good = [&](const ZnccMatch& m) {
        return m.found && m.refined && m.score >= options.min_score &&
               (m.position - guess).cwiseAbs().maxCoeff() < options.search_half_px - 0.5;
      };
      if (!good(a) || !good(b) || (a.position - b.position).norm() > options.max_disagreement_px) {
        report.left.push_back(f);
        continue;
      }
      const Vec2 position = (a.score * a.position + b.score * b.position) / (a.score + b.score);
      if (tracker.set_tracked(f, position)) {
        tracker.quality[f] = std::clamp(std::min(a.score, b.score), 0.0, 1.0);
        report.filled.push_back(f);
        before = f;
      } else {
        report.left.push_back(f);
      }
    }
  }
  return report;
}

std::optional<int> validation_frame(const Tracker& tracker, int to, bool forward, int max_distance) {
  const auto& samples = tracker.samples();
  if (forward) {
    for (auto it = samples.upper_bound(to); it != samples.end() && it->first - to <= max_distance; ++it) {
      if (it->second.state != TrackerState::kInvalid && tracker.is_enabled(it->first)) {
        return it->first;
      }
    }
  } else {
    for (auto it = samples.lower_bound(to); it != samples.begin();) {
      --it;
      if (to - it->first > max_distance) {
        break;
      }
      if (it->second.state != TrackerState::kInvalid && tracker.is_enabled(it->first)) {
        return it->first;
      }
    }
  }
  return std::nullopt;
}

Result<SpanResult> track_span(const Tracker& tracker, int from, bool forward,
                              std::span<const GrayImage> frames, const DriverOptions& options) {
  const auto here = tracker.sample(from);
  if (!here.has_value() || here->state == TrackerState::kInvalid) {
    return Error{"tracker " + std::to_string(tracker.id) + " has no position on frame " +
                 std::to_string(from) + " to track from"};
  }
  if (from < 0 || from >= static_cast<int>(frames.size())) {
    return Error{"frame " + std::to_string(from) + " is not in the sequence"};
  }
  SpanResult out;
  // The key ahead, if any: the next start, key or end in the direction of travel.
  std::optional<std::pair<int, Vec2>> key;
  {
    const auto& samples = tracker.samples();
    const auto is_key = [](TrackerState s) {
      return s == TrackerState::kStart || s == TrackerState::kUserKey || s == TrackerState::kEnd;
    };
    if (forward) {
      for (auto it = samples.upper_bound(from); it != samples.end(); ++it) {
        if (is_key(it->second.state)) {
          key = std::make_pair(it->first, it->second.position);
          break;
        }
      }
    } else {
      for (auto it = samples.lower_bound(from); it != samples.begin();) {
        --it;
        if (is_key(it->second.state)) {
          key = std::make_pair(it->first, it->second.position);
          break;
        }
      }
    }
  }
  if (key.has_value()) {
    out.next_anchor = key->first;
    if (key->first >= static_cast<int>(frames.size()) && forward) {
      return Error{"the frames the track runs through are not available up to frame " +
                   std::to_string(key->first)};
    }
    if (std::abs(key->first - from) <= 1) {
      out.reached_anchor = true;  // the key is the next frame: nothing lies between
      out.closure_px = (here->position - key->second).norm();
      return out;
    }
  }
  // A scratch tracker holding only the two anchors: the driver tracks between them (or to the end of the
  // frames) and the real tracker, and its keys, are never written.
  Tracker probe = probe_like(tracker, from);
  DriverOptions run = options;
  if (forward) {
    probe.set_start(from, here->position);
    if (key.has_value()) {
      probe.set_end(key->first, key->second);
    }
    run.direction = TrackDirection::kForward;
  } else {
    probe.set_end(from, here->position);
    if (key.has_value()) {
      probe.set_start(key->first, key->second);
    }
    run.direction = TrackDirection::kBackward;
  }
  const std::size_t needed = forward ? (key.has_value() ? static_cast<std::size_t>(key->first) + 1 : frames.size())
                                     : static_cast<std::size_t>(from) + 1;
  auto report = run_tracker(probe, frames.first(std::min(needed, frames.size())), run);
  if (!report.ok()) {
    return report.error();
  }
  const int lo = std::min(from, key.has_value() ? key->first : from);
  const int hi = std::max(from, key.has_value() ? key->first : from);
  for (const auto& [frame, sample] : probe.samples()) {
    if (sample.state != TrackerState::kTracked) {
      continue;
    }
    const bool inside = key.has_value() ? (frame > lo && frame < hi)
                                        : (forward ? frame > from : frame < from);
    if (inside) {
      out.positions[frame] = sample.position;
      if (const auto q = probe.quality.find(frame); q != probe.quality.end()) {
        out.scores[frame] = q->second;
      }
    }
  }
  for (const StopEvent& stop : report.value().stops) {
    out.stop = stop.reason;
    out.stop_frame = stop.frame;
    if (stop.reason == StopReason::kReachedAnchor) {
      out.reached_anchor = true;
      out.closure_px = stop.closure_px;
    }
  }
  return out;
}

}  // namespace librecam::track
