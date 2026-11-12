#include "timeline/timeline_panel.hpp"

#include <algorithm>
#include <cmath>

namespace LibreCam {

namespace {

using librecam::FrameRange;

bool covers(const std::vector<FrameRange>& ranges, int frame) {
  return std::any_of(ranges.begin(), ranges.end(),
                     [frame](const FrameRange& r) { return frame >= r.first && frame <= r.last; });
}

// The runs of [first, last] where `state(frame)` is true, as inclusive ranges.
template <typename Predicate>
std::vector<FrameRange> runs(int first, int last, Predicate state) {
  std::vector<FrameRange> out;
  int start = 0;
  bool open = false;
  for (int f = first; f <= last; ++f) {
    if (state(f)) {
      if (!open) {
        start = f;
        open = true;
      }
    } else if (open) {
      out.push_back({start, f - 1});
      open = false;
    }
  }
  if (open) out.push_back({start, last});
  return out;
}

}  // namespace

TimelinePanel::TimelinePanel(librecam::SelectionModel& selection) : selection_(selection) {}

void TimelinePanel::setSequence(int firstFrame, int lastFrame) {
  seqFirst_ = firstFrame;
  seqLast_ = std::max(firstFrame, lastFrame);
  playFirst_ = seqFirst_;
  playLast_ = seqLast_;
  playhead_ = std::clamp(playhead_, playFirst_, playLast_);
}

void TimelinePanel::setTrackers(const std::vector<librecam::Tracker>& trackers) {
  lanes_.clear();
  lanes_.reserve(trackers.size());
  for (const librecam::Tracker& t : trackers) {
    Lane lane;
    lane.trackerId = t.id;
    if (!t.samples().empty()) {
      lane.first = t.samples().begin()->first;
      lane.last = t.samples().rbegin()->first;
    }
    for (const auto& [frame, sample] : t.samples()) {
      if (sample.state == librecam::TrackerState::kUserKey ||
          sample.state == librecam::TrackerState::kStart ||
          sample.state == librecam::TrackerState::kEnd) {
        lane.keys.push_back(frame);
      }
    }
    lane.disabled = t.disabled();
    lane.forcedDisabled = t.forced_disabled();
    lane.forcedEnabled = t.forced_enabled();
    lanes_.push_back(std::move(lane));
  }
}

void TimelinePanel::setSolveMarkers(std::vector<TimelineMarker> markers) {
  markers_ = std::move(markers);
  std::sort(markers_.begin(), markers_.end(),
            [](const TimelineMarker& a, const TimelineMarker& b) { return a.frame < b.frame; });
}

void TimelinePanel::setPlaybackRange(int first, int last) {
  playFirst_ = std::clamp(first, seqFirst_, seqLast_);
  playLast_ = std::clamp(last, playFirst_, seqLast_);
  playhead_ = std::clamp(playhead_, playFirst_, playLast_);
}

void TimelinePanel::setPlayhead(int frame) {
  playhead_ = std::clamp(frame, playFirst_, playLast_);
  selection_.select_frame(playhead_);
}

int TimelinePanel::frameAt(double x) const {
  const int frame = static_cast<int>(std::floor(viewFirst_ + x / pixelsPerFrame_));
  return std::clamp(frame, playFirst_, playLast_);
}

void TimelinePanel::scrubTo(double x) {
  setPlayhead(frameAt(x));
}

void TimelinePanel::setView(double firstVisibleFrame, double pixelsPerFrame, double widthPixels) {
  viewFirst_ = firstVisibleFrame;
  pixelsPerFrame_ = std::max(pixelsPerFrame, 1e-6);
  viewWidth_ = std::max(widthPixels, 1.0);
}

double TimelinePanel::xOf(int frame) const {
  return (static_cast<double>(frame) - viewFirst_) * pixelsPerFrame_;
}

std::vector<RulerTick> TimelinePanel::ruler(double minLabelPixels) const {
  std::vector<RulerTick> ticks;
  const int firstFrame = static_cast<int>(std::floor(viewFirst_));
  const int lastFrame = static_cast<int>(std::ceil(viewFirst_ + viewWidth_ / pixelsPerFrame_));
  // The smallest step of the form 1, 2 or 5 times a power of ten whose labels keep their distance.
  int step = 1;
  const double target = minLabelPixels / pixelsPerFrame_;
  double magnitude = std::pow(10.0, std::floor(std::log10(std::max(target, 1.0))));
  for (const double m : {1.0, 2.0, 5.0, 10.0}) {
    if (m * magnitude >= target) {
      step = std::max(1, static_cast<int>(m * magnitude));
      break;
    }
  }
  for (int f = firstFrame - (firstFrame % step + step) % step; f <= lastFrame; f += step) {
    if (f < seqFirst_ || f > seqLast_) continue;
    RulerTick tick;
    tick.frame = f;
    tick.major = true;
    tick.label = std::to_string(f);
    ticks.push_back(tick);
  }
  return ticks;
}

void TimelinePanel::appendSegments(std::size_t row, const Lane& lane, TimelineDrawList& out) const {
  if (lane.last < lane.first) return;
  const int visibleFirst = std::max(lane.first, static_cast<int>(std::floor(viewFirst_)));
  const int visibleLast =
      std::min(lane.last, static_cast<int>(std::ceil(viewFirst_ + viewWidth_ / pixelsPerFrame_)));
  if (visibleFirst > visibleLast) return;
  const auto state = [&](int f) {
    if (covers(lane.forcedDisabled, f)) return 0;
    if (covers(lane.forcedEnabled, f)) return 2;
    return covers(lane.disabled, f) ? 1 : 3;
  };
  const int r = static_cast<int>(row);
  for (const FrameRange& run :
       runs(visibleFirst, visibleLast, [&](int f) { return state(f) == 3 || state(f) == 2; })) {
    out.segments.push_back({r, run.first, run.last, SegmentKind::kLifespan});
  }
  for (const FrameRange& run :
       runs(visibleFirst, visibleLast, [&](int f) { return state(f) == 1; })) {
    out.segments.push_back({r, run.first, run.last, SegmentKind::kDisabled});
  }
  for (const FrameRange& run :
       runs(visibleFirst, visibleLast, [&](int f) { return state(f) == 0; })) {
    out.segments.push_back({r, run.first, run.last, SegmentKind::kForcedDisabled});
  }
  for (const FrameRange& run :
       runs(visibleFirst, visibleLast, [&](int f) { return state(f) == 2; })) {
    out.segments.push_back({r, run.first, run.last, SegmentKind::kForcedEnabled});
  }
  for (const int key : lane.keys) {
    if (key >= visibleFirst && key <= visibleLast) out.keys.push_back({r, key});
  }
}

TimelineDrawList TimelinePanel::drawList(std::size_t scrollRows, std::size_t visibleRows) const {
  TimelineDrawList out;
  out.playhead = playhead_;
  const std::size_t end = std::min(lanes_.size(), scrollRows + visibleRows);
  const int selected = selectedLane();
  for (std::size_t row = scrollRows; row < end; ++row) {
    out.visibleRows.push_back(static_cast<int>(row));
    appendSegments(row, lanes_[row], out);
    if (static_cast<int>(row) == selected) out.highlightedRow = selected;
  }
  const int viewLast = static_cast<int>(std::ceil(viewFirst_ + viewWidth_ / pixelsPerFrame_));
  for (const TimelineMarker& m : markers_) {
    if (m.frame >= static_cast<int>(std::floor(viewFirst_)) && m.frame <= viewLast)
      out.markers.push_back(m);
  }
  return out;
}

bool TimelinePanel::selectLane(std::size_t row) {
  if (row >= lanes_.size()) return false;
  selection_.select_track(lanes_[row].trackerId);
  return true;
}

int TimelinePanel::selectedLane() const {
  const auto track = selection_.selected_track();
  if (!track) return -1;
  for (std::size_t i = 0; i < lanes_.size(); ++i) {
    if (lanes_[i].trackerId == *track) return static_cast<int>(i);
  }
  return -1;
}

int TimelinePanel::trackerIdOfLane(std::size_t row) const {
  return row < lanes_.size() ? lanes_[row].trackerId : -1;
}

}  // namespace LibreCam
