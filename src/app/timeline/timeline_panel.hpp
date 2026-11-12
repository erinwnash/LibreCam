// Timeline panel model (chunk S08 08H): the frame ruler, the playback range, one lane per tracker
// showing its lifespan, keyframes and enable/disable ranges, solve-state markers and the playhead.
// It is plain C++ with no Qt, so it is tested headless; the Qt widget only paints what it hands
// out. Drawing is virtualised: `drawList` produces rectangles for the lanes in view only, so ten
// thousand trackers cost no more than a screenful.
//
// The panel shares its selection with every other panel through the SelectionModel: picking a lane
// selects that tracker everywhere, picking a frame selects the frame, and selecting either from
// another panel highlights it here.

#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "librecam/tracker.hpp"
#include "model/selection.hpp"

namespace LibreCam {

/// What a drawn rectangle means.
enum class SegmentKind {
  kLifespan,        ///< Frames the tracker is on and usable.
  kDisabled,        ///< Frames inside its life that are off.
  kForcedDisabled,  ///< Off by a person's decision (beats proposals).
  kForcedEnabled,   ///< On by a person's decision against a proposal.
};

struct TimelineSegment {
  int row = 0;    ///< Lane index (not the screen row).
  int first = 0;  ///< Inclusive frames.
  int last = 0;
  SegmentKind kind = SegmentKind::kLifespan;
};

struct TimelineKeyMark {
  int row = 0;
  int frame = 0;
};

struct TimelineMarker {
  int frame = 0;
  std::string stage;  ///< Solve stage that finished at this frame ("track", "solve", ...).
};

struct RulerTick {
  int frame = 0;
  bool major = false;
  std::string label;  ///< Only major ticks carry a label.
};

/// What to paint for the lanes and frames in view.
struct TimelineDrawList {
  std::vector<TimelineSegment> segments;
  std::vector<TimelineKeyMark> keys;
  std::vector<TimelineMarker> markers;  ///< Markers in the visible frame span.
  std::vector<int> visibleRows;         ///< Lanes in view, in order.
  int highlightedRow = -1;              ///< The lane of the selected tracker when in view.
  int playhead = 0;
};

class TimelinePanel {
 public:
  /// The panel reads and writes the application's shared selection.
  explicit TimelinePanel(librecam::SelectionModel& selection);

  // ---- The sequence and the trackers. ----
  void setSequence(int firstFrame, int lastFrame);
  void setTrackers(const std::vector<librecam::Tracker>& trackers);
  void setSolveMarkers(std::vector<TimelineMarker> markers);
  [[nodiscard]] std::size_t laneCount() const noexcept {
    return lanes_.size();
  }

  // ---- Playback range (the open bounds the playhead moves in) and the playhead. ----
  /// Clamped to the sequence; first never exceeds last.
  void setPlaybackRange(int first, int last);
  [[nodiscard]] int playbackFirst() const noexcept {
    return playFirst_;
  }
  [[nodiscard]] int playbackLast() const noexcept {
    return playLast_;
  }
  /// Moves the playhead, clamped to the playback range. Selects the frame.
  void setPlayhead(int frame);
  [[nodiscard]] int playhead() const noexcept {
    return playhead_;
  }
  /// The frame under a horizontal pixel position: scrubbing. Clamped to the playback range.
  [[nodiscard]] int frameAt(double x) const;
  void scrubTo(double x);

  // ---- The view. ----
  /// `firstVisibleFrame` is at x = 0; each frame is `pixelsPerFrame` wide (> 0).
  void setView(double firstVisibleFrame, double pixelsPerFrame, double widthPixels);
  [[nodiscard]] double xOf(int frame) const;
  /// Ruler ticks across the view, thinned so labels keep at least `minLabelPixels` apart.
  [[nodiscard]] std::vector<RulerTick> ruler(double minLabelPixels = 60.0) const;

  // ---- Lanes. ----
  /// Lanes whose rows fall in [scrollRows, scrollRows + visibleRows).
  [[nodiscard]] TimelineDrawList drawList(std::size_t scrollRows, std::size_t visibleRows) const;
  /// Selects the tracker of a lane (the same selection every panel reads). False if out of range.
  bool selectLane(std::size_t row);
  /// The lane of the currently selected tracker, or -1.
  [[nodiscard]] int selectedLane() const;
  [[nodiscard]] int trackerIdOfLane(std::size_t row) const;

 private:
  struct Lane {
    int trackerId = 0;
    int first = 0;
    int last = -1;  ///< last < first: no samples.
    std::vector<int> keys;
    std::vector<librecam::FrameRange> disabled;
    std::vector<librecam::FrameRange> forcedDisabled;
    std::vector<librecam::FrameRange> forcedEnabled;
  };

  void appendSegments(std::size_t row, const Lane& lane, TimelineDrawList& out) const;

  librecam::SelectionModel& selection_;
  std::vector<Lane> lanes_;
  std::vector<TimelineMarker> markers_;
  int seqFirst_ = 0;
  int seqLast_ = 0;
  int playFirst_ = 0;
  int playLast_ = 0;
  int playhead_ = 0;
  double viewFirst_ = 0.0;
  double pixelsPerFrame_ = 4.0;
  double viewWidth_ = 1000.0;
};

}  // namespace LibreCam
