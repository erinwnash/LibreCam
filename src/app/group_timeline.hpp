#pragma once

#include <QColor>
#include <QString>
#include <QWidget>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "track_timeline.hpp"

namespace LibreCam {

/// One track inside a group of the tracks panel, as its own row: where it has usable frames and its keys.
struct TimelineTrack {
  int id = 0;
  QString name;
  std::vector<std::pair<int, int>> ranges;  ///< unbroken runs of usable frames, first..last
  std::vector<int> keys;                    ///< frames the user decided (keys, start, end)
  bool off = false;     ///< switched off for the solve
  bool hidden = false;  ///< not drawn on the plate (eye, filter)
};

/// A row of the tracks panel: a named set of tracks with one colour, how many tracks are alive on
/// each frame, and whether its markers are shown on the plate. Unfolded, its tracks follow one per row.
struct TimelineGroup {
  int id = 0;
  QString name;
  QColor colour;
  bool visible = true;
  int tracks = 0;
  std::vector<int> coverage;  ///< live tracks on each frame, index 0 is the first frame of the range
  std::vector<int> births;    ///< frames on which a track of the group starts
  std::vector<TimelineTrack> members;
};

/// The bottom panel: the tracks as groups with colour and an eye, beside a timeline with one row per
/// group showing how many of its tracks are alive over time, the playhead with its frame number, the
/// cache band and the work range, and, at the top, the frames of the selected track (keys, matched,
/// filled in, lost). Each group unfolds (its arrow) into one row per track, scrolled with the wheel.
/// Click or drag on the timeline to go to a frame. It can be made as short as the frame axis alone.
class GroupTimeline : public QWidget {
  Q_OBJECT

 public:
  explicit GroupTimeline(QWidget* parent = nullptr);
  void setRange(int first, int last);
  void setCurrent(int frame);
  /// The frames of the selected track, drawn as the top row; nothing clears it.
  void setData(std::optional<TimelineData> data);
  void setWorkRange(std::optional<std::pair<int, int>> range);
  void setCachedFrames(std::vector<int> frames);
  /// Frames with too few live points for a solve: marked red on the axis (a thin band above the cache band).
  void setThinFrames(std::vector<int> frames);
  void setGroups(std::vector<TimelineGroup> groups, int totalTracks);
  /// Groups holding a selected track are marked.
  void setActiveGroups(std::set<int> ids);
  /// The selected tracks are marked on their rows; a single one is scrolled into view.
  void setSelectedTracks(std::set<int> ids);
  [[nodiscard]] QSize sizeHint() const override;
  [[nodiscard]] QSize minimumSizeHint() const override;
  [[nodiscard]] int frameAt(double x) const;
  /// The frames picked in the selected track's strip (drag across them, Shift adds, Ctrl-click toggles one).
  [[nodiscard]] std::vector<int> pickedFrames() const {
    return {m_picked.begin(), m_picked.end()};
  }
  void setPickedFrames(std::set<int> frames);
  /// Untrackable sections (frames, both ends included), drawn hatched across the whole timeline, and the start of one
  /// being marked (drawn as a bracket until its end is marked).
  void setUntrackable(std::vector<std::pair<int, int>> sections, std::optional<int> pendingStart);

 signals:
  void frameRequested(int frame);
  /// Delete: the keys on these frames of every selected point.
  void keysDeleteRequested(std::vector<int> frames);
  /// Switch these frames off (false) or back on (true) for every selected point.
  void framesEnableRequested(std::vector<int> frames, bool enabled);
  /// Split the picked stretch of the selected point into a new point.
  void splitRequested(std::vector<int> frames);
  /// Fill the picked frames of every selected point from its keys with a smooth curve.
  void fillRequested(std::vector<int> frames);
  /// Mend the selected points' frames left dead between good ones (matched again from both sides).
  void fillDeadRequested();
  /// Untrackable sections, at the playhead: a section starts here, ends here, or the one here is removed.
  void untrackableStartRequested();
  void untrackableEndRequested();
  void untrackableRemoveRequested();
  void groupVisibilityChanged(int groupId, bool visible);
  /// A group's name was clicked: select its tracks (Shift adds them to the selection).
  void groupClicked(int groupId, bool additive);
  /// A track's name was clicked: select it (Shift adds it, or takes it out when it is selected).
  void trackClicked(int trackId, bool additive);

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;
  bool event(QEvent* event) override;

 private:
  void showPickMenu(const QPoint& global);
  static constexpr int kListWidth = 236;
  static constexpr int kAxisHeight = 26;
  static constexpr int kRowHeight = 26;
  [[nodiscard]] double cellWidth() const;
  [[nodiscard]] double canvasLeft() const {
    return kListWidth + 8;
  }
  /// The y of the top of row `row` (0 is the selected-track strip, then the groups).
  [[nodiscard]] int rowTop(int row) const {
    return kAxisHeight + kRowHeight + row * kRowHeight - m_scroll;
  }
  [[nodiscard]] int rowAt(double y) const;
  [[nodiscard]] int rowCount() const {
    return 1 + static_cast<int>(m_rows.size());
  }
  /// What a row below the selected-track strip shows: a group, or one of its tracks (member >= 0).
  struct RowRef {
    std::size_t group = 0;
    int member = -1;
  };
  /// Lays the rows out again from the groups and which of them are folded.
  void rebuildRows();
  void clampScroll();

  int m_first = 0;
  int m_last = 0;
  int m_current = 0;
  int m_scroll = 0;
  bool m_scrubbing = false;
  std::set<int> m_picked;       ///< Frames picked in row 0.
  std::set<int> m_pickedBase;   ///< What was picked before the drag in progress (kept when Shift is held).
  int m_pickFrom = 0;
  bool m_picking = false;
  int m_totalTracks = 0;
  std::optional<TimelineData> m_data;
  std::optional<std::pair<int, int>> m_work;
  std::vector<int> m_cached;
  std::vector<int> m_thin;
  std::vector<std::pair<int, int>> m_untrackable;
  std::optional<int> m_untrackableStart;
  std::vector<TimelineGroup> m_groups;
  std::vector<RowRef> m_rows;
  std::set<int> m_folded;  ///< groups shown as one row; the others list their tracks
  std::set<int> m_active;
  std::set<int> m_selectedTracks;
};

}  // namespace LibreCam
