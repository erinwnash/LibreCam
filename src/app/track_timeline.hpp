#pragma once

#include <QString>
#include <QWidget>
#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "librecam/tracker.hpp"

namespace LibreCam {

/// What the timeline draws for the track being edited: the state of each frame.
struct TimelineData {
  QString name;
  std::map<int, librecam::TrackerState> states;
  std::vector<librecam::FrameRange> disabled;
  /// Lost frames made stale by a key edit (they are to be tracked again); drawn apart from the real losses.
  std::set<int> outdated;
};

/// Frame strip for the one track being edited, and nothing for the others: a cell per frame
/// coloured by what is there (key, tracked, filled in, lost), switched-off frames hatched, and the
/// current frame. Click or drag to go to a frame.
class TrackTimeline : public QWidget {
  Q_OBJECT

 public:
  explicit TrackTimeline(QWidget* parent = nullptr);
  void setRange(int first, int last);
  void setCurrent(int frame);
  void setData(std::optional<TimelineData> data);
  /// The work range (in and out frames, inclusive): drawn with the frames outside it dimmed.
  void setWorkRange(std::optional<std::pair<int, int>> range);
  /// Frames held in the cache, drawn as a thin band under the axis so caching is visible.
  void setCachedFrames(std::vector<int> frames);
  [[nodiscard]] QSize sizeHint() const override;
  /// The frame under an x position of the widget (clamped to the range); for tests and clicks.
  [[nodiscard]] int frameAt(double x) const;

 signals:
  void frameRequested(int frame);

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;

 private:
  [[nodiscard]] double cellWidth() const;
  int m_first = 0;
  int m_last = 0;
  int m_current = 0;
  std::optional<TimelineData> m_data;
  std::optional<std::pair<int, int>> m_work;
  std::vector<int> m_cached;
};

}  // namespace LibreCam
