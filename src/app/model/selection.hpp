// Selection model shared by all panels (chunk S08 08I): one instance lives in the main window and
// is handed out to every pane so that a frame picked in the timeline, a tracker chosen in the image
// viewer and a point inspected through the properties pane are all the same selection. Panels call
// the selection instead of keeping their own copy so that highlighting stays consistent app-wide
// and a property edit can be tied to the single picked item.
//
// A pick is a single item at a time: selecting a new thing in any panel drops the other kinds so a
// panel never inherits a mixed pick left over from another panel.

#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace librecam {

class SelectionModel {
 public:
  enum class Kind : std::uint8_t { kFrame = 1, kTrack = 2, kPoint = 3 };

  [[nodiscard]] std::optional<int> selected_frame() const;
  [[nodiscard]] std::optional<int> selected_track() const;
  [[nodiscard]] std::optional<int> selected_point() const;

  [[nodiscard]] bool has_selection() const noexcept;

  // Replaces the current pick; any other kind is cleared along with it so no two panels disagree on
  // which item is live.
  void select_frame(int frame);
  void select_track(int track);
  void select_point(int id);
  void clear();

  // Notified on the UI thread after every mutation; panes use this to refresh their highlights.
  using Observer = std::function<void()>;
  void observe(Observer listener);

 private:
  void notify();

  int frame_{-1};
  int track_{-1};
  int point_{-1};
  std::vector<Observer> observers_;
};

}  // namespace librecam
