#pragma once

// Drawing and editing roto masks on the plate (the Mask tool). Works in plate pixels; the plate view hands it the
// mouse and keys while the tool is on and asks it to paint. Every finished edit is reported through a callback as
// the whole changed shape, keyed on the frame being shown, for the window to store as one undoable step.
//
//  - Click empty plate to start a shape: each click adds a corner, a drag while placing a point pulls out smooth
//    handles. Click the first point, double-click or press Enter to close it (three points or more); Backspace
//    takes back the last point, Escape drops the shape being drawn.
//  - Drag a point to move it, or one of the selected point's handles to bend the curve (the opposite handle turns
//    with it; hold Alt to break them apart). Drag inside a shape to move all of it. Ctrl+click on the outline of the
//    selected shape adds a point there; Delete removes the selected point.

#include <QPointF>
#include <QString>
#include <functional>
#include <optional>
#include <vector>

#include "librecam/roto.hpp"

class QPainter;

namespace LibreCam {

class RotoOverlay {
 public:
  struct Callbacks {
    std::function<void(std::vector<librecam::RotoVertex>)> created;  ///< A shape was closed.
    std::function<void(librecam::RotoShape)> edited;                 ///< A shape changed on the shown frame.
    std::function<void(int)> picked;                                 ///< A shape was selected (-1: none).
    std::function<void(QString)> hint;
  };
  void setCallbacks(Callbacks callbacks) {
    m_cb = std::move(callbacks);
  }
  void setShapes(std::vector<librecam::RotoShape> shapes, int frame);
  void setSelected(int id);
  [[nodiscard]] int selected() const noexcept {
    return m_selected;
  }
  [[nodiscard]] bool drawing() const noexcept {
    return !m_draft.empty();
  }
  /// Drops a shape being drawn and any drag.
  void reset();

  /// `pixelsPerPlatePixel`: the zoom, so the grab distance stays the same on screen.
  bool press(const QPointF& plate, Qt::KeyboardModifiers mods, double pixelsPerPlatePixel);
  bool move(const QPointF& plate, Qt::KeyboardModifiers mods);
  bool release(const QPointF& plate);
  bool doubleClick();
  bool key(int key);
  /// Whether `key` would be used now (drawing a shape, or a point selected): the view then takes it before the
  /// window's shortcuts (Delete and Backspace also delete points).
  [[nodiscard]] bool wantsKey(int key) const;
  /// `toWidget` maps plate pixels to the widget.
  void paint(QPainter& painter, const std::function<QPointF(const librecam::Vec2&)>& toWidget, bool active) const;

 private:
  enum class Drag { kNone, kDraftHandle, kPoint, kHandleIn, kHandleOut, kShape };
  [[nodiscard]] librecam::RotoShape* find(int id);
  [[nodiscard]] const librecam::RotoShape* find(int id) const;
  void commit(const librecam::RotoShape& shape);
  void closeDraft();

  Callbacks m_cb;
  std::vector<librecam::RotoShape> m_shapes;
  int m_frame = 0;
  int m_selected = -1;
  int m_vertex = -1;  ///< Selected point of the selected shape.
  std::vector<librecam::RotoVertex> m_draft;
  std::optional<QPointF> m_hover;
  Drag m_drag = Drag::kNone;
  bool m_breakHandles = false;
  QPointF m_dragFrom;
  bool m_moved = false;
  librecam::RotoShape m_before;  ///< The shape as the drag started.
  double m_grab = 8.0;           ///< Grab distance, plate pixels.
};

}  // namespace LibreCam
