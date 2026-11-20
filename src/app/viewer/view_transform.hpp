#pragma once

// Where the plate is drawn in the viewer: zoom, pan and "follow the track", plus the handles on a
// tracker's pattern and search boxes. Pure geometry with no Qt in it, so it is tested without a
// window and the plate view only forwards to it.
//
// Coordinates: "image" points are continuous plate coordinates (0..width, 0..height; the centre of
// pixel (x, y) is (x + 0.5, y + 0.5)); "widget" points are pixels of the view.

#include <vector>

namespace LibreCam {

struct Point2 {
  double x = 0.0;
  double y = 0.0;
};

struct Rect2 {
  double left = 0.0;
  double top = 0.0;
  double width = 0.0;
  double height = 0.0;
  [[nodiscard]] double right() const noexcept {
    return left + width;
  }
  [[nodiscard]] double bottom() const noexcept {
    return top + height;
  }
  [[nodiscard]] bool contains(Point2 p) const noexcept {
    return p.x >= left && p.x <= right() && p.y >= top && p.y <= bottom();
  }
};

class ViewTransform {
 public:
  static constexpr double kMinZoom = 0.05;  ///< Of the fitted size.
  static constexpr double kMaxZoom = 256.0;

  /// The view and the plate sizes. The zoom and the centre are kept; the centre is re-clamped.
  void set_sizes(double widget_width, double widget_height, double image_width, double image_height);

  /// Whole plate fitted and centred.
  void fit();
  /// One plate pixel per screen pixel, centred on the same point.
  void actual_size();
  void set_zoom(double zoom);
  /// Multiplies the zoom by `factor`, keeping the plate point under `anchor` (a widget point) fixed.
  void zoom_about(Point2 anchor, double factor);
  /// Moves the plate under the mouse by (dx, dy) widget pixels.
  void pan_by(double dx, double dy);
  /// Puts a plate point at the centre of the view.
  void centre_on(Point2 image_point);

  /// 1 is the whole plate fitted to the view.
  [[nodiscard]] double zoom() const noexcept {
    return zoom_;
  }
  [[nodiscard]] bool zoomed_in() const noexcept {
    return zoom_ > 1.0001;
  }
  /// The plate point at the centre of the view.
  [[nodiscard]] Point2 centre() const noexcept {
    return centre_;
  }
  /// Widget pixels per plate pixel.
  [[nodiscard]] double scale() const noexcept;
  /// Where the whole plate lies in the view (it can extend past the view when zoomed in).
  [[nodiscard]] Rect2 image_rect() const noexcept;
  [[nodiscard]] Point2 to_image(Point2 widget) const noexcept;
  [[nodiscard]] Point2 to_widget(Point2 image) const noexcept;

 private:
  [[nodiscard]] double fit_scale() const noexcept;
  void clamp_centre() noexcept;

  double widget_w_ = 1.0;
  double widget_h_ = 1.0;
  double image_w_ = 1.0;
  double image_h_ = 1.0;
  double zoom_ = 1.0;
  Point2 centre_{0.5, 0.5};
};

/// Whether `p` is inside the closed outline `polygon` (even-odd rule: a lasso that crosses itself
/// leaves its loops out). Fewer than three points is no outline and contains nothing.
[[nodiscard]] bool point_in_polygon(const std::vector<Point2>& polygon, Point2 p);

/// The rectangle with these two opposite corners, in either order (a marquee drag).
[[nodiscard]] Rect2 rect_from_corners(Point2 a, Point2 b);

/// Which part of a box a point is on.
enum class BoxHandle {
  kNone,
  kLeft,
  kRight,
  kTop,
  kBottom,
  kTopLeft,
  kTopRight,
  kBottomLeft,
  kBottomRight,
};

/// The handle of `box` within `tolerance` pixels of `p`: corners first, then edges. Only the outline
/// counts, so a point well inside the box is not a handle (the box does not swallow clicks).
[[nodiscard]] BoxHandle hit_box_handle(const Rect2& box, Point2 p, double tolerance);

/// Half sizes of a box centred on `centre` after `handle` has been dragged to `pointer` (plate
/// coordinates). An edge changes one half size, a corner both; the box stays centred.
struct HalfSize {
  double width = 0.0;
  double height = 0.0;
};
[[nodiscard]] HalfSize resized_half(BoxHandle handle, Point2 centre, Point2 pointer, HalfSize current,
                                    double minimum);

/// A box after one side of it has been dragged: its half sizes and where its centre has moved to.
struct BoxShape {
  HalfSize half;
  Point2 centre;
};
/// `handle` dragged to `pointer` with the opposite edge (or corner) held still, so only that side
/// moves: the box changes size and its centre shifts by half the move. `centre` and `current` are
/// the box before the drag.
[[nodiscard]] BoxShape resized_one_sided(BoxHandle handle, Point2 centre, HalfSize current, Point2 pointer,
                                         double minimum);

}  // namespace LibreCam
