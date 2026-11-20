#include "viewer/view_transform.hpp"

#include <algorithm>
#include <cmath>

namespace LibreCam {

void ViewTransform::set_sizes(double widget_width, double widget_height, double image_width,
                              double image_height) {
  const bool new_image = image_width != image_w_ || image_height != image_h_;
  widget_w_ = std::max(1.0, widget_width);
  widget_h_ = std::max(1.0, widget_height);
  image_w_ = std::max(1.0, image_width);
  image_h_ = std::max(1.0, image_height);
  if (new_image) {
    fit();
  } else {
    clamp_centre();
  }
}

double ViewTransform::fit_scale() const noexcept {
  return std::min(widget_w_ / image_w_, widget_h_ / image_h_);
}

double ViewTransform::scale() const noexcept {
  return fit_scale() * zoom_;
}

void ViewTransform::fit() {
  zoom_ = 1.0;
  centre_ = {image_w_ / 2.0, image_h_ / 2.0};
}

void ViewTransform::actual_size() {
  zoom_ = std::clamp(1.0 / fit_scale(), kMinZoom, kMaxZoom);
  clamp_centre();
}

void ViewTransform::set_zoom(double zoom) {
  zoom_ = std::clamp(zoom, kMinZoom, kMaxZoom);
  clamp_centre();
}

void ViewTransform::zoom_about(Point2 anchor, double factor) {
  const Point2 before = to_image(anchor);
  zoom_ = std::clamp(zoom_ * factor, kMinZoom, kMaxZoom);
  const double s = scale();
  centre_ = {before.x - (anchor.x - widget_w_ / 2.0) / s, before.y - (anchor.y - widget_h_ / 2.0) / s};
  clamp_centre();
}

void ViewTransform::pan_by(double dx, double dy) {
  const double s = scale();
  centre_.x -= dx / s;
  centre_.y -= dy / s;
  clamp_centre();
}

void ViewTransform::centre_on(Point2 image_point) {
  centre_ = image_point;
  clamp_centre();
}

void ViewTransform::clamp_centre() noexcept {
  const double s = scale();
  // An axis the plate fits inside stays centred; otherwise the centre may reach the plate's edge.
  centre_.x = image_w_ * s <= widget_w_ ? image_w_ / 2.0 : std::clamp(centre_.x, 0.0, image_w_);
  centre_.y = image_h_ * s <= widget_h_ ? image_h_ / 2.0 : std::clamp(centre_.y, 0.0, image_h_);
}

Rect2 ViewTransform::image_rect() const noexcept {
  const double s = scale();
  return {widget_w_ / 2.0 - centre_.x * s, widget_h_ / 2.0 - centre_.y * s, image_w_ * s, image_h_ * s};
}

Point2 ViewTransform::to_image(Point2 widget) const noexcept {
  const double s = scale();
  return {(widget.x - widget_w_ / 2.0) / s + centre_.x, (widget.y - widget_h_ / 2.0) / s + centre_.y};
}

Point2 ViewTransform::to_widget(Point2 image) const noexcept {
  const double s = scale();
  return {(image.x - centre_.x) * s + widget_w_ / 2.0, (image.y - centre_.y) * s + widget_h_ / 2.0};
}

bool point_in_polygon(const std::vector<Point2>& polygon, Point2 p) {
  if (polygon.size() < 3) {
    return false;
  }
  bool inside = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const Point2& a = polygon[i];
    const Point2& b = polygon[j];
    // A ray to the right of p crosses this edge when the edge straddles p's height and the crossing
    // lies to the right of p.
    if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) {
      inside = !inside;
    }
  }
  return inside;
}

Rect2 rect_from_corners(Point2 a, Point2 b) {
  return {std::min(a.x, b.x), std::min(a.y, b.y), std::abs(a.x - b.x), std::abs(a.y - b.y)};
}

BoxHandle hit_box_handle(const Rect2& box, Point2 p, double tolerance) {
  const bool in_x = p.x >= box.left - tolerance && p.x <= box.right() + tolerance;
  const bool in_y = p.y >= box.top - tolerance && p.y <= box.bottom() + tolerance;
  const bool l = std::abs(p.x - box.left) <= tolerance && in_y;
  const bool r = std::abs(p.x - box.right()) <= tolerance && in_y;
  const bool t = std::abs(p.y - box.top) <= tolerance && in_x;
  const bool b = std::abs(p.y - box.bottom()) <= tolerance && in_x;
  if (l && t) {
    return BoxHandle::kTopLeft;
  }
  if (r && t) {
    return BoxHandle::kTopRight;
  }
  if (l && b) {
    return BoxHandle::kBottomLeft;
  }
  if (r && b) {
    return BoxHandle::kBottomRight;
  }
  if (l) {
    return BoxHandle::kLeft;
  }
  if (r) {
    return BoxHandle::kRight;
  }
  if (t) {
    return BoxHandle::kTop;
  }
  if (b) {
    return BoxHandle::kBottom;
  }
  return BoxHandle::kNone;
}

HalfSize resized_half(BoxHandle handle, Point2 centre, Point2 pointer, HalfSize current,
                      double minimum) {
  const bool horizontal = handle == BoxHandle::kLeft || handle == BoxHandle::kRight ||
                          handle == BoxHandle::kTopLeft || handle == BoxHandle::kTopRight ||
                          handle == BoxHandle::kBottomLeft || handle == BoxHandle::kBottomRight;
  const bool vertical = handle == BoxHandle::kTop || handle == BoxHandle::kBottom ||
                        handle == BoxHandle::kTopLeft || handle == BoxHandle::kTopRight ||
                        handle == BoxHandle::kBottomLeft || handle == BoxHandle::kBottomRight;
  HalfSize out = current;
  if (horizontal) {
    out.width = std::max(minimum, std::abs(pointer.x - centre.x));
  }
  if (vertical) {
    out.height = std::max(minimum, std::abs(pointer.y - centre.y));
  }
  return out;
}

BoxShape resized_one_sided(BoxHandle handle, Point2 centre, HalfSize current, Point2 pointer, double minimum) {
  double left = centre.x - current.width;
  double right = centre.x + current.width;
  double top = centre.y - current.height;
  double bottom = centre.y + current.height;
  const double least = 2.0 * minimum;  // the smallest whole box
  switch (handle) {
    case BoxHandle::kLeft:
    case BoxHandle::kTopLeft:
    case BoxHandle::kBottomLeft:
      left = std::min(pointer.x, right - least);
      break;
    case BoxHandle::kRight:
    case BoxHandle::kTopRight:
    case BoxHandle::kBottomRight:
      right = std::max(pointer.x, left + least);
      break;
    default:
      break;
  }
  switch (handle) {
    case BoxHandle::kTop:
    case BoxHandle::kTopLeft:
    case BoxHandle::kTopRight:
      top = std::min(pointer.y, bottom - least);
      break;
    case BoxHandle::kBottom:
    case BoxHandle::kBottomLeft:
    case BoxHandle::kBottomRight:
      bottom = std::max(pointer.y, top + least);
      break;
    default:
      break;
  }
  return BoxShape{{0.5 * (right - left), 0.5 * (bottom - top)}, {0.5 * (left + right), 0.5 * (top + bottom)}};
}

}  // namespace LibreCam
