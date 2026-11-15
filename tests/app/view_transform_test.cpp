// Zoom, pan, follow and the tracker box handles: the viewer's geometry, without a window.
#include "viewer/view_transform.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <vector>

using Catch::Approx;
using LibreCam::BoxHandle;
using LibreCam::HalfSize;
using LibreCam::Point2;
using LibreCam::Rect2;
using LibreCam::ViewTransform;

namespace {

ViewTransform make(double ww = 1000, double wh = 500, double iw = 4000, double ih = 3000) {
  ViewTransform t;
  t.set_sizes(ww, wh, iw, ih);
  return t;
}

}  // namespace

TEST_CASE("view: the plate is fitted and centred to start with", "[view]") {
  const ViewTransform t = make();
  // 4000 x 3000 into 1000 x 500: height limits, scale 1/6.
  CHECK(t.scale() == Approx(500.0 / 3000.0));
  const Rect2 r = t.image_rect();
  CHECK(r.height == Approx(500.0));
  CHECK(r.width == Approx(4000.0 * 500.0 / 3000.0));
  CHECK(r.left + r.width / 2.0 == Approx(500.0));  // centred
  CHECK(r.top == Approx(0.0));
  CHECK_FALSE(t.zoomed_in());
}

TEST_CASE("view: zoom keeps the plate point under the cursor where it is", "[view]") {
  ViewTransform t = make();
  const Point2 cursor{700.0, 200.0};
  const Point2 before = t.to_image(cursor);
  t.zoom_about(cursor, 8.0);
  CHECK(t.zoomed_in());
  const Point2 after = t.to_image(cursor);
  CHECK(after.x == Approx(before.x).margin(1e-6));
  CHECK(after.y == Approx(before.y).margin(1e-6));
  t.zoom_about(cursor, 1.0 / 8.0);
  const Point2 back = t.to_image(cursor);
  CHECK(back.x == Approx(before.x).margin(1e-6));
}

TEST_CASE("view: zoom is limited at both ends", "[view]") {
  ViewTransform t = make();
  t.zoom_about({500, 250}, 1e9);
  CHECK(t.zoom() == Approx(ViewTransform::kMaxZoom));
  t.zoom_about({500, 250}, 1e-12);
  CHECK(t.zoom() == Approx(ViewTransform::kMinZoom));
}

TEST_CASE("view: widget and plate points convert both ways", "[view]") {
  ViewTransform t = make();
  t.zoom_about({300, 100}, 5.0);
  for (const Point2 p : {Point2{0, 0}, Point2{123.5, 456.25}, Point2{999, 499}}) {
    const Point2 round = t.to_widget(t.to_image(p));
    CHECK(round.x == Approx(p.x).margin(1e-9));
    CHECK(round.y == Approx(p.y).margin(1e-9));
  }
}

TEST_CASE("view: actual size shows one plate pixel per screen pixel", "[view]") {
  ViewTransform t = make();
  t.actual_size();
  CHECK(t.scale() == Approx(1.0));
}

TEST_CASE("view: panning moves the plate with the mouse and stops at the plate's edge", "[view]") {
  ViewTransform t = make();
  t.actual_size();
  const Point2 p0 = t.to_widget({2000, 1500});
  t.pan_by(40.0, -25.0);
  const Point2 p1 = t.to_widget({2000, 1500});
  CHECK(p1.x - p0.x == Approx(40.0));
  CHECK(p1.y - p0.y == Approx(-25.0));
  t.pan_by(-1e9, -1e9);  // far past the corner
  CHECK(t.centre().x == Approx(4000.0));
  CHECK(t.centre().y == Approx(3000.0));
}

TEST_CASE("view: centring on a track puts it in the middle of the view", "[view]") {
  ViewTransform t = make();
  t.actual_size();
  t.centre_on({1234.0, 2345.0});
  const Point2 w = t.to_widget({1234.0, 2345.0});
  CHECK(w.x == Approx(500.0));
  CHECK(w.y == Approx(250.0));
}

TEST_CASE("view: a plate that fits the view stays centred however it is pushed", "[view]") {
  ViewTransform t = make();
  t.pan_by(300.0, 300.0);  // fitted: nowhere to go
  CHECK(t.centre().x == Approx(2000.0));
  CHECK(t.centre().y == Approx(1500.0));
}

TEST_CASE("view: a new plate size starts fitted", "[view]") {
  ViewTransform t = make();
  t.zoom_about({500, 250}, 10.0);
  t.set_sizes(1000, 500, 1920, 1080);
  CHECK_FALSE(t.zoomed_in());
  CHECK(t.centre().x == Approx(960.0));
}

TEST_CASE("view: a lasso selects what is inside its outline", "[view]") {
  // An L shape, so a point can be inside the bounding box and outside the outline.
  const std::vector<Point2> lasso = {{0, 0}, {100, 0}, {100, 40}, {40, 40}, {40, 100}, {0, 100}};
  CHECK(LibreCam::point_in_polygon(lasso, {20, 20}));
  CHECK(LibreCam::point_in_polygon(lasso, {80, 20}));
  CHECK(LibreCam::point_in_polygon(lasso, {20, 80}));
  CHECK_FALSE(LibreCam::point_in_polygon(lasso, {80, 80}));   // in the notch of the L
  CHECK_FALSE(LibreCam::point_in_polygon(lasso, {-5, 20}));
  CHECK_FALSE(LibreCam::point_in_polygon(lasso, {120, 20}));
  CHECK_FALSE(LibreCam::point_in_polygon(lasso, {50, 150}));
  // Fewer than three points is not an outline: nothing is inside it.
  CHECK_FALSE(LibreCam::point_in_polygon({}, {1, 1}));
  CHECK_FALSE(LibreCam::point_in_polygon({{0, 0}, {10, 10}}, {5, 5}));
  // A rectangle given by two corners in either order.
  const Rect2 box = LibreCam::rect_from_corners({50, 10}, {20, 60});
  CHECK(box.left == Approx(20.0));
  CHECK(box.top == Approx(10.0));
  CHECK(box.width == Approx(30.0));
  CHECK(box.height == Approx(50.0));
  CHECK(box.contains({30, 30}));
  CHECK_FALSE(box.contains({60, 30}));
}

TEST_CASE("view: the handles of a box are its corners and edges, not its inside", "[view]") {
  const Rect2 box{100, 100, 200, 100};  // 100..300 x 100..200
  CHECK(LibreCam::hit_box_handle(box, {100, 100}, 6) == BoxHandle::kTopLeft);
  CHECK(LibreCam::hit_box_handle(box, {300, 100}, 6) == BoxHandle::kTopRight);
  CHECK(LibreCam::hit_box_handle(box, {100, 200}, 6) == BoxHandle::kBottomLeft);
  CHECK(LibreCam::hit_box_handle(box, {300, 200}, 6) == BoxHandle::kBottomRight);
  CHECK(LibreCam::hit_box_handle(box, {102, 150}, 6) == BoxHandle::kLeft);
  CHECK(LibreCam::hit_box_handle(box, {298, 150}, 6) == BoxHandle::kRight);
  CHECK(LibreCam::hit_box_handle(box, {200, 104}, 6) == BoxHandle::kTop);
  CHECK(LibreCam::hit_box_handle(box, {200, 197}, 6) == BoxHandle::kBottom);
  CHECK(LibreCam::hit_box_handle(box, {200, 150}, 6) == BoxHandle::kNone);   // inside
  CHECK(LibreCam::hit_box_handle(box, {50, 150}, 6) == BoxHandle::kNone);    // outside
}

TEST_CASE("view: dragging an edge changes one half size and a corner both", "[view]") {
  const Point2 centre{500, 400};
  const HalfSize now{10, 20};
  const HalfSize right = LibreCam::resized_half(BoxHandle::kRight, centre, {540, 999}, now, 3);
  CHECK(right.width == Approx(40.0));
  CHECK(right.height == Approx(20.0));  // unchanged
  const HalfSize left = LibreCam::resized_half(BoxHandle::kLeft, centre, {470, 0}, now, 3);
  CHECK(left.width == Approx(30.0));     // symmetric about the centre
  const HalfSize top = LibreCam::resized_half(BoxHandle::kTop, centre, {0, 350}, now, 3);
  CHECK(top.height == Approx(50.0));
  CHECK(top.width == Approx(10.0));
  const HalfSize corner = LibreCam::resized_half(BoxHandle::kBottomRight, centre, {525, 430}, now, 3);
  CHECK(corner.width == Approx(25.0));
  CHECK(corner.height == Approx(30.0));
  const HalfSize tiny = LibreCam::resized_half(BoxHandle::kRight, centre, {501, 400}, now, 3);
  CHECK(tiny.width == Approx(3.0));      // never below the minimum
  const HalfSize none = LibreCam::resized_half(BoxHandle::kNone, centre, {900, 900}, now, 3);
  CHECK(none.width == Approx(10.0));
}
