#include "librecam/roto.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;

namespace {

/// A square with corner vertices (no tangents), 100 px a side, top left at (x, y).
std::vector<RotoVertex> square(double x, double y, double size = 100.0) {
  return {RotoVertex{Vec2(x, y)}, RotoVertex{Vec2(x + size, y)}, RotoVertex{Vec2(x + size, y + size)},
          RotoVertex{Vec2(x, y + size)}};
}

RotoShape keyed_square(int frame, double x, double y) {
  RotoShape s;
  s.id = 1;
  key_shape(s, frame, square(x, y));
  return s;
}

}  // namespace

TEST_CASE("a keyed shape holds outside its keys and covers what is inside it", "[roto]") {
  const RotoShape s = keyed_square(10, 100.0, 100.0);
  REQUIRE(s.points.size() == 4);
  for (const int frame : {0, 10, 50}) {
    const auto v = shape_at(s, frame);
    REQUIRE(v.size() == 4);
    CHECK(v[2].point.x() == Approx(200.0));
  }
  CHECK(roto_covers(s, 10, Vec2(150.0, 150.0)));
  CHECK_FALSE(roto_covers(s, 10, Vec2(250.0, 150.0)));
  CHECK_FALSE(roto_covers(s, 10, Vec2(99.0, 150.0)));
}

TEST_CASE("each point keeps keys of its own and is interpolated between them", "[roto]") {
  RotoShape s = keyed_square(0, 0.0, 0.0);
  key_shape(s, 10, square(100.0, 0.0));  // the whole shape moves 100 px right by frame 10
  // Only the first point gets a key at frame 20: the others hold their frame 10 place.
  key_point(s, 0, 20, RotoVertex{Vec2(150.0, -50.0)});

  CHECK(shape_at(s, 5)[1].point.x() == Approx(150.0));  // halfway between 100 and 200
  CHECK(shape_at(s, 20)[1].point.x() == Approx(200.0));
  CHECK(shape_at(s, 20)[0].point.x() == Approx(150.0));
  CHECK(shape_at(s, 15)[0].point.y() == Approx(-25.0).margin(5.0));  // between its own keys
  CHECK(point_key_frames(s, 0) == std::set<int>{0, 10, 20});
  CHECK(point_key_frames(s, 1) == std::set<int>{0, 10});
  CHECK(shape_key_frames(s) == std::set<int>{0, 10, 20});
}

TEST_CASE("interpolation is smooth through three or more keys", "[roto]") {
  RotoShape s = keyed_square(0, 0.0, 0.0);
  key_shape(s, 10, square(100.0, 0.0));
  key_shape(s, 20, square(200.0, 0.0));
  // Even spacing: a smooth curve through evenly spaced keys passes through the even midpoints.
  CHECK(shape_at(s, 5)[0].point.x() == Approx(50.0).margin(1e-6));
  CHECK(shape_at(s, 15)[0].point.x() == Approx(150.0).margin(1e-6));
  // Uneven: the curve has no kinks, so it stays between the neighbouring keys.
  key_shape(s, 30, square(220.0, 0.0));
  const double x = shape_at(s, 25)[0].point.x();
  CHECK(x > 200.0);
  CHECK(x < 225.0);
}

TEST_CASE("removing keys: one point's or the whole shape's", "[roto]") {
  RotoShape s = keyed_square(0, 0.0, 0.0);
  key_shape(s, 10, square(50.0, 0.0));
  CHECK(remove_point_key(s, 0, 10));
  CHECK(point_key_frames(s, 0) == std::set<int>{0});
  CHECK_FALSE(remove_point_key(s, 0, 0));  // a point's last key stays: the point has to be somewhere
  CHECK(remove_shape_key(s, 10) == 3);
  CHECK(shape_key_frames(s) == std::set<int>{0});
}

TEST_CASE("bezier tangents bend the outline", "[roto]") {
  RotoShape s;
  // A diamond whose vertices carry tangents along the axes: the outline bulges towards a circle.
  const double r = 100.0;
  const double k = 0.5523 * r;
  std::vector<RotoVertex> v = {
      RotoVertex{Vec2(r, 0.0), Vec2(0.0, -k), Vec2(0.0, k)},
      RotoVertex{Vec2(0.0, r), Vec2(k, 0.0), Vec2(-k, 0.0)},
      RotoVertex{Vec2(-r, 0.0), Vec2(0.0, k), Vec2(0.0, -k)},
      RotoVertex{Vec2(0.0, -r), Vec2(-k, 0.0), Vec2(k, 0.0)},
  };
  key_shape(s, 0, v);
  const auto outline = roto_outline(shape_at(s, 0), 16);
  REQUIRE(outline.size() == 4 * 16);
  for (const Vec2& p : outline) {
    CHECK(p.norm() == Approx(r).margin(0.5));  // within half a pixel of the circle
  }
  // (60, 60) is inside the circle but outside the straight diamond: only the curve holds it.
  CHECK(roto_covers(s, 0, Vec2(60.0, 60.0)));
  CHECK_FALSE(roto_covers(s, 0, Vec2(75.0, 75.0)));
}

TEST_CASE("grow, invert, switching off and the life range", "[roto]") {
  RotoShape s = keyed_square(0, 100.0, 100.0);
  CHECK_FALSE(roto_covers(s, 0, Vec2(205.0, 150.0)));
  s.grow_px = 10.0;
  CHECK(roto_covers(s, 0, Vec2(205.0, 150.0)));
  CHECK_FALSE(roto_covers(s, 0, Vec2(215.0, 150.0)));
  s.grow_px = 0.0;
  s.inverted = true;
  CHECK(roto_covers(s, 0, Vec2(10.0, 10.0)));
  CHECK_FALSE(roto_covers(s, 0, Vec2(150.0, 150.0)));
  s.inverted = false;
  s.life = FrameRange{5, 9};
  CHECK_FALSE(roto_covers(s, 0, Vec2(150.0, 150.0)));
  CHECK(roto_covers(s, 7, Vec2(150.0, 150.0)));
  s.life.reset();
  s.enabled = false;
  CHECK_FALSE(roto_covers(s, 0, Vec2(150.0, 150.0)));
}

TEST_CASE("a point inserted on a segment leaves the outline where it was", "[roto]") {
  RotoShape s = keyed_square(0, 0.0, 0.0);
  key_shape(s, 10, square(40.0, 20.0));
  const auto before0 = roto_outline(shape_at(s, 0), 32);
  const auto before10 = roto_outline(shape_at(s, 10), 32);
  // The curve's own point at t = 0.25 (a segment without handles is not evenly paced along its length).
  const Vec2 at0 = roto_segment_point(shape_at(s, 0), 0, 0.25);
  const Vec2 at10 = roto_segment_point(shape_at(s, 10), 0, 0.25);
  REQUIRE(insert_point(s, 0, 0.25));
  REQUIRE(s.points.size() == 5);
  CHECK((shape_at(s, 0)[1].point - at0).norm() < 1e-9);
  CHECK((shape_at(s, 10)[1].point - at10).norm() < 1e-9);
  CHECK(at0.y() == Approx(0.0));  // on the top edge
  CHECK(point_key_frames(s, 1) == std::set<int>{0, 10});
  // Every old outline sample still lies on the new outline (distance near zero).
  for (const auto& [frame, before] : {std::pair{0, before0}, std::pair{10, before10}}) {
    const auto after = roto_outline(shape_at(s, frame), 32);
    for (const Vec2& p : before) {
      CHECK(distance_to_outline(after, p) < 0.05);
    }
  }
  REQUIRE(remove_point(s, 1));
  CHECK(s.points.size() == 4);
  CHECK_FALSE(remove_point(s, 9));
}

TEST_CASE("moving the whole shape on a frame keys every point there", "[roto]") {
  RotoShape s = keyed_square(0, 0.0, 0.0);
  move_shape(s, 5, Vec2(10.0, -5.0));
  CHECK(shape_key_frames(s) == std::set<int>{0, 5});
  CHECK(shape_at(s, 5)[2].point.x() == Approx(110.0));
  CHECK(shape_at(s, 5)[2].point.y() == Approx(95.0));
  CHECK(shape_at(s, 0)[2].point.x() == Approx(100.0));
}

TEST_CASE("masks round-trip through JSON and a bad document is refused", "[roto]") {
  RotoShape s = keyed_square(0, 0.0, 0.0);
  key_point(s, 2, 7, RotoVertex{Vec2(1.0, 2.0), Vec2(3.0, 4.0), Vec2(-3.0, -4.0)});
  s.name = "car";
  s.inverted = true;
  s.grow_px = 4.5;
  s.life = FrameRange{2, 40};
  RotoShape t = s;
  t.id = 2;
  t.enabled = false;
  const nlohmann::json j = roto_to_json(std::vector<RotoShape>{s, t});
  const auto back = roto_from_json(j);
  REQUIRE(back.ok());
  REQUIRE(back.value().size() == 2);
  const RotoShape& r = back.value()[0];
  CHECK(r.name == "car");
  CHECK(r.inverted);
  CHECK(r.grow_px == Approx(4.5));
  REQUIRE(r.life.has_value());
  CHECK(r.life->last == 40);
  CHECK(shape_at(r, 7)[2].out.y() == Approx(-4.0));
  CHECK_FALSE(back.value()[1].enabled);

  CHECK_FALSE(roto_from_json(nlohmann::json::object()).ok());
  CHECK_FALSE(roto_from_json(nlohmann::json::array({{{"id", 1}, {"points", "nope"}}})).ok());
}

TEST_CASE("a new mask id is one past the highest", "[roto]") {
  RotoShape a;
  a.id = 3;
  RotoShape b;
  b.id = 7;
  CHECK(next_roto_id(std::vector<RotoShape>{}) == 1);
  CHECK(next_roto_id(std::vector<RotoShape>{a, b}) == 8);
}
