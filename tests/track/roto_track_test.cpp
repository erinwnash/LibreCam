#include "librecam/track/roto_track.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <map>

using namespace librecam;         // NOLINT(google-build-using-namespace)
using namespace librecam::track;  // NOLINT(google-build-using-namespace)

namespace {

constexpr int kW = 320;
constexpr int kH = 240;

/// Blob texture with corners everywhere (products of waves at unrelated frequencies).
float texture(double u, double v, double seed) {
  return static_cast<float>(0.5 + 0.18 * std::sin(0.31 * u + seed) * std::cos(0.27 * v - seed) +
                            0.12 * std::sin(0.13 * u - 0.21 * v + 2.0 * seed) +
                            0.08 * std::cos(0.47 * u + 0.05 * v + seed));
}

/// Where the object's own coordinates land on `frame`: a slow drift, turn and growth about its centre.
Vec2 object_to_plate(int frame, const Vec2& o) {
  const double a = 0.006 * frame;
  const double s = 1.0 + 0.004 * frame;
  const Vec2 centre(120.0 + 2.2 * frame, 110.0 + 0.9 * frame);
  return centre + s * Vec2(std::cos(a) * o.x() - std::sin(a) * o.y(), std::sin(a) * o.x() + std::cos(a) * o.y());
}

Vec2 plate_to_object(int frame, const Vec2& p) {
  const double a = 0.006 * frame;
  const double s = 1.0 + 0.004 * frame;
  const Vec2 centre(120.0 + 2.2 * frame, 110.0 + 0.9 * frame);
  const Vec2 d = (p - centre) / s;
  return Vec2(std::cos(a) * d.x() + std::sin(a) * d.y(), -std::sin(a) * d.x() + std::cos(a) * d.y());
}

/// A 90 px square object moving over a still background of a different texture.
GrayImage render(int frame) {
  GrayImage img(kW, kH);
  for (int y = 0; y < kH; ++y) {
    for (int x = 0; x < kW; ++x) {
      const Vec2 o = plate_to_object(frame, Vec2(x, y));
      const bool on_object = std::abs(o.x()) <= 45.0 && std::abs(o.y()) <= 45.0;
      img.at(x, y) = on_object ? texture(o.x(), o.y(), 0.7) : texture(x, y, 2.9);
    }
  }
  return img;
}

/// The mask: a quad 6 px inside the object's edge.
std::vector<RotoVertex> mask_on(int frame) {
  const double h = 39.0;
  std::vector<RotoVertex> v;
  for (const Vec2& o : {Vec2(-h, -h), Vec2(h, -h), Vec2(h, h), Vec2(-h, h)}) {
    v.push_back(RotoVertex{object_to_plate(frame, o)});
  }
  return v;
}

FrameFetch fetch_from(const std::map<int, GrayImage>& frames) {
  return [&frames](int f) -> const GrayImage* {
    const auto it = frames.find(f);
    return it == frames.end() ? nullptr : &it->second;
  };
}

std::map<int, GrayImage> rendered(int first, int last) {
  std::map<int, GrayImage> frames;
  for (int f = first; f <= last; ++f) {
    frames.emplace(f, render(f));
  }
  return frames;
}

}  // namespace

TEST_CASE("a mask follows the object it covers and is keyed on every frame", "[roto_track]") {
  const auto frames = rendered(0, 20);
  RotoShape shape;
  shape.id = 1;
  key_shape(shape, 0, mask_on(0));

  const auto run = track_roto_shape(shape, 0, 20, fetch_from(frames));
  REQUIRE(run.ok());
  CHECK(run.value().frames_tracked == 20);
  CHECK(run.value().last_frame == 20);
  CHECK(shape_key_frames(shape).size() == 21);
  for (const int f : {5, 12, 20}) {
    const auto got = shape_at(shape, f);
    const auto want = mask_on(f);
    for (std::size_t i = 0; i < 4; ++i) {
      CHECK((got[i].point - want[i].point).norm() < 1.0);
    }
  }
}

TEST_CASE("tracking backwards from a later frame works the same", "[roto_track]") {
  const auto frames = rendered(10, 20);
  RotoShape shape;
  key_shape(shape, 20, mask_on(20));
  const auto run = track_roto_shape(shape, 20, 10, fetch_from(frames));
  REQUIRE(run.ok());
  CHECK(run.value().last_frame == 10);
  const auto got = shape_at(shape, 10);
  const auto want = mask_on(10);
  for (std::size_t i = 0; i < 4; ++i) {
    CHECK((got[i].point - want[i].point).norm() < 1.0);
  }
}

TEST_CASE("tracking stops where frames run out and says why", "[roto_track]") {
  const auto frames = rendered(0, 4);
  RotoShape shape;
  key_shape(shape, 0, mask_on(0));
  const auto run = track_roto_shape(shape, 0, 10, fetch_from(frames));
  REQUIRE(run.ok());
  CHECK(run.value().last_frame == 4);
  CHECK_FALSE(run.value().stop_reason.empty());
}

TEST_CASE("a mask over a featureless area is refused", "[roto_track]") {
  const GrayImage flat(kW, kH, 0.5F);
  const FrameFetch fetch = [&flat](int) -> const GrayImage* { return &flat; };
  RotoShape shape;
  key_shape(shape, 0, mask_on(0));
  const auto run = track_roto_shape(shape, 0, 5, fetch);
  CHECK_FALSE(run.ok());
  CHECK(shape_key_frames(shape) == std::set<int>{0});  // nothing keyed
}

TEST_CASE("a cancelled run keeps the frames it tracked", "[roto_track]") {
  const auto frames = rendered(0, 10);
  std::atomic<bool> cancel{false};
  const FrameFetch inner = fetch_from(frames);
  const FrameFetch fetch = [&](int f) -> const GrayImage* {
    if (f == 4) {
      cancel = true;  // stop while frame 4 is being read
    }
    return inner(f);
  };
  RotoShape shape;
  key_shape(shape, 0, mask_on(0));
  const auto run = track_roto_shape(shape, 0, 10, fetch, {}, &cancel);
  REQUIRE(run.ok());
  CHECK(run.value().last_frame < 10);
  CHECK(shape_key_frames(shape).size() == static_cast<std::size_t>(run.value().last_frame + 1));
}
