// The undistorted-frame memory cache: the grid map reproduces the lens it sampled, a frame is kept and dropped
// farthest from the playhead, and a new key starts again.
#include "playback/undistort_cache.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdlib>
#include <vector>

using LibreCam::UndistortCache;

namespace {

// A plate whose red channel is its own x and green its own y (as 0..255 over a 256 x 256 plate).
std::vector<unsigned char> ramp_plate() {
  std::vector<unsigned char> rgba(256 * 256 * 4);
  for (int y = 0; y < 256; ++y) {
    for (int x = 0; x < 256; ++x) {
      unsigned char* p = rgba.data() + (static_cast<std::size_t>(y) * 256 + x) * 4;
      p[0] = static_cast<unsigned char>(x);
      p[1] = static_cast<unsigned char>(y);
      p[2] = 0;
      p[3] = 255;
    }
  }
  return rgba;
}

}  // namespace

TEST_CASE("undistort cache: a shift lens moves the picture by the shift", "[undistort_cache]") {
  UndistortCache cache(std::uint64_t{64} << 20);
  // Each undistorted pixel comes from 10.25 px to the right and 4.5 px down on the plate.
  const auto shift = [](double x, double y, double& sx, double& sy) {
    sx = x + 10.25;
    sy = y + 4.5;
    return true;
  };
  REQUIRE(cache.prepare("a", 256, 256, 256, 256, shift));
  REQUIRE_FALSE(cache.prepare("a", 256, 256, 256, 256, shift));  // the same key keeps the map
  const auto plate = ramp_plate();
  const auto out = cache.make(1, plate.data(), 256, 256, 256 * 4, 1);
  REQUIRE(out);
  const auto at = [&](int x, int y, int c) { return out->rgba[(static_cast<std::size_t>(y) * 256 + x) * 4 + c]; };
  CHECK(std::abs(at(100, 50, 0) - 110.25) <= 0.51);
  CHECK(std::abs(at(100, 50, 1) - 54.5) <= 0.51);
  CHECK(at(250, 50, 3) == 0);  // past the plate's right edge: nothing behind it
  CHECK(cache.get(1) == out);
}

TEST_CASE("undistort cache: a smaller output samples the whole plate", "[undistort_cache]") {
  UndistortCache cache(std::uint64_t{64} << 20);
  const auto none = [](double x, double y, double& sx, double& sy) {
    sx = x;
    sy = y;
    return true;
  };
  cache.prepare("a", 256, 256, 128, 128, none);
  const auto plate = ramp_plate();
  const auto out = cache.make(1, plate.data(), 256, 256, 256 * 4, 1);
  REQUIRE(out);
  REQUIRE(out->width == 128);
  // Output pixel 64 is centred on plate position (64 + 0.5) * 2 - 0.5 = 128.5: between 128 and 129.
  CHECK(std::abs(out->rgba[(64 * 128 + 64) * 4 + 0] - 128.5) <= 0.51);
}

TEST_CASE("undistort cache: kept within its budget, farthest first; a new key drops everything",
          "[undistort_cache]") {
  const std::uint64_t one = 64ull * 64 * 4;
  UndistortCache cache(one * 3);
  const auto none = [](double x, double y, double& sx, double& sy) {
    sx = x;
    sy = y;
    return true;
  };
  cache.prepare("a", 64, 64, 64, 64, none);
  std::vector<unsigned char> plate(64 * 64 * 4, 9);
  for (int f = 1; f <= 5; ++f) {
    cache.make(f, plate.data(), 64, 64, 64 * 4, 5);
  }
  CHECK(cache.held() == 3);
  CHECK(cache.get(1) == nullptr);
  CHECK(cache.get(5) != nullptr);
  CHECK(cache.prepare("b", 64, 64, 64, 64, none));
  CHECK(cache.held() == 0);
}
