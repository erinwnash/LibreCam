#include "librecam/stmap.hpp"

#include <OpenImageIO/imageio.h>

#include <algorithm>
#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <vector>

#include "lens/brown_conrady.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/lens_warp.hpp"

using namespace librecam;

namespace {

struct Map {
  int w = 0;
  int h = 0;
  std::vector<float> rgba;
};

Map read_map(const std::string& path) {
  std::unique_ptr<OIIO::ImageInput> in = OIIO::ImageInput::open(path);
  REQUIRE(in != nullptr);
  const OIIO::ImageSpec& s = in->spec();
  REQUIRE(s.nchannels == 4);
  REQUIRE(s.format == OIIO::TypeDesc::FLOAT);
  Map m;
  m.w = s.width;
  m.h = s.height;
  m.rgba.resize(static_cast<std::size_t>(m.w) * m.h * 4);
  REQUIRE(in->read_image(0, 0, 0, 4, OIIO::TypeDesc::FLOAT, m.rgba.data()));
  in->close();
  return m;
}

// Bilinear sample of a one-channel image at a continuous coordinate (pixel centres at +0.5).
// Returns false when the 2x2 footprint leaves the image.
bool sample(const std::vector<float>& img, int w, int h, double x, double y, double& out) {
  const double fx = x - 0.5;
  const double fy = y - 0.5;
  const int x0 = static_cast<int>(std::floor(fx));
  const int y0 = static_cast<int>(std::floor(fy));
  if (x0 < 0 || y0 < 0 || x0 + 1 >= w || y0 + 1 >= h) return false;
  const double tx = fx - x0;
  const double ty = fy - y0;
  auto at = [&](int i, int j) {
    return static_cast<double>(img[static_cast<std::size_t>(j) * w + i]);
  };
  out = at(x0, y0) * (1 - tx) * (1 - ty) + at(x0 + 1, y0) * tx * (1 - ty) +
        at(x0, y0 + 1) * (1 - tx) * ty + at(x0 + 1, y0 + 1) * tx * ty;
  return true;
}

std::filesystem::path temp_dir() {
  // A folder of its own per call: files left by an earlier run are not ours to overwrite (the output guard refuses
  // an untagged file), so each test starts clean.
  static std::atomic<int> counter{0};
  const auto d = std::filesystem::temp_directory_path() /
                 ("librecam_stmap_test_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
                  "_" + std::to_string(counter.fetch_add(1)));
  std::filesystem::remove_all(d);
  std::filesystem::create_directories(d);
  return d;
}

}  // namespace

TEST_CASE("stmap: redistort(undistort(img)) reproduces a grid image within 0.05 px", "[stmap]") {
  constexpr int W = 96;
  constexpr int H = 64;
  auto model = make_brown_conrady_lens_model(2);
  REQUIRE(model);
  std::vector<double> params = model.value()->default_parameters();
  params[0] = 0.08;  // k1, moderate barrel/pincushion
  params[1] = -0.02;
  REQUIRE(model.value()->parameters_within_bounds(params.data()));

  StmapRequest rq;
  rq.model = model.value().get();
  rq.params = params;
  rq.estimated.assign(params.size(), false);
  rq.width = W;
  rq.height = H;
  rq.overscan = 0;
  rq.source_intrinsics = Intrinsics{90.0, 90.0, W / 2.0, H / 2.0};
  rq.output_intrinsics = rq.source_intrinsics;
  rq.source_width = W;
  rq.source_height = H;

  const auto dir = temp_dir();
  const std::string up = (dir / "undistort.exr").string();
  const std::string rp = (dir / "redistort.exr").string();
  rq.kind = StmapKind::kUndistort;
  REQUIRE(write_stmap(rq, up));
  rq.kind = StmapKind::kRedistort;
  rq.output_width = W;
  rq.output_height = H;
  REQUIRE(write_stmap(rq, rp));
  const Map um = read_map(up);
  const Map rm = read_map(rp);
  REQUIRE(um.w == W);
  REQUIRE(rm.h == H);

  // The files count green up from the bottom (the compositors' STMap convention), so V = 1 - G.
  // Test image whose value is a linear function of position: bilinear sampling reproduces it
  // exactly, so any error left is the map's own position error (value difference = pixels).
  std::vector<float> src(static_cast<std::size_t>(W) * H);
  for (int j = 0; j < H; ++j)
    for (int i = 0; i < W; ++i)
      src[static_cast<std::size_t>(j) * W + i] = static_cast<float>(i + 0.5);
  std::vector<float> rectified(src.size(), std::nanf(""));
  for (int j = 0; j < H; ++j) {
    for (int i = 0; i < W; ++i) {
      const float* e = &um.rgba[(static_cast<std::size_t>(j) * W + i) * 4];
      double v = 0.0;
      if (e[3] > 0.0F && sample(src, W, H, e[0] * W, (1.0 - e[1]) * H, v)) {
        rectified[static_cast<std::size_t>(j) * W + i] = static_cast<float>(v);
      }
    }
  }
  int compared = 0;
  double worst = 0.0;
  for (int j = 0; j < H; ++j) {
    for (int i = 0; i < W; ++i) {
      const float* e = &rm.rgba[(static_cast<std::size_t>(j) * W + i) * 4];
      double v = 0.0;
      if (e[3] > 0.0F && sample(rectified, W, H, e[0] * W, (1.0 - e[1]) * H, v) && std::isfinite(v)) {
        worst = std::max(worst, std::abs(v - (i + 0.5)));
        ++compared;
      }
    }
  }
  INFO("worst round-trip error (px): " << worst);
  CHECK(compared > W * H / 2);
  CHECK(worst < 0.05);
}

TEST_CASE("stmap: metadata round-trips and overscan grows the grid", "[stmap]") {
  auto model = make_brown_conrady_lens_model(2);
  REQUIRE(model);
  std::vector<double> params = model.value()->default_parameters();
  params[0] = 0.05;
  StmapRequest rq;
  rq.model = model.value().get();
  rq.params = params;
  rq.estimated.assign(params.size(), false);
  rq.estimated[0] = true;
  rq.width = 40;
  rq.height = 30;
  rq.overscan = 8;
  rq.source_intrinsics = Intrinsics{50.0, 52.0, 20.0, 15.0};
  rq.output_intrinsics = Intrinsics{48.0, 48.0, 20.0, 15.0};
  rq.source_width = 44;
  rq.source_height = 33;

  const std::string path = (temp_dir() / "meta.exr").string();
  REQUIRE(write_stmap(rq, path));
  const Map m = read_map(path);
  CHECK(m.w == 40 + 16);
  CHECK(m.h == 30 + 16);

  const auto meta = read_stmap_metadata(path);
  REQUIRE(meta);
  CHECK(meta.value().lens_model_id == "brown_conrady");
  CHECK(meta.value().lens_model_version == model.value()->version());
  CHECK(meta.value().overscan == 8);
  CHECK(meta.value().kind == StmapKind::kUndistort);
  CHECK(meta.value().source_intrinsics.fy == 52.0);
  CHECK(meta.value().source_width == 44);
  REQUIRE(meta.value().parameters.size() == params.size());
  CHECK(meta.value().parameters[0].name == std::string(model.value()->parameter_name(0)));
  CHECK(meta.value().parameters[0].value == 0.05);
  CHECK(meta.value().parameters[0].estimated);
  CHECK_FALSE(meta.value().parameters[1].estimated);
}

TEST_CASE("stmap: bad requests are rejected, not guessed", "[stmap]") {
  auto model = make_brown_conrady_lens_model(2);
  REQUIRE(model);
  StmapRequest rq;
  rq.model = model.value().get();
  rq.params = model.value()->default_parameters();
  rq.width = 8;
  rq.height = 8;
  const std::string path = (temp_dir() / "bad.exr").string();
  CHECK_FALSE(write_stmap(rq, path));  // size of the sampled (source) image missing
  rq.source_intrinsics = rq.output_intrinsics = Intrinsics{10.0, 10.0, 4.0, 4.0};
  CHECK_FALSE(write_stmap(rq, path));  // source size missing for Undistort
  rq.source_width = rq.source_height = 8;
  rq.overscan = -1;
  CHECK_FALSE(write_stmap(rq, path));
  rq.overscan = 0;
  rq.params.pop_back();
  CHECK_FALSE(write_stmap(rq, path));
}

TEST_CASE("stmap: overscan in pixels, as a share of the plate, or as the final size", "[stmap][overscan]") {
  const auto px = resolve_overscan(OverscanSpec{.mode = OverscanMode::kPixels, .amount = 20.0}, 100, 50);
  REQUIRE(px.ok());
  CHECK(px.value() == Overscan(20));
  // 10 % of the plate: the undistorted image is 1.1 times the plate in both directions, half on each side.
  const auto pct = resolve_overscan(OverscanSpec{.mode = OverscanMode::kPercent, .amount = 10.0}, 1920, 1080);
  REQUIRE(pct.ok());
  CHECK(pct.value() == Overscan(96, 54, 96, 54));
  const auto box = resolve_overscan(OverscanSpec{.mode = OverscanMode::kSize, .width = 2000, .height = 1100}, 1920, 1080);
  REQUIRE(box.ok());
  CHECK(box.value() == Overscan(40, 10, 40, 10));
  // An odd difference: the extra pixel goes right and down, and the size is exactly what was asked.
  const auto odd = resolve_overscan(OverscanSpec{.mode = OverscanMode::kSize, .width = 1925, .height = 1081}, 1920, 1080);
  REQUIRE(odd.ok());
  CHECK(odd.value() == Overscan(2, 0, 3, 1));
  CHECK(1920 + odd.value().left + odd.value().right == 1925);
  CHECK(1080 + odd.value().top + odd.value().bottom == 1081);
  CHECK_FALSE(resolve_overscan(OverscanSpec{.mode = OverscanMode::kSize, .width = 1900, .height = 1080}, 1920, 1080).ok());
  CHECK_FALSE(resolve_overscan(OverscanSpec{.mode = OverscanMode::kPixels, .amount = -1.0}, 1920, 1080).ok());
  CHECK_FALSE(resolve_overscan(OverscanSpec{.mode = OverscanMode::kPercent, .amount = -5.0}, 1920, 1080).ok());
}

TEST_CASE("stmap: uneven overscan grows each side by its own amount and is kept in the file", "[stmap][overscan]") {
  auto model = make_brown_conrady_lens_model(2);
  REQUIRE(model);
  StmapRequest rq;
  rq.model = model.value().get();
  rq.params = model.value()->default_parameters();
  rq.width = 40;
  rq.height = 30;
  rq.overscan = Overscan(2, 0, 3, 1);
  rq.source_intrinsics = rq.output_intrinsics = Intrinsics{50.0, 50.0, 20.0, 15.0};
  rq.source_width = 40;
  rq.source_height = 30;
  const auto grid = build_stmap(rq);
  REQUIRE(grid.ok());
  CHECK(grid.value().width == 45);
  CHECK(grid.value().height == 31);
  // With no distortion the map is the identity shifted by the left and top margins.
  const float* centre = &grid.value().rgba[(static_cast<std::size_t>(15) * 45 + 22) * 4];  // plate pixel (20, 15)
  CHECK(std::abs(centre[0] * 40.0F - 20.5F) < 1e-3F);
  CHECK(std::abs(centre[1] * 30.0F - 15.5F) < 1e-3F);
  const std::string path = (temp_dir() / "uneven.exr").string();
  REQUIRE(write_stmap(rq, path));
  const auto meta = read_stmap_metadata(path);
  REQUIRE(meta);
  CHECK(meta.value().margins == Overscan(2, 0, 3, 1));
  // In the file green counts up from the bottom: the same plate pixel (20, 15) reads 1 - 15.5 / 30.
  const Map file = read_map(path);
  const float* in_file = &file.rgba[(static_cast<std::size_t>(15) * 45 + 22) * 4];
  CHECK(std::abs(in_file[0] * 40.0F - 20.5F) < 1e-3F);
  CHECK(std::abs((1.0F - in_file[1]) * 30.0F - 15.5F) < 1e-3F);
  // The top row of the file samples near the top of the plate, so its green is near 1; the bottom row's near 0.
  CHECK(file.rgba[(static_cast<std::size_t>(0) * 45 + 22) * 4 + 1] > 0.95F);
  CHECK(file.rgba[(static_cast<std::size_t>(30) * 45 + 22) * 4 + 1] < 0.05F);
  rq.overscan = Overscan(1, -1, 0, 0);
  CHECK_FALSE(build_stmap(rq).ok());
}

TEST_CASE("stmap: an undistorted plate with overscan is bigger, and redistorting it gives the plate back",
          "[stmap][overscan]") {
  auto model = make_brown_conrady_lens_model(2);
  REQUIRE(model);
  std::vector<double> params = model.value()->default_parameters();
  params[0] = -0.08;
  ImageFrame plate;
  plate.width = 64;
  plate.height = 48;
  plate.rgba.assign(static_cast<std::size_t>(plate.width) * plate.height * 4, 0.0F);
  for (int y = 0; y < plate.height; ++y) {
    for (int x = 0; x < plate.width; ++x) {
      float* p = &plate.rgba[(static_cast<std::size_t>(y) * plate.width + x) * 4];
      p[0] = static_cast<float>(x) / plate.width;  // a smooth ramp, so bilinear sampling is exact enough
      p[1] = static_cast<float>(y) / plate.height;
      p[3] = 1.0F;
    }
  }
  LensWarp warp;
  warp.model = model.value().get();
  warp.params = params;
  warp.source = warp.output = Intrinsics{60.0, 60.0, 32.0, 24.0};
  warp.overscan = Overscan(6, 4, 6, 4);
  warp.kind = StmapKind::kUndistort;
  const auto straight = warp_with_lens(plate, warp);
  REQUIRE(straight.ok());
  CHECK(straight.value().width == 64 + 12);
  CHECK(straight.value().height == 48 + 8);
  warp.kind = StmapKind::kRedistort;
  const auto back = warp_with_lens(straight.value(), warp);
  REQUIRE(back.ok());
  CHECK(back.value().width == 64);  // the redistorted image is the plate's size, never overscanned
  CHECK(back.value().height == 48);
  double worst = 0.0;
  for (int y = 8; y < 40; ++y) {
    for (int x = 8; x < 56; ++x) {
      const std::size_t i = (static_cast<std::size_t>(y) * 64 + x) * 4;
      worst = std::max({worst, std::abs(static_cast<double>(back.value().rgba[i] - plate.rgba[i])) * 64.0,
                        std::abs(static_cast<double>(back.value().rgba[i + 1] - plate.rgba[i + 1])) * 48.0});
    }
  }
  CHECK(worst < 0.1);  // in plate pixels, away from the edges
}

TEST_CASE("stmap: the overscan a lens needs keeps every plate pixel in the undistorted image, and no less does",
          "[stmap][overscan]") {
  auto made = make_lens_model("brown_conrady", 1);
  REQUIRE(made.ok());
  const LensModel& lens = *made.value();
  constexpr int kW = 96;
  constexpr int kH = 64;
  const Intrinsics k{.fx = 80.0, .fy = 80.0, .cx = 47.5, .cy = 31.5};
  // No distortion: none needed. A lens that pulls the edges in (pincushion): none either.
  const auto none = overscan_for_plate(lens, {0.0, 0.0, 0.0, 0.0}, k, kW, kH);
  REQUIRE(none.ok());
  CHECK(none.value().none());
  const auto pin = overscan_for_plate(lens, {0.1, 0.0, 0.0, 0.0}, k, kW, kH);
  REQUIRE(pin.ok());
  CHECK(pin.value().none());

  // Barrel: the straight image reaches past the plate on every side.
  const std::vector<double> barrel = {-0.12, 0.0, 0.0, 0.0};
  const auto need = overscan_for_plate(lens, barrel, k, kW, kH);
  REQUIRE(need.ok());
  const Overscan n = need.value();
  CHECK(n.left > 0);
  CHECK(n.top > 0);
  CHECK(n.right > 0);
  CHECK(n.bottom > 0);

  // The redistort map says where each plate pixel sits in the straight image: with the overscan found, inside it;
  // one pixel less on the left, some fall outside.
  const auto all_inside = [&](const Overscan& o) {
    StmapRequest rq;
    rq.model = &lens;
    rq.params = barrel;
    rq.kind = StmapKind::kRedistort;
    rq.width = kW;
    rq.height = kH;
    rq.source_intrinsics = k;
    rq.output_intrinsics = overscanned(k, o);
    rq.output_width = kW + o.left + o.right;
    rq.output_height = kH + o.top + o.bottom;
    const auto grid = build_stmap(rq);
    REQUIRE(grid.ok());
    const int ow = rq.output_width;
    const int oh = rq.output_height;
    for (int i = 0; i < grid.value().width * grid.value().height; ++i) {
      const float* px = &grid.value().rgba[static_cast<std::size_t>(i) * 4];
      if (px[3] == 0.0F) {
        return false;
      }
      // Normalised to the straight image, pixel centres; its pixels' outer edges are at -0.5/ow and 1 + 0.5/ow.
      const double x = px[0] * ow - 0.5;
      const double y = px[1] * oh - 0.5;
      if (x < -0.5 - 1e-6 || y < -0.5 - 1e-6 || x > ow - 0.5 + 1e-6 || y > oh - 0.5 + 1e-6) {
        return false;
      }
    }
    return true;
  };
  CHECK(all_inside(n));
  CHECK_FALSE(all_inside(Overscan(n.left - 1, n.top, n.right, n.bottom)));
}
