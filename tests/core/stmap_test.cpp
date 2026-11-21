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
      if (e[3] > 0.0F && sample(src, W, H, e[0] * W, e[1] * H, v)) {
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
      if (e[3] > 0.0F && sample(rectified, W, H, e[0] * W, e[1] * H, v) && std::isfinite(v)) {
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
