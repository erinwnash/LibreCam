#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "librecam/gpu/warp.hpp"
#include "librecam/lens_model.hpp"

using librecam::StmapGrid;
using librecam::StmapKind;
using librecam::StmapRequest;
using librecam::gpu::Device;
using librecam::gpu::warp_image;
using librecam::gpu::warp_with_stmap;
using librecam::gpu::WarpFilter;
using librecam::gpu::WarpJob;

namespace {

constexpr int kWidth = 97;
constexpr int kHeight = 73;
constexpr int kChannels = 3;
constexpr double kTolerance = 1e-3;

std::vector<float> smooth_image() {
  std::vector<float> image(static_cast<std::size_t>(kWidth) * kHeight * kChannels);
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x) {
      for (int c = 0; c < kChannels; ++c) {
        image[(static_cast<std::size_t>(y) * kWidth + static_cast<std::size_t>(x)) * kChannels +
              static_cast<std::size_t>(c)] =
            static_cast<float>(0.5 + 0.3 * std::sin(0.11 * x + 0.7 * c) * std::cos(0.09 * y) +
                               0.1 * std::sin(0.23 * x - 0.19 * y));
      }
    }
  }
  return image;
}

StmapGrid brown_grid(StmapKind kind, int overscan) {
  auto model = librecam::make_lens_model("brown_conrady");
  REQUIRE(model.ok());
  StmapRequest request;
  request.model = model.value().get();
  request.params.assign(static_cast<std::size_t>(request.model->parameter_count()), 0.0);
  request.params[0] = -0.12;  // Mild barrel on the first radial term.
  request.kind = kind;
  request.width = kWidth;
  request.height = kHeight;
  request.overscan = overscan;
  request.source_intrinsics = {.fx = 90.0, .fy = 90.0, .cx = 48.0, .cy = 36.0};
  request.output_intrinsics = {.fx = 90.0, .fy = 90.0, .cx = 48.0, .cy = 36.0};
  request.source_width = kWidth;
  request.source_height = kHeight;
  request.output_width = kWidth;
  request.output_height = kHeight;
  auto grid = librecam::build_stmap(request);
  REQUIRE(grid.ok());
  return grid.value();
}

double worst(const std::vector<float>& a, const std::vector<float>& b) {
  REQUIRE(a.size() == b.size());
  double w = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    w = std::max(w, static_cast<double>(std::abs(a[i] - b[i])));
  }
  return w;
}

}  // namespace

TEST_CASE("warp_parity: an identity map reproduces the image with both filters", "[warp_parity]") {
  const std::vector<float> image = smooth_image();
  std::vector<float> map(static_cast<std::size_t>(kWidth) * kHeight * 2);
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x) {
      map[(static_cast<std::size_t>(y) * kWidth + static_cast<std::size_t>(x)) * 2] =
          static_cast<float>((x + 0.5) / kWidth);
      map[(static_cast<std::size_t>(y) * kWidth + static_cast<std::size_t>(x)) * 2 + 1] =
          static_cast<float>((y + 0.5) / kHeight);
    }
  }
  auto device = Device::create(false);
  for (const WarpFilter filter : {WarpFilter::kBicubic, WarpFilter::kLanczos3}) {
    WarpJob job{image.data(), kWidth, kHeight, kChannels, map.data(), kWidth, kHeight, filter};
    CHECK(worst(warp_image(*device, job), image) < 1e-5);
  }
}

TEST_CASE("warp_parity: constants stay constant and NaN entries give zero", "[warp_parity]") {
  const std::vector<float> flat(static_cast<std::size_t>(kWidth) * kHeight, 0.7F);
  std::vector<float> map(static_cast<std::size_t>(kWidth) * kHeight * 2, 0.37F);
  map[0] = std::numeric_limits<float>::quiet_NaN();
  auto device = Device::create(false);
  for (const WarpFilter filter : {WarpFilter::kBicubic, WarpFilter::kLanczos3}) {
    WarpJob job{flat.data(), kWidth, kHeight, 1, map.data(), kWidth, kHeight, filter};
    const std::vector<float> out = warp_image(*device, job);
    REQUIRE(out.size() == flat.size());
    CHECK(out[0] == 0.0F);
    CHECK(std::abs(out[5] - 0.7F) < 1e-4F);
  }
}

TEST_CASE("warp_parity: undistort then redistort returns the interior", "[warp_parity]") {
  const std::vector<float> image = smooth_image();
  const StmapGrid undistort = brown_grid(StmapKind::kUndistort, 0);
  const StmapGrid redistort = brown_grid(StmapKind::kRedistort, 0);
  auto device = Device::create(false);
  const std::vector<float> flat = warp_with_stmap(*device, image.data(), kWidth, kHeight, kChannels,
                                                  undistort, WarpFilter::kBicubic);
  REQUIRE(flat.size() == image.size());
  const std::vector<float> back = warp_with_stmap(*device, flat.data(), kWidth, kHeight, kChannels,
                                                  redistort, WarpFilter::kBicubic);
  double err = 0.0;
  for (int y = 16; y < kHeight - 16; ++y) {
    for (int x = 16; x < kWidth - 16; ++x) {
      for (int c = 0; c < kChannels; ++c) {
        const std::size_t i =
            (static_cast<std::size_t>(y) * kWidth + static_cast<std::size_t>(x)) * kChannels +
            static_cast<std::size_t>(c);
        err = std::max(err, static_cast<double>(std::abs(back[i] - image[i])));
      }
    }
  }
  CHECK(err < 0.02);  // Two interpolations of a smooth image.
}

TEST_CASE("warp_parity: the GPU matches the CPU twin within 1e-3", "[warp_parity]") {
  auto gpu = Device::create();
  if (gpu->is_cpu()) {
    SKIP("no usable GPU on this machine");
  }
  INFO("GPU backend: " << gpu->backend_name());
  auto cpu = Device::create(false);
  const std::vector<float> image = smooth_image();
  const StmapGrid grid = brown_grid(StmapKind::kUndistort, 6);
  for (const WarpFilter filter : {WarpFilter::kBicubic, WarpFilter::kLanczos3}) {
    const std::vector<float> a =
        warp_with_stmap(*cpu, image.data(), kWidth, kHeight, kChannels, grid, filter);
    const std::vector<float> b =
        warp_with_stmap(*gpu, image.data(), kWidth, kHeight, kChannels, grid, filter);
    CHECK(worst(a, b) <= kTolerance);
  }
}
