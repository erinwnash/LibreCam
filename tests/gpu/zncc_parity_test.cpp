#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <random>
#include <vector>

#include "librecam/gpu/zncc_batch.hpp"

using librecam::Vec2;
using librecam::gpu::Device;
using librecam::gpu::match_zncc_batch;
using librecam::gpu::ZnccQuery;
using librecam::track::GrayImage;
using librecam::track::match_zncc;
using librecam::track::ZnccMatch;
using librecam::track::ZnccOptions;

namespace {

constexpr int kWidth = 256;
constexpr int kHeight = 192;
constexpr double kShiftX = 2.37;
constexpr double kShiftY = -1.62;
constexpr double kTolerancePx = 0.05;

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

double texture(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.41 * x + 0.5) * std::cos(0.37 * y) +
         0.14 * std::sin(0.29 * x - 0.47 * y + 1.3) + 0.10 * std::cos(0.53 * x + 0.33 * y) +
         0.06 * std::sin(0.71 * y - 0.2) + 0.05 * std::sin(1.3 * x + 0.9 * y);
}

GrayImage render(double shift_x, double shift_y) {
  GrayImage image(kWidth, kHeight);
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x) {
      image.at(x, y) = static_cast<float>(texture(x - shift_x, y - shift_y));
    }
  }
  return image;
}

std::vector<ZnccQuery> random_queries(int count, unsigned seed, int pattern_half, int search_half) {
  std::mt19937 rng = make_rng(seed);
  const int margin = pattern_half + search_half + 6;
  std::uniform_real_distribution<double> ux(margin, kWidth - 1 - margin);
  std::uniform_real_distribution<double> uy(margin, kHeight - 1 - margin);
  std::uniform_real_distribution<double> jitter(-3.0, 3.0);
  std::vector<ZnccQuery> queries;
  for (int i = 0; i < count; ++i) {
    ZnccQuery q;
    q.reference_centre = Vec2(ux(rng), uy(rng));
    q.predicted = q.reference_centre + Vec2(kShiftX + jitter(rng), kShiftY + jitter(rng));
    q.options.pattern_half_width = pattern_half;
    q.options.pattern_half_height = pattern_half;
    q.options.search_half_width = search_half;
    q.options.search_half_height = search_half;
    queries.push_back(q);
  }
  return queries;
}

// Largest position difference between a batch result and the CPU reference matcher.
double worst_difference(Device& device, std::span<const ZnccQuery> queries, const GrayImage& a,
                        const GrayImage& b, int& found) {
  const std::vector<ZnccMatch> batch = match_zncc_batch(device, a, b, queries);
  REQUIRE(batch.size() == queries.size());
  double worst = 0.0;
  found = 0;
  for (std::size_t i = 0; i < queries.size(); ++i) {
    // The batch kernels scan the whole search window, so the reference must too; the default
    // matcher stops early on a clear match near the prediction and can pick another peak.
    ZnccOptions full = queries[i].options;
    full.exhaustive = true;
    const ZnccMatch reference =
        match_zncc(a, queries[i].reference_centre, b, queries[i].predicted, full);
    REQUIRE(batch[i].found == reference.found);
    if (reference.found) {
      ++found;
      worst = std::max(worst, (batch[i].position - reference.position).norm());
    }
  }
  return worst;
}

}  // namespace

TEST_CASE("zncc_parity: the CPU device matches the reference matcher on 1000 patches",
          "[zncc_parity]") {
  const GrayImage a = render(0.0, 0.0);
  const GrayImage b = render(kShiftX, kShiftY);
  const std::vector<ZnccQuery> queries = random_queries(1000, 11, 6, 8);
  auto device = Device::create(false);
  int found = 0;
  CHECK(worst_difference(*device, queries, a, b, found) <= kTolerancePx);
  CHECK(found > 900);
}

TEST_CASE("zncc_parity: the GPU matches the reference matcher on 1000 patches", "[zncc_parity]") {
  auto device = Device::create();
  if (device->is_cpu()) {
    SKIP("no usable GPU on this machine");
  }
  INFO("GPU backend: " << device->backend_name());
  const GrayImage a = render(0.0, 0.0);
  const GrayImage b = render(kShiftX, kShiftY);
  const std::vector<ZnccQuery> queries = random_queries(1000, 12, 6, 8);
  int found = 0;
  CHECK(worst_difference(*device, queries, a, b, found) <= kTolerancePx);
  CHECK(found > 900);
}

TEST_CASE("zncc_parity: mixed pattern sizes are batched by size class", "[zncc_parity]") {
  const GrayImage a = render(0.0, 0.0);
  const GrayImage b = render(kShiftX, kShiftY);
  std::vector<ZnccQuery> queries = random_queries(60, 13, 4, 6);
  const std::vector<ZnccQuery> large = random_queries(60, 14, 10, 10);
  const std::vector<ZnccQuery> wide = random_queries(60, 15, 7, 5);
  queries.insert(queries.end(), large.begin(), large.end());
  for (ZnccQuery q : wide) {
    q.options.pattern_half_height = 3;  // Rectangular patterns are a class of their own.
    queries.push_back(q);
  }
  for (const bool gpu : {false, true}) {
    auto device = Device::create(gpu);
    int found = 0;
    CHECK(worst_difference(*device, queries, a, b, found) <= kTolerancePx);
    CHECK(found > 150);
  }
}

TEST_CASE("zncc_parity: unusable patterns and windows leaving the image are not found",
          "[zncc_parity]") {
  const GrayImage flat(kWidth, kHeight, 0.4F);
  const GrayImage b = render(kShiftX, kShiftY);
  std::vector<ZnccQuery> queries = random_queries(8, 16, 6, 8);
  queries[0].reference_centre = Vec2(2.0, 2.0);      // Pattern leaves the reference image.
  queries[1].predicted = Vec2(kWidth + 40.0, 50.0);  // Whole search window is outside.
  for (const bool gpu : {false, true}) {
    auto device = Device::create(gpu);
    const auto from_flat = match_zncc_batch(*device, flat, b, queries);
    for (const ZnccMatch& m : from_flat) {
      CHECK_FALSE(m.found);  // A pattern without contrast cannot be matched.
    }
    const GrayImage a = render(0.0, 0.0);
    const auto matches = match_zncc_batch(*device, a, b, queries);
    CHECK_FALSE(matches[0].found);
    CHECK_FALSE(matches[1].found);
    CHECK(matches[2].found);
  }
}
