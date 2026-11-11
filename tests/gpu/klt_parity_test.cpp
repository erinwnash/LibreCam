#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <random>
#include <vector>

#include "librecam/gpu/klt_batch.hpp"

using librecam::Vec2;
using librecam::gpu::Device;
using librecam::gpu::KltQuery;
using librecam::gpu::track_klt_batch;
using librecam::track::GrayImage;
using librecam::track::KltOptions;
using librecam::track::KltResult;
using librecam::track::PatternWarp;
using librecam::track::track_klt;
using librecam::track::WarpModel;

namespace {

constexpr int kWidth = 256;
constexpr int kHeight = 192;
constexpr double kTolerancePx = 0.1;
constexpr double kToleranceRad = 0.01;

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

double texture(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.41 * x + 0.5) * std::cos(0.37 * y) +
         0.14 * std::sin(0.29 * x - 0.47 * y + 1.3) + 0.10 * std::cos(0.53 * x + 0.33 * y) +
         0.06 * std::sin(0.71 * y - 0.2) + 0.05 * std::sin(1.3 * x + 0.9 * y);
}

// The target sees the reference texture through a small rotation, scale and shift.
GrayImage render_target(double angle, double scale, double shift_x, double shift_y) {
  GrayImage image(kWidth, kHeight);
  const double ca = std::cos(angle) / scale;
  const double sa = std::sin(angle) / scale;
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x) {
      const double u = x - 0.5 * kWidth - shift_x;
      const double v = y - 0.5 * kHeight - shift_y;
      image.at(x, y) = static_cast<float>(
          texture(ca * u + sa * v + 0.5 * kWidth, -sa * u + ca * v + 0.5 * kHeight));
    }
  }
  return image;
}

GrayImage render_reference() {
  GrayImage image(kWidth, kHeight);
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x) {
      image.at(x, y) = static_cast<float>(texture(x, y));
    }
  }
  return image;
}

std::vector<KltQuery> make_queries(int count, unsigned seed, int half) {
  std::mt19937 rng = make_rng(seed);
  const int margin = half + 14;
  std::uniform_real_distribution<double> ux(margin, kWidth - 1 - margin);
  std::uniform_real_distribution<double> uy(margin, kHeight - 1 - margin);
  std::uniform_real_distribution<double> jitter(-0.8, 0.8);
  std::vector<KltQuery> queries;
  for (int i = 0; i < count; ++i) {
    KltQuery q;
    q.reference_centre = Vec2(ux(rng), uy(rng));
    q.options.half_width = half;
    q.options.half_height = half;
    q.options.model = WarpModel::kAffine;
    q.initial.translation = q.reference_centre + Vec2(1.4 + jitter(rng), -0.8 + jitter(rng));
    queries.push_back(q);
  }
  return queries;
}

struct Comparison {
  double worst_position = 0.0;
  double worst_rotation = 0.0;
  int flag_mismatches = 0;
  int converged = 0;
};

Comparison compare(Device& device, const std::vector<KltQuery>& queries, const GrayImage& a,
                   const GrayImage& b) {
  const std::vector<KltResult> batch = track_klt_batch(device, a, b, queries);
  REQUIRE(batch.size() == queries.size());
  Comparison c;
  for (std::size_t i = 0; i < queries.size(); ++i) {
    const KltResult reference =
        track_klt(a, queries[i].reference_centre, b, queries[i].initial, queries[i].options);
    if (batch[i].converged != reference.converged) {
      ++c.flag_mismatches;
    }
    if (!reference.converged || !batch[i].converged) {
      continue;
    }
    ++c.converged;
    c.worst_position =
        std::max(c.worst_position, (batch[i].warp.translation - reference.warp.translation).norm());
    const auto angle = [](const PatternWarp& w) {
      return std::atan2(w.linear(1, 0) - w.linear(0, 1), w.linear(0, 0) + w.linear(1, 1));
    };
    c.worst_rotation =
        std::max(c.worst_rotation, std::abs(angle(batch[i].warp) - angle(reference.warp)));
  }
  return c;
}

void check_parity(Device& device, unsigned seed) {
  const GrayImage a = render_reference();
  const GrayImage b = render_target(0.02, 1.015, 1.4, -0.8);
  const std::vector<KltQuery> queries = make_queries(300, seed, 8);
  const Comparison c = compare(device, queries, a, b);
  CHECK(c.converged > 250);
  CHECK(c.flag_mismatches <= 6);  // Trackers on the tolerance edge may flip with float rounding.
  CHECK(c.worst_position <= kTolerancePx);
  CHECK(c.worst_rotation <= kToleranceRad);
}

}  // namespace

TEST_CASE("klt_parity: the CPU device matches the reference tracker", "[klt_parity]") {
  auto device = Device::create(false);
  check_parity(*device, 21);
}

TEST_CASE("klt_parity: the GPU matches the reference tracker", "[klt_parity]") {
  auto device = Device::create();
  if (device->is_cpu()) {
    SKIP("no usable GPU on this machine");
  }
  INFO("GPU backend: " << device->backend_name());
  check_parity(*device, 22);
}

TEST_CASE("klt_parity: convergence flags are reported per tracker", "[klt_parity]") {
  const GrayImage a = render_reference();
  const GrayImage b = render_target(0.02, 1.015, 1.4, -0.8);
  std::vector<KltQuery> queries = make_queries(20, 23, 8);
  queries[0].reference_centre = Vec2(3.0, 3.0);                // Pattern leaves the image.
  queries[1].initial.translation = Vec2(kWidth + 50.0, 40.0);  // Starts outside the image.
  queries[2].options.max_iterations = 1;                       // Too few iterations to settle.
  queries[3].options.model = WarpModel::kTranslation;          // Handled by the reference path.
  for (const bool gpu : {false, true}) {
    auto device = Device::create(gpu);
    const std::vector<KltResult> results = track_klt_batch(*device, a, b, queries);
    CHECK_FALSE(results[0].converged);
    CHECK_FALSE(results[1].converged);
    CHECK_FALSE(results[2].converged);
    int converged = 0;
    for (std::size_t i = 4; i < results.size(); ++i) {
      converged += results[i].converged ? 1 : 0;
    }
    CHECK(converged >= 12);
  }
}
