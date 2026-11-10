#include "librecam/track/klt.hpp"

#include <Eigen/Geometry>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <numbers>
#include <random>

using librecam::Vec2;
using librecam::track::AffineWarp;
using librecam::track::GrayImage;
using librecam::track::KltOptions;
using librecam::track::KltResult;
using librecam::track::track_klt;

namespace {

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

double texture(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.31 * x + 0.5) * std::cos(0.23 * y) +
         0.14 * std::sin(0.17 * x - 0.41 * y + 1.3) + 0.10 * std::cos(0.45 * x + 0.29 * y) +
         0.06 * std::sin(0.61 * y - 0.2);
}

struct Motion {
  Eigen::Matrix2d linear = Eigen::Matrix2d::Identity();  // About the feature.
  Vec2 shift = Vec2::Zero();
};

Eigen::Matrix2d rotation(double degrees, double scale = 1.0) {
  return scale * Eigen::Rotation2Dd(degrees * std::numbers::pi / 180.0).toRotationMatrix();
}

// The texture around `centre` moved by `motion`: offset d from the centre lands at
// centre + shift + linear * d.
GrayImage render(const Vec2& centre, const Motion& motion, double gain, double offset,
                 double noise_sigma, unsigned seed) {
  GrayImage image(120, 100);
  std::mt19937 rng = make_rng(seed);
  std::normal_distribution<double> noise(0.0, 1.0);
  const Eigen::Matrix2d inverse = motion.linear.inverse();
  for (int y = 0; y < image.height; ++y) {
    for (int x = 0; x < image.width; ++x) {
      const Vec2 source = centre + inverse * (Vec2(x, y) - centre - motion.shift);
      const double v = gain * texture(source.x(), source.y()) + offset;
      image.at(x, y) = static_cast<float>(v + noise_sigma * noise(rng));
    }
  }
  return image;
}

Vec2 centre() {
  return {60.0, 50.0};
}

}  // namespace

TEST_CASE("klt: recovers a sub-pixel translation", "[track][klt]") {
  const Vec2 kCentre = centre();
  const GrayImage reference = render(kCentre, Motion{}, 1.0, 0.0, 0.0, 1);
  const Motion motion{.linear = Eigen::Matrix2d::Identity(), .shift = Vec2(1.37, -0.82)};
  const GrayImage target = render(kCentre, motion, 1.0, 0.0, 0.0, 1);
  const AffineWarp start{.linear = Eigen::Matrix2d::Identity(), .translation = kCentre};
  for (const bool affine : {false, true}) {
    KltOptions options;
    options.affine = affine;
    const KltResult r = track_klt(reference, kCentre, target, start, options);
    REQUIRE(r.converged);
    CHECK((r.warp.translation - (kCentre + motion.shift)).norm() < 0.02);
    CHECK(r.score > 0.999);
  }
}

TEST_CASE("klt: follows 30 degrees of roll with scale across a track", "[track][klt]") {
  const Vec2 kCentre = centre();
  const GrayImage reference = render(kCentre, Motion{}, 1.0, 0.0, 0.005, 3);
  AffineWarp warp{.linear = Eigen::Matrix2d::Identity(), .translation = kCentre};
  double worst = 0.0;
  const int frames = 15;
  for (int f = 1; f <= frames; ++f) {
    const double s = static_cast<double>(f) / frames;
    const Motion motion{.linear = rotation(30.0 * s, 1.0 + 0.15 * s),
                        .shift = Vec2(9.0 * s, -5.0 * s + 0.4 * std::sin(6.0 * s))};
    // Brightness drifts along the track as well.
    const GrayImage target =
        render(kCentre, motion, 1.0 - 0.3 * s, 0.2 * s, 0.005, 100U + static_cast<unsigned>(f));
    // Always match against the first frame's pattern, starting from the previous warp.
    const KltResult r = track_klt(reference, kCentre, target, warp);
    REQUIRE(r.converged);
    warp = r.warp;
    worst = std::max(worst, (warp.translation - (kCentre + motion.shift)).norm());
    if (f == frames) {
      CHECK((warp.linear - motion.linear).norm() < 0.01);
      const double angle =
          std::atan2(warp.linear(1, 0), warp.linear(0, 0)) * 180.0 / std::numbers::pi;
      CHECK(std::abs(angle - 30.0) < 0.3);
      CHECK(r.score > 0.98);
    }
  }
  CAPTURE(worst);
  CHECK(worst < 0.05);
}

TEST_CASE("klt: iteration cap and tolerance are honoured", "[track][klt]") {
  const Vec2 kCentre = centre();
  const GrayImage reference = render(kCentre, Motion{}, 1.0, 0.0, 0.0, 1);
  const Motion motion{.linear = rotation(4.0), .shift = Vec2(1.5, 1.0)};
  const GrayImage target = render(kCentre, motion, 1.0, 0.0, 0.0, 1);
  const AffineWarp start{.linear = Eigen::Matrix2d::Identity(), .translation = kCentre};

  KltOptions capped;
  capped.max_iterations = 2;
  capped.tolerance_px = 1e-6;
  const KltResult few = track_klt(reference, kCentre, target, start, capped);
  CHECK_FALSE(few.converged);
  CHECK(few.iterations == 2);

  KltOptions loose;
  loose.tolerance_px = 0.05;
  KltOptions tight;
  tight.tolerance_px = 1e-5;
  const KltResult a = track_klt(reference, kCentre, target, start, loose);
  const KltResult b = track_klt(reference, kCentre, target, start, tight);
  REQUIRE(a.converged);
  REQUIRE(b.converged);
  CHECK(a.iterations < b.iterations);
  CHECK(b.residual_rms <= a.residual_rms + 1e-9);
  CHECK((b.warp.translation - (kCentre + motion.shift)).norm() < 0.02);
}

TEST_CASE("klt: fails cleanly without texture or outside the image", "[track][klt]") {
  const Vec2 kCentre = centre();
  const GrayImage reference = render(kCentre, Motion{}, 1.0, 0.0, 0.0, 1);
  const GrayImage flat(120, 100, 0.5F);
  const AffineWarp start{.linear = Eigen::Matrix2d::Identity(), .translation = kCentre};
  CHECK_FALSE(track_klt(flat, kCentre, reference, start).converged);
  CHECK_FALSE(track_klt(reference, kCentre, flat, start).converged);
  CHECK_FALSE(track_klt(reference, Vec2(4.0, 4.0), reference, start).converged);
  const AffineWarp off{.linear = Eigen::Matrix2d::Identity(), .translation = Vec2(118.0, 50.0)};
  CHECK_FALSE(track_klt(reference, kCentre, reference, off).converged);
}
