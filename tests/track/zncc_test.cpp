#include "librecam/track/zncc.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

using librecam::Vec2;
using librecam::track::GrayImage;
using librecam::track::match_zncc;
using librecam::track::sample;
using librecam::track::zncc_score;
using librecam::track::ZnccMatch;
using librecam::track::ZnccOptions;

namespace {

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

// Smooth band-limited texture, defined for any real coordinate so a shift is exact.
double texture(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.31 * x + 0.5) * std::cos(0.23 * y) +
         0.14 * std::sin(0.17 * x - 0.41 * y + 1.3) + 0.10 * std::cos(0.45 * x + 0.29 * y) +
         0.06 * std::sin(0.61 * y - 0.2);
}

// Image of the texture moved by `shift`: a feature at p in the unshifted image is at p + shift.
GrayImage render(const Vec2& shift, double gain, double offset, double noise_sigma, unsigned seed) {
  GrayImage image(96, 80);
  std::mt19937 rng = make_rng(seed);
  std::normal_distribution<double> noise(0.0, 1.0);
  for (int y = 0; y < image.height; ++y) {
    for (int x = 0; x < image.width; ++x) {
      const double v = gain * texture(x - shift.x(), y - shift.y()) + offset;
      image.at(x, y) = static_cast<float>(v + noise_sigma * noise(rng));
    }
  }
  return image;
}

}  // namespace

TEST_CASE("zncc: bicubic sampling reproduces pixels and interpolates smoothly", "[track][zncc]") {
  const GrayImage image = render(Vec2(0.0, 0.0), 1.0, 0.0, 0.0, 1);
  CHECK(std::abs(sample(image, 40.0, 30.0) - static_cast<double>(image.at(40, 30))) < 1e-7);
  CHECK(std::abs(sample(image, 40.37, 30.81) - texture(40.37, 30.81)) < 2e-3);
  CHECK(std::isfinite(sample(image, -3.0, 500.0)));
}

TEST_CASE("zncc: score is 1 on itself and unchanged by gain and offset", "[track][zncc]") {
  const GrayImage a = render(Vec2(0.0, 0.0), 1.0, 0.0, 0.0, 1);
  const GrayImage b = render(Vec2(0.0, 0.0), 2.3, -0.4, 0.0, 1);
  const Vec2 c(48.0, 40.0);
  CHECK(std::abs(zncc_score(a, c, a, c, 8, 8) - 1.0) < 1e-9);
  CHECK(std::abs(zncc_score(a, c, b, c, 8, 8) - 1.0) < 1e-5);
  CHECK(zncc_score(a, c, a, Vec2(53.0, 44.0), 8, 8) < 0.9);
  CHECK(zncc_score(a, Vec2(2.0, 2.0), a, c, 8, 8) == -1.0);
  const GrayImage flat(96, 80, 0.5F);
  CHECK(zncc_score(a, c, flat, c, 8, 8) == -1.0);
}

TEST_CASE("zncc: sub-pixel shifts are recovered within 0.05 px under noise", "[track][zncc]") {
  const GrayImage reference = render(Vec2(0.0, 0.0), 1.0, 0.0, 0.01, 11);
  const Vec2 centre(48.0, 40.0);
  double worst = 0.0;
  unsigned seed = 100;
  for (const double sx : {-6.37, -0.5, 0.0, 0.25, 3.81, 9.5}) {
    for (const double sy : {-4.12, 0.5, 2.66, 7.03}) {
      const Vec2 shift(sx, sy);
      const GrayImage target = render(shift, 1.0, 0.0, 0.01, ++seed);
      const ZnccMatch m = match_zncc(reference, centre, target, centre);
      REQUIRE(m.found);
      CHECK(m.refined);
      CHECK(m.score > 0.95);
      worst = std::max(worst, (m.position - (centre + shift)).norm());
    }
  }
  CAPTURE(worst);
  CHECK(worst < 0.05);
}

TEST_CASE("zncc: brightness and contrast changes do not move the match", "[track][zncc]") {
  const GrayImage reference = render(Vec2(0.0, 0.0), 1.0, 0.0, 0.005, 21);
  const Vec2 centre(48.0, 40.0);
  const Vec2 shift(4.3, -2.7);
  const ZnccMatch plain = match_zncc(reference, centre, render(shift, 1.0, 0.0, 0.0, 1), centre);
  const ZnccMatch graded = match_zncc(reference, centre, render(shift, 0.45, 0.35, 0.0, 1), centre);
  REQUIRE(plain.found);
  REQUIRE(graded.found);
  CHECK((graded.position - (centre + shift)).norm() < 0.05);
  CHECK((graded.position - plain.position).norm() < 1e-3);
  CHECK(std::abs(graded.score - plain.score) < 1e-4);
}

TEST_CASE("zncc: no match is reported outside the search or on a flat target", "[track][zncc]") {
  const GrayImage reference = render(Vec2(0.0, 0.0), 1.0, 0.0, 0.0, 1);
  const Vec2 centre(48.0, 40.0);
  const GrayImage flat(96, 80, 0.5F);
  CHECK_FALSE(match_zncc(reference, centre, flat, centre).found);
  CHECK_FALSE(match_zncc(reference, Vec2(3.0, 3.0), reference, centre).found);

  std::mt19937 rng = make_rng(5);
  std::uniform_real_distribution<float> uniform(0.0F, 1.0F);
  GrayImage noise(96, 80);
  for (float& v : noise.pixels) {
    v = uniform(rng);
  }
  const ZnccMatch m = match_zncc(reference, centre, noise, centre);
  CHECK_FALSE(m.found);
  CHECK(m.score < 0.5);

  // Deterministic: the same inputs give the same bits.
  const GrayImage target = render(Vec2(1.4, 0.6), 1.0, 0.0, 0.01, 9);
  const ZnccMatch first = match_zncc(reference, centre, target, centre);
  const ZnccMatch second = match_zncc(reference, centre, target, centre);
  CHECK(first.position == second.position);
  CHECK(first.score == second.score);
}
