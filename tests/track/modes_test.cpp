#include "librecam/track/modes.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

using librecam::Tracker;
using librecam::TrackerMode;
using librecam::Vec2;
using librecam::track::FeatureLocation;
using librecam::track::GrayImage;
using librecam::track::locate_corner;
using librecam::track::locate_feature;
using librecam::track::locate_marker;
using librecam::track::ModeOptions;

namespace {

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

// A disc of the given radius, area-sampled, on a gently sloping surround.
GrayImage render_spot(const Vec2& centre, double radius, double surround, double spot,
                      double noise_sigma, std::mt19937& rng) {
  std::normal_distribution<double> noise(0.0, 1.0);
  GrayImage image(72, 64);
  for (int y = 0; y < image.height; ++y) {
    for (int x = 0; x < image.width; ++x) {
      // Fraction of the pixel's area inside the disc, so the image's centroid is the disc's.
      const double distance = (Vec2(x, y) - centre).norm();
      double coverage = distance < radius ? 1.0 : 0.0;
      if (std::abs(distance - radius) < 1.0) {
        int inside = 0;
        for (int j = 0; j < 8; ++j) {
          for (int i = 0; i < 8; ++i) {
            const Vec2 p(x + (i + 0.5) / 8.0 - 0.5, y + (j + 0.5) / 8.0 - 0.5);
            inside += (p - centre).norm() < radius ? 1 : 0;
          }
        }
        coverage = inside / 64.0;
      }
      const double base = surround + 0.0004 * (x - 36) - 0.0003 * (y - 32);
      image.at(x, y) =
          static_cast<float>(base + (spot - surround) * coverage + noise_sigma * noise(rng));
    }
  }
  return image;
}

// Two soft edges crossing at `apex`, the pattern turned by `angle` and sheared by `skew`.
GrayImage render_saddle(const Vec2& apex, double angle, double skew, double noise_sigma,
                        std::mt19937& rng) {
  std::normal_distribution<double> noise(0.0, 1.0);
  GrayImage image(64, 64);
  const Vec2 a(std::cos(angle), std::sin(angle));
  const Vec2 b(-std::sin(angle + skew), std::cos(angle + skew));
  for (int y = 0; y < image.height; ++y) {
    for (int x = 0; x < image.width; ++x) {
      const Vec2 d = Vec2(x, y) - apex;
      image.at(x, y) =
          static_cast<float>(0.5 + 0.4 * std::tanh(d.dot(a) / 1.2) * std::tanh(d.dot(b) / 1.2) +
                             noise_sigma * noise(rng));
    }
  }
  return image;
}

Vec2 spot_path(int frame) {
  const double s = frame / 499.0;
  return {36.0 + 11.0 * std::sin(7.0 * s) + 2.3 * s, 32.0 + 8.0 * std::cos(5.0 * s) - 1.7 * s};
}

}  // namespace

TEST_CASE("modes: marker mode shows no drift over 500 frames", "[track][modes]") {
  std::mt19937 rng = make_rng(11);
  ModeOptions options;
  options.search_half_width = 4;
  options.search_half_height = 4;
  Vec2 predicted = spot_path(0) + Vec2(1.4, -0.8);
  double worst = 0.0;
  double early = 0.0;
  double late = 0.0;
  for (int frame = 0; frame < 500; ++frame) {
    const Vec2 truth = spot_path(frame);
    // The spot dims and the surround brightens along the shot.
    const double s = frame / 499.0;
    const GrayImage image = render_spot(truth, 3.6, 0.2 + 0.15 * s, 0.85 - 0.2 * s, 0.004, rng);
    const FeatureLocation found = locate_marker(image, predicted, options);
    CAPTURE(frame, truth.x(), truth.y(), predicted.x(), predicted.y(), found.score);
    REQUIRE(found.found);
    const double error = (found.position - truth).norm();
    worst = std::max(worst, error);
    (frame < 100 ? early : late) += frame < 100 || frame >= 400 ? error / 100.0 : 0.0;
    predicted = found.position;
  }
  CAPTURE(worst, early, late);
  CHECK(worst < 0.05);
  CHECK(late < early + 0.01);  // The last hundred frames are no worse than the first hundred.
}

TEST_CASE("modes: marker mode handles a dark spot and refuses a blank frame", "[track][modes]") {
  std::mt19937 rng = make_rng(3);
  const Vec2 truth(30.3, 28.7);
  const GrayImage dark = render_spot(truth, 4.2, 0.8, 0.15, 0.003, rng);
  const FeatureLocation found = locate_marker(dark, truth + Vec2(-5.0, 4.0));
  REQUIRE(found.found);
  CHECK((found.position - truth).norm() < 0.05);
  CHECK(found.score > 0.9);

  CHECK_FALSE(locate_marker(GrayImage(72, 64, 0.5F), truth).found);
  CHECK_FALSE(locate_marker(dark, Vec2(2.0, 2.0)).found);  // Window leaves the image.
  CHECK_FALSE(locate_marker(GrayImage(), truth).found);
}

TEST_CASE("modes: corner mode finds the apex of a turned, sheared saddle", "[track][modes]") {
  std::mt19937 rng = make_rng(5);
  double worst = 0.0;
  for (int k = 0; k < 8; ++k) {
    const Vec2 truth(31.0 + 0.37 * k, 30.0 - 0.21 * k);
    const GrayImage image = render_saddle(truth, 0.35 * k, 0.1 * (k % 3) - 0.1, 0.004, rng);
    const FeatureLocation found = locate_corner(image, truth + Vec2(2.0 - 0.5 * k, -1.5 + 0.4 * k));
    REQUIRE(found.found);
    worst = std::max(worst, (found.position - truth).norm());
    CHECK(found.score > 0.5);
  }
  CAPTURE(worst);
  CHECK(worst < 0.05);
}

TEST_CASE("modes: corner mode refuses a single edge and a blank frame", "[track][modes]") {
  GrayImage edge(64, 64);
  for (int y = 0; y < edge.height; ++y) {
    for (int x = 0; x < edge.width; ++x) {
      edge.at(x, y) = static_cast<float>(0.5 + 0.4 * std::tanh((x - 31.3) / 1.2));
    }
  }
  CHECK_FALSE(locate_corner(edge, Vec2(31.0, 30.0)).found);
  CHECK_FALSE(locate_corner(GrayImage(64, 64, 0.5F), Vec2(31.0, 30.0)).found);
  CHECK_FALSE(locate_corner(edge, Vec2(3.0, 3.0)).found);
}

TEST_CASE("modes: the mode is chosen per tracker and survives a save", "[track][modes]") {
  std::mt19937 rng = make_rng(9);
  const Vec2 truth(33.4, 30.6);
  const GrayImage spot = render_spot(truth, 3.6, 0.2, 0.8, 0.003, rng);
  const GrayImage saddle = render_saddle(truth, 0.4, 0.0, 0.003, rng);

  Tracker tracker;
  tracker.id = 4;
  tracker.search = librecam::TrackerRegion{.half_width = 6.0, .half_height = 6.0};
  CHECK(tracker.mode == TrackerMode::kPattern);
  CHECK_FALSE(locate_feature(tracker, spot, truth).found);

  tracker.mode = TrackerMode::kMarker;
  const FeatureLocation marker = locate_feature(tracker, spot, truth + Vec2(2.0, 1.0));
  REQUIRE(marker.found);
  CHECK((marker.position - truth).norm() < 0.05);

  tracker.mode = TrackerMode::kCorner;
  const FeatureLocation corner = locate_feature(tracker, saddle, truth + Vec2(1.0, -1.0));
  REQUIRE(corner.found);
  CHECK((corner.position - truth).norm() < 0.05);

  const auto reread = Tracker::from_json(tracker.to_json());
  REQUIRE(reread.ok());
  CHECK(reread.value().mode == TrackerMode::kCorner);
  nlohmann::json legacy = tracker.to_json();
  legacy.erase("mode");
  const auto defaulted = Tracker::from_json(legacy);
  REQUIRE(defaulted.ok());
  CHECK(defaulted.value().mode == TrackerMode::kPattern);
  legacy["mode"] = "wobble";
  CHECK_FALSE(Tracker::from_json(legacy).ok());
}
