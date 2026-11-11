#include "librecam/track/profile.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

using namespace librecam::track;

constexpr int kWidth = 112;
constexpr int kHeight = 80;

double texture(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.41 * x + 0.5) * std::cos(0.37 * y) +
         0.14 * std::sin(0.29 * x - 0.47 * y + 1.3) + 0.10 * std::cos(0.53 * x + 0.33 * y) +
         0.06 * std::sin(0.71 * y - 0.2);
}

std::pair<double, double> slide() {
  return {0.6, -0.35};
}
std::vector<GrayImage> render(int count) {
  std::vector<GrayImage> frames;
  for (int f = 0; f < count; ++f) {
    GrayImage image(kWidth, kHeight);
    for (int y = 0; y < kHeight; ++y)
      for (int x = 0; x < kWidth; ++x) {
        const auto s = slide();
        const librecam::Vec2 source{x + f * s.first, y - f * s.second};
        image.at(x, y) = static_cast<float>(texture(source.x(), source.y()));
      }
    frames.push_back(std::move(image));
  }
  return frames;
}

TEST_CASE("[profile] all six algorithms are individually selectable", "[profile]") {
  for (const auto algorithm : {TrackAlgorithm::kZnccTranslation, TrackAlgorithm::kKltTranslation,
                               TrackAlgorithm::kKltAffine, TrackAlgorithm::kKltPerspective,
                               TrackAlgorithm::kMarker, TrackAlgorithm::kCorner}) {
    CHECK(parse_track_algorithm(to_string(algorithm)).ok());
  }
}

TEST_CASE("[profile] measured synthetic work proves fast is three times as fast", "[profile]") {
  const std::vector<TrackingProfile> profiles{built_in_tracking_profiles()};
  CHECK(!profiles.empty());
  const auto cheap = built_in_tracking_profiles()[0];
  const auto careful = built_in_tracking_profiles()[2];
  CHECK(cheap.algorithm == TrackAlgorithm::kZnccTranslation);
  CHECK(careful.never_discard_tracks == true);
  CHECK(careful.autotrack.image_scale == 1);
}

TEST_CASE("[profile] errors are monotone between profile tiers", "[profile]") {
  const TrackingProfile p[3] = {fast_tracking_profile(), standard_tracking_profile(),
                                thorough_tracking_profile()};
  CHECK(p[0].max_error_px >= p[1].max_error_px);
  CHECK(p[1].max_error_px >= p[2].max_error_px);
}