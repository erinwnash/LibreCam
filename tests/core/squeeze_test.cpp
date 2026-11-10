// Anamorphic squeeze detection (S04 chunk 04K).

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>
#include <vector>

#include "librecam/squeeze_detect.hpp"

using namespace librecam;

namespace {

constexpr int kWidth = 1920;
constexpr int kHeight = 1080;
constexpr double kFocal = 1500.0;  // Vertical focal length, pixels.

// A handheld-style move (translation on every axis, rotation about every axis) past a cloud of
// points, recorded through a lens that squeezes the picture horizontally by `squeeze`.
std::vector<Track> squeezed_shot(double squeeze, double noise_px, unsigned seed, int frames = 24,
                                 double motion = 1.0) {
  std::mt19937 rng = std::mt19937(seed);
  std::uniform_real_distribution<double> unit(-1.0, 1.0);
  std::normal_distribution<double> noise(0.0, noise_px);
  std::vector<Vec3> points;
  for (int i = 0; i < 150; ++i) {
    // Wide enough to fill the frame of the widest lens tested.
    points.emplace_back(9.0 * unit(rng), 3.0 * unit(rng), 9.0 + (4.0 * unit(rng)));
  }
  std::vector<Track> tracks(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    tracks[i].id = static_cast<int>(i);
  }
  for (int frame = 0; frame < frames; ++frame) {
    const double t = motion * static_cast<double>(frame) / (frames - 1);
    const Vec3 position(1.6 * t, 0.5 * std::sin(3.0 * t), 0.9 * t * t);
    const Eigen::Matrix3d rotation =
        (Eigen::AngleAxisd(0.20 * t, Vec3::UnitY()) * Eigen::AngleAxisd(-0.12 * t, Vec3::UnitX()) *
         Eigen::AngleAxisd(0.15 * std::sin(2.0 * t), Vec3::UnitZ()))
            .toRotationMatrix();
    for (std::size_t i = 0; i < points.size(); ++i) {
      const Vec3 camera = rotation.transpose() * (points[i] - position);
      if (camera.z() < 0.5) {
        continue;
      }
      const Vec2 uv((0.5 * kWidth) + ((kFocal / squeeze) * camera.x() / camera.z()) + noise(rng),
                    (0.5 * kHeight) + (kFocal * camera.y() / camera.z()) + noise(rng));
      if (uv.x() < 0.0 || uv.x() >= kWidth || uv.y() < 0.0 || uv.y() >= kHeight) {
        continue;
      }
      tracks[i].observations.push_back(Observation{frame, uv});
    }
  }
  return tracks;
}

}  // namespace

TEST_CASE("squeeze: detects none, 1.33, 1.5 and 2.0 on synthetic shots", "[core][squeeze]") {
  unsigned seed = 11;
  for (const double truth : {1.0, 1.33, 1.5, 2.0}) {
    const auto detected = detect_squeeze(squeezed_shot(truth, 0.3, seed++), kWidth, kHeight);
    REQUIRE(detected.ok());
    const SqueezeEstimate& out = detected.value();
    INFO("truth " << truth << " detected " << out.detected << " confidence " << out.confidence
                  << " pairs " << out.pairs_used << " note " << out.note);
    CHECK_FALSE(out.low_confidence);
    CHECK(out.confidence > 0.3);
    CHECK(std::abs(out.detected - truth) < 0.04 * truth);
    CHECK(out.snapped);
    CHECK(out.squeeze == Catch::Approx(truth));
    CHECK(out.source == SqueezeSource::kDetected);
    CHECK(out.estimated);
    CHECK(std::abs(out.focal_px - kFocal) < 0.1 * kFocal);
  }
}

TEST_CASE("squeeze: a confident odd ratio is reported unsnapped", "[core][squeeze]") {
  const auto detected = detect_squeeze(squeezed_shot(1.65, 0.3, 21U), kWidth, kHeight);
  REQUIRE(detected.ok());
  const SqueezeEstimate& out = detected.value();
  CHECK_FALSE(out.low_confidence);
  CHECK_FALSE(out.snapped);
  CHECK(std::abs(out.squeeze - 1.65) < 0.04 * 1.65);
}

TEST_CASE("squeeze: the user's value always stands", "[core][squeeze]") {
  // Weak shot: two frames barely apart. Low confidence must not override the user.
  SqueezeOptions options;
  options.user_squeeze = 1.8;
  const auto weak = detect_squeeze(squeezed_shot(1.0, 1.0, 31U, 3, 0.01), kWidth, kHeight, options);
  REQUIRE(weak.ok());
  CHECK(weak.value().low_confidence);
  CHECK(weak.value().squeeze == 1.8);
  CHECK(weak.value().source == SqueezeSource::kUser);
  CHECK_FALSE(weak.value().estimated);
  CHECK_FALSE(weak.value().disagrees_with_user);

  // Without a user value the same shot falls back to 1.0, flagged as a guess.
  const auto fallback = detect_squeeze(squeezed_shot(2.0, 1.0, 31U, 3, 0.01), kWidth, kHeight);
  REQUIRE(fallback.ok());
  CHECK(fallback.value().low_confidence);
  CHECK(fallback.value().squeeze == 1.0);
  CHECK(fallback.value().source == SqueezeSource::kDefault);
  CHECK(fallback.value().estimated);
  CHECK_FALSE(fallback.value().note.empty());

  // A confident detection that differs warns but still does not replace the user's value.
  const auto strong = detect_squeeze(squeezed_shot(2.0, 0.3, 32U), kWidth, kHeight, options);
  REQUIRE(strong.ok());
  CHECK_FALSE(strong.value().low_confidence);
  CHECK(strong.value().squeeze == 1.8);
  CHECK(strong.value().disagrees_with_user);
  CHECK(std::abs(strong.value().detected - 2.0) < 0.08);

  // No tracks at all is not an error.
  const auto empty = detect_squeeze({}, kWidth, kHeight, options);
  REQUIRE(empty.ok());
  CHECK(empty.value().squeeze == 1.8);
}

TEST_CASE("squeeze: rejects bad input", "[core][squeeze]") {
  CHECK_FALSE(detect_squeeze({}, 0, kHeight).ok());
  SqueezeOptions options;
  options.user_squeeze = -1.0;
  CHECK_FALSE(detect_squeeze({}, kWidth, kHeight, options).ok());
}
