// Focal length initialisation from two-view geometry (S04 chunk 04F).

#include "librecam/focal_init.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "support/scene.hpp"

using namespace librecam;
using librecam::testing::TestRng;

namespace {

constexpr int kWidth = 1920;
constexpr int kHeight = 1080;
constexpr double kFocal = 1500.0;
constexpr double kPi = 3.14159265358979323846;

enum class Motion : std::uint8_t {
  kDolly,        ///< Sideways travel with yaw, pitch and roll: the S01 "dolly" path.
  kTranslation,  ///< The same travel with no rotation at all (focal not observable).
  kOrbit,        ///< Circling a fixated target at constant radius (degenerate for two views).
};

Sophus::SE3d camera_at(Motion motion, double s, const Vec3& phase) {
  if (motion == Motion::kOrbit) {
    const Vec3 target(0.0, 0.0, 7.0);
    const double angle = (-30.0 + (60.0 * s)) * kPi / 180.0;
    const Vec3 pos(target.x() + (4.0 * std::sin(angle)), 0.0, target.z() - (4.0 * std::cos(angle)));
    const Vec3 z = (target - pos).normalized();
    const Vec3 x = Vec3(0.0, 1.0, 0.0).cross(z).normalized();
    const Vec3 y = z.cross(x);
    Eigen::Matrix3d r;
    r.row(0) = x;
    r.row(1) = y;
    r.row(2) = z;
    const Sophus::SO3d rot(Eigen::Quaterniond(r).normalized());
    return {rot, -(rot * pos)};
  }
  const Vec3 pos(-1.5 + (3.0 * s), 0.3 * std::sin((2.0 * kPi * s) + phase.x()), 0.6 * s);
  Vec3 rotation = Vec3::Zero();
  if (motion == Motion::kDolly) {
    rotation = Vec3(0.04 * std::sin((4.0 * kPi * s) + phase.z()),
                    0.12 * std::sin((2.0 * kPi * s) + phase.y()), 0.02 * std::sin(2.0 * kPi * s));
  }
  const Sophus::SO3d rot = Sophus::SO3d::exp(rotation);
  return {rot, -(rot * pos)};
}

std::vector<Track> make_tracks(Motion motion, int frames, int points, double noise_px,
                               double outlier_fraction, std::uint64_t seed) {
  TestRng geo(seed);
  TestRng noise(seed + 1000);
  TestRng outlier(seed + 2000);
  std::vector<Track> tracks;
  std::vector<Vec3> world;
  for (int p = 0; p < points; ++p) {
    world.emplace_back(geo.uniform(-3.0, 3.0), geo.uniform(-2.0, 2.0), geo.uniform(4.0, 10.0));
    tracks.push_back(Track{.id = p, .observations = {}});
  }
  const Vec3 phase(geo.uniform(0.0, 2.0 * kPi), geo.uniform(0.0, 2.0 * kPi),
                   geo.uniform(0.0, 2.0 * kPi));
  for (int f = 0; f < frames; ++f) {
    const Sophus::SE3d pose = camera_at(motion, static_cast<double>(f) / (frames - 1), phase);
    for (int p = 0; p < points; ++p) {
      const Vec3 cam = pose * world[static_cast<std::size_t>(p)];
      Vec2 uv((kFocal * cam.x() / cam.z()) + (0.5 * kWidth),
              (kFocal * cam.y() / cam.z()) + (0.5 * kHeight));
      if (cam.z() <= 0.1 || uv.x() < 0 || uv.x() >= kWidth || uv.y() < 0 || uv.y() >= kHeight) {
        continue;
      }
      uv += noise_px * Vec2(noise.normal(), noise.normal());
      if (outlier.uniform01() < outlier_fraction) {
        uv = Vec2(outlier.uniform(0.0, kWidth), outlier.uniform(0.0, kHeight));
      }
      tracks[static_cast<std::size_t>(p)].observations.push_back(Observation{f, uv});
    }
  }
  return tracks;
}

FocalEstimate estimate(const std::vector<Track>& tracks) {
  const Result<FocalEstimate> result = estimate_focal_from_tracks(tracks, kWidth, kHeight);
  REQUIRE(result.ok());
  return result.value();
}

}  // namespace

TEST_CASE("focal_init: rejects a missing image size", "[core][focal_init]") {
  CHECK_FALSE(estimate_focal_from_tracks({}, 0, 1080).ok());
  CHECK_FALSE(estimate_focal_from_tracks({}, 1920, -1).ok());
}

TEST_CASE("focal_init: too little data is low confidence, not an error", "[core][focal_init]") {
  const FocalEstimate none = estimate({});
  CHECK(none.low_confidence);
  CHECK(none.focal_px == 0.0);
  CHECK_FALSE(none.note.empty());

  const FocalEstimate few = estimate(make_tracks(Motion::kDolly, 20, 6, 0.1, 0.0, 3));
  CHECK(few.low_confidence);
  CHECK(few.pairs_used == 0);
}

TEST_CASE("focal_init: a dolly with rotation gives the focal within 10%", "[core][focal_init]") {
  int confident = 0;
  int within = 0;
  for (std::uint64_t seed = 1; seed <= 5; ++seed) {
    const double noise = seed % 2 == 0 ? 0.5 : 0.1;
    const double outliers = seed % 3 == 0 ? 0.05 : 0.0;
    const FocalEstimate e = estimate(make_tracks(Motion::kDolly, 60, 150, noise, outliers, seed));
    UNSCOPED_INFO("seed " << seed << " focal " << e.focal_px << " low " << e.low_confidence
                          << " spread " << e.pair_spread << " pairs " << e.pairs_used);
    if (!e.low_confidence) {
      ++confident;
      if (std::abs((e.focal_px / kFocal) - 1.0) < 0.10) {
        ++within;
      }
    }
  }
  CHECK(confident >= 4);                // The method must usually commit on a good shot.
  CHECK(within * 10 >= confident * 9);  // And be right when it does.
}

TEST_CASE("focal_init: motions that do not constrain the focal are low confidence",
          "[core][focal_init]") {
  for (std::uint64_t seed = 1; seed <= 2; ++seed) {
    const FocalEstimate still =
        estimate(make_tracks(Motion::kTranslation, 60, 150, 0.3, 0.0, seed));
    INFO("translation seed " << seed << " focal " << still.focal_px << " spread "
                             << still.pair_spread << " pairs " << still.pairs_used);
    CHECK(still.low_confidence);
    CHECK_FALSE(still.note.empty());
    const FocalEstimate orbit = estimate(make_tracks(Motion::kOrbit, 60, 150, 0.3, 0.0, seed));
    INFO("orbit seed " << seed << " focal " << orbit.focal_px << " spread " << orbit.pair_spread
                       << " pairs " << orbit.pairs_used);
    CHECK(orbit.low_confidence);
  }
}

TEST_CASE("focal_init: the estimate is deterministic for a seed", "[core][focal_init]") {
  const std::vector<Track> tracks = make_tracks(Motion::kDolly, 40, 120, 0.5, 0.05, 4);
  const FocalEstimate a = estimate(tracks);
  const FocalEstimate b = estimate(tracks);
  CHECK(a.focal_px == b.focal_px);
  CHECK(a.pair_spread == b.pair_spread);
}

// Hidden: needs the generated S01 corpus (tools/synth/synth_v1.py --corpus). Run with
//   LIBRECAM_CORPUS_V1=<corpus root> librecam_tests "[focal_init_corpus]"
// Registered in docs/finalTests.md.
TEST_CASE("focal_init: S01 corpus, within 10% on 90% of confident shots",
          "[.][focal_init_corpus]") {
  const char* root = std::getenv("LIBRECAM_CORPUS_V1");  // NOLINT(concurrency-mt-unsafe)
  if (root == nullptr) {
    SKIP("LIBRECAM_CORPUS_V1 is not set");
  }
  int shots = 0;
  int confident = 0;
  int within = 0;
  for (const auto& entry : std::filesystem::directory_iterator(root)) {
    const Result<Project> project = load_project(entry.path() / "project.json");
    std::ifstream truth_file(entry.path() / "truth.json");
    if (!project.ok() || !truth_file) {
      continue;
    }
    const double truth = nlohmann::json::parse(truth_file).at("camera").at("fx").get<double>();
    const Result<FocalEstimate> result =
        estimate_focal_from_tracks(project.value().tracks, project.value().camera.image_width,
                                   project.value().camera.image_height);
    REQUIRE(result.ok());
    const FocalEstimate& e = result.value();
    ++shots;
    const double error = (e.focal_px / truth) - 1.0;
    if (!e.low_confidence) {
      ++confident;
      within += std::abs(error) < 0.10 ? 1 : 0;
    }
    std::cout << entry.path().filename().string() << " focal " << e.focal_px << " error "
              << 100.0 * error << "% low " << e.low_confidence << " confidence " << e.confidence
              << " pairs " << e.pairs_used << "/" << e.pairs_tried << " spread " << e.pair_spread
              << "\n";
  }
  std::cout << shots << " shots, " << confident << " confident, " << within << " within 10%\n";
  REQUIRE(shots > 0);
  CHECK(confident * 3 >= shots);  // Dolly and handheld shots are half the corpus.
  CHECK(within * 10 >= confident * 9);
}
