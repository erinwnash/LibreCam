// Two-view robust initialisation (chunk 07A). Synthetic dolly and orbit shots with a known
// relative pose, 15 % gross outliers and pixel noise; success is measured against the truth.

#include "librecam/two_view.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>
#include <vector>

using namespace librecam;

namespace {

constexpr int kWidth = 1920;
constexpr int kHeight = 1080;
constexpr int kPoints = 200;
constexpr double kOutlierFraction = 0.15;
constexpr double kNoisePx = 0.3;
constexpr double kPi = 3.14159265358979323846;

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

struct Shot {
  std::vector<Match> matches;
  Pose truth;  // Second camera from the first.
  std::vector<bool> is_inlier;
  Intrinsics k{1500.0, 1500.0, 0.5 * kWidth, 0.5 * kHeight};
};

Shot make_shot(unsigned seed, bool orbit) {
  std::mt19937 rng = make_rng(seed);
  std::uniform_real_distribution<double> ux(-3.0, 3.0);
  std::uniform_real_distribution<double> uy(-1.8, 1.8);
  std::uniform_real_distribution<double> uz(5.0, 12.0);
  std::normal_distribution<double> noise(0.0, kNoisePx);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  Shot shot;
  // Dolly: sideways translation. Orbit: a turn about the scene centre with the matching shift.
  const double angle = orbit ? 8.0 * kPi / 180.0 : 0.0;
  const Eigen::Matrix3d rotation = Eigen::AngleAxisd(angle, Vec3::UnitY()).toRotationMatrix();
  const Vec3 centre_of_interest(0.0, 0.0, 8.0);
  Vec3 translation =
      orbit ? Vec3(centre_of_interest - rotation * centre_of_interest) : Vec3(0.6, 0.05, 0.0);
  shot.truth = Pose{Sophus::SE3d{Sophus::SO3d(rotation), translation}};
  const Pose first{};
  while (static_cast<int>(shot.matches.size()) < kPoints) {
    const Vec3 world(ux(rng), uy(rng), uz(rng));
    const auto a = project(first, shot.k, world);
    const auto b = project(shot.truth, shot.k, world);
    if (!a || !b || a->x() < 0 || a->y() < 0 || a->x() > kWidth || a->y() > kHeight || b->x() < 0 ||
        b->y() < 0 || b->x() > kWidth || b->y() > kHeight) {
      continue;
    }
    Match m;
    m.a = *a + Vec2(noise(rng), noise(rng));
    m.b = *b + Vec2(noise(rng), noise(rng));
    const bool outlier = unit(rng) < kOutlierFraction;
    if (outlier) {
      m.b = Vec2(unit(rng) * kWidth, unit(rng) * kHeight);
    }
    shot.is_inlier.push_back(!outlier);
    shot.matches.push_back(m);
  }
  return shot;
}

double rotation_error_deg(const Pose& a, const Pose& b) {
  const Eigen::Matrix3d delta =
      a.camera_from_world.rotationMatrix().transpose() * b.camera_from_world.rotationMatrix();
  return Eigen::AngleAxisd(delta).angle() * 180.0 / kPi;
}

double direction_error_deg(const Pose& a, const Pose& b) {
  const Vec3 ta = a.camera_from_world.translation().normalized();
  const Vec3 tb = b.camera_from_world.translation().normalized();
  return std::acos(std::clamp(ta.dot(tb), -1.0, 1.0)) * 180.0 / kPi;
}

}  // namespace

TEST_CASE("two_view: the fit recovers the relative pose on dolly and orbit shots with 15% outliers",
          "[two_view]") {
  int succeeded = 0;
  int total = 0;
  for (const bool orbit : {false, true}) {
    for (unsigned seed = 0; seed < 25; ++seed) {
      const Shot shot = make_shot(100 + seed, orbit);
      TwoViewOptions options;
      options.calibration = shot.k;
      options.seed = seed + 1;
      const auto fit = estimate_relative_pose(shot.matches, options);
      ++total;
      if (!fit.ok()) {
        continue;
      }
      const TwoViewResult& r = fit.value();
      int true_inliers = 0;
      for (const int i : r.inliers) {
        true_inliers += shot.is_inlier[static_cast<std::size_t>(i)] ? 1 : 0;
      }
      const bool good =
          rotation_error_deg(r.relative, shot.truth) < 1.0 &&
          direction_error_deg(r.relative, shot.truth) < 3.0 && r.inliers.size() >= 150 &&
          static_cast<double>(true_inliers) >= 0.95 * static_cast<double>(r.inliers.size());
      succeeded += good ? 1 : 0;
    }
  }
  INFO(succeeded << " of " << total << " fits were accurate");
  CHECK(succeeded >= static_cast<int>(0.98 * total));
}

TEST_CASE("two_view: the parallax angle matches the geometry", "[two_view]") {
  const Shot shot = make_shot(7, false);
  TwoViewOptions options;
  options.calibration = shot.k;
  const auto fit = estimate_relative_pose(shot.matches, options);
  REQUIRE(fit.ok());
  // 0.6 m of sideways dolly at 5 to 12 m depth: roughly 3 to 7 degrees between the rays.
  const double degrees = fit.value().parallax_angle * 180.0 / kPi;
  CHECK(degrees > 2.0);
  CHECK(degrees < 9.0);
}

TEST_CASE("two_view: too few matches and a pure outlier set are errors", "[two_view]") {
  CHECK_FALSE(estimate_relative_pose(std::vector<Match>(4), TwoViewOptions{}).ok());
  std::mt19937 rng = make_rng(3);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  std::vector<Match> noise;
  for (int i = 0; i < 100; ++i) {
    noise.push_back(
        Match{Vec2(u(rng) * kWidth, u(rng) * kHeight), Vec2(u(rng) * kWidth, u(rng) * kHeight)});
  }
  TwoViewOptions options;
  options.calibration = Intrinsics{1500.0, 1500.0, 0.5 * kWidth, 0.5 * kHeight};
  options.min_inliers = 60;
  CHECK_FALSE(estimate_relative_pose(noise, options).ok());
}
