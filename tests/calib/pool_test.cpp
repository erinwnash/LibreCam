// Multi-shot calibration pooling (S04 chunk 04J).

#include "calib/pool.hpp"

#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <random>
#include <vector>

using namespace librecam;

namespace {

constexpr std::array<double, 4> kTruth = {-0.12, 0.03, 0.001, -0.002};

// A shot's profile: truth plus Gaussian error of `sigma` per parameter, reported honestly.
LensProfile shot_profile(double sigma, unsigned seed, Provenance provenance = Provenance::kSolved) {
  std::mt19937 rng = std::mt19937(seed);
  std::normal_distribution<double> noise(0.0, sigma);
  LensProfile profile;
  profile.model_id = "brown_conrady";
  profile.provenance = provenance;
  const std::size_t n = kTruth.size();
  profile.covariance.assign(n, std::vector<double>(n, 0.0));
  for (std::size_t i = 0; i < n; ++i) {
    profile.parameters.push_back(kTruth[i] + noise(rng));
    profile.covariance[i][i] = sigma * sigma;
  }
  return profile;
}

}  // namespace

TEST_CASE("pool: pooled covariance is smaller than any individual", "[calib][pool]") {
  std::vector<LensProfile> shots;
  const std::vector<double> sigmas = {0.004, 0.002, 0.006, 0.003};
  for (std::size_t i = 0; i < sigmas.size(); ++i) {
    shots.push_back(shot_profile(sigmas[i], 10U + static_cast<unsigned>(i)));
  }
  shots[1].provenance = Provenance::kMeasured;

  const auto pooled = pool_profiles(shots);
  REQUIRE(pooled.ok());
  const PoolResult& out = pooled.value();
  CHECK(out.used == 4);
  const std::size_t n = kTruth.size();
  for (std::size_t i = 0; i < n; ++i) {
    for (const LensProfile& shot : shots) {
      CHECK(out.profile.covariance[i][i] < shot.covariance[i][i]);
    }
    // Information form: 1 / sum(1 / sigma^2).
    double information = 0.0;
    for (const double s : sigmas) {
      information += 1.0 / (s * s);
    }
    CHECK(out.profile.covariance[i][i] == Catch::Approx(1.0 / information).epsilon(1e-9));
    CHECK(std::abs(out.profile.parameters[i] - kTruth[i]) <
          4.0 * std::sqrt(out.profile.covariance[i][i]));
  }
  // Provenance follows the strongest shot; the fused belief is offered as the lens prior.
  CHECK(out.profile.provenance == Provenance::kMeasured);
  REQUIRE(out.profile.priors.count("lens") == 1);
  CHECK(out.profile.priors.at("lens").value.size() == 4);
  CHECK(validate_prior(out.profile.priors.at("lens")).ok());
}

TEST_CASE("pool: a shot that disagrees with the rest is rejected", "[calib][pool]") {
  std::vector<LensProfile> shots;
  for (unsigned i = 0; i < 5; ++i) {
    shots.push_back(shot_profile(0.003, 20U + i));
  }
  shots[2].parameters[0] += 0.05;  // Confidently wrong k1: about 17 sigma.

  const auto pooled = pool_profiles(shots);
  REQUIRE(pooled.ok());
  const PoolResult& out = pooled.value();
  CHECK(out.used == 4);
  for (std::size_t i = 0; i < shots.size(); ++i) {
    CHECK(out.shots[i].used == (i != 2));
  }
  CHECK(out.shots[2].distance > 3.0);
  CHECK(std::abs(out.profile.parameters[0] - kTruth[0]) < 0.006);

  // With rejection off the outlier drags the pool.
  PoolOptions keep_all;
  keep_all.outlier_threshold = 0.0;
  const auto dragged = pool_profiles(shots, keep_all);
  REQUIRE(dragged.ok());
  CHECK(dragged.value().used == 5);
  CHECK(std::abs(dragged.value().profile.parameters[0] - kTruth[0]) > 0.006);
}

TEST_CASE("pool: two shots are never rejected, one shot passes through", "[calib][pool]") {
  std::vector<LensProfile> two = {shot_profile(0.003, 30U), shot_profile(0.003, 31U)};
  two[1].parameters[0] += 0.05;
  const auto pooled = pool_profiles(two);
  REQUIRE(pooled.ok());
  CHECK(pooled.value().used == 2);
  CHECK(pooled.value().shots[1].distance > 3.0);  // Still reported.

  const auto single = pool_profiles({two[0]});
  REQUIRE(single.ok());
  CHECK(single.value().profile.parameters[0] == Catch::Approx(two[0].parameters[0]));
}

TEST_CASE("pool: rejects bad input", "[calib][pool]") {
  CHECK_FALSE(pool_profiles({}).ok());
  std::vector<LensProfile> mixed = {shot_profile(0.003, 40U), shot_profile(0.003, 41U)};
  mixed[1].model_id = "division";
  CHECK_FALSE(pool_profiles(mixed).ok());
  std::vector<LensProfile> bare = {shot_profile(0.003, 42U)};
  bare[0].covariance.clear();
  CHECK_FALSE(pool_profiles(bare).ok());
  std::vector<LensProfile> flat = {shot_profile(0.003, 43U)};
  flat[0].covariance[0][0] = 0.0;
  CHECK_FALSE(pool_profiles(flat).ok());
}
