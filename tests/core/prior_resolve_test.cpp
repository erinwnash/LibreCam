#include "librecam/prior_resolve.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <string>

using namespace librecam;

namespace {

Prior block(const std::string& name, double value, Provenance provenance = Provenance::kEstimated) {
  Prior p;
  p.value = Eigen::VectorXd::Constant(1, value);
  p.covariance = Eigen::MatrixXd::Constant(1, 1, 100.0);
  p.confidence = 1.0;
  p.provenance = provenance;
  return p;
}

}  // namespace

TEST_CASE("prior_resolve own measured belief wins the walk", "[core][prior-resolve]") {
  ShotPriors sources;
  sources.community["focal"] = block("focal", 1900.0, Provenance::kCommunity);
  sources.family["focal"] = block("focal", 1700.0, Provenance::kFamily);
  sources.measured["focal"] = block("focal", 1800.0, Provenance::kMeasured);

  const ResolvedPrior resolved = resolve_prior("focal", sources);
  REQUIRE(resolved.prior.value.size() == 1);
  CHECK(resolved.prior.value(0) == Catch::Approx(1800.0));
  CHECK(resolved.provenance == Provenance::kMeasured);
  CHECK(resolved.tier == PriorTier::kMeasured);
  const std::string explanation = prior_resolution_explanation(resolved);
  CHECK(explanation.find("chosen from measured") != std::string::npos);
}

TEST_CASE("prior_resolve missing measured drops to community next", "[core][prior-resolve]") {
  ShotPriors sources;
  sources.family["focal"] = block("focal", 1700.0, Provenance::kFamily);
  sources.community["focal"] = block("focal", 1900.0, Provenance::kCommunity);

  const ResolvedPrior resolved = resolve_prior("focal", sources);
  CHECK(resolved.provenance == Provenance::kCommunity);
  CHECK(resolved.tier == PriorTier::kCommunity);
  const std::string explanation = prior_resolution_explanation(resolved);
  CHECK(explanation.find("chosen from community") != std::string::npos);
  CHECK(explanation.find("no measured prior for block") != std::string::npos);
}

TEST_CASE("family is the last typed tier left standing", "[core][prior-resolve]") {
  ShotPriors sources;
  sources.generic["focal"] = block("focal", 1234.0, Provenance::kGeneric);
  sources.family["lens"] = block("lens", 1.0, Provenance::kFamily);

  const ResolvedPrior focal = resolve_prior("focal", sources);
  CHECK(focal.provenance == Provenance::kGeneric);
  CHECK(resolve_prior("lens", sources).provenance == Provenance::kFamily);
}

TEST_CASE("generic by type precedes the kEstimated fallback", "[core][prior-resolve]") {
  ShotPriors sources;  // nothing filled at any level

  const ResolvedPrior resolved = resolve_prior("nope", sources);
  REQUIRE(resolved.tier == PriorTier::kUnknown);
  CHECK(resolved.provenance == Provenance::kEstimated);
  CHECK(validate_prior(resolved.prior).ok());  // the fallback always stays usable
  CHECK(resolved.prior.value.size() >= 1);
  CHECK(resolved.prior.covariance.rows() == static_cast<Eigen::Index>(resolved.prior.value.size()));
  const std::string explanation = prior_resolution_explanation(resolved);
  CHECK(explanation.find("fully unknown") != std::string::npos);
}

TEST_CASE("the explanation log lists each walked tier and why", "[core][prior-resolve]") {
  ShotPriors sources;
  sources.measured["a"] = block("a", 1.0, Provenance::kMeasured);

  const ResolvedPrior resolved = resolve_prior("b", sources);
  bool saw_measured_miss = false;
  bool saw_unknown = false;
  for (const PriorResolutionStep& step : resolved.steps) {
    if (!step.used && std::string(step.source) == "measured") {
      saw_measured_miss = true;
    }
    if (std::string(step.source) == "unknown") {
      REQUIRE(!step.used);  // the fully unknown tier is never reported as a choice
      saw_unknown = true;
    }
  }
  CHECK(saw_measured_miss);
  CHECK(saw_unknown);
  REQUIRE(resolved.steps.size() >= 4);
  for (const PriorResolutionStep& step : resolved.steps) {
    CHECK(!step.reason.empty());
  }
}

TEST_CASE("prior_resolve tolerates a malformed belief on one level", "[core][prior-resolve]") {
  ShotPriors sources;
  Prior broken = block("bad", 3.0, Provenance::kMeasured);
  broken.value = Eigen::VectorXd();
  // Empty values violate validation of this block.
  sources.measured["bad"] = broken;
  sources.measured["good"] = block("good", 5.0, Provenance::kMeasured);

  const ResolvedPrior good = resolve_prior("good", sources);
  CHECK(good.provenance == Provenance::kMeasured);
  const ResolvedPrior bad = resolve_prior("bad", sources);
  CHECK(bad.tier == PriorTier::kUnknown);
  CHECK(validate_prior(bad.prior).ok());
}

TEST_CASE("prior_resolve always returns at least an unknown prior", "[core][prior-resolve]") {
  const ShotPriors none;
  for (const char* block_name : {"x", "", "focal"}) {
    const ResolvedPrior resolved = resolve_prior(block_name, none);
    CHECK(validate_prior(resolved.prior).ok());
    CHECK(resolved.tier == PriorTier::kUnknown);
    CHECK(resolved.prior.provenance == Provenance::kEstimated);
  }
  const Prior neutral = unknown_prior(3);
  CHECK(neutral.value.size() == 3);
  CHECK(validate_prior(neutral).ok());
}
