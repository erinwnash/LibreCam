#include "librecam/prior.hpp"

#include <ceres/ceres.h>

#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "librecam/lens_profile.hpp"
#include "librecam/project.hpp"

using Catch::Approx;
using namespace librecam;

namespace {

Prior scalar_prior(double value, double variance, double confidence = 1.0,
                   Provenance provenance = Provenance::kEstimated) {
  Prior prior;
  prior.value = Eigen::VectorXd::Constant(1, value);
  prior.covariance = Eigen::MatrixXd::Constant(1, 1, variance);
  prior.confidence = confidence;
  prior.provenance = provenance;
  return prior;
}

Prior vector_prior() {
  Prior prior;
  prior.value = Eigen::Vector2d(12.5, -1.25);
  prior.covariance = Eigen::Matrix2d{{9.0, 1.0}, {1.0, 4.0}};
  prior.provenance = Provenance::kFamily;
  prior.confidence = 0.5;
  return prior;
}

// One-dimensional observation residual x - 10, for the solve test below.
struct Observation1d {
  template <typename T>
  bool operator()(const T* x, T* r) const {
    r[0] = x[0] - T(10.0);
    return true;
  }
};

}  // namespace

TEST_CASE("combining two priors adds their information", "[core][prior]") {
  // Variances 9 and 16: information 1/9 + 1/16 = 25/144, so the fused variance is 144/25 and the
  // mean is the precision-weighted average of 1 and 5.
  const Result<Prior> fused = combine_priors(scalar_prior(1.0, 9.0), scalar_prior(5.0, 16.0));
  REQUIRE(fused.ok());
  CHECK(fused.value().covariance(0, 0) == Approx(144.0 / 25.0));
  const double expected_mean = (1.0 / 9.0 * 1.0 + 1.0 / 16.0 * 5.0) / (25.0 / 144.0);
  CHECK(fused.value().value(0) == Approx(expected_mean));
}

TEST_CASE("equal priors halve the variance and keep the value", "[core][prior]") {
  const Result<Prior> fused = combine_priors(scalar_prior(3.0, 4.0), scalar_prior(3.0, 4.0));
  REQUIRE(fused.ok());
  CHECK(fused.value().covariance(0, 0) == Approx(2.0));
  CHECK(fused.value().value(0) == Approx(3.0));
}

TEST_CASE("confidence scales information and fusion is symmetric", "[core][prior]") {
  // Confidence 0.5 doubles the effective variance: 4 / 0.5 = 8.
  const Prior weak = scalar_prior(0.0, 4.0, 0.5);
  const Prior firm = scalar_prior(10.0, 8.0, 1.0);
  const Result<Prior> ab = combine_priors(weak, firm);
  const Result<Prior> ba = combine_priors(firm, weak);
  REQUIRE(ab.ok());
  REQUIRE(ba.ok());
  CHECK(ab.value().covariance(0, 0) == Approx(4.0));
  CHECK(ab.value().value(0) == Approx(5.0));
  CHECK(ba.value().value(0) == Approx(ab.value().value(0)));
  CHECK(ba.value().covariance(0, 0) == Approx(ab.value().covariance(0, 0)));
  // The confidence is already inside the covariance, so the fused prior must not count it twice.
  CHECK(ab.value().confidence == Approx(1.0));
}

TEST_CASE("full covariances combine as matrices", "[core][prior]") {
  const Prior a = vector_prior();
  const Result<Prior> fused = combine_priors(a, a);
  REQUIRE(fused.ok());
  // Same belief twice at confidence 0.5 each: information adds to 1.0 * inverse(covariance).
  CHECK((fused.value().covariance - a.covariance).norm() < 1e-12);
  CHECK((fused.value().value - a.value).norm() < 1e-12);
}

TEST_CASE("the fused provenance follows the more informative source", "[core][prior]") {
  const Result<Prior> fused = combine_priors(scalar_prior(0.0, 100.0, 1.0, Provenance::kEstimated),
                                             scalar_prior(0.0, 1.0, 1.0, Provenance::kMeasured));
  REQUIRE(fused.ok());
  CHECK(fused.value().provenance == Provenance::kMeasured);
  const Result<Prior> flipped =
      combine_priors(scalar_prior(0.0, 1.0, 1.0, Provenance::kEstimated),
                     scalar_prior(0.0, 100.0, 1.0, Provenance::kMeasured));
  REQUIRE(flipped.ok());
  CHECK(flipped.value().provenance == Provenance::kEstimated);
}

TEST_CASE("invalid priors are rejected with a message", "[core][prior]") {
  Prior mismatch = scalar_prior(0.0, 1.0);
  mismatch.value = Eigen::Vector2d(0.0, 0.0);
  CHECK_FALSE(validate_prior(mismatch).ok());
  CHECK_FALSE(combine_priors(mismatch, mismatch).ok());

  CHECK_FALSE(validate_prior(scalar_prior(0.0, 0.0)).ok());
  CHECK_FALSE(validate_prior(scalar_prior(0.0, -1.0)).ok());
  CHECK_FALSE(validate_prior(scalar_prior(0.0, 1.0, 0.0)).ok());
  CHECK_FALSE(validate_prior(scalar_prior(0.0, 1.0, -2.0)).ok());
  CHECK_FALSE(validate_prior(scalar_prior(std::nan(""), 1.0)).ok());
  CHECK_FALSE(validate_prior(Prior{}).ok());

  Prior asymmetric = vector_prior();
  asymmetric.covariance(0, 1) = 5.0;
  CHECK_FALSE(validate_prior(asymmetric).ok());

  CHECK_FALSE(combine_priors(scalar_prior(0.0, 1.0), vector_prior()).ok());
  CHECK(validate_prior(vector_prior()).ok());
}

TEST_CASE("the prior residual pulls a solve to the information-weighted mean", "[core][prior]") {
  // Minimise (x - 10)^2 / sigma_obs^2 + (x - 0)^T cov^-1 (x - 0) in one dimension:
  // observation variance 1 around 10, prior variance 4 around 2 at confidence 0.5 (variance 8).
  double x = 0.0;
  ceres::Problem problem;
  problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Observation1d, 1, 1>(new Observation1d),
                           nullptr, &x);
  const Prior prior = scalar_prior(2.0, 4.0, 0.5);
  Result<std::unique_ptr<ceres::CostFunction>> cost = make_prior_cost(prior);
  REQUIRE(cost.ok());
  problem.AddResidualBlock(cost.value().release(), nullptr, &x);

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_QR;
  options.function_tolerance = 1e-15;
  options.gradient_tolerance = 1e-15;
  options.parameter_tolerance = 1e-15;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);

  // Precisions 1 and 1/8: x = (10 + 2/8) / (1 + 1/8).
  CHECK(x == Approx((10.0 + 2.0 / 8.0) / (1.0 + 1.0 / 8.0)).margin(1e-9));
}

TEST_CASE("the prior residual has exact Jacobians", "[core][prior]") {
  Prior prior = vector_prior();
  prior.confidence = 2.0;
  Result<std::unique_ptr<ceres::CostFunction>> cost = make_prior_cost(prior);
  REQUIRE(cost.ok());
  const ceres::CostFunction& f = *cost.value();
  REQUIRE(f.parameter_block_sizes().size() == 1U);
  REQUIRE(f.parameter_block_sizes()[0] == 2);
  REQUIRE(f.num_residuals() == 2);

  const std::array<double, 2> x = {11.0, 0.5};
  std::array<double, 2> r{};
  std::array<double, 4> jac{};
  std::array<double*, 1> jacs = {jac.data()};
  const std::array<const double*, 1> params = {x.data()};
  REQUIRE(f.Evaluate(params.data(), r.data(), jacs.data()));

  // r^T r must equal (x - mu)^T (confidence * cov^-1) (x - mu).
  const Eigen::Vector2d d = Eigen::Vector2d(x[0], x[1]) - prior.value;
  const double expected = d.dot(2.0 * prior.covariance.inverse() * d);
  CHECK(r[0] * r[0] + r[1] * r[1] == Approx(expected));

  for (int i = 0; i < 2; ++i) {
    std::array<double, 2> xp = x;
    std::array<double, 2> xm = x;
    xp.at(static_cast<std::size_t>(i)) += 1e-6;
    xm.at(static_cast<std::size_t>(i)) -= 1e-6;
    std::array<double, 2> rp{};
    std::array<double, 2> rm{};
    const std::array<const double*, 1> pp = {xp.data()};
    const std::array<const double*, 1> pm = {xm.data()};
    REQUIRE(f.Evaluate(pp.data(), rp.data(), nullptr));
    REQUIRE(f.Evaluate(pm.data(), rm.data(), nullptr));
    for (int row = 0; row < 2; ++row) {
      CHECK(jac[row * 2 + i] == Approx((rp[row] - rm[row]) / 2e-6).margin(1e-6));
    }
  }
}

TEST_CASE("priors round trip through json", "[core][prior]") {
  const Prior saved = vector_prior();
  const Result<Prior> loaded = prior_from_json(prior_to_json(saved));
  REQUIRE(loaded.ok());
  CHECK((loaded.value().value - saved.value).norm() == 0.0);
  CHECK((loaded.value().covariance - saved.covariance).norm() == 0.0);
  CHECK(loaded.value().provenance == Provenance::kFamily);
  CHECK(loaded.value().confidence == 0.5);
}

TEST_CASE("malformed prior json is rejected", "[core][prior]") {
  const std::vector<std::string> bad = {
      R"([])",
      R"({})",
      R"({"value":[1],"covariance":[[1]],"provenance":"bogus"})",
      R"({"value":[1],"covariance":[[1]],"provenance":3})",
      R"({"value":[1,2],"covariance":[[1]],"provenance":"measured"})",
      R"({"value":[1],"covariance":[[1,0]],"provenance":"measured"})",
      R"({"value":[1],"covariance":[["a"]],"provenance":"measured"})",
      R"({"value":["a"],"covariance":[[1]],"provenance":"measured"})",
      R"({"value":[1],"covariance":[[-1]],"provenance":"measured"})",
      R"({"value":[1],"covariance":[[1]],"provenance":"measured","confidence":0})",
      R"({"value":[1],"covariance":[[1]],"provenance":"measured","confidence":"x"})",
      R"({"value":[1],"covariance":[[1]]})",
  };
  for (const std::string& text : bad) {
    CAPTURE(text);
    const nlohmann::json parsed = nlohmann::json::parse(text);
    const Result<Prior> loaded = prior_from_json(parsed);
    CHECK_FALSE(loaded.ok());
    if (!loaded.ok()) {
      CHECK_FALSE(loaded.error().message.empty());
    }
  }
}

TEST_CASE("priors survive a lens profile round trip", "[core][prior]") {
  LensProfile profile;
  profile.model_id = "from_the_future";
  profile.parameters = {12.5, -1.25};
  profile.priors["lens"] = vector_prior();
  profile.priors["note"] = scalar_prior(1.0, 2.0, 1.0, Provenance::kMeasured);

  const Result<LensProfile> loaded = parse_lens_profile(serialize_lens_profile(profile));
  REQUIRE(loaded.ok());
  REQUIRE(loaded.value().priors.size() == 2U);
  const Prior& lens = loaded.value().priors.at("lens");
  CHECK((lens.covariance - vector_prior().covariance).norm() == 0.0);
  CHECK(lens.provenance == Provenance::kFamily);
  CHECK(loaded.value().priors.at("note").provenance == Provenance::kMeasured);
}

TEST_CASE("priors survive a project round trip", "[core][prior]") {
  Project project;
  project.camera.image_width = 1600;
  project.camera.image_height = 900;
  project.camera.fx = project.camera.fy = 1800.0;
  project.camera.cx = 800.0;
  project.camera.cy = 450.0;
  project.priors["focal_length_px"] = scalar_prior(1800.0, 2500.0, 1.0, Provenance::kGeneric);

  const Result<Project> loaded = parse_project(serialize_project(project));
  REQUIRE(loaded.ok());
  REQUIRE(loaded.value().priors.count("focal_length_px") == 1U);
  const Prior& focal = loaded.value().priors.at("focal_length_px");
  CHECK(focal.value(0) == 1800.0);
  CHECK(focal.covariance(0, 0) == 2500.0);
  CHECK(focal.provenance == Provenance::kGeneric);
}

TEST_CASE("a project without priors loads and bad priors are rejected", "[core][prior]") {
  const std::string base =
      R"({"schema_version":"0.1","camera":{"image_width":10,"image_height":10,"fx":9,"fy":9,
          "cx":5,"cy":5,"source":"known"},"poses":[],"tracks":[],"points":[])";
  const Result<Project> plain = parse_project(base + "}");
  REQUIRE(plain.ok());
  CHECK(plain.value().priors.empty());
  CHECK_FALSE(parse_project(base + R"(,"priors":{"x":{"value":[1]}}})").ok());
  CHECK_FALSE(parse_project(base + R"(,"priors":[]})").ok());
}
