#include "librecam/loss.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <memory>
#include <vector>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using namespace librecam;

namespace {

struct ScalarResidual {
  explicit ScalarResidual(double y) : y_(y) {}
  template <typename T>
  bool operator()(const T* x, T* r) const {
    r[0] = x[0] - T(y_);
    return true;
  }
  double y_;
};

// Estimate the mean of data (100 samples near 10.0 with 10 gross outliers at 500) with a loss.
double estimate(const LossConfig& config) {
  std::vector<double> data;
  for (int i = 0; i < 90; ++i) {
    data.push_back(10.0 + 0.1 * std::sin(1.7 * i));  // deterministic small jitter
  }
  for (int i = 0; i < 10; ++i) {
    data.push_back(500.0);
  }
  double x = 10.5;  // Tukey is redescending: it needs a start within its scale of the inliers.
  ceres::Problem problem;
  for (double y : data) {
    problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<ScalarResidual, 1, 1>(new ScalarResidual(y)),
        make_loss(config), &x);
  }
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_QR;
  options.max_num_iterations = 200;
  options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  return x;
}

}  // namespace

TEST_CASE("plain L2 is pulled far away by gross outliers", "[core][loss]") {
  const double x = estimate({LossKind::kNone, 1.0});
  CHECK(x > 50.0);
}

TEST_CASE("robust losses recover the inlier value", "[core][loss]") {
  CHECK(estimate({LossKind::kHuber, 1.0}) == Approx(10.0).margin(0.5));
  CHECK(estimate({LossKind::kCauchy, 1.0}) == Approx(10.0).margin(0.5));
  CHECK(estimate({LossKind::kTukey, 1.0}) == Approx(10.0).margin(0.5));
}

TEST_CASE("make_loss returns null only for the none loss", "[core][loss]") {
  CHECK(make_loss({LossKind::kNone, 1.0}) == nullptr);
  std::unique_ptr<ceres::LossFunction> h(make_loss({LossKind::kHuber, 2.0}));
  CHECK(h != nullptr);
}

TEST_CASE("loss config round trips through JSON", "[core][loss]") {
  for (const LossKind kind :
       {LossKind::kNone, LossKind::kHuber, LossKind::kCauchy, LossKind::kTukey}) {
    const LossConfig in{kind, 3.5};
    const auto out = loss_config_from_json(loss_config_to_json(in));
    REQUIRE(out.ok());
    CHECK(out.value().kind == kind);
    CHECK(out.value().scale_px == Approx(3.5));
  }
}

TEST_CASE("invalid loss JSON is rejected", "[core][loss]") {
  const auto r = loss_config_from_json(nlohmann::json{{"kind", "bogus"}, {"scale_px", 1.0}});
  REQUIRE_FALSE(r.ok());
  CHECK_THAT(r.error().message, ContainsSubstring("bogus"));
  CHECK_FALSE(loss_config_from_json(nlohmann::json{{"kind", "huber"}, {"scale_px", -1.0}}).ok());
}
