#include <algorithm>
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <memory>
#include <random>
#include <vector>

#include "lens/brown_conrady.hpp"
#include "lens/smooth_warp.hpp"
#include "librecam/lens_model.hpp"

using namespace librecam;

namespace {

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

constexpr double kFocal = 1500.0;  // For quoting normalised errors in pixels.

std::unique_ptr<LensModel> make_warp(int grid = kSmoothWarpDefaultGrid) {
  auto model = make_smooth_warp_lens_model(grid);
  REQUIRE(model.ok());
  return std::move(model.value());
}

std::unique_ptr<LensModel> make_brown() {
  auto model = make_brown_conrady_lens_model(2);
  REQUIRE(model.ok());
  return std::move(model.value());
}

// A smooth displacement no polynomial lens model has: ripples plus a localised bump (normalised
// units; the largest values are about 6 px at a focal length of 1500 px).
Vec2 ripple(const Vec2& u) {
  const double bump =
      0.003 * std::exp(-((u.x() - 0.3) * (u.x() - 0.3) + (u.y() + 0.2) * (u.y() + 0.2)) / 0.12);
  return {0.003 * std::sin(2.3 * u.x() + 0.4) * std::cos(1.7 * u.y()) + bump,
          0.002 * std::cos(1.9 * u.x() - 0.6) * std::sin(2.1 * u.y() + 0.3) - 0.5 * bump};
}

std::vector<Vec2> grid_points(int n, double half) {
  std::vector<Vec2> points;
  for (int j = 0; j < n; ++j) {
    for (int i = 0; i < n; ++i) {
      points.emplace_back(-half + (2.0 * half * i / (n - 1)), -half + (2.0 * half * j / (n - 1)));
    }
  }
  return points;
}

Vec2 brown_distort(const LensModel& brown, const std::vector<double>& params, const Vec2& u) {
  // The model reads parameter_count() values from the pointer: a shorter vector is read past its end.
  REQUIRE(params.size() == static_cast<std::size_t>(brown.parameter_count()));
  Vec2 d;
  REQUIRE(brown.distort(params.data(), u, d));
  return d;
}

struct Fit {
  std::vector<double> controls;
};

Fit fit_residual(const std::vector<Vec2>& at, const std::vector<Vec2>& base,
                 const std::vector<Vec2>& target, double sigma = kSmoothWarpDefaultPriorSigma,
                 double noise = 1e-5) {
  const auto prior = smooth_warp_prior(kSmoothWarpDefaultGrid, sigma);
  REQUIRE(prior.ok());
  auto fitted = fit_smooth_warp(kSmoothWarpDefaultGrid, kSmoothWarpDefaultExtent, at, base, target,
                                prior.value(), noise);
  REQUIRE(fitted.ok());
  return Fit{std::move(fitted.value())};
}

}  // namespace

TEST_CASE("lens_warp: rejects bad grids and extents", "[core][lens_warp]") {
  CHECK_FALSE(make_smooth_warp_lens_model(3).ok());
  CHECK_FALSE(make_smooth_warp_lens_model(13).ok());
  CHECK_FALSE(make_smooth_warp_lens_model(5, 0.0).ok());
  CHECK(make_smooth_warp_lens_model(4).ok());
}

TEST_CASE("lens_warp: zero controls are the identity and the model is registered",
          "[core][lens_warp]") {
  const auto model = make_warp();
  CHECK(model->id() == "smooth_warp");
  CHECK(model->parameter_count() == 200);
  const std::vector<double> zero = model->default_parameters();
  for (const Vec2 u : {Vec2(0.0, 0.0), Vec2(0.4, -0.3), Vec2(-0.7, 0.6)}) {
    Vec2 d;
    REQUIRE(model->distort(zero.data(), u, d));
    CHECK((d - u).norm() < 1e-15);
  }
  CHECK(builtin_lens_registry().contains("smooth_warp"));
}

TEST_CASE("lens_warp: conformance on a non-trivial field", "[core][lens_warp]") {
  const auto model = make_warp();
  std::mt19937 rng = make_rng(5);
  std::uniform_real_distribution<double> value(-0.02, 0.02);
  std::vector<double> params(static_cast<std::size_t>(model->parameter_count()));
  for (double& p : params) {
    p = value(rng);
  }
  const LensConformanceReport report =
      run_lens_conformance(*model, std::span<const double>(params));
  INFO((report.failures.empty() ? "" : report.failures.front()));
  CHECK(report.passed);
  CHECK(report.max_round_trip_error < 1e-9);
}

TEST_CASE("lens_warp: absorbs a non-parametric warp to under 0.3 px", "[core][lens_warp]") {
  const auto warp = make_warp();
  const auto brown = make_brown();
  const std::vector<double> lens = {-0.12, 0.03, 0.0, 0.0};  // k1, k2, p1, p2
  const std::vector<Vec2> at = grid_points(41, 0.75);
  std::vector<Vec2> base;
  std::vector<Vec2> target;
  for (const Vec2& u : at) {
    base.push_back(brown_distort(*brown, lens, u));
    target.push_back(base.back() + ripple(u));
  }
  // What the parametric lens leaves is the warp's job; the lens parameters stay as they are.
  std::vector<Vec2> residual_base;
  residual_base.reserve(at.size());
  for (const Vec2& u : at) {
    residual_base.push_back(u + (brown_distort(*brown, lens, u) - u));
  }
  const Fit fit = fit_residual(at, base, target);
  double worst = 0.0;
  for (const Vec2& u : grid_points(53, 0.7)) {  // Different points from the ones fitted.
    Vec2 shifted;
    INFO("u = " << u.transpose() << ", controls "
                << *std::min_element(fit.controls.begin(), fit.controls.end()) << " .. "
                << *std::max_element(fit.controls.begin(), fit.controls.end()));
    REQUIRE(warp->distort(fit.controls.data(), u, shifted));
    worst = std::max(worst, kFocal * ((shifted - u) - ripple(u)).norm());
  }
  CAPTURE(worst);
  CHECK(worst < 0.3);

  // And it inverts inside its validity domain.
  const ValidityDomain domain = warp->validity_domain(fit.controls.data());
  CHECK(domain.max_undistorted_radius > 0.8);
  for (const Vec2& u : grid_points(15, 0.5)) {
    Vec2 d;
    Vec2 back;
    REQUIRE(warp->distort(fit.controls.data(), u, d));
    REQUIRE(warp->undistort(fit.controls.data(), d, back));
    CHECK((back - u).norm() < 1e-9);
  }
}

TEST_CASE("lens_warp: leaves a purely parametric lens alone", "[core][lens_warp]") {
  const auto brown = make_brown();
  const std::vector<double> lens = {-0.12, 0.03, 0.0, 0.0};  // k1, k2, p1, p2
  const std::vector<Vec2> at = grid_points(41, 0.75);
  std::vector<Vec2> base;
  for (const Vec2& u : at) {
    base.push_back(brown_distort(*brown, lens, u));
  }
  // The data are exactly the lens's own prediction plus pixel-scale noise.
  std::mt19937 rng = make_rng(11);
  std::normal_distribution<double> noise(0.0, 0.2 / kFocal);
  std::vector<Vec2> target = base;
  for (Vec2& t : target) {
    t += Vec2(noise(rng), noise(rng));
  }
  const Fit fit = fit_residual(at, base, target, kSmoothWarpDefaultPriorSigma, 0.2 / kFocal);
  // Noise of 0.2 px on 1681 points moves the fitted field by far less than that anywhere.
  const auto warp = make_warp();
  double worst = 0.0;
  for (const Vec2& u : grid_points(31, 0.7)) {
    Vec2 shifted;
    REQUIRE(warp->distort(fit.controls.data(), u, shifted));
    worst = std::max(worst, kFocal * (shifted - u).norm());
  }
  CAPTURE(worst);
  CHECK(worst < 0.1);

  // With the data confined to one corner, the controls far from it stay at the prior mean.
  std::vector<Vec2> corner_at;
  std::vector<Vec2> corner_base;
  std::vector<Vec2> corner_target;
  for (const Vec2& u : grid_points(15, 0.75)) {
    if (u.x() > 0.3 && u.y() > 0.3) {
      corner_at.push_back(u);
      corner_base.push_back(u);
      corner_target.push_back(u + ripple(u));
    }
  }
  const Fit local = fit_residual(corner_at, corner_base, corner_target);
  CHECK(std::abs(local.controls.at(0)) * kFocal < 0.05);  // Control (0,0): the far corner.
}

TEST_CASE("lens_warp: the regularisation is a prior and is strong by default",
          "[core][lens_warp]") {
  const auto prior = smooth_warp_prior();
  REQUIRE(prior.ok());
  CHECK(validate_prior(prior.value()).ok());
  CHECK(prior.value().value.size() == 200);
  CHECK(prior.value().provenance == Provenance::kEstimated);
  CHECK(std::sqrt(prior.value().covariance(0, 0)) == kSmoothWarpDefaultPriorSigma);
  CHECK_FALSE(smooth_warp_prior(3).ok());
  CHECK_FALSE(smooth_warp_prior(5, 0.0).ok());

  // A looser prior lets the same sparse data pull the field further.
  const std::vector<Vec2> at = {Vec2(0.1, 0.1), Vec2(0.2, 0.0)};
  const std::vector<Vec2> base = at;
  const std::vector<Vec2> target = {Vec2(0.1, 0.1) + Vec2(0.01, 0.0),
                                    Vec2(0.2, 0.0) + Vec2(0.01, 0.0)};
  const Fit strong = fit_residual(at, base, target, 1e-3, 1e-2);
  const Fit loose = fit_residual(at, base, target, 1e-1, 1e-2);
  CHECK(*std::max_element(loose.controls.begin(), loose.controls.end()) >
        *std::max_element(strong.controls.begin(), strong.controls.end()));
}
