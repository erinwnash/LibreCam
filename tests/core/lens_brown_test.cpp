#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <memory>
#include <vector>

#include "lens/brown_conrady.hpp"
#include "librecam/lens_model.hpp"

using Catch::Approx;
using namespace librecam;

namespace {

std::unique_ptr<LensModel> make_model(int order) {
  auto result = make_brown_conrady_lens_model(order);
  REQUIRE(result.ok());
  return std::move(result.value());
}

}  // namespace

TEST_CASE("lens_brown: brown-conrady rejects radial orders outside 1..6", "[core][lens_brown]") {
  CHECK_FALSE(make_brown_conrady_lens_model(0).ok());
  CHECK_FALSE(make_brown_conrady_lens_model(7).ok());
  CHECK_FALSE(make_brown_conrady_lens_model(-1).ok());
}

TEST_CASE("lens_brown: brown-conrady exposes order-dependent parameter layout",
          "[core][lens_brown]") {
  for (int order = 1; order <= 6; ++order) {
    const auto model = make_model(order);
    CHECK(model->id() == "brown_conrady");
    CHECK(model->version() == 1);
    REQUIRE(model->parameter_count() == order + 2);
    CHECK(model->parameter_name(0) == "k1");
    CHECK(model->parameter_name(order - 1) == "k" + std::to_string(order));
    CHECK(model->parameter_name(order) == "p1");
    CHECK(model->parameter_name(order + 1) == "p2");
  }
}

TEST_CASE("lens_brown: brown-conrady passes the conformance suite at every order",
          "[core][lens_brown]") {
  for (int order = 1; order <= 6; ++order) {
    const auto model = make_model(order);
    INFO("order " << order);

    // Defaults (zero distortion).
    {
      const LensConformanceReport report = run_lens_conformance(*model);
      INFO((report.failures.empty() ? "" : report.failures.front()));
      CHECK(report.passed);
    }

    // Barrel + tangential.
    {
      std::vector<double> p(static_cast<std::size_t>(order) + 2U, 0.0);
      p[0] = -0.2;
      if (order >= 2) {
        p[1] = 0.05;
      }
      if (order >= 3) {
        p[2] = -0.01;
      }
      p[static_cast<std::size_t>(order)] = 0.002;
      p[static_cast<std::size_t>(order) + 1U] = -0.003;
      const LensConformanceReport report = run_lens_conformance(*model, std::span<const double>(p));
      INFO((report.failures.empty() ? "" : report.failures.front()));
      CHECK(report.passed);
      CHECK(report.max_round_trip_error < 1e-9);
    }

    // Pincushion.
    {
      std::vector<double> p(static_cast<std::size_t>(order) + 2U, 0.0);
      p[0] = 0.15;
      p[static_cast<std::size_t>(order)] = -0.004;
      p[static_cast<std::size_t>(order) + 1U] = 0.001;
      const LensConformanceReport report = run_lens_conformance(*model, std::span<const double>(p));
      INFO((report.failures.empty() ? "" : report.failures.front()));
      CHECK(report.passed);
    }
  }
}

TEST_CASE("lens_brown: brown-conrady matches the published formula", "[core][lens_brown]") {
  const auto model = make_model(3);
  const std::array<double, 5> p = {-0.1, 0.02, -0.003, 0.004, -0.002};
  const double x = 0.3;
  const double y = -0.4;
  const double r2 = (x * x) + (y * y);
  const double g = 1.0 + (p[0] * r2) + (p[1] * r2 * r2) + (p[2] * r2 * r2 * r2);
  const double xd = (x * g) + (2.0 * p[3] * x * y) + (p[4] * (r2 + (2.0 * x * x)));
  const double yd = (y * g) + (p[3] * (r2 + (2.0 * y * y))) + (2.0 * p[4] * x * y);

  Vec2 d = Vec2::Zero();
  REQUIRE(model->distort(p.data(), Vec2(x, y), d));
  CHECK(d.x() == Approx(xd).margin(1e-14));
  CHECK(d.y() == Approx(yd).margin(1e-14));
}

TEST_CASE("lens_brown: brown-conrady strong barrel shrinks the validity domain",
          "[core][lens_brown]") {
  const auto model = make_model(1);
  const std::array<double, 3> p = {-0.5, 0.0, 0.0};
  const ValidityDomain dom = model->validity_domain(p.data());
  // r*(1 + k1 r^2) folds at r = 1/sqrt(3*0.5).
  CHECK(dom.max_undistorted_radius < 1.0 / std::sqrt(1.5));
  CHECK(dom.max_undistorted_radius > 0.5);
  Vec2 d = Vec2::Zero();
  CHECK_FALSE(model->distort(p.data(), Vec2(1.2, 0.0), d));
}
