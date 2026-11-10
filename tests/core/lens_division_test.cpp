#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <memory>
#include <vector>

#include "lens/division.hpp"
#include "lens/rational.hpp"
#include "librecam/lens_model.hpp"

using Catch::Approx;
using namespace librecam;

namespace {

std::unique_ptr<LensModel> make_division(int order) {
  auto result = make_division_lens_model(order);
  REQUIRE(result.ok());
  return std::move(result.value());
}

void check_conformance(const LensModel& model, const std::vector<double>& p) {
  const LensConformanceReport report = run_lens_conformance(model, std::span<const double>(p));
  INFO((report.failures.empty() ? "" : report.failures.front()));
  CHECK(report.passed);
  CHECK(report.max_round_trip_error < 1e-9);
}

}  // namespace

TEST_CASE("lens_division: rejects radial orders outside 1..3", "[core][lens_division]") {
  CHECK_FALSE(make_division_lens_model(0).ok());
  CHECK_FALSE(make_division_lens_model(4).ok());
}

TEST_CASE("lens_division: exposes parameter layout", "[core][lens_division]") {
  for (int order = 1; order <= 3; ++order) {
    const auto model = make_division(order);
    CHECK(model->id() == "division");
    CHECK(model->version() == 1);
    REQUIRE(model->parameter_count() == order);
    CHECK(model->parameter_name(order - 1) == "k" + std::to_string(order));
  }
}

TEST_CASE("lens_division: passes the conformance suite", "[core][lens_division]") {
  for (int order = 1; order <= 3; ++order) {
    const auto model = make_division(order);
    INFO("order " << order);
    check_conformance(*model, std::vector<double>(static_cast<std::size_t>(order), 0.0));
    std::vector<double> barrel(static_cast<std::size_t>(order), 0.0);
    barrel[0] = -0.2;
    check_conformance(*model, barrel);
    std::vector<double> pincushion(static_cast<std::size_t>(order), 0.0);
    pincushion[0] = 0.15;
    check_conformance(*model, pincushion);
  }
  check_conformance(*make_division(3), {-0.15, 0.04, -0.01});
}

TEST_CASE("lens_division: undistort is the exact closed form", "[core][lens_division]") {
  const auto model = make_division(2);
  const std::array<double, 2> p = {-0.12, 0.03};
  const Vec2 d(0.4, -0.3);
  const double s = d.squaredNorm();
  const double h = 1.0 + (p[0] * s) + (p[1] * s * s);
  Vec2 u = Vec2::Zero();
  REQUIRE(model->undistort(p.data(), d, u));
  CHECK(u.x() == Approx(d.x() / h).margin(1e-15));
  CHECK(u.y() == Approx(d.y() / h).margin(1e-15));

  Vec2 back = Vec2::Zero();
  REQUIRE(model->distort(p.data(), u, back));
  CHECK((back - d).norm() < 1e-13);
}

TEST_CASE("lens_division: strong distortion shrinks the validity domain", "[core][lens_division]") {
  const auto model = make_division(1);
  const std::array<double, 1> p = {1.0};
  const ValidityDomain dom = model->validity_domain(p.data());
  // rd / (1 + rd^2) folds at rd = 1.
  CHECK(dom.max_distorted_radius < 1.0);
  Vec2 d = Vec2::Zero();
  CHECK_FALSE(model->distort(p.data(), Vec2(1.0, 0.0), d));
}

TEST_CASE("lens_division: rational model passes the conformance suite", "[core][lens_division]") {
  const auto model = make_rational_lens_model();
  CHECK(model->id() == "rational");
  CHECK(model->version() == 1);
  REQUIRE(model->parameter_count() == 6);
  check_conformance(*model, std::vector<double>(6, 0.0));
  check_conformance(*model, {-0.2, 0.03, -0.005, 0.02, 0.01, 0.0});
  check_conformance(*model, {0.1, 0.0, 0.0, 0.05, 0.02, 0.01});
  check_conformance(*model, {-0.3, 0.1, 0.0, -0.05, 0.0, 0.0});
}

TEST_CASE("lens_division: rational model matches the published formula", "[core][lens_division]") {
  const auto model = make_rational_lens_model();
  const std::array<double, 6> p = {-0.1, 0.02, -0.003, 0.04, -0.01, 0.002};
  const Vec2 u(0.3, -0.4);
  const double s = u.squaredNorm();
  const double num = 1.0 + (p[0] * s) + (p[1] * s * s) + (p[2] * s * s * s);
  const double den = 1.0 + (p[3] * s) + (p[4] * s * s) + (p[5] * s * s * s);
  Vec2 d = Vec2::Zero();
  REQUIRE(model->distort(p.data(), u, d));
  CHECK(d.x() == Approx(u.x() * num / den).margin(1e-14));
  CHECK(d.y() == Approx(u.y() * num / den).margin(1e-14));
}
