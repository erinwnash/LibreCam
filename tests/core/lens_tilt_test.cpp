#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <memory>
#include <span>
#include <vector>

#include "lens/anamorphic.hpp"
#include "lens/brown_conrady.hpp"
#include "lens/division.hpp"
#include "lens/fisheye.hpp"
#include "lens/tilt_shift.hpp"
#include "librecam/lens_model.hpp"

using Catch::Approx;
using namespace librecam;

namespace {

void check_conformance(const LensModel& model, const std::vector<double>& p) {
  const LensConformanceReport report = run_lens_conformance(model, std::span<const double>(p));
  INFO(model.id() << ": " << (report.failures.empty() ? "" : report.failures.front()));
  CHECK(report.passed);
  CHECK(report.points_tested > 0);
  CHECK(report.max_round_trip_error < 1e-9);
}

std::shared_ptr<const LensModel> shared_stage() {
  return std::shared_ptr<const LensModel>(make_tilt_shift_lens_model());
}

std::shared_ptr<const LensModel> brown(int order) {
  auto result = make_brown_conrady_lens_model(order);
  REQUIRE(result.ok());
  return std::shared_ptr<const LensModel>(std::move(result.value()));
}

std::shared_ptr<const LensModel> division(int order) {
  auto result = make_division_lens_model(order);
  REQUIRE(result.ok());
  return std::shared_ptr<const LensModel>(std::move(result.value()));
}

std::unique_ptr<LensModel> compose(const std::shared_ptr<const LensModel>& lens) {
  auto result = make_composed_lens_model(shared_stage(), lens);
  REQUIRE(result.ok());
  return std::move(result.value());
}

/// [tilt_x, tilt_y, shift_x, shift_y, lens...]
std::vector<double> params_of(std::array<double, 4> stage, const std::vector<double>& lens) {
  std::vector<double> p(stage.begin(), stage.end());
  p.insert(p.end(), lens.begin(), lens.end());
  return p;
}

constexpr std::array<std::array<double, 4>, 5> kStages = {{
    {0.0, 0.0, 0.0, 0.0},
    {0.1, 0.0, 0.0, 0.0},
    {0.0, -0.15, 0.05, -0.03},
    {0.12, 0.2, -0.1, 0.08},
    {-0.3, 0.25, 0.2, 0.0},
}};

}  // namespace

TEST_CASE("lens_tilt: stage exposes its parameter layout", "[core][lens_tilt]") {
  const auto model = make_tilt_shift_lens_model();
  CHECK(model->id() == "tilt_shift");
  CHECK(model->version() == 1);
  REQUIRE(model->parameter_count() == kTiltShiftParameterCount);
  CHECK(model->parameter_name(0) == "tilt_x");
  CHECK(model->parameter_name(1) == "tilt_y");
  CHECK(model->parameter_name(2) == "shift_x");
  CHECK(model->parameter_name(3) == "shift_y");
}

TEST_CASE("lens_tilt: zero parameters are the identity", "[core][lens_tilt]") {
  const auto model = make_tilt_shift_lens_model();
  const std::vector<double> p = model->default_parameters();
  Vec2 d = Vec2::Zero();
  REQUIRE(model->distort(p.data(), Vec2(0.3, -0.4), d));
  CHECK(d.x() == Approx(0.3));
  CHECK(d.y() == Approx(-0.4));
}

TEST_CASE("lens_tilt: shift translates and tilt keeps the optical centre on the axis",
          "[core][lens_tilt]") {
  const auto model = make_tilt_shift_lens_model();
  const std::vector<double> shifted = {0.0, 0.0, 0.1, -0.2};
  Vec2 d = Vec2::Zero();
  REQUIRE(model->distort(shifted.data(), Vec2(0.3, 0.4), d));
  CHECK(d.x() == Approx(0.4));
  CHECK(d.y() == Approx(0.2));

  const std::vector<double> tilted = {0.2, 0.0, 0.0, 0.0};
  REQUIRE(model->distort(tilted.data(), Vec2(0.0, 0.0), d));
  CHECK(d.x() == Approx(0.0).margin(1e-12));
  CHECK(d.y() == Approx(-std::tan(0.2)).margin(1e-9));
}

TEST_CASE("lens_tilt: stage passes the conformance suite", "[core][lens_tilt]") {
  const auto model = make_tilt_shift_lens_model();
  for (const auto& stage : kStages) {
    check_conformance(*model, std::vector<double>(stage.begin(), stage.end()));
  }
}

TEST_CASE("lens_tilt: composition rejects missing components", "[core][lens_tilt]") {
  CHECK_FALSE(make_composed_lens_model(nullptr, brown(2)).ok());
  CHECK_FALSE(make_composed_lens_model(shared_stage(), nullptr).ok());
}

TEST_CASE("lens_tilt: composition concatenates parameters stage-first", "[core][lens_tilt]") {
  const auto model = compose(brown(2));
  REQUIRE(model->parameter_count() == kTiltShiftParameterCount + 4);
  CHECK(model->parameter_name(0) == "tilt_x");
  CHECK(model->parameter_name(kTiltShiftParameterCount) == "k1");
  CHECK(model->id() == "composed(tilt_shift,brown_conrady)");
  CHECK(model->version() == 1);
}

TEST_CASE("lens_tilt: composition applies the lens first and the stage second",
          "[core][lens_tilt]") {
  const auto lens = brown(2);
  const auto stage = shared_stage();
  const auto model = compose(lens);
  const std::vector<double> lens_p = {-0.1, 0.02, 0.003, -0.002};
  const std::array<double, 4> stage_p = {0.1, -0.05, 0.03, 0.02};
  const std::vector<double> p = params_of(stage_p, lens_p);

  const Vec2 u(0.25, -0.15);
  Vec2 v = Vec2::Zero();
  Vec2 expected = Vec2::Zero();
  REQUIRE(lens->distort(lens_p.data(), u, v));
  REQUIRE(stage->distort(stage_p.data(), v, expected));
  Vec2 got = Vec2::Zero();
  REQUIRE(model->distort(p.data(), u, got));
  CHECK((got - expected).norm() < 1e-14);
}

TEST_CASE("lens_tilt: composed Jacobians equal the chain rule of the components",
          "[core][lens_tilt]") {
  const auto lens = brown(2);
  const auto stage = shared_stage();
  const auto model = compose(lens);
  const std::vector<double> lens_p = {-0.1, 0.02, 0.003, -0.002};
  const std::array<double, 4> stage_p = {0.1, -0.05, 0.03, 0.02};
  const std::vector<double> p = params_of(stage_p, lens_p);
  const Vec2 u(0.25, -0.15);

  std::array<double, 2 * 8> dp{};
  std::array<double, 4> dpt{};
  Vec2 d = Vec2::Zero();
  REQUIRE(model->distort(p.data(), u, d, dp.data(), dpt.data()));

  std::array<double, 2 * 4> lens_dp{};
  std::array<double, 4> lens_dpt{};
  std::array<double, 2 * 4> stage_dp{};
  std::array<double, 4> stage_dpt{};
  Vec2 v = Vec2::Zero();
  Vec2 w = Vec2::Zero();
  REQUIRE(lens->distort(lens_p.data(), u, v, lens_dp.data(), lens_dpt.data()));
  REQUIRE(stage->distort(stage_p.data(), v, w, stage_dp.data(), stage_dpt.data()));
  const Eigen::Matrix2d js =
      Eigen::Map<const Eigen::Matrix<double, 2, 2, Eigen::RowMajor>>(stage_dpt.data());
  const Eigen::Matrix2d jl =
      Eigen::Map<const Eigen::Matrix<double, 2, 2, Eigen::RowMajor>>(lens_dpt.data());
  const Eigen::Matrix2d expected_point = js * jl;
  for (int r = 0; r < 2; ++r) {
    for (int c = 0; c < 2; ++c) {
      CHECK(dpt[static_cast<std::size_t>((2 * r) + c)] == Approx(expected_point(r, c)));
    }
    for (std::size_t i = 0; i < 4; ++i) {
      CHECK(dp[(static_cast<std::size_t>(r) * 8U) + i] ==
            Approx(stage_dp[(static_cast<std::size_t>(r) * 4U) + i]));
      const double chained = (js(r, 0) * lens_dp[i]) + (js(r, 1) * lens_dp[4U + i]);
      CHECK(dp[(static_cast<std::size_t>(r) * 8U) + 4U + i] == Approx(chained));
    }
  }
}

// [slow]: families x tilt/shift stages x parameter sets, each with finite-difference Jacobian and
// round-trip sweeps. Minutes in Debug; excluded from the default ctest presets (see
// CMakePresets.json), run with `ctest --preset linux-slow` before sprint gates and in the Windows
// sweep.
TEST_CASE("lens_tilt: composed models pass the conformance suite", "[core][lens_tilt][slow]") {
  SECTION("brown-conrady") {
    const auto model = compose(brown(3));
    for (const auto& stage : kStages) {
      check_conformance(*model, params_of(stage, {0.0, 0.0, 0.0, 0.0, 0.0}));
      check_conformance(*model, params_of(stage, {-0.15, 0.03, -0.004, 0.002, -0.001}));
    }
  }
  SECTION("division") {
    const auto model = compose(division(2));
    for (const auto& stage : kStages) {
      check_conformance(*model, params_of(stage, {0.0, 0.0}));
      check_conformance(*model, params_of(stage, {-0.2, 0.05}));
      check_conformance(*model, params_of(stage, {0.1, 0.0}));
    }
  }
  SECTION("fisheye") {
    const std::shared_ptr<const LensModel> lens =
        make_fisheye_lens_model(FisheyeBase::kEquidistant);
    const auto model = compose(lens);
    const std::vector<double> lens_default = lens->default_parameters();
    for (const auto& stage : kStages) {
      check_conformance(*model, params_of(stage, lens_default));
    }
  }
  SECTION("anamorphic") {
    const std::shared_ptr<const LensModel> lens = make_anamorphic_lens_model();
    const auto model = compose(lens);
    std::vector<double> lens_p = lens->default_parameters();
    for (const auto& stage : kStages) {
      check_conformance(*model, params_of(stage, lens_p));
    }
    lens_p[static_cast<std::size_t>(AnamorphicParam::kSqueeze)] = 1.5;
    lens_p[static_cast<std::size_t>(AnamorphicParam::kKx1)] = -0.05;
    check_conformance(*model, params_of(kStages[3], lens_p));
  }
}

TEST_CASE("lens_tilt: composition nests", "[core][lens_tilt][slow]") {
  const std::shared_ptr<const LensModel> inner_shared(compose(brown(1)));
  auto outer = make_composed_lens_model(shared_stage(), inner_shared);
  REQUIRE(outer.ok());
  CHECK(outer.value()->parameter_count() == (2 * kTiltShiftParameterCount) + 3);
  std::vector<double> p(static_cast<std::size_t>(outer.value()->parameter_count()), 0.0);
  p[0] = 0.05;
  p[kTiltShiftParameterCount] = -0.04;
  p[kTiltShiftParameterCount + 2] = 0.02;
  check_conformance(*outer.value(), p);
}

TEST_CASE("lens_tilt: a strong tilt shrinks the composed validity domain", "[core][lens_tilt]") {
  const auto model = compose(brown(1));
  const ValidityDomain mild =
      model->validity_domain(params_of({0.0, 0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}).data());
  const ValidityDomain strong =
      model->validity_domain(params_of({0.45, 0.45, 0.0, 0.0}, {0.0, 0.0, 0.0}).data());
  CHECK(strong.max_undistorted_radius > 0.0);
  CHECK(strong.max_undistorted_radius < mild.max_undistorted_radius);
}

TEST_CASE("lens_tilt: composed model rejects out-of-bounds parameters", "[core][lens_tilt]") {
  const auto model = compose(brown(1));
  const std::vector<double> bad = params_of({0.9, 0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
  Vec2 d = Vec2::Zero();
  CHECK_FALSE(model->distort(bad.data(), Vec2(0.1, 0.1), d));
  CHECK_FALSE(model->undistort(bad.data(), Vec2(0.1, 0.1), d));
}
