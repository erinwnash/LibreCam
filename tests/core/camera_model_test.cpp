#include "librecam/camera_model.hpp"

#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

using Catch::Approx;
using namespace librecam;

namespace {

constexpr std::array<double, 4> kParams = {1200.0, 1180.0, 970.0, 530.0};  // fx fy cx cy

}  // namespace

TEST_CASE("pinhole exposes a stable parameter layout", "[core][camera_model]") {
  const auto model = make_pinhole_model();
  REQUIRE(model->parameter_count() == 4);
  CHECK(model->parameter_name(0) == "fx");
  CHECK(model->parameter_name(1) == "fy");
  CHECK(model->parameter_name(2) == "cx");
  CHECK(model->parameter_name(3) == "cy");
  CHECK(model->id() == "pinhole");
}

TEST_CASE("pinhole projection matches the geometry module", "[core][camera_model]") {
  const auto model = make_pinhole_model();
  const Vec3 xc(0.4, -0.3, 3.0);
  Vec2 uv;
  REQUIRE(model->project(kParams.data(), xc, uv, nullptr, nullptr));
  const Intrinsics k{kParams[0], kParams[1], kParams[2], kParams[3]};
  const auto expected = librecam::project(Pose{}, k, xc);
  REQUIRE(expected.has_value());
  CHECK((uv - expected.value_or(Vec2::Zero())).norm() < 1e-12);
}

TEST_CASE("points behind the camera are rejected", "[core][camera_model]") {
  const auto model = make_pinhole_model();
  Vec2 uv;
  CHECK_FALSE(model->project(kParams.data(), Vec3(0.0, 0.0, -1.0), uv, nullptr, nullptr));
  CHECK_FALSE(model->project(kParams.data(), Vec3(0.0, 0.0, 0.0), uv, nullptr, nullptr));
}

TEST_CASE("analytic Jacobians match central finite differences", "[core][camera_model]") {
  const auto model = make_pinhole_model();
  const int np = model->parameter_count();
  const Vec3 xc(0.4, -0.3, 3.0);

  Vec2 uv;
  std::array<double, 8> d_params{};
  std::array<double, 6> d_point{};
  REQUIRE(model->project(kParams.data(), xc, uv, d_params.data(), d_point.data()));

  // Parameters.
  for (int p = 0; p < np; ++p) {
    auto plus = kParams;
    auto minus = kParams;
    const double h = 1e-4 * std::max(1.0, std::abs(kParams[p]));
    plus[p] += h;
    minus[p] -= h;
    Vec2 up, um;
    REQUIRE(model->project(plus.data(), xc, up, nullptr, nullptr));
    REQUIRE(model->project(minus.data(), xc, um, nullptr, nullptr));
    const Vec2 fd = (up - um) / (2.0 * h);
    for (int r = 0; r < 2; ++r) {
      CHECK(d_params[r * np + p] == Approx(fd[r]).epsilon(1e-6).margin(1e-8));
    }
  }
  // Point.
  for (int c = 0; c < 3; ++c) {
    Vec3 plus = xc;
    Vec3 minus = xc;
    const double h = 1e-6;
    plus[c] += h;
    minus[c] -= h;
    Vec2 up, um;
    REQUIRE(model->project(kParams.data(), plus, up, nullptr, nullptr));
    REQUIRE(model->project(kParams.data(), minus, um, nullptr, nullptr));
    const Vec2 fd = (up - um) / (2.0 * h);
    for (int r = 0; r < 2; ++r) {
      CHECK(d_point[r * 3 + c] == Approx(fd[r]).epsilon(1e-6).margin(1e-6));
    }
  }
}

TEST_CASE("unproject inverts project up to depth", "[core][camera_model]") {
  const auto model = make_pinhole_model();
  const Vec3 points[] = {{0.4, -0.3, 3.0}, {-2.0, 1.0, 5.0}, {0.0, 0.0, 1.0}};
  for (const Vec3& xc : points) {
    Vec2 uv;
    REQUIRE(model->project(kParams.data(), xc, uv, nullptr, nullptr));
    const Vec3 ray = model->unproject(kParams.data(), uv);
    CHECK(ray.norm() == Approx(1.0));
    CHECK((ray - xc.normalized()).norm() < 1e-12);
  }
}

TEST_CASE("parameter block defaults every parameter to free", "[core][camera_model]") {
  const ParamBlock block = ParamBlock::from_intrinsics(Intrinsics{1000, 1000, 960, 540});
  REQUIRE(block.values.size() == 4);
  REQUIRE(block.states.size() == 4);
  for (const ParamBlockState& s : block.states) {
    CHECK(s.state == ParamState::kFree);
  }
  CHECK(block.values[2] == Approx(960.0));
}

TEST_CASE("parameter states can be fixed or given a prior", "[core][camera_model]") {
  ParamBlock block = ParamBlock::from_intrinsics(Intrinsics{1000, 1000, 960, 540});
  block.fix(2);
  block.set_prior(0, 1000.0, 50.0);
  CHECK(block.states[2].state == ParamState::kFixed);
  CHECK(block.states[0].state == ParamState::kPrior);
  CHECK(block.states[0].prior_sigma == Approx(50.0));
  CHECK(block.free_count() == 3);  // fx (prior) + fy + cy are optimised; cx is fixed
}
