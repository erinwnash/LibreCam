#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <memory>
#include <vector>

#include "lens/anamorphic.hpp"
#include "librecam/lens_model.hpp"

using Catch::Approx;
using namespace librecam;

namespace {

constexpr std::array<double, 3> kSqueezes = {1.33, 1.5, 2.0};

constexpr int idx(AnamorphicParam p) {
  return static_cast<int>(p);
}

std::vector<double> make_params(double squeeze) {
  const auto model = make_anamorphic_lens_model();
  std::vector<double> p = model->default_parameters();
  p[idx(AnamorphicParam::kSqueeze)] = squeeze;
  return p;
}

void check_conformance(const LensModel& model, const std::vector<double>& p) {
  const LensConformanceReport report = run_lens_conformance(model, std::span<const double>(p));
  INFO(model.id() << ": " << (report.failures.empty() ? "" : report.failures.front()));
  CHECK(report.passed);
  CHECK(report.max_round_trip_error < 1e-9);
}

}  // namespace

TEST_CASE("lens_anamorphic: exposes ids, units and bounds", "[core][lens_anamorphic]") {
  const auto model = make_anamorphic_lens_model();
  CHECK(model->id() == "anamorphic");
  CHECK(model->version() == 1);
  REQUIRE(model->parameter_count() == kAnamorphicParameterCount);
  CHECK(model->parameter_name(idx(AnamorphicParam::kSqueeze)) == "squeeze");
  CHECK(model->parameter_meta(idx(AnamorphicParam::kSqueeze)).unit == "ratio");
  CHECK(model->parameter_meta(idx(AnamorphicParam::kFocusDistance)).unit == "m");
  CHECK(model->parameter_meta(idx(AnamorphicParam::kFocalLength)).unit == "mm");
  CHECK(model->parameter_meta(idx(AnamorphicParam::kSqueezeFocalSlope)).unit == "ratio/mm");
  for (const LensParamMeta& m : model->parameters()) {
    CHECK_FALSE(m.unit.empty());
    CHECK(m.min_value < m.max_value);
    CHECK(m.default_value > m.min_value);
    CHECK(m.default_value < m.max_value);
  }
  // 1.33, 1.5 and 2.0 are all inside the squeeze bounds.
  const LensParamMeta& s = model->parameter_meta(idx(AnamorphicParam::kSqueeze));
  for (const double v : kSqueezes) {
    CHECK(v >= s.min_value);
    CHECK(v <= s.max_value);
  }
  CHECK(model->parameters_within_bounds(model->default_parameters().data()));
}

TEST_CASE("lens_anamorphic: defaults are the identity", "[core][lens_anamorphic]") {
  const auto model = make_anamorphic_lens_model();
  const std::vector<double> p = model->default_parameters();
  check_conformance(*model, p);
  Vec2 d = Vec2::Zero();
  REQUIRE(model->distort(p.data(), Vec2(0.4, -0.3), d));
  CHECK(d.x() == Approx(0.4));
  CHECK(d.y() == Approx(-0.3));
}

TEST_CASE("lens_anamorphic: passes the conformance suite for squeeze 1.33, 1.5 and 2.0",
          "[core][lens_anamorphic]") {
  const auto model = make_anamorphic_lens_model();
  for (const double squeeze : kSqueezes) {
    // Pure squeeze.
    check_conformance(*model, make_params(squeeze));

    // Per-axis radial polynomials with different x and y behaviour.
    std::vector<double> radial = make_params(squeeze);
    radial[idx(AnamorphicParam::kKx1)] = -0.05;
    radial[idx(AnamorphicParam::kKx2)] = 0.01;
    radial[idx(AnamorphicParam::kKy1)] = -0.02;
    radial[idx(AnamorphicParam::kKy2)] = 0.004;
    check_conformance(*model, radial);

    // Decentred cylindrical distortion plus an off-axis optical centre.
    std::vector<double> full = radial;
    full[idx(AnamorphicParam::kCylX)] = 0.03;
    full[idx(AnamorphicParam::kCylY)] = -0.02;
    full[idx(AnamorphicParam::kAxisX)] = 0.1;
    full[idx(AnamorphicParam::kAxisY)] = -0.05;
    full[idx(AnamorphicParam::kCenterX)] = 0.02;
    full[idx(AnamorphicParam::kCenterY)] = -0.01;
    check_conformance(*model, full);

    // Squeeze varying with focus and focal length.
    std::vector<double> breathing = full;
    breathing[idx(AnamorphicParam::kSqueezeFocusSlope)] = 0.05;
    breathing[idx(AnamorphicParam::kSqueezeFocalSlope)] = 0.0004;
    breathing[idx(AnamorphicParam::kFocusDistance)] = 1.5;
    breathing[idx(AnamorphicParam::kFocalLength)] = 75.0;
    check_conformance(*model, breathing);
  }
}

TEST_CASE("lens_anamorphic: squeeze is a pure linear x scale, separate from distortion",
          "[core][lens_anamorphic]") {
  const auto model = make_anamorphic_lens_model();
  std::vector<double> base = make_params(1.0);
  base[idx(AnamorphicParam::kKx1)] = -0.04;
  base[idx(AnamorphicParam::kKy1)] = -0.04;
  for (const double squeeze : kSqueezes) {
    std::vector<double> squeezed = base;
    squeezed[idx(AnamorphicParam::kSqueeze)] = squeeze;
    for (const Vec2& u : {Vec2(0.3, 0.2), Vec2(-0.5, 0.4), Vec2(0.0, 0.0)}) {
      Vec2 d1 = Vec2::Zero();
      Vec2 ds = Vec2::Zero();
      REQUIRE(model->distort(base.data(), u, d1));
      REQUIRE(model->distort(squeezed.data(), u, ds));
      CHECK(ds.x() == Approx(d1.x() / squeeze).margin(1e-14));
      CHECK(ds.y() == Approx(d1.y()).margin(1e-14));
    }
  }
  // With isotropic distortion terms and no squeeze the model is rotationally symmetric.
  Vec2 a = Vec2::Zero();
  Vec2 b = Vec2::Zero();
  REQUIRE(model->distort(base.data(), Vec2(0.4, 0.0), a));
  REQUIRE(model->distort(base.data(), Vec2(0.0, 0.4), b));
  CHECK(a.x() == Approx(b.y()).margin(1e-14));
}

TEST_CASE("lens_anamorphic: distortion anisotropy does not change the squeeze",
          "[core][lens_anamorphic]") {
  std::vector<double> p = make_params(1.5);
  CHECK(anamorphic_effective_squeeze(p.data()) == Approx(1.5));
  p[idx(AnamorphicParam::kKx1)] = -0.1;
  p[idx(AnamorphicParam::kKy1)] = 0.05;
  p[idx(AnamorphicParam::kCylX)] = 0.1;
  CHECK(anamorphic_effective_squeeze(p.data()) == Approx(1.5));
}

TEST_CASE("lens_anamorphic: squeeze follows focus distance and focal length",
          "[core][lens_anamorphic]") {
  std::vector<double> p = make_params(1.5);
  p[idx(AnamorphicParam::kSqueezeFocusSlope)] = 0.1;
  p[idx(AnamorphicParam::kSqueezeFocalSlope)] = 0.001;
  p[idx(AnamorphicParam::kFocusDistance)] = 2.0;
  p[idx(AnamorphicParam::kFocalLength)] = 80.0;
  CHECK(anamorphic_effective_squeeze(p.data()) == Approx(1.5 + (0.1 / 2.0) + (0.001 * 30.0)));

  // The reference focal length leaves the squeeze untouched by the focal slope.
  p[idx(AnamorphicParam::kFocalLength)] = kAnamorphicReferenceFocalLengthMm;
  CHECK(anamorphic_effective_squeeze(p.data()) == Approx(1.5 + 0.05));

  // The distorted point scales by the effective squeeze, not the nominal one.
  const auto model = make_anamorphic_lens_model();
  Vec2 d = Vec2::Zero();
  REQUIRE(model->distort(p.data(), Vec2(0.5, 0.25), d));
  CHECK(d.x() == Approx(0.5 / 1.55));
  CHECK(d.y() == Approx(0.25));
}

TEST_CASE("lens_anamorphic: optical centre and cylinder axis are per axis",
          "[core][lens_anamorphic]") {
  const auto model = make_anamorphic_lens_model();
  std::vector<double> p = make_params(2.0);
  p[idx(AnamorphicParam::kCenterX)] = 0.05;
  Vec2 d = Vec2::Zero();
  // With no distortion the centre cancels: the map is still the pure squeeze.
  REQUIRE(model->distort(p.data(), Vec2(0.2, 0.3), d));
  CHECK(d.x() == Approx(0.1));
  CHECK(d.y() == Approx(0.3));

  // A cylinder acting on x only leaves y untouched.
  p[idx(AnamorphicParam::kCylX)] = 0.1;
  REQUIRE(model->distort(p.data(), Vec2(0.4, 0.3), d));
  CHECK(d.y() == Approx(0.3).margin(1e-14));
  CHECK(d.x() != Approx(0.2).margin(1e-6));

  // The cylinder pivots about the origin: it does not move the image origin.
  p[idx(AnamorphicParam::kCenterX)] = 0.0;
  p[idx(AnamorphicParam::kAxisX)] = 0.2;
  REQUIRE(model->distort(p.data(), Vec2(0.0, 0.0), d));
  CHECK(d.norm() == Approx(0.0).margin(1e-14));
}

TEST_CASE("lens_anamorphic: rejects out-of-bounds parameters", "[core][lens_anamorphic]") {
  const auto model = make_anamorphic_lens_model();
  Vec2 d = Vec2::Zero();

  std::vector<double> bad_squeeze = make_params(5.0);
  CHECK_FALSE(model->parameters_within_bounds(bad_squeeze.data()));
  CHECK_FALSE(model->distort(bad_squeeze.data(), Vec2(0.1, 0.1), d));

  std::vector<double> bad_focus = make_params(1.5);
  bad_focus[idx(AnamorphicParam::kFocusDistance)] = 0.0;
  CHECK_FALSE(model->distort(bad_focus.data(), Vec2(0.1, 0.1), d));

  // The effective squeeze, not just the nominal one, must stay in range.
  std::vector<double> bad_effective = make_params(2.9);
  bad_effective[idx(AnamorphicParam::kSqueezeFocusSlope)] = 0.5;
  bad_effective[idx(AnamorphicParam::kFocusDistance)] = 0.2;
  CHECK_FALSE(model->distort(bad_effective.data(), Vec2(0.1, 0.1), d));
}

TEST_CASE("lens_anamorphic: a folding polynomial shrinks the validity domain",
          "[core][lens_anamorphic]") {
  const auto model = make_anamorphic_lens_model();
  const ValidityDomain mild = model->validity_domain(make_params(2.0).data());
  std::vector<double> folding = make_params(2.0);
  folding[idx(AnamorphicParam::kKx1)] = -0.9;
  const ValidityDomain strong = model->validity_domain(folding.data());
  CHECK(strong.max_undistorted_radius > 0.0);
  CHECK(strong.max_undistorted_radius < mild.max_undistorted_radius);
}
