#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <memory>
#include <vector>

#include "lens/fisheye.hpp"
#include "librecam/lens_model.hpp"

using Catch::Approx;
using namespace librecam;

namespace {

constexpr double kPi = 3.14159265358979323846;

constexpr std::array<FisheyeBase, 4> kAllBases = {
    FisheyeBase::kEquidistant, FisheyeBase::kEquisolid, FisheyeBase::kStereographic,
    FisheyeBase::kOrthographic};

void check_conformance(const LensModel& model, const std::vector<double>& p) {
  const LensConformanceReport report = run_lens_conformance(model, std::span<const double>(p));
  INFO(model.id() << ": " << (report.failures.empty() ? "" : report.failures.front()));
  CHECK(report.passed);
  CHECK(report.max_round_trip_error < 1e-9);
}

double base_radius(FisheyeBase base, double theta) {
  switch (base) {
    case FisheyeBase::kEquidistant:
      return theta;
    case FisheyeBase::kEquisolid:
      return 2.0 * std::sin(0.5 * theta);
    case FisheyeBase::kStereographic:
      return 2.0 * std::tan(0.5 * theta);
    case FisheyeBase::kOrthographic:
      return std::sin(theta);
  }
  return 0.0;
}

}  // namespace

TEST_CASE("lens_fisheye: exposes ids and parameter layout", "[core][lens_fisheye]") {
  const std::array<const char*, 4> ids = {"fisheye_equidistant", "fisheye_equisolid",
                                          "fisheye_stereographic", "fisheye_orthographic"};
  for (std::size_t i = 0; i < kAllBases.size(); ++i) {
    const auto model = make_fisheye_lens_model(kAllBases[i]);
    CHECK(model->base() == kAllBases[i]);
    CHECK(model->id() == ids[i]);
    CHECK(model->version() == 1);
    REQUIRE(model->parameter_count() == 4);
    CHECK(model->parameter_name(0) == "k1");
    CHECK(model->parameter_name(3) == "k4");
  }
}

TEST_CASE("lens_fisheye: passes the conformance suite", "[core][lens_fisheye]") {
  const std::vector<std::vector<double>> sets = {
      {0.0, 0.0, 0.0, 0.0},
      {-0.02, 0.0, 0.0, 0.0},
      {0.01, -0.003, 0.0005, 0.0},
      {-0.05, 0.01, -0.002, 0.0003},
  };
  for (const FisheyeBase base : kAllBases) {
    const auto model = make_fisheye_lens_model(base);
    for (const auto& p : sets) {
      check_conformance(*model, p);
    }
  }
}

TEST_CASE("lens_fisheye: matches the published projection formulas", "[core][lens_fisheye]") {
  const std::array<double, 4> p = {-0.03, 0.006, -0.001, 0.0001};
  for (const FisheyeBase base : kAllBases) {
    const auto model = make_fisheye_lens_model(base);
    const double theta = 0.7;
    const double poly = 1.0 + (p[0] * std::pow(theta, 2)) + (p[1] * std::pow(theta, 4)) +
                        (p[2] * std::pow(theta, 6)) + (p[3] * std::pow(theta, 8));
    const Vec2 dir = Vec2(0.6, -0.8);
    const Vec2 u = dir * std::tan(theta);
    Vec2 d = Vec2::Zero();
    REQUIRE(model->distort(p.data(), u, d));
    const double expected = base_radius(base, theta) * poly;
    CHECK(d.x() == Approx(dir.x() * expected).margin(1e-14));
    CHECK(d.y() == Approx(dir.y() * expected).margin(1e-14));
  }
}

TEST_CASE("lens_fisheye: with no correction the base is the pinhole at small angles",
          "[core][lens_fisheye]") {
  const std::array<double, 4> p = {0.0, 0.0, 0.0, 0.0};
  for (const FisheyeBase base : kAllBases) {
    const auto model = make_fisheye_lens_model(base);
    Vec2 d = Vec2::Zero();
    REQUIRE(model->distort(p.data(), Vec2(1e-4, 2e-4), d));
    CHECK(d.x() == Approx(1e-4).epsilon(1e-6));
    CHECK(d.y() == Approx(2e-4).epsilon(1e-6));
  }
}

TEST_CASE("lens_fisheye: validity domain reports fields of view beyond 180 degrees",
          "[core][lens_fisheye]") {
  const std::array<double, 4> p = {0.0, 0.0, 0.0, 0.0};
  const auto equidistant = make_fisheye_lens_model(FisheyeBase::kEquidistant);
  const auto equisolid = make_fisheye_lens_model(FisheyeBase::kEquisolid);
  const auto stereographic = make_fisheye_lens_model(FisheyeBase::kStereographic);
  const auto orthographic = make_fisheye_lens_model(FisheyeBase::kOrthographic);

  CHECK(equidistant->validity_domain(p.data()).supports_fov_beyond_180());
  CHECK(equisolid->validity_domain(p.data()).supports_fov_beyond_180());
  CHECK(stereographic->validity_domain(p.data()).supports_fov_beyond_180());
  CHECK(equidistant->validity_domain(p.data()).max_angle_rad == Approx(kPi));

  // The orthographic projection folds at 90 degrees from the axis (180 degree field of view).
  const ValidityDomain ortho = orthographic->validity_domain(p.data());
  CHECK_FALSE(ortho.supports_fov_beyond_180());
  CHECK(ortho.max_angle_rad < 0.5 * kPi);

  // A strong correction that folds the profile shrinks the reported angle.
  const std::array<double, 4> folding = {-0.1, 0.0, 0.0, 0.0};
  const ValidityDomain folded = equidistant->validity_domain(folding.data());
  CHECK(folded.max_angle_rad < kPi);
  CHECK(folded.max_angle_rad > 0.0);
}

TEST_CASE("lens_fisheye: ray interface round-trips beyond 180 degrees", "[core][lens_fisheye]") {
  const std::array<double, 4> p = {-0.01, 0.002, 0.0, 0.0};
  for (const FisheyeBase base :
       {FisheyeBase::kEquidistant, FisheyeBase::kEquisolid, FisheyeBase::kStereographic}) {
    const auto model = make_fisheye_lens_model(base);
    const ValidityDomain dom = model->validity_domain(p.data());
    REQUIRE(dom.supports_fov_beyond_180());
    // Interior angles, including one past 90 degrees and one close to the limit of this base.
    for (const double theta : {0.3, 1.2, 0.5 * kPi, 0.5 * (0.5 * kPi + dom.max_angle_rad)}) {
      const Vec3 ray(std::sin(theta) * 0.6, std::sin(theta) * 0.8, std::cos(theta));
      Vec2 d = Vec2::Zero();
      INFO(model->id() << " theta " << theta);
      REQUIRE(model->project_ray(p.data(), ray, d));
      Vec3 back = Vec3::Zero();
      REQUIRE(model->unproject_ray(p.data(), d, back));
      CHECK((back - ray).norm() < 1e-9);
    }
    // Beyond the validity limit and degenerate rays are rejected.
    // A ray cannot be more than pi from the axis, so there is nothing beyond the limit to reject
    // for bases whose valid range is the whole sphere (the angle would just wrap around).
    const double over = dom.max_angle_rad + 0.05;
    Vec2 d = Vec2::Zero();
    if (over < kPi) {
      CHECK_FALSE(model->project_ray(p.data(), Vec3(std::sin(over), 0.0, std::cos(over)), d));
    }
    CHECK_FALSE(model->project_ray(p.data(), Vec3::Zero(), d));
    CHECK_FALSE(model->project_ray(p.data(), Vec3(0.0, 0.0, -1.0), d));
    REQUIRE(model->project_ray(p.data(), Vec3(0.0, 0.0, 2.0), d));
    CHECK(d.norm() == 0.0);
    Vec3 ray = Vec3::Zero();
    CHECK_FALSE(model->unproject_ray(p.data(), Vec2(100.0, 0.0), ray));
  }
}

TEST_CASE("lens_fisheye: planar interface agrees with the ray interface", "[core][lens_fisheye]") {
  const std::array<double, 4> p = {-0.02, 0.003, 0.0, 0.0};
  for (const FisheyeBase base : kAllBases) {
    const auto model = make_fisheye_lens_model(base);
    const Vec2 u(0.5, -0.3);
    Vec2 planar = Vec2::Zero();
    REQUIRE(model->distort(p.data(), u, planar));
    Vec2 via_ray = Vec2::Zero();
    REQUIRE(model->project_ray(p.data(), Vec3(u.x(), u.y(), 1.0), via_ray));
    CHECK((planar - via_ray).norm() < 1e-13);
  }
}

TEST_CASE("lens_fisheye: rejects out-of-bounds parameters", "[core][lens_fisheye]") {
  const auto model = make_fisheye_lens_model(FisheyeBase::kEquidistant);
  const std::array<double, 4> bad = {5.0, 0.0, 0.0, 0.0};
  Vec2 d = Vec2::Zero();
  CHECK_FALSE(model->distort(bad.data(), Vec2(0.1, 0.1), d));
  CHECK_FALSE(model->project_ray(bad.data(), Vec3(0.1, 0.1, 1.0), d));
}
