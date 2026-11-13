#include "lens/focus_breathing.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <Eigen/Geometry>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <numbers>
#include <random>
#include <span>
#include <vector>

#include "lens/brown_conrady.hpp"

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;

namespace {

std::vector<double> params(double inv, double breathing, double k1_inf, double k1_slope,
                           double k2 = 0.0, double p1 = 0.0, double p2 = 0.0) {
  return {inv, breathing, k1_inf, k1_slope, k2, p1, p2};
}

}  // namespace

TEST_CASE("lens_breathing: metadata and conformance at the defaults", "[lens_breathing]") {
  const auto model = make_focus_breathing_lens_model();
  CHECK(model->id() == "focus_breathing");
  CHECK(model->version() == 1);
  REQUIRE(model->parameter_count() == static_cast<int>(FocusBreathingParam::kCount));
  CHECK(model->parameter_name(0) == "inv_focus");
  CHECK(model->parameter_name(1) == "breathing");
  CHECK(model->parameter_meta(0).unit == "1/m");
  const LensConformanceReport report = run_lens_conformance(*model);
  CHECK(report.passed);
  for (const std::string& f : report.failures) {
    FAIL_CHECK(f);
  }
}

TEST_CASE("lens_breathing: conformance with focus, breathing and distortion", "[lens_breathing]") {
  const auto model = make_focus_breathing_lens_model();
  const std::vector<std::vector<double>> cases = {
      params(0.0, 0.05, -0.12, 0.02, 0.01),                  // at infinity
      params(0.5, 0.05, -0.12, 0.02, 0.01),                  // 2 m
      params(2.0, 0.05, -0.12, 0.04, 0.01, 0.001, -0.0005),  // 0.5 m, with tangential terms
      params(4.0, -0.03, 0.05, -0.02),                       // close focus, shrinking, pincushion
  };
  for (const auto& p : cases) {
    const LensConformanceReport report = run_lens_conformance(*model, std::span<const double>(p));
    CHECK(report.passed);
    for (const std::string& f : report.failures) {
      FAIL_CHECK(f);
    }
    CHECK(report.points_tested > 0);
  }
}

TEST_CASE("lens_breathing: at infinity it is plain Brown-Conrady", "[lens_breathing]") {
  const auto model = make_focus_breathing_lens_model();
  auto bc = make_brown_conrady_lens_model(2);
  REQUIRE(bc.ok());
  const std::vector<double> p = params(0.0, 0.08, -0.1, 0.5, 0.02, 0.001, 0.002);
  const std::vector<double> q = {-0.1, 0.02, 0.001, 0.002};
  for (const Vec2 u : {Vec2(0.1, 0.2), Vec2(-0.3, 0.1), Vec2(0.0, 0.0), Vec2(0.4, -0.25)}) {
    Vec2 a;
    Vec2 b;
    REQUIRE(model->distort(p.data(), u, a));
    REQUIRE(bc.value()->distort(q.data(), u, b));
    CHECK((a - b).norm() < 1e-14);
  }
}

TEST_CASE("lens_breathing: focusing closer magnifies by one plus breathing over distance",
          "[lens_breathing]") {
  const auto model = make_focus_breathing_lens_model();
  // No distortion, so only the magnification acts.
  const Vec2 u(0.2, -0.1);
  Vec2 far_d;
  Vec2 near_d;
  const std::vector<double> far = params(0.0, 0.05, 0.0, 0.0);
  const std::vector<double> near = params(1.0, 0.05, 0.0, 0.0);  // 1 m
  REQUIRE(model->distort(far.data(), u, far_d));
  REQUIRE(model->distort(near.data(), u, near_d));
  CHECK(far_d.x() == Approx(0.2));
  CHECK(near_d.x() == Approx(0.2 * 1.05));
  CHECK(near_d.y() == Approx(-0.1 * 1.05));
  CHECK(thin_lens_breathing(50.0) == Approx(0.05));
}

TEST_CASE("lens_breathing: the first radial term follows focus", "[lens_breathing]") {
  const auto model = make_focus_breathing_lens_model();
  auto bc = make_brown_conrady_lens_model(2);
  const Vec2 u(0.3, 0.2);
  const std::vector<double> p = params(2.0, 0.0, -0.10, 0.03);  // k1 = -0.10 + 0.03 * 2 = -0.04
  Vec2 a;
  Vec2 b;
  REQUIRE(model->distort(p.data(), u, a));
  const std::vector<double> q = {-0.04, 0.0, 0.0, 0.0};
  REQUIRE(bc.value()->distort(q.data(), u, b));
  CHECK((a - b).norm() < 1e-14);
}

TEST_CASE("lens_breathing: unreasonable magnification is refused", "[lens_breathing]") {
  const auto model = make_focus_breathing_lens_model();
  Vec2 d;
  const std::vector<double> ok = params(10.0, -0.05, 0.0, 0.0);  // m = 0.5
  CHECK(model->distort(ok.data(), Vec2(0.1, 0.1), d));
  const std::vector<double> bad = params(10.0, -0.095, 0.0, 0.0);  // m = 0.05
  CHECK_FALSE(model->distort(bad.data(), Vec2(0.1, 0.1), d));
  const std::vector<double> out_of_range = params(-1.0, 0.0, 0.0, 0.0);  // negative focus inverse
  CHECK_FALSE(model->distort(out_of_range.data(), Vec2(0.1, 0.1), d));
}

TEST_CASE("lens_breathing: breathing and the focus-dependent distortion are recovered",
          "[lens_breathing]") {
  const auto model = make_focus_breathing_lens_model();
  const std::vector<double> truth = params(0.0, 0.062, -0.11, 0.035, 0.012, 0.0008, -0.0006);

  std::mt19937 rng(7);  // NOLINT(bugprone-random-generator-seed): deterministic on purpose
  std::uniform_real_distribution<double> radius(0.05, 0.7);
  std::uniform_real_distribution<double> angle(0.0, 2.0 * std::numbers::pi);
  std::normal_distribution<double> noise(0.0, 1e-5);
  std::vector<BreathingSample> samples;
  for (const double inv : {0.0, 0.4, 1.0, 2.5}) {  // infinity, 2.5 m, 1 m, 0.4 m
    std::vector<double> p = truth;
    p[0] = inv;
    for (int i = 0; i < 40; ++i) {
      const double r = radius(rng);
      const double a = angle(rng);
      const Vec2 u(r * std::cos(a), r * std::sin(a));
      Vec2 d;
      REQUIRE(model->distort(p.data(), u, d));
      samples.push_back(BreathingSample{
          .inv_focus = inv, .undistorted = u, .distorted = d + Vec2(noise(rng), noise(rng))});
    }
  }
  // Start from the thin-lens guess for a 50 mm lens and no knowledge of the distortion.
  const std::vector<double> start = params(0.0, thin_lens_breathing(50.0), 0.0, 0.0);
  const auto fit = fit_focus_breathing(samples, start);
  REQUIRE(fit.ok());
  CHECK(fit.value().converged);
  CHECK(fit.value().parameters[1] == Approx(0.062).margin(1e-3));
  CHECK(fit.value().parameters[2] == Approx(-0.11).margin(2e-3));
  CHECK(fit.value().parameters[3] == Approx(0.035).margin(2e-3));
  CHECK(fit.value().rms < 5e-5);
  CHECK(fit.value().parameters[0] == 0.0);
}

TEST_CASE("lens_breathing: a fit needs several focus distances", "[lens_breathing]") {
  std::vector<BreathingSample> one_focus;
  for (int i = 0; i < 30; ++i) {
    BreathingSample s;
    s.inv_focus = 1.0;
    s.undistorted = Vec2(0.02 * i, 0.01 * i);
    s.distorted = s.undistorted;
    one_focus.push_back(s);
  }
  const auto fit = fit_focus_breathing(one_focus);
  REQUIRE_FALSE(fit.ok());
  CHECK(fit.error().message.find("focus distances") != std::string::npos);
  CHECK_FALSE(fit_focus_breathing({}).ok());
  CHECK_FALSE(fit_focus_breathing(one_focus, {1.0, 2.0}).ok());  // start of the wrong length
}

TEST_CASE("lens_breathing: the entrance pupil offset follows focus", "[lens_breathing]") {
  const NodalOffset offset{.constant = 0.03, .slope = 0.01};
  CHECK(offset.at(0.0) == Approx(0.03));
  CHECK(offset.at(2.0) == Approx(0.05));
}

TEST_CASE("lens_breathing: shifting to the entrance pupil moves the centre along the axis",
          "[lens_breathing]") {
  const Eigen::Quaterniond q(Eigen::AngleAxisd(0.4, Vec3::UnitY()));
  const Sophus::SE3d camera_from_world = Sophus::SE3d(q, Vec3(1.0, 2.0, 3.0)).inverse();
  const Sophus::SE3d pupil = shift_to_entrance_pupil(camera_from_world, 0.1);
  const Vec3 axis = q * Vec3::UnitZ();  // the optical axis in the world
  const Vec3 moved = pupil.inverse().translation() - camera_from_world.inverse().translation();
  CHECK((moved - 0.1 * axis).norm() < 1e-12);
  CHECK((pupil.rotationMatrix() - camera_from_world.rotationMatrix()).norm() < 1e-14);
  // And back again.
  const Sophus::SE3d back = shift_to_entrance_pupil(pupil, -0.1);
  CHECK((back.matrix() - camera_from_world.matrix()).norm() < 1e-12);
}

TEST_CASE("lens_breathing: a nodal pan about the pupil shows no parallax once shifted",
          "[lens_breathing]") {
  // The camera body rotates about the entrance pupil, which sits `offset` in front of the body's
  // reference point. The body's own position therefore swings; the pupil's does not.
  const double offset = 0.08;
  const Vec3 pupil_world(0.5, 0.2, -1.0);
  const auto body_at = [&](double yaw) {
    const Eigen::Quaterniond q(Eigen::AngleAxisd(yaw, Vec3::UnitY()));
    return Sophus::SE3d(q, pupil_world - q * (offset * Vec3::UnitZ())).inverse();
  };
  const Sophus::SE3d first_body = body_at(0.0);
  double worst_body_motion = 0.0;
  double worst_pupil_motion = 0.0;
  for (int i = 1; i <= 12; ++i) {
    const Sophus::SE3d body = body_at(0.05 * i);
    worst_body_motion =
        std::max(worst_body_motion,
                 (body.inverse().translation() - first_body.inverse().translation()).norm());
    const Sophus::SE3d pupil = shift_to_entrance_pupil(body, offset);
    worst_pupil_motion =
        std::max(worst_pupil_motion, (pupil.inverse().translation() - pupil_world).norm());
  }
  CHECK(worst_body_motion > 0.03);    // the reference point swings visibly
  CHECK(worst_pupil_motion < 1e-12);  // the pupil stays put
}
