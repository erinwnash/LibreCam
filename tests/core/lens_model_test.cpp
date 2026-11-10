#include "librecam/lens_model.hpp"

#include <algorithm>
#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdint>
#include <memory>
#include <span>
#include <string_view>
#include <tuple>
#include <vector>

using Catch::Approx;
using namespace librecam;

namespace {

/// Parametric cubic radial + centre shift test model in normalised coordinates:
///   d(u) = (1 + k1 * r^2) * u + [dx, dy],   where r^2 = ux^2 + uy^2.
/// For barrel distortion (k1 < 0), the radial derivative d(rd)/d(ru) = 1 + 3*k1*r^2 vanishes at
/// r_fold = 1 / sqrt(-3 * k1); we set max_undistorted_radius = 0.9 * r_fold so the mapping is
/// strictly invertible throughout the declared validity domain.
class CubicRadialShiftModel final : public LensModel {
 public:
  enum class Fault : std::uint8_t {
    kNone,
    kBadUndistort,
    kBadPointJacobian,
    kBadParamJacobian,
    kIgnoreDomain,
  };

  explicit CubicRadialShiftModel(int version = 1, Fault fault = Fault::kNone)
      : version_(version), fault_(fault) {}

  [[nodiscard]] std::string_view id() const override {
    return "cubic_radial_shift";
  }

  [[nodiscard]] int version() const override {
    return version_;
  }

  [[nodiscard]] int parameter_count() const override {
    return 3;
  }

  [[nodiscard]] std::span<const LensParamMeta> parameters() const override {
    static const std::array<LensParamMeta, 3> metas = {{
        {.name = "k1",
         .unit = "dimensionless",
         .default_value = 0.0,
         .min_value = -0.5,
         .max_value = 0.5,
         .default_prior_sigma = 0.05},
        {.name = "dx",
         .unit = "normalized",
         .default_value = 0.0,
         .min_value = -0.2,
         .max_value = 0.2,
         .default_prior_sigma = 0.01},
        {.name = "dy",
         .unit = "normalized",
         .default_value = 0.0,
         .min_value = -0.2,
         .max_value = 0.2,
         .default_prior_sigma = 0.01},
    }};
    return metas;
  }

  ValidityDomain validity_domain(const double* params) const override {
    const double k1 = params != nullptr ? params[0] : 0.0;
    const double shift_norm = params != nullptr ? std::hypot(params[1], params[2]) : 0.0;
    double max_u = 2.0;
    if (k1 < -1e-9) {
      const double r_fold = 1.0 / std::sqrt(-3.0 * k1);
      max_u = std::min(max_u, 0.9 * r_fold);
    }
    const double max_d = max_u * (1.0 + k1 * max_u * max_u) + shift_norm;
    return ValidityDomain{
        .max_undistorted_radius = max_u,
        .max_distorted_radius = max_d,
        .max_angle_rad = std::atan(max_u),
    };
  }

  bool distort(const double* params, const Vec2& undistorted, Vec2& distorted,
               double* d_params = nullptr, double* d_point = nullptr) const override {
    if (fault_ != Fault::kIgnoreDomain && !is_valid_undistorted(params, undistorted)) {
      return false;
    }
    const double k1 = params[0];
    const double dx = params[1];
    const double dy = params[2];
    const double ux = undistorted.x();
    const double uy = undistorted.y();
    const double r2 = ux * ux + uy * uy;
    const double scale = 1.0 + k1 * r2;

    distorted = Vec2(scale * ux + dx, scale * uy + dy);

    if (d_params != nullptr) {
      const double bias = fault_ == Fault::kBadParamJacobian ? 0.25 : 0.0;
      d_params[0] = r2 * ux + bias;
      d_params[1] = 1.0;
      d_params[2] = 0.0;
      d_params[3] = r2 * uy;
      d_params[4] = 0.0;
      d_params[5] = 1.0;
    }

    if (d_point != nullptr) {
      const double bias = fault_ == Fault::kBadPointJacobian ? 0.25 : 0.0;
      d_point[0] = scale + 2.0 * k1 * ux * ux + bias;
      d_point[1] = 2.0 * k1 * ux * uy;
      d_point[2] = 2.0 * k1 * uy * ux;
      d_point[3] = scale + 2.0 * k1 * uy * uy;
    }
    return true;
  }

  bool undistort(const double* params, const Vec2& distorted, Vec2& undistorted) const override {
    if (!is_valid_distorted(params, distorted)) {
      return false;
    }
    if (fault_ == Fault::kBadUndistort) {
      undistorted = distorted + Vec2(0.01, -0.01);
      return true;
    }

    const double k1 = params[0];
    const Vec2 target(distorted.x() - params[1], distorted.y() - params[2]);
    const double rd = target.norm();
    if (rd < 1e-15) {
      undistorted = Vec2::Zero();
      return true;
    }

    const ValidityDomain dom = validity_domain(params);
    double ru = std::min(rd, dom.max_undistorted_radius);
    constexpr int kMaxIterations = 30;
    for (int iter = 0; iter < kMaxIterations; ++iter) {
      const double f = ru * (1.0 + k1 * ru * ru) - rd;
      if (std::abs(f) < 1e-13) {
        break;
      }
      const double df = 1.0 + 3.0 * k1 * ru * ru;
      if (df <= 1e-9) {
        return false;
      }
      ru = std::clamp(ru - f / df, 0.0, dom.max_undistorted_radius);
    }

    if (ru > dom.max_undistorted_radius * (1.0 + 1e-9)) {
      return false;
    }
    undistorted = target * (ru / rd);
    return true;
  }

 private:
  int version_;
  Fault fault_;
};

}  // namespace

TEST_CASE("identity lens model passes the conformance suite", "[core][lens_model]") {
  const auto model = make_identity_lens_model();
  REQUIRE(model != nullptr);
  CHECK(model->id() == "identity");
  CHECK(model->version() == 1);
  CHECK(model->parameter_count() == 0);

  const LensConformanceReport report = run_lens_conformance(*model);
  INFO((report.failures.empty() ? "" : report.failures.front()));
  CHECK(report.passed);
  CHECK(report.points_tested > 20);
  CHECK(report.max_round_trip_error < 1e-12);
  CHECK(report.max_point_jacobian_error < 1e-9);
}

TEST_CASE("parametric lens model passes conformance across barrel and pincushion domains",
          "[core][lens_model]") {
  const CubicRadialShiftModel model;
  REQUIRE(model.parameter_count() == 3);
  CHECK(model.parameter_name(0) == "k1");
  CHECK(model.parameter_name(1) == "dx");
  CHECK(model.parameter_name(2) == "dy");

  // Default parameters (zero distortion).
  {
    const LensConformanceReport report = run_lens_conformance(model);
    INFO((report.failures.empty() ? "" : report.failures.front()));
    CHECK(report.passed);
  }

  // Pincushion distortion (k1 > 0) with non-zero centre offset.
  {
    constexpr std::array<double, 3> kPincushion = {0.12, 0.015, -0.01};
    const LensConformanceReport report = run_lens_conformance(model, kPincushion);
    INFO((report.failures.empty() ? "" : report.failures.front()));
    CHECK(report.passed);
    CHECK(report.max_round_trip_error < 1e-10);
    CHECK(report.max_point_jacobian_error < 1e-7);
    CHECK(report.max_param_jacobian_error < 1e-7);
  }

  // Barrel distortion (k1 < 0): finite folding horizon shrinks the validity domain.
  {
    constexpr std::array<double, 3> kBarrel = {-0.18, -0.01, 0.02};
    const ValidityDomain dom = model.validity_domain(kBarrel.data());
    const double expected_fold = 1.0 / std::sqrt(-3.0 * kBarrel[0]);
    CHECK(dom.max_undistorted_radius == Approx(0.9 * expected_fold));
    CHECK_FALSE(dom.supports_fov_beyond_180());

    const LensConformanceReport report = run_lens_conformance(model, kBarrel);
    INFO((report.failures.empty() ? "" : report.failures.front()));
    CHECK(report.passed);
  }
}

TEST_CASE("conformance suite detects broken round-trip, Jacobians and domain",
          "[core][lens_model]") {
  constexpr std::array<double, 3> kParams = {0.1, 0.01, -0.01};

  const CubicRadialShiftModel bad_undistort(1, CubicRadialShiftModel::Fault::kBadUndistort);
  CHECK_FALSE(run_lens_conformance(bad_undistort, kParams).passed);

  const CubicRadialShiftModel bad_point_jac(1, CubicRadialShiftModel::Fault::kBadPointJacobian);
  CHECK_FALSE(run_lens_conformance(bad_point_jac, kParams).passed);

  const CubicRadialShiftModel bad_param_jac(1, CubicRadialShiftModel::Fault::kBadParamJacobian);
  CHECK_FALSE(run_lens_conformance(bad_param_jac, kParams).passed);

  const CubicRadialShiftModel bad_domain(1, CubicRadialShiftModel::Fault::kIgnoreDomain);
  CHECK_FALSE(run_lens_conformance(bad_domain, kParams).passed);
}

TEST_CASE("registry resolves versioned models by id and rejects invalid registrations",
          "[core][lens_model]") {
  // Built-in registry contains identity@v1.
  CHECK(builtin_lens_registry().contains("identity"));
  CHECK(builtin_lens_registry().contains("identity", 1));
  CHECK(builtin_lens_registry().contains("identity@v1"));
  CHECK_FALSE(builtin_lens_registry().contains("identity", 2));
  CHECK_FALSE(builtin_lens_registry().contains("unknown_model"));

  const auto builtin = make_lens_model("identity@v1");
  REQUIRE(builtin.ok());
  CHECK(builtin.value()->id() == "identity");
  CHECK(builtin.value()->version() == 1);

  // Custom registry with multiple versions of a plugin model.
  LensModelRegistry registry = LensModelRegistry::with_builtins();
  REQUIRE(registry
              .register_model([]() -> std::unique_ptr<LensModel> {
                return std::make_unique<CubicRadialShiftModel>(1);
              })
              .ok());
  REQUIRE(registry
              .register_model([]() -> std::unique_ptr<LensModel> {
                return std::make_unique<CubicRadialShiftModel>(2);
              })
              .ok());

  // Duplicate registration is rejected.
  CHECK_FALSE(registry
                  .register_model([]() -> std::unique_ptr<LensModel> {
                    return std::make_unique<CubicRadialShiftModel>(2);
                  })
                  .ok());
  CHECK_FALSE(registry.register_model("", 1, []() { return make_identity_lens_model(); }).ok());
  CHECK_FALSE(
      registry.register_model("bad@id", 1, []() { return make_identity_lens_model(); }).ok());
  CHECK_FALSE(
      registry.register_model("bad_ver", 0, []() { return make_identity_lens_model(); }).ok());

  // Unversioned lookup returns highest version (v2).
  const auto latest = registry.create("cubic_radial_shift");
  REQUIRE(latest.ok());
  CHECK(latest.value()->version() == 2);

  // Explicit version lookup by (id, version) and "<id>@v<version>".
  const auto v1_by_num = registry.create("cubic_radial_shift", 1);
  REQUIRE(v1_by_num.ok());
  CHECK(v1_by_num.value()->version() == 1);

  const auto v1_by_str = registry.create("cubic_radial_shift@v1");
  REQUIRE(v1_by_str.ok());
  CHECK(v1_by_str.value()->version() == 1);

  const auto v2_by_str = registry.create("cubic_radial_shift@v2");
  REQUIRE(v2_by_str.ok());
  CHECK(v2_by_str.value()->version() == 2);

  // Unknown model or version returns an error.
  CHECK_FALSE(registry.create("cubic_radial_shift", 99).ok());
  CHECK_FALSE(registry.create("cubic_radial_shift@v99").ok());
  CHECK_FALSE(registry.create("cubic_radial_shift@invalid").ok());
  CHECK_FALSE(registry.create("nonexistent").ok());

  // The built-in families plus the two cubic_radial_shift versions registered above, sorted by
  // (id, version).
  const auto entries = registry.entries();
  REQUIRE(entries.size() == LensModelRegistry::with_builtins().entries().size() + 2);
  CHECK(std::ranges::is_sorted(entries, [](const auto& l, const auto& r) {
    return std::tie(l.id, l.version) < std::tie(r.id, r.version);
  }));
  const auto cubic =
      std::ranges::find_if(entries, [](const auto& e) { return e.id == "cubic_radial_shift"; });
  REQUIRE(cubic != entries.end());
  CHECK(cubic->version == 1);
  CHECK((cubic + 1)->id == "cubic_radial_shift");
  CHECK((cubic + 1)->version == 2);
  CHECK(registry.contains("identity", 1));
}

TEST_CASE("pixel conversion lives in the camera model while lens model stays normalised",
          "[core][lens_model]") {
  const auto lens = std::make_shared<CubicRadialShiftModel>();
  const auto cam = make_camera_model_with_lens(lens);
  REQUIRE(cam->parameter_count() == 7);
  CHECK(cam->parameter_name(0) == "fx");
  CHECK(cam->parameter_name(1) == "fy");
  CHECK(cam->parameter_name(2) == "cx");
  CHECK(cam->parameter_name(3) == "cy");
  CHECK(cam->parameter_name(4) == "k1");
  CHECK(cam->parameter_name(5) == "dx");
  CHECK(cam->parameter_name(6) == "dy");

  // [fx, fy, cx, cy, k1, dx, dy]
  constexpr std::array<double, 7> kCamParams = {1200.0, 1150.0, 960.0, 540.0, -0.08, 0.01, -0.005};
  const Intrinsics k{
      .fx = kCamParams[0], .fy = kCamParams[1], .cx = kCamParams[2], .cy = kCamParams[3]};
  const Vec3 point_cam(0.5, -0.35, 2.5);

  Vec2 pixel = Vec2::Zero();
  std::array<double, 14> d_params{};
  std::array<double, 6> d_point{};
  REQUIRE(cam->project(kCamParams.data(), point_cam, pixel, d_params.data(), d_point.data()));

  // Verify pixel equals normalized_to_pixel(lens.distort(point_cam / z)).
  const Vec2 u_norm(point_cam.x() / point_cam.z(), point_cam.y() / point_cam.z());
  Vec2 d_norm = Vec2::Zero();
  REQUIRE(lens->distort(kCamParams.data() + 4, u_norm, d_norm));
  CHECK((pixel - normalized_to_pixel(k, d_norm)).norm() < 1e-12);
  CHECK((pixel_to_normalized(k, pixel) - d_norm).norm() < 1e-12);

  // Unproject inverts project up to depth.
  const Vec3 ray = cam->unproject(kCamParams.data(), pixel);
  CHECK((ray - point_cam.normalized()).norm() < 1e-11);

  // Analytic Jacobians of CameraModel::project match central finite differences.
  const int np = cam->parameter_count();
  for (int p = 0; p < np; ++p) {
    auto plus = kCamParams;
    auto minus = kCamParams;
    const double h = 1e-6 * std::max(1.0, std::abs(kCamParams[static_cast<std::size_t>(p)]));
    plus[static_cast<std::size_t>(p)] += h;
    minus[static_cast<std::size_t>(p)] -= h;
    Vec2 up = Vec2::Zero();
    Vec2 um = Vec2::Zero();
    REQUIRE(cam->project(plus.data(), point_cam, up, nullptr, nullptr));
    REQUIRE(cam->project(minus.data(), point_cam, um, nullptr, nullptr));
    const Vec2 fd = (up - um) / (2.0 * h);
    for (int r = 0; r < 2; ++r) {
      CHECK(d_params[static_cast<std::size_t>(r * np + p)] ==
            Approx(fd[r]).epsilon(1e-5).margin(1e-6));
    }
  }

  for (int c = 0; c < 3; ++c) {
    Vec3 plus = point_cam;
    Vec3 minus = point_cam;
    constexpr double kStep = 1e-6;
    plus[c] += kStep;
    minus[c] -= kStep;
    Vec2 up = Vec2::Zero();
    Vec2 um = Vec2::Zero();
    REQUIRE(cam->project(kCamParams.data(), plus, up, nullptr, nullptr));
    REQUIRE(cam->project(kCamParams.data(), minus, um, nullptr, nullptr));
    const Vec2 fd = (up - um) / (2.0 * kStep);
    for (int r = 0; r < 2; ++r) {
      CHECK(d_point[static_cast<std::size_t>(r * 3 + c)] ==
            Approx(fd[r]).epsilon(1e-5).margin(1e-6));
    }
  }
}
