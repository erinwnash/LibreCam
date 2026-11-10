#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#if __has_include(<catch2/benchmark/catch_benchmark.hpp>)
#include <catch2/benchmark/catch_benchmark.hpp>
#endif

#include "lens/anamorphic.hpp"
#include "lens/brown_conrady.hpp"
#include "lens/division.hpp"
#include "lens/fisheye.hpp"
#include "lens/rational.hpp"
#include "lens/tilt_shift.hpp"
#include "librecam/lens_inverse.hpp"
#include "librecam/lens_model.hpp"

using Catch::Approx;
using namespace librecam;

namespace {

void verify_inverse_for_model(const LensModel& model, const std::vector<double>& params,
                              const LensConformanceOptions& conf_opts = {}) {
  const double* raw_params = params.data();
  REQUIRE(model.parameters_within_bounds(raw_params));
  const ValidityDomain dom = model.validity_domain(raw_params);
  REQUIRE(dom.max_undistorted_radius > 0.0);
  REQUIRE(dom.max_distorted_radius > 0.0);

  const double max_r =
      conf_opts.domain_margin * std::min(dom.max_undistorted_radius, conf_opts.max_test_radius);
  constexpr std::array<double, 4> kFractions = {0.05, 0.25, 0.55, 0.9};
  constexpr int kNumAngles = 8;
  constexpr double kTwoPi = 6.28318530717958647692;

  std::vector<Vec2> points;
  points.emplace_back(0.0, 0.0);
  for (const double frac : kFractions) {
    const double r = frac * max_r;
    for (int a = 0; a < kNumAngles; ++a) {
      const double theta = (kTwoPi * static_cast<double>(a)) / static_cast<double>(kNumAngles);
      points.emplace_back(r * std::cos(theta), r * std::sin(theta));
    }
  }

  const LensInverseOptions inv_opts{.max_iterations = 60, .tolerance = 1e-12};

  for (const Vec2& u_true : points) {
    if (!model.is_valid_undistorted(raw_params, u_true)) {
      continue;
    }
    Vec2 d = Vec2::Zero();
    REQUIRE(model.distort(raw_params, u_true, d));

    Vec2 u_recovered = Vec2::Zero();
    LensInverseStats stats{};
    const bool ok = invert_lens_model(model, raw_params, d, u_recovered, inv_opts, &stats);
    INFO("Model: " << model.id() << " target: (" << d.x() << ", " << d.y() << ") final_residual: "
                   << stats.final_residual << " iterations: " << stats.iterations);
    CHECK(ok);
    CHECK(stats.converged);
    CHECK((u_recovered - u_true).norm() < 1e-9);

    // Verify round-trip re-distortion matches target within tolerance.
    Vec2 d_re = Vec2::Zero();
    REQUIRE(model.distort(raw_params, u_recovered, d_re));
    CHECK((d_re - d).norm() < 1e-11);
  }
}

}  // namespace

TEST_CASE("lens_inverse: brown-conrady conformance cases converge", "[core][lens_inverse]") {
  for (int order = 1; order <= 6; ++order) {
    const auto result = make_brown_conrady_lens_model(order);
    REQUIRE(result.ok());
    const auto& model = *result.value();
    const auto np = static_cast<std::size_t>(order) + 2U;

    // Defaults (zero distortion).
    verify_inverse_for_model(model, std::vector<double>(np, 0.0));

    // Barrel + tangential distortion.
    std::vector<double> barrel(np, 0.0);
    barrel[0] = -0.15;
    if (order >= 2) {
      barrel[1] = 0.04;
    }
    barrel[static_cast<std::size_t>(order)] = 0.002;
    barrel[static_cast<std::size_t>(order) + 1U] = -0.003;
    verify_inverse_for_model(model, barrel);

    // Pincushion distortion.
    std::vector<double> pincushion(np, 0.0);
    pincushion[0] = 0.12;
    pincushion[static_cast<std::size_t>(order)] = -0.002;
    verify_inverse_for_model(model, pincushion);
  }
}

TEST_CASE("lens_inverse: division model conformance cases converge", "[core][lens_inverse]") {
  for (int order = 1; order <= 3; ++order) {
    const auto result = make_division_lens_model(order);
    REQUIRE(result.ok());
    const auto& model = *result.value();
    const auto np = static_cast<std::size_t>(order);

    verify_inverse_for_model(model, std::vector<double>(np, 0.0));

    std::vector<double> barrel(np, 0.0);
    barrel[0] = -0.2;
    verify_inverse_for_model(model, barrel);

    std::vector<double> pincushion(np, 0.0);
    pincushion[0] = 0.15;
    verify_inverse_for_model(model, pincushion);
  }
}

TEST_CASE("lens_inverse: rational model conformance cases converge", "[core][lens_inverse]") {
  const auto model = make_rational_lens_model();

  verify_inverse_for_model(*model, std::vector<double>(6, 0.0));
  verify_inverse_for_model(*model, {-0.2, 0.03, -0.005, 0.02, 0.01, 0.0});
  verify_inverse_for_model(*model, {0.1, 0.0, 0.0, 0.05, 0.02, 0.01});
}

TEST_CASE("lens_inverse: fisheye conformance cases converge", "[core][lens_inverse]") {
  for (const FisheyeBase base :
       {FisheyeBase::kEquidistant, FisheyeBase::kEquisolid, FisheyeBase::kStereographic}) {
    const auto model = make_fisheye_lens_model(base);
    const std::vector<double> defaults(4, 0.0);
    verify_inverse_for_model(*model, defaults);

    const std::vector<double> params = {-0.02, 0.003, 0.0, 0.0};
    verify_inverse_for_model(*model, params);
  }
}

TEST_CASE("lens_inverse: anamorphic conformance cases converge", "[core][lens_inverse]") {
  const auto model = make_anamorphic_lens_model();

  const std::vector<double> defaults = model->default_parameters();
  verify_inverse_for_model(*model, defaults);

  // Set by parameter name: the layout is squeeze, focus/focal slopes, focus distance, focal length,
  // kx1, kx2, ky1, ky2, cyl_x, cyl_y, axis_x, ...
  std::vector<double> skewed = defaults;
  const auto set = [&](const char* name, double value) {
    for (int i = 0; i < model->parameter_count(); ++i) {
      if (model->parameter_name(i) == name) {
        skewed[static_cast<std::size_t>(i)] = value;
        return;
      }
    }
    FAIL("anamorphic model has no parameter " << name);
  };
  set("squeeze", 1.33);
  set("kx1", -0.08);
  set("kx2", 0.02);
  set("ky1", -0.05);
  set("cyl_x", 0.05);
  set("cyl_y", -0.03);
  verify_inverse_for_model(*model, skewed);
}

TEST_CASE("lens_inverse: tilt-shift conformance cases converge", "[core][lens_inverse]") {
  const auto model = make_tilt_shift_lens_model();
  verify_inverse_for_model(*model, {0.0, 0.0, 0.0, 0.0});
  verify_inverse_for_model(*model, {0.1, -0.15, 0.05, -0.03});
}

TEST_CASE("lens_inverse: identity model converges immediately", "[core][lens_inverse]") {
  const auto model = make_identity_lens_model();
  const double dummy = 0.0;
  const Vec2 target(0.4, -0.3);
  Vec2 u = Vec2::Zero();
  LensInverseStats stats{};
  REQUIRE(invert_lens_model(*model, &dummy, target, u, {}, &stats));
  CHECK((u - target).norm() < 1e-15);
  CHECK(stats.converged);
}

TEST_CASE("lens_inverse: reports failure outside validity domain and on invalid input",
          "[core][lens_inverse]") {
  const auto result = make_brown_conrady_lens_model(2);
  REQUIRE(result.ok());
  const auto& model = *result.value();
  const std::array<double, 4> params = {-0.1, 0.02, 0.0, 0.0};
  const ValidityDomain dom = model.validity_domain(params.data());

  Vec2 u = Vec2::Zero();
  LensInverseStats stats{};

  // Point outside distorted radius must fail.
  const Vec2 exterior(1.5 * dom.max_distorted_radius, 0.0);
  CHECK_FALSE(invert_lens_model(model, params.data(), exterior, u, {}, &stats));
  CHECK_FALSE(stats.converged);

  // Non-finite target coordinates must fail.
  const Vec2 nan_pt(std::numeric_limits<double>::quiet_NaN(), 0.0);
  CHECK_FALSE(invert_lens_model(model, params.data(), nan_pt, u, {}, &stats));

  const Vec2 inf_pt(0.0, std::numeric_limits<double>::infinity());
  CHECK_FALSE(invert_lens_model(model, params.data(), inf_pt, u, {}, &stats));

  // Out-of-bounds parameters must fail.
  const std::array<double, 4> bad_params = {100.0, 0.0, 0.0, 0.0};
  CHECK_FALSE(invert_lens_model(model, bad_params.data(), Vec2(0.1, 0.1), u, {}, &stats));

  // Null parameters must fail.
  CHECK_FALSE(invert_lens_model(model, nullptr, Vec2(0.1, 0.1), u, {}, &stats));
}

TEST_CASE("lens_inverse: iteration cap is configurable and respected", "[core][lens_inverse]") {
  const auto result = make_brown_conrady_lens_model(3);
  REQUIRE(result.ok());
  const auto& model = *result.value();
  const std::array<double, 5> params = {-0.25, 0.06, -0.01, 0.005, -0.004};

  const Vec2 u_true(0.8, -0.6);
  Vec2 d = Vec2::Zero();
  REQUIRE(model.distort(params.data(), u_true, d));

  // Single iteration with very tight tolerance will not achieve 1e-14.
  const LensInverseOptions capped_opts{.max_iterations = 1, .tolerance = 1e-14};
  Vec2 u_out = Vec2::Zero();
  LensInverseStats stats{};
  const bool capped_ok = invert_lens_model(model, params.data(), d, u_out, capped_opts, &stats);
  CHECK_FALSE(capped_ok);
  CHECK(stats.iterations == 1);
  CHECK_FALSE(stats.converged);

  // Default iteration cap converges easily.
  const LensInverseOptions normal_opts{.max_iterations = 60, .tolerance = 1e-12};
  const bool normal_ok = invert_lens_model(model, params.data(), d, u_out, normal_opts, &stats);
  CHECK(normal_ok);
  CHECK(stats.converged);
  CHECK(stats.iterations < 15);
  CHECK((u_out - u_true).norm() < 1e-10);
}

TEST_CASE("lens_inverse: tolerance is configurable and respected", "[core][lens_inverse]") {
  const auto result = make_brown_conrady_lens_model(2);
  REQUIRE(result.ok());
  const auto& model = *result.value();
  const std::array<double, 4> params = {-0.15, 0.03, 0.002, -0.001};

  const Vec2 u_true(0.5, 0.4);
  Vec2 d = Vec2::Zero();
  REQUIRE(model.distort(params.data(), u_true, d));

  // Loose tolerance 1e-3 stops earlier with residual <= 1e-3.
  const LensInverseOptions loose_opts{.max_iterations = 60, .tolerance = 1e-3};
  Vec2 u_loose = Vec2::Zero();
  LensInverseStats stats_loose{};
  REQUIRE(invert_lens_model(model, params.data(), d, u_loose, loose_opts, &stats_loose));
  CHECK(stats_loose.converged);
  CHECK(stats_loose.final_residual <= 1e-3);

  // Tight tolerance 1e-13 reaches tight precision.
  const LensInverseOptions tight_opts{.max_iterations = 60, .tolerance = 1e-13};
  Vec2 u_tight = Vec2::Zero();
  LensInverseStats stats_tight{};
  REQUIRE(invert_lens_model(model, params.data(), d, u_tight, tight_opts, &stats_tight));
  CHECK(stats_tight.converged);
  CHECK(stats_tight.final_residual <= 1e-13);
  CHECK(stats_tight.iterations >= stats_loose.iterations);
}

TEST_CASE("lens_inverse: 1D solve_increasing_radial converges and brackets",
          "[core][lens_inverse]") {
  // f(r) = r + 0.2 r^3, f'(r) = 1 + 0.6 r^2 on [0, 2.0].
  const auto profile = [](double r, double& value, double& slope) {
    value = r + (0.2 * r * r * r);
    slope = 1.0 + (0.6 * r * r);
  };

  double r_out = 0.0;
  LensInverseStats stats{};

  // Origin target.
  REQUIRE(solve_increasing_radial(profile, 0.0, 2.0, r_out, {}, &stats));
  CHECK(r_out == 0.0);
  CHECK(stats.converged);

  // Interior target: f(1.2) = 1.2 + 0.2 * 1.728 = 1.5456.
  const double target = 1.5456;
  REQUIRE(solve_increasing_radial(profile, target, 2.0, r_out, {}, &stats));
  CHECK(r_out == Approx(1.2).margin(1e-12));
  CHECK(stats.converged);
  CHECK(stats.iterations < 10);

  // Target outside range [0, f(2.0)] = [0, 3.6] fails.
  CHECK_FALSE(solve_increasing_radial(profile, 5.0, 2.0, r_out, {}, &stats));

  // Negative target fails.
  CHECK_FALSE(solve_increasing_radial(profile, -0.5, 2.0, r_out, {}, &stats));

  // Non-finite target fails.
  CHECK_FALSE(solve_increasing_radial(profile, std::numeric_limits<double>::quiet_NaN(), 2.0, r_out,
                                      {}, &stats));

  // Iteration cap of 1 stops before convergence on tight tolerance.
  const LensInverseOptions cap1{.max_iterations = 1, .tolerance = 1e-14};
  CHECK_FALSE(solve_increasing_radial(profile, target, 2.0, r_out, cap1, &stats));
  CHECK(stats.iterations == 1);
}

TEST_CASE("lens_inverse: benchmark inversion throughput", "[core][lens_inverse]") {
  const auto result = make_brown_conrady_lens_model(3);
  REQUIRE(result.ok());
  const auto& model = *result.value();
  const std::array<double, 5> params = {-0.15, 0.03, -0.005, 0.002, -0.001};

  const Vec2 target(0.35, -0.28);
  Vec2 u = Vec2::Zero();
  const LensInverseOptions opts{.max_iterations = 60, .tolerance = 1e-12};

  REQUIRE(invert_lens_model(model, params.data(), target, u, opts));
  CHECK(u.norm() > 0.0);

#if defined(CATCH_BENCHMARK)
  BENCHMARK("invert_lens_model Brown-Conrady 3") {
    return invert_lens_model(model, params.data(), target, u, opts);
  };
#endif

  // Steady clock timing loop to guarantee execution and output timing statistics.
  constexpr int kBenchIters = 2000;
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < kBenchIters; ++i) {
    const bool ok = invert_lens_model(model, params.data(), target, u, opts);
    (void)ok;
  }
  const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now() - start);
  const double avg_us = static_cast<double>(elapsed.count()) / static_cast<double>(kBenchIters);
  INFO("Average inversion time: " << avg_us << " us per point (" << (1e6 / avg_us) << " pts/sec)");
  // Wall-clock bounds flake under load (parallel ctest, busy CI), so this only catches a
  // pathological regression (about 25x the typical Debug time), not ordinary jitter. Track
  // throughput from the INFO line.
  CHECK(avg_us < 5000.0);
}
