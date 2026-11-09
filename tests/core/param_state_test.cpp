#include "librecam/param_state.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "librecam/solver.hpp"
#include "support/scene.hpp"

using Catch::Approx;
using namespace librecam;
using librecam::testing::make_scene;

TEST_CASE("preset sigmas are ordered fixed < fine adjust < unknown", "[core][param_state]") {
  CHECK(preset_sigma(ParamPreset::kFixed, 1200.0) == 0.0);
  CHECK(preset_sigma(ParamPreset::kFineAdjust, 1200.0) == Approx(24.0));
  CHECK(preset_sigma(ParamPreset::kUnknown, 1200.0) == Approx(12000.0));
  CHECK(preset_sigma(ParamPreset::kFineAdjust, 1200.0) <
        preset_sigma(ParamPreset::kUnknown, 1200.0));
}

TEST_CASE("applying presets sets values and states", "[core][param_state]") {
  ParamBlock block = ParamBlock::from_intrinsics(Intrinsics{1000, 1000, 960, 540});
  apply_preset(block, 0, ParamPreset::kFixed, 1100.0, 1100.0);
  apply_preset(block, 1, ParamPreset::kFineAdjust, 1050.0, 1050.0);
  apply_preset(block, 2, ParamPreset::kUnknown, 900.0, 1920.0);
  CHECK(block.values[0] == Approx(1100.0));
  CHECK(block.states[0].state == ParamState::kFixed);
  CHECK(block.states[1].state == ParamState::kPrior);
  CHECK(block.states[1].prior_sigma == Approx(21.0));
  CHECK(block.states[2].state == ParamState::kPrior);
  CHECK(block.states[2].prior_sigma == Approx(19200.0));
  CHECK(block.states[3].state == ParamState::kFree);
}

TEST_CASE("prior residual is the sigma-normalised difference", "[core][param_state]") {
  const double block[4] = {1210.0, 1200.0, 960.0, 540.0};
  const PriorCost cost(0, 1200.0, 5.0);
  double r = 0.0;
  REQUIRE(cost(block, &r));
  CHECK(r == Approx(2.0));
}

TEST_CASE("tightening a prior moves the solution toward it, monotonically", "[core][param_state]") {
  const auto scene = make_scene(10, 60, /*noise_px=*/0.5, 0.02, 0.05, /*seed=*/4);
  const double prior_fx = 1250.0;  // truth is 1200

  double previous_distance = 1e30;
  for (const double sigma : {1.0e5, 300.0, 30.0, 3.0, 0.3}) {
    auto sp = build_problem(scene.project);
    REQUIRE(sp.ok());
    sp.value().intrinsics.set_prior(0, prior_fx, sigma);
    const auto out = solve(sp.value(), SolverOptions{});
    REQUIRE(out.ok());
    const double distance = std::abs(out.value().problem.intrinsics.values[0] - prior_fx);
    INFO("sigma " << sigma << " distance " << distance);
    CHECK(distance <= previous_distance + 1e-9);
    previous_distance = distance;
  }
  CHECK(previous_distance < 1.0);  // the tightest prior essentially pins fx
}
