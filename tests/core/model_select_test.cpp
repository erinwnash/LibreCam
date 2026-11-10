// Parameter significance and model selection (S04 chunk 04D).

#include "librecam/model_select.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include "lens/brown_conrady.hpp"
#include "support/lens_shot.hpp"

using namespace librecam;
using librecam::testing::lens_param_index;
using librecam::testing::make_lens_shot;

namespace {

std::shared_ptr<const LensModel> brown() {
  auto m = make_brown_conrady_lens_model(2);
  REQUIRE(m.ok());
  return std::shared_ptr<const LensModel>(std::move(m.value()));
}

std::vector<ModelCandidate> radial_candidates() {
  return {ModelCandidate{.name = "pinhole", .lens_parameters = {}},
          ModelCandidate{.name = "radial1", .lens_parameters = {"k1"}},
          ModelCandidate{.name = "radial2", .lens_parameters = {"k1", "k2"}}};
}

// Shot through a lens with the given radial terms; the solve starts from the ideal lens with the
// focal length unknown and the principal point known.
SolveProblem shot(const std::shared_ptr<const LensModel>& model, double k1, double k2,
                  std::uint64_t seed) {
  std::vector<double> truth = model->default_parameters();
  truth[static_cast<std::size_t>(lens_param_index(*model, "k1"))] = k1;
  truth[static_cast<std::size_t>(lens_param_index(*model, "k2"))] = k2;
  SolveProblem sp = make_lens_shot(model, truth, 6, 40, 0.3, seed);
  REQUIRE_FALSE(sp.observations.empty());
  sp.lens.parameters.values = model->default_parameters();
  sp.intrinsics.fix(2);
  sp.intrinsics.fix(3);
  return sp;
}

SolverOptions options() {
  SolverOptions opts;
  opts.max_iterations = 100;
  return opts;
}

}  // namespace

TEST_CASE("model_select: rejects bad candidate lists", "[core][model_select]") {
  const auto model = brown();
  const SolveProblem sp = shot(model, 0.0, 0.0, 1);
  CHECK_FALSE(select_lens_model(sp, {}, options()).ok());
  const std::vector<ModelCandidate> unknown = {
      ModelCandidate{.name = "x", .lens_parameters = {"nope"}}};
  CHECK_FALSE(select_lens_model(sp, unknown, options()).ok());
  const std::vector<ModelCandidate> not_nested = {
      ModelCandidate{.name = "a", .lens_parameters = {"k1"}},
      ModelCandidate{.name = "b", .lens_parameters = {"k2"}}};
  CHECK_FALSE(select_lens_model(sp, not_nested, options()).ok());
}

TEST_CASE("model_select: a pinhole shot does not select distortion terms across 50 noise seeds",
          "[core][model_select]") {
  const auto model = brown();
  int false_positives = 0;
  for (std::uint64_t seed = 1; seed <= 50; ++seed) {
    const Result<ModelSelection> picked =
        select_lens_model(shot(model, 0.0, 0.0, seed), radial_candidates(), options());
    REQUIRE(picked.ok());
    if (picked.value().selected != 0) {
      ++false_positives;
    }
  }
  INFO("false positives: " << false_positives << " of 50");
  CHECK(false_positives < 3);  // Under 5%.
}

TEST_CASE("model_select: strong distortion selects the terms that are present",
          "[core][model_select]") {
  const auto model = brown();
  const auto i_k1 = static_cast<std::size_t>(lens_param_index(*model, "k1"));
  const auto i_k2 = static_cast<std::size_t>(lens_param_index(*model, "k2"));

  SECTION("k1 only stops at the one-term model") {
    const Result<ModelSelection> picked =
        select_lens_model(shot(model, -0.12, 0.0, 3), radial_candidates(), options());
    REQUIRE(picked.ok());
    const ModelSelection& sel = picked.value();
    CHECK(sel.selected == 1);
    REQUIRE(sel.scores.size() == 3);
    CHECK(sel.scores[1].criterion < sel.scores[0].criterion);
    CHECK(sel.scores[1].min_significance > 3.0);
    CHECK_FALSE(sel.scores[2].accepted);
    const SolveProblem& solved = sel.output.problem;
    CHECK(std::abs(solved.lens.parameters.values[i_k1] + 0.12) < 0.01);
    CHECK(solved.lens.parameters.values[i_k2] == 0.0);
    CHECK(solved.lens.parameters.states[i_k1].state == ParamState::kFree);
    CHECK(solved.lens.parameters.states[i_k2].state == ParamState::kFixed);
  }
  SECTION("k1 and k2 select the two-term model") {
    const Result<ModelSelection> picked =
        select_lens_model(shot(model, -0.15, 0.08, 3), radial_candidates(), options());
    REQUIRE(picked.ok());
    for (const CandidateScore& score : picked.value().scores) {
      UNSCOPED_INFO(score.name << " rss " << score.rss_px2 << " crit " << score.criterion << " z "
                               << score.min_significance);
    }
    CHECK(picked.value().selected == 2);
  }
}
