// User-drawn straight-line constraints (S04 chunk 04H).

#include "librecam/line_constraint.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <memory>
#include <random>
#include <utility>
#include <vector>

#include "lens/brown_conrady.hpp"
#include "librecam/lens_model.hpp"
#include "support/lens_shot.hpp"

using namespace librecam;
using librecam::testing::kLensShotIntrinsics;
using librecam::testing::lens_param_index;

namespace {

std::shared_ptr<const LensModel> brown() {
  auto m = make_brown_conrady_lens_model(2);
  REQUIRE(m.ok());
  return std::shared_ptr<const LensModel>(std::move(m.value()));
}

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

// A scene-straight segment from `a` to `b` (normalised, undistorted) as it appears through the
// lens, sampled at `count` points with Gaussian placement noise.
LineConstraint drawn_line(const LensModel& model, const std::vector<double>& lens, const Vec2& a,
                          const Vec2& b, int count, double noise_px, std::mt19937& rng) {
  std::normal_distribution<double> noise(0.0, 1.0);
  LineConstraint line;
  for (int i = 0; i < count; ++i) {
    const double t = static_cast<double>(i) / (count - 1);
    Vec2 distorted = Vec2::Zero();
    REQUIRE(model.distort(lens.data(), a + (t * (b - a)), distorted, nullptr, nullptr));
    const Vec2 jitter(noise_px * noise(rng), noise_px * noise(rng));
    line.points.emplace_back(normalized_to_pixel(kLensShotIntrinsics, distorted) + jitter);
  }
  return line;
}

// Five lines of a grid: three horizontal, two vertical, none through the centre.
std::vector<LineConstraint> grid_lines(const LensModel& model, const std::vector<double>& lens,
                                       double noise_px, unsigned seed) {
  std::mt19937 rng = make_rng(seed);
  std::vector<LineConstraint> lines;
  for (const double y : {-0.35, 0.2, 0.38}) {
    lines.push_back(drawn_line(model, lens, Vec2(-0.7, y), Vec2(0.7, y), 12, noise_px, rng));
  }
  for (const double x : {-0.6, 0.65}) {
    lines.push_back(drawn_line(model, lens, Vec2(x, -0.4), Vec2(x, 0.4), 12, noise_px, rng));
  }
  return lines;
}

LensBlock k1_free(const std::shared_ptr<const LensModel>& model) {
  LensBlock block = make_lens_block(model);
  const auto i_k1 = static_cast<std::size_t>(lens_param_index(*model, "k1"));
  for (std::size_t i = 0; i < block.parameters.states.size(); ++i) {
    if (i != i_k1) {
      block.parameters.fix(static_cast<int>(i));
    }
  }
  return block;
}

}  // namespace

TEST_CASE("line_constraint: line constraints recover k1 from five lines of a distorted grid",
          "[core][line_constraint]") {
  const auto model = brown();
  const auto i_k1 = static_cast<std::size_t>(lens_param_index(*model, "k1"));
  std::vector<double> truth = model->default_parameters();
  truth[i_k1] = -0.12;

  const auto lines = grid_lines(*model, truth, 0.2, 7U);
  const auto solved = calibrate_lens_from_lines(lines, kLensShotIntrinsics, k1_free(model));
  REQUIRE(solved.ok());
  const LineCalibration& out = solved.value();
  CHECK(out.informative_lines == 5);
  CHECK(out.converged);
  CHECK(out.rms_px < 0.5);
  const double k1 = out.lens.parameters.values[i_k1];
  INFO("k1 = " << k1);
  CHECK(std::abs(k1 - truth[i_k1]) < 0.05 * std::abs(truth[i_k1]));
}

TEST_CASE("line_constraint: a line through the centre is flagged uninformative",
          "[core][line_constraint]") {
  const auto model = brown();
  const auto i_k1 = static_cast<std::size_t>(lens_param_index(*model, "k1"));
  std::vector<double> truth = model->default_parameters();
  truth[i_k1] = -0.12;
  std::mt19937 rng = make_rng(3U);
  const Vec2 centre(kLensShotIntrinsics.cx, kLensShotIntrinsics.cy);

  const LineConstraint through =
      drawn_line(*model, truth, Vec2(-0.6, -0.3), Vec2(0.6, 0.3), 10, 0.0, rng);
  const LineDiagnostics central = analyse_line(through, centre);
  CHECK_FALSE(central.informative);
  CHECK_FALSE(central.note.empty());
  CHECK(central.bow_px < 1e-6);  // Distortion leaves it straight.

  const LineConstraint edge =
      drawn_line(*model, truth, Vec2(-0.6, 0.38), Vec2(0.6, 0.38), 10, 0.0, rng);
  const LineDiagnostics outer = analyse_line(edge, centre);
  CHECK(outer.informative);
  CHECK(outer.bow_px > 1.0);

  // Only central lines: nothing to solve from.
  const auto solved = calibrate_lens_from_lines({through}, kLensShotIntrinsics, k1_free(model));
  CHECK_FALSE(solved.ok());
}

TEST_CASE("line_constraint: line residuals grow with distance from the centre",
          "[core][line_constraint]") {
  const auto model = brown();
  const auto i_k1 = static_cast<std::size_t>(lens_param_index(*model, "k1"));
  std::vector<double> truth = model->default_parameters();
  truth[i_k1] = -0.12;
  std::mt19937 rng = make_rng(5U);
  const std::vector<double> ideal = model->default_parameters();
  const std::vector<double> k = {kLensShotIntrinsics.fx, kLensShotIntrinsics.fy,
                                 kLensShotIntrinsics.cx, kLensShotIntrinsics.cy};
  const std::vector<const double*> blocks = {k.data(), ideal.data()};

  // Residual norm with the (wrong) ideal lens, for a line near the centre and one near the edge.
  std::vector<double> norms;
  for (const double y : {0.08, 0.38}) {
    const LineConstraint line =
        drawn_line(*model, truth, Vec2(-0.6, y), Vec2(0.6, y), 10, 0.0, rng);
    auto cost = make_line_cost(model, line);
    REQUIRE(cost.ok());
    std::vector<double> residuals(line.points.size());
    REQUIRE(cost.value()->Evaluate(blocks.data(), residuals.data(), nullptr));
    double sum = 0.0;
    for (const double r : residuals) {
      sum += r * r;
    }
    norms.push_back(std::sqrt(sum));
  }
  CHECK(norms[1] > 2.0 * norms[0]);
}

TEST_CASE("line_constraint: line constraints reject bad input", "[core][line_constraint]") {
  const auto model = brown();
  LineConstraint two;
  two.points = {Vec2(0, 0), Vec2(10, 0)};
  CHECK_FALSE(make_line_cost(model, two).ok());
  LineConstraint three;
  three.points = {Vec2(0, 0), Vec2(10, 1), Vec2(20, 0)};
  CHECK_FALSE(make_line_cost(nullptr, three).ok());
  three.sigma_px = 0.0;
  CHECK_FALSE(make_line_cost(model, three).ok());
}
