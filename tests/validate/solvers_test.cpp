#include "solvers.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

using Catch::Matchers::ContainsSubstring;
using namespace librecam;
using namespace librecam::validate;

namespace {

Truth make_truth() {
  Truth t;
  t.intrinsics = Intrinsics{1000.0, 1000.0, 960.0, 540.0};
  for (int i = 0; i < 8; ++i) {
    t.points[i] = Vec3(0.4 * i - 1.5, 0.2 * (i % 3) - 0.3, 5.0 + 0.5 * i);
  }
  for (int f = 0; f < 8; ++f) {
    Sophus::SE3d::Tangent xi;
    xi << -0.2 * f, 0.03 * f, 0.1 * f, 0.01 * f, 0.02 * f, -0.005 * f;
    t.poses[f] = Sophus::SE3d::exp(xi);
  }
  return t;
}

Project make_input(const Truth& t) {
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  for (const auto& [id, x] : t.points) {
    Track tr;
    tr.id = id;
    for (const auto& [f, pose] : t.poses) {
      const auto uv = project(Pose{pose}, t.intrinsics, x);
      REQUIRE(uv.has_value());
      tr.observations.push_back(Observation{f, uv.value_or(Vec2::Zero())});
    }
    p.tracks.push_back(tr);
  }
  return p;
}

Metrics score(const SolverOptions& o) {
  const Truth t = make_truth();
  const auto est = run_solver(o, make_input(t), t);
  REQUIRE(est.ok());
  const auto m = evaluate(est.value(), t);
  REQUIRE(m.ok());
  return m.value();
}

}  // namespace

TEST_CASE("identity-truth scores about zero", "[validate][solvers]") {
  const Metrics m = score({"identity-truth", 1, 0.01});
  CHECK(m.reprojection_rms_px < 1e-9);
  CHECK(m.abs_translation_rmse < 1e-9);
  CHECK(m.point_rmse < 1e-9);
}

TEST_CASE("perturbed-truth is deterministic for a seed", "[validate][solvers]") {
  const Metrics a = score({"perturbed-truth", 7, 0.01});
  const Metrics b = score({"perturbed-truth", 7, 0.01});
  CHECK(a.reprojection_rms_px == b.reprojection_rms_px);
  CHECK(a.point_rmse == b.point_rmse);
  const Metrics c = score({"perturbed-truth", 8, 0.01});
  CHECK(c.point_rmse != a.point_rmse);
}

TEST_CASE("perturbed-truth error grows with the noise level", "[validate][solvers]") {
  const Metrics small = score({"perturbed-truth", 3, 0.005});
  const Metrics large = score({"perturbed-truth", 3, 0.05});
  CHECK(small.reprojection_rms_px > 0.0);
  CHECK(small.point_rmse > 0.0);
  CHECK(large.reprojection_rms_px > 5.0 * small.reprojection_rms_px);
  CHECK(large.point_rmse > 5.0 * small.point_rmse);
}

TEST_CASE("unknown solver names list the available ones", "[validate][solvers]") {
  const Truth t = make_truth();
  const auto est = run_solver({"nope", 1, 0.01}, make_input(t), t);
  REQUIRE_FALSE(est.ok());
  CHECK_THAT(est.error().message, ContainsSubstring("identity-truth"));
}
