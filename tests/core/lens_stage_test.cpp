// The lens stage of the solve: distortion is fitted from the tracks of a solved project, kept only
// when it earns its place, stored on the project as an estimate, and honoured by later solves.

#include "librecam/lens_stage.hpp"

#include <cmath>
#include <cstddef>
#include <memory>
#include <utility>

#include "lens/brown_conrady.hpp"
#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "support/lens_shot.hpp"
// Ceres-including headers come before Catch2 so Catch's CHECK is the one that stays defined.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

using namespace librecam;
using librecam::testing::lens_param_index;
using librecam::testing::make_lens_shot;

namespace {

std::shared_ptr<const LensModel> brown() {
  auto m = make_lens_model("brown_conrady");
  REQUIRE(m.ok());
  return std::shared_ptr<const LensModel>(std::move(m.value()));
}

// A project as the initial solve leaves it: perturbed poses and points, observations seen through
// the lens with `k1`, `k2`, and no lens recorded.
Project project_through_lens(double k1, double k2, std::uint64_t seed) {
  const auto model = brown();
  std::vector<double> truth = model->default_parameters();
  truth[static_cast<std::size_t>(lens_param_index(*model, "k1"))] = k1;
  truth[static_cast<std::size_t>(lens_param_index(*model, "k2"))] = k2;
  const SolveProblem sp = make_lens_shot(model, truth, 6, 40, 0.3, seed);
  REQUIRE_FALSE(sp.observations.empty());
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  const std::vector<double>& k = sp.intrinsics.values;
  p.camera.fx = k[0];
  p.camera.fy = k[1];
  p.camera.cx = k[2];
  p.camera.cy = k[3];
  for (std::size_t i = 0; i < sp.frames.size(); ++i) {
    p.poses.push_back(FramePose{sp.frames[i], sp.cameras[i]});
  }
  for (std::size_t i = 0; i < sp.track_ids.size(); ++i) {
    p.points.push_back(PointEntry{sp.track_ids[i], sp.points[i]});
    p.tracks.push_back(Track{sp.track_ids[i], {}});
  }
  for (const ProblemObservation& o : sp.observations) {
    p.tracks.at(static_cast<std::size_t>(o.point_index))
        .observations.push_back(Observation{sp.frames.at(static_cast<std::size_t>(o.camera_index)), o.uv});
  }
  return p;
}

SolverOptions solver() {
  SolverOptions o;
  o.max_iterations = 100;
  return o;
}

}  // namespace

TEST_CASE("lens_stage: a distorted plate gets a stored, estimated lens", "[core][lens_stage]") {
  const Project p = project_through_lens(-0.1, 0.0, 3);
  LensStageOptions options;
  options.solver = solver();
  const auto r = calibrate_lens(p, options);
  REQUIRE(r.ok());
  CHECK(r.value().applied);
  CHECK(r.value().chosen != "pinhole");
  REQUIRE(r.value().project.lens.has_value());
  const ProjectLens lens = r.value().project.lens.value_or(ProjectLens{});
  CHECK(lens.model == "brown_conrady");
  CHECK(lens.source == ParamSource::kEstimated);
  const auto model = brown();
  const double k1 = lens.params.at(static_cast<std::size_t>(lens_param_index(*model, "k1")));
  CHECK_THAT(k1, Catch::Matchers::WithinAbs(-0.1, 0.02));
}

TEST_CASE("lens_stage: an undistorted plate keeps no lens", "[core][lens_stage]") {
  const Project p = project_through_lens(0.0, 0.0, 4);
  LensStageOptions options;
  options.solver = solver();
  const auto r = calibrate_lens(p, options);
  REQUIRE(r.ok());
  CHECK_FALSE(r.value().applied);
  CHECK(r.value().chosen == "pinhole");
  CHECK_FALSE(r.value().project.lens.has_value());
}

TEST_CASE("lens_stage: a known lens is left alone", "[core][lens_stage]") {
  Project p = project_through_lens(-0.1, 0.0, 5);
  const auto model = brown();
  std::vector<double> params = model->default_parameters();
  p.lens = ProjectLens{"brown_conrady", 1, params, ParamSource::kKnown};
  const auto r = calibrate_lens(p, {});
  REQUIRE(r.ok());
  CHECK_FALSE(r.value().applied);
  CHECK(r.value().project.lens.value_or(ProjectLens{}).source == ParamSource::kKnown);
}

TEST_CASE("lens_stage: the stored lens round trips through the project file and builds a problem",
          "[core][lens_stage]") {
  Project p = project_through_lens(-0.1, 0.0, 6);
  p.lens = ProjectLens{"brown_conrady", 1, brown()->default_parameters(), ParamSource::kEstimated};
  p.lens->params.at(0) = -0.08;
  const auto parsed = parse_project(serialize_project(p));
  REQUIRE(parsed.ok());
  REQUIRE(parsed.value().lens.has_value());
  CHECK(parsed.value().lens.value_or(ProjectLens{}).params == p.lens->params);
  CHECK(parsed.value().lens.value_or(ProjectLens{}).source == ParamSource::kEstimated);
  const auto problem = build_problem(parsed.value());
  REQUIRE(problem.ok());
  REQUIRE(problem.value().lens.model != nullptr);
  CHECK(problem.value().lens.parameters.values.at(0) == -0.08);
}

TEST_CASE("lens_stage: a malformed lens in a project file is an error", "[core][lens_stage]") {
  Project p = project_through_lens(0.0, 0.0, 7);
  p.lens = ProjectLens{"brown_conrady", 1, {0.0}, ParamSource::kEstimated};
  const auto parsed = parse_project(serialize_project(p));
  REQUIRE(parsed.ok());  // the file is well formed ...
  CHECK_FALSE(build_problem(parsed.value()).ok());  // ... but the parameter count is wrong
  CHECK_FALSE(parse_project(R"({"schema_version":"1.3","camera":{"image_width":2,"image_height":2,"fx":1,"fy":1,"cx":1,"cy":1,"source":"known"},"lens":{"model":"brown_conrady","params":["x"]}})").ok());
  CHECK_FALSE(parse_project(R"({"schema_version":"1.3","camera":{"image_width":2,"image_height":2,"fx":1,"fy":1,"cx":1,"cy":1,"source":"known"},"lens":{"params":[]}})").ok());
}

TEST_CASE("lens_stage: tracks without a solved point are kept and do not stop the stage",
          "[core][lens_stage]") {
  Project p = project_through_lens(-0.1, 0.0, 8);
  p.tracks.push_back(Track{9999, {Observation{0, Vec2(10, 10)}, Observation{1, Vec2(12, 11)}}});
  LensStageOptions options;
  options.solver = solver();
  const auto r = calibrate_lens(p, options);
  REQUIRE(r.ok());
  CHECK(r.value().applied);
  bool kept = false;
  for (const Track& t : r.value().project.tracks) {
    kept = kept || t.id == 9999;
  }
  CHECK(kept);
}

TEST_CASE("lens_stage: a lens that wins only marginally is not stored", "[core][lens_stage]") {
  const Project p = project_through_lens(-0.1, 0.0, 9);
  LensStageOptions options;
  options.solver = solver();
  options.min_criterion_gain = 1e12;  // nothing is decisive enough
  const auto r = calibrate_lens(p, options);
  REQUIRE(r.ok());
  CHECK_FALSE(r.value().applied);
  CHECK(r.value().chosen == "pinhole");
  CHECK_FALSE(r.value().project.lens.has_value());
}
