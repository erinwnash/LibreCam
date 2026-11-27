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

// The two-term Brown-Conrady lens (version 1) these profile cases were written for: a profile with a third radial
// term at zero and no covariance is a different case (that term may move a little with the shot).
std::shared_ptr<const LensModel> brown() {
  auto m = make_lens_model("brown_conrady", 1);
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

TEST_CASE("lens_stage: a known focal length is held while the lens is fitted", "[core][lens_stage]") {
  Project p = project_through_lens(-0.1, 0.0, 3);
  p.camera.fx *= 1.04;  // a typed focal length that is a little off: the user's value, not the tracks'
  p.camera.fy = p.camera.fx;
  p.camera.source = ParamSource::kKnown;
  const double typed = p.camera.fx;
  LensStageOptions options;
  options.solver = solver();
  const auto r = calibrate_lens(p, options);
  REQUIRE(r.ok());
  CHECK(r.value().project.camera.fx == typed);
  CHECK(r.value().project.camera.fy == typed);
  CHECK(r.value().project.camera.source == ParamSource::kKnown);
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
  p.lens = ProjectLens{"brown_conrady", brown()->version(), brown()->default_parameters(), ParamSource::kEstimated};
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

namespace {

// A project seen through a lens with the given brown_conrady parameters by name.
Project project_through(const std::vector<std::pair<std::string, double>>& named, std::uint64_t seed) {
  const auto model = brown();
  std::vector<double> truth = model->default_parameters();
  for (const auto& [name, value] : named) {
    truth[static_cast<std::size_t>(lens_param_index(*model, name))] = value;
  }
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

ProjectLens profile_with(const std::vector<std::pair<std::string, double>>& named) {
  const auto model = brown();
  std::vector<double> v = model->default_parameters();
  for (const auto& [name, value] : named) {
    v[static_cast<std::size_t>(lens_param_index(*model, name))] = value;
  }
  return ProjectLens{"brown_conrady", model->version(), v, ParamSource::kKnown};
}

double param(const ProjectLens& lens, const char* name) {
  return lens.params.at(static_cast<std::size_t>(lens_param_index(*brown(), name)));
}

}  // namespace

TEST_CASE("lens_stage: a profile that matches the shot is kept, close to as given",
          "[core][lens_stage][profile]") {
  const std::vector<std::pair<std::string, double>> truth = {{"k1", -0.1}, {"k2", 0.02}, {"p1", 0.002}, {"p2", -0.001}};
  const Project p = project_through(truth, 5);
  ProfileRefineOptions options;
  options.solver = solver();
  const auto r = refine_lens_from_profile(p, profile_with(truth), options);
  REQUIRE(r.ok());
  const ProjectLens lens = r.value().project.lens.value_or(ProjectLens{});
  CHECK_THAT(param(lens, "k1"), Catch::Matchers::WithinAbs(-0.1, 0.005));
  CHECK_THAT(param(lens, "p1"), Catch::Matchers::WithinAbs(0.002, 0.001));
  CHECK(lens.source != ParamSource::kKnown);  // the shot was allowed to disagree: not "as given"
  CHECK(r.value().rms_px < 1.0);
  CHECK(r.value().deviation_sigma < 1.0);  // and it is not flagged as stale
}

TEST_CASE("lens_stage: a profile whose lens was re-mounted rotated is corrected by the shot",
          "[core][lens_stage][profile]") {
  // Shot day: the decentring (p1, p2) points one way; the lens was then re-mounted and it points
  // another. The radial terms do not care about roll, the tangential ones do.
  const std::vector<std::pair<std::string, double>> shot = {{"k1", -0.1}, {"k2", 0.02}, {"p1", 0.002}, {"p2", 0.001}};
  const std::vector<std::pair<std::string, double>> stale = {{"k1", -0.1}, {"k2", 0.02}, {"p1", -0.001}, {"p2", 0.002}};
  const Project p = project_through(shot, 6);
  ProfileRefineOptions options;
  options.solver = solver();
  const auto r = refine_lens_from_profile(p, profile_with(stale), options);
  REQUIRE(r.ok());
  const ProjectLens lens = r.value().project.lens.value_or(ProjectLens{});
  CHECK_THAT(param(lens, "p1"), Catch::Matchers::WithinAbs(0.002, 0.0007));
  CHECK_THAT(param(lens, "p2"), Catch::Matchers::WithinAbs(0.001, 0.0007));
  // Holding the stale profile fixed fits worse than letting the shot move it.
  CHECK(r.value().rms_px < r.value().rms_px_as_given);
  CHECK(r.value().deviation_sigma > 1.0);  // and the stage says the profile did not match
}

TEST_CASE("lens_stage: a parameter the calibration could not pin is not called stale for moving",
          "[core][lens_stage][profile]") {
  // The grid shoot never reached the corners, so k2 came out at 0.12 with a standard deviation of
  // 0.1; this shot has 0.02. That is inside what the calibration itself knew.
  const std::vector<std::pair<std::string, double>> shot = {{"k1", -0.1}, {"k2", 0.02}};
  const Project p = project_through(shot, 8);
  const ProjectLens profile = profile_with({{"k1", -0.1}, {"k2", 0.12}});
  ProfileRefineOptions plain;
  plain.solver = solver();
  const auto blind = refine_lens_from_profile(p, profile, plain);
  REQUIRE(blind.ok());
  ProfileRefineOptions informed = plain;
  informed.profile_sigma = {0.01, 0.1, 0.005, 0.005};
  const auto aware = refine_lens_from_profile(p, profile, informed);
  REQUIRE(aware.ok());
  const auto k2 = static_cast<std::size_t>(lens_param_index(*brown(), "k2"));
  REQUIRE(blind.value().deviations.size() > k2);
  REQUIRE(aware.value().deviations.size() > k2);
  // The same kind of move counts for far less once the calibration's own uncertainty is known.
  CHECK(aware.value().deviations[k2] <= 0.2 * blind.value().deviations[k2] + 1e-9);
  CHECK(aware.value().deviation_sigma < 1.0);
}

TEST_CASE("lens_stage: a profile with the wrong parameter count is an error",
          "[core][lens_stage][profile]") {
  const Project p = project_through({{"k1", -0.1}}, 7);
  ProjectLens bad = profile_with({{"k1", -0.1}});
  bad.params.pop_back();
  CHECK_FALSE(refine_lens_from_profile(p, bad).ok());
}
