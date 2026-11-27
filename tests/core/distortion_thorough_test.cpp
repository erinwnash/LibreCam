// The anamorphic lens version 2 (terms that vary around the image), Brown-Conrady version 2 (a third radial term),
// and the thorough adjustment from the tracks: at least as close as the standard one, and always a usable lens.

#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "lens/anamorphic.hpp"
#include "librecam/distortion_adjust.hpp"
#include "librecam/lens_model.hpp"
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

std::shared_ptr<const LensModel> latest(const char* id) {
  auto m = make_lens_model(id);
  REQUIRE(m.ok());
  return std::shared_ptr<const LensModel>(std::move(m.value()));
}

void set(const LensModel& model, std::vector<double>& p, const char* name, double value) {
  const int i = lens_param_index(model, name);
  REQUIRE(i >= 0);
  p[static_cast<std::size_t>(i)] = value;
}

// A project as an initial pinhole solve leaves it: slightly off poses and points, observations seen through
// `model` with `truth`, no lens recorded.
Project shot_through(const std::shared_ptr<const LensModel>& model, const std::vector<double>& truth, std::uint64_t seed) {
  const SolveProblem sp = make_lens_shot(model, truth, 10, 80, 0.2, seed);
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

// Largest distance, in normalised units, between two lenses over the central part of the frame.
double map_distance(const LensModel& a, const std::vector<double>& pa, const LensModel& b, const std::vector<double>& pb) {
  double worst = 0.0;
  for (int i = -4; i <= 4; ++i) {
    for (int j = -4; j <= 4; ++j) {
      const Vec2 u(0.12 * i, 0.07 * j);
      Vec2 da = Vec2::Zero();
      Vec2 db = Vec2::Zero();
      REQUIRE(a.distort(pa.data(), u, da));
      REQUIRE(b.distort(pb.data(), u, db));
      worst = std::max(worst, (da - db).norm());
    }
  }
  return worst;
}

}  // namespace

TEST_CASE("lens_anamorphic v2: the registry's latest, 23 terms, version 1 kept for old projects", "[core][lens_anamorphic]") {
  const auto v2 = latest("anamorphic");
  CHECK(v2->version() == 2);
  CHECK(v2->parameter_count() == kAnamorphicV2ParameterCount);
  for (const char* name : {"kx3", "ky3", "ex1", "ex2", "ex3", "ey1", "ey2", "ey3"}) {
    CHECK(lens_param_index(*v2, name) >= 0);
    CHECK(is_lens_distortion_term("anamorphic", name));
  }
  CHECK_FALSE(is_lens_distortion_term("anamorphic", "squeeze"));
  auto v1 = make_lens_model("anamorphic", 1);
  REQUIRE(v1.ok());
  CHECK(v1.value()->parameter_count() == kAnamorphicParameterCount);
}

TEST_CASE("lens_anamorphic v2: passes conformance with every new term set", "[core][lens_anamorphic]") {
  const auto model = latest("anamorphic");
  std::vector<double> p = model->default_parameters();
  set(*model, p, "squeeze", 2.0);
  set(*model, p, "kx1", -0.1);
  set(*model, p, "ky1", -0.05);
  set(*model, p, "kx2", 0.02);
  set(*model, p, "kx3", 0.002);
  set(*model, p, "ex1", 0.03);
  set(*model, p, "ex2", 0.01);
  set(*model, p, "ex3", 0.005);
  set(*model, p, "ey1", -0.02);
  set(*model, p, "ey3", -0.005);
  const LensConformanceReport report = run_lens_conformance(*model, std::span<const double>(p));
  INFO((report.failures.empty() ? std::string() : report.failures.front()));
  CHECK(report.passed);
  CHECK(report.max_round_trip_error < 1e-9);
}

TEST_CASE("lens_anamorphic v2: with the new terms at zero it is version 1 exactly", "[core][lens_anamorphic]") {
  auto v1 = make_lens_model("anamorphic", 1);
  REQUIRE(v1.ok());
  const auto v2 = latest("anamorphic");
  std::vector<double> p1 = v1.value()->default_parameters();
  set(*v1.value(), p1, "squeeze", 1.5);
  set(*v1.value(), p1, "kx1", -0.08);
  set(*v1.value(), p1, "ky2", 0.01);
  set(*v1.value(), p1, "cyl_x", 0.01);
  std::vector<double> p2 = v2->default_parameters();
  std::copy(p1.begin(), p1.end(), p2.begin());
  CHECK(map_distance(*v1.value(), p1, *v2, p2) < 1e-15);
}

TEST_CASE("lens_anamorphic v2: a shape term bends the diagonal differently from the axis", "[core][lens_anamorphic]") {
  const auto model = latest("anamorphic");
  std::vector<double> p = model->default_parameters();
  set(*model, p, "ex1", 0.05);  // x gain grows with qx^2 only
  Vec2 on_axis = Vec2::Zero();
  Vec2 diagonal = Vec2::Zero();
  const double r = 0.5;
  REQUIRE(model->distort(p.data(), Vec2(r, 0.0), on_axis));
  REQUIRE(model->distort(p.data(), Vec2(r / std::sqrt(2.0), r / std::sqrt(2.0)), diagonal));
  // A purely radial lens scales both points by the same factor; this one does not.
  const double gain_axis = on_axis.x() / r;
  const double gain_diagonal = diagonal.x() / (r / std::sqrt(2.0));
  CHECK_THAT(gain_axis, Catch::Matchers::WithinAbs(1.0 + (0.05 * r * r), 1e-12));
  CHECK_THAT(gain_diagonal, Catch::Matchers::WithinAbs(1.0 + (0.05 * r * r / 2.0), 1e-12));
  CHECK_THAT(diagonal.y(), Catch::Matchers::WithinAbs(r / std::sqrt(2.0), 1e-12));  // y is untouched
}

TEST_CASE("lens_brown v2: three radial terms, version 1 kept", "[core][lens_brown]") {
  const auto v2 = latest("brown_conrady");
  CHECK(v2->version() == 2);
  CHECK(v2->parameter_count() == 5);
  CHECK(lens_param_index(*v2, "k3") >= 0);
  auto v1 = make_lens_model("brown_conrady", 1);
  REQUIRE(v1.ok());
  CHECK(v1.value()->parameter_count() == 4);
}

TEST_CASE("distortion thorough: frees k2 and lands at least as close as the standard adjustment", "[core][distortion]") {
  const auto model = latest("brown_conrady");
  std::vector<double> truth = model->default_parameters();
  set(*model, truth, "k1", -0.12);
  set(*model, truth, "k2", 0.05);
  const Project p = shot_through(model, truth, 31);
  const auto fast = adjust_distortion(p);
  const auto thorough = adjust_distortion_thorough(p);
  REQUIRE(fast.ok());
  REQUIRE(thorough.ok());
  CHECK(thorough.value().rms_px <= fast.value().rms_px * 1.001);
  CHECK(thorough.value().rms_px < thorough.value().rms_pinhole_px);
  const std::vector<double>& got = thorough.value().params;
  CHECK_THAT(got[static_cast<std::size_t>(lens_param_index(*model, "k1"))], Catch::Matchers::WithinAbs(-0.12, 0.02));
  CHECK_THAT(got[static_cast<std::size_t>(lens_param_index(*model, "k2"))], Catch::Matchers::WithinAbs(0.05, 0.03));
  CHECK(map_distance(*model, got, *model, truth) <= map_distance(*model, fast.value().params, *model, truth) + 1e-4);
  CHECK(thorough.value().check.monotonic);
  REQUIRE_FALSE(thorough.value().notes.empty());
  CHECK(thorough.value().notes.front().rfind("Thorough adjustment", 0) == 0);
  CHECK(thorough.value().project.lens.has_value());
  CHECK(thorough.value().project.lens->version == 2);
}

TEST_CASE("distortion thorough: recovers an anamorphic lens whose bending changes around the image", "[core][distortion]") {
  const auto model = latest("anamorphic");
  std::vector<double> truth = model->default_parameters();
  set(*model, truth, "kx1", -0.10);
  set(*model, truth, "ky1", -0.05);
  set(*model, truth, "ex1", 0.04);
  const Project p = shot_through(model, truth, 41);
  DistortionAdjustOptions options;
  options.model = "anamorphic";
  const auto fast = adjust_distortion(p, options);
  const auto thorough = adjust_distortion_thorough(p, options);
  REQUIRE(fast.ok());
  REQUIRE(thorough.ok());
  // The standard adjustment only searches kx1 and ky1; the thorough one also frees the shape terms.
  CHECK(thorough.value().rms_px < fast.value().rms_px);
  CHECK(map_distance(*model, thorough.value().params, *model, truth) <
        map_distance(*model, fast.value().params, *model, truth));
}

TEST_CASE("distortion thorough: a term fixed at a given value stays there", "[core][distortion]") {
  const auto model = latest("brown_conrady");
  std::vector<double> truth = model->default_parameters();
  set(*model, truth, "k1", -0.1);
  set(*model, truth, "k2", 0.03);
  const Project p = shot_through(model, truth, 51);
  DistortionAdjustOptions options;
  options.start = model->default_parameters();
  options.start[static_cast<std::size_t>(lens_param_index(*model, "k2"))] = 0.03;
  options.states.assign(static_cast<std::size_t>(model->parameter_count()), ParamPreset::kFixed);
  options.states[static_cast<std::size_t>(lens_param_index(*model, "k1"))] = ParamPreset::kUnknown;
  const auto r = adjust_distortion_thorough(p, options);
  REQUIRE(r.ok());
  CHECK(r.value().params[static_cast<std::size_t>(lens_param_index(*model, "k2"))] == 0.03);
}

TEST_CASE("distortion thorough: which models it frees stage by stage", "[core][distortion]") {
  CHECK(thorough_adjust_supported("brown_conrady"));
  CHECK(thorough_adjust_supported("anamorphic"));
  CHECK_FALSE(thorough_adjust_supported("smooth_warp"));
  CHECK_FALSE(thorough_adjust_supported("tilt_shift"));
}

TEST_CASE("refine safeguards: only the distortion terms in use move; unused and non-distortion terms stay", "[core][distortion]") {
  const auto model = latest("anamorphic");
  std::vector<double> truth = model->default_parameters();
  set(*model, truth, "kx1", -0.10);
  set(*model, truth, "ky1", -0.05);
  Project p = shot_through(model, truth, 61);
  std::vector<double> fitted = model->default_parameters();
  set(*model, fitted, "kx1", -0.08);  // a lens from an earlier adjustment, a little off
  set(*model, fitted, "ky1", -0.04);
  p.lens = ProjectLens{"anamorphic", model->version(), fitted, ParamSource::kEstimated};
  auto problem = build_problem(p);
  REQUIRE(problem.ok());
  const auto out = solve_with_lens_safeguards(problem.value(), SolverOptions{}, p.camera.image_width, p.camera.image_height);
  REQUIRE(out.ok());
  const std::vector<double>& got = out.value().problem.lens.parameters.values;
  // The terms in use moved towards the truth...
  CHECK(std::abs(got[static_cast<std::size_t>(lens_param_index(*model, "kx1"))] + 0.10) <
        std::abs(fitted[static_cast<std::size_t>(lens_param_index(*model, "kx1"))] + 0.10));
  // ...and nothing else did: the squeeze and centre belong to the camera, unused terms stay unused.
  for (const char* name : {"squeeze", "focus_distance", "focal_length", "cx", "cy", "axis_x", "kx2", "ex1", "ey3", "kx3"}) {
    CAPTURE(name);
    const auto i = static_cast<std::size_t>(lens_param_index(*model, name));
    CHECK(got[i] == fitted[i]);
  }
}

TEST_CASE("refine safeguards: a lens with no model is a plain solve", "[core][distortion]") {
  const auto model = latest("brown_conrady");
  std::vector<double> truth = model->default_parameters();
  set(*model, truth, "k1", -0.05);
  const Project p = shot_through(model, truth, 62);
  auto problem = build_problem(p);
  REQUIRE(problem.ok());
  CHECK(solve_with_lens_safeguards(problem.value(), SolverOptions{}, p.camera.image_width, p.camera.image_height).ok());
}

TEST_CASE("distortion thorough: the coplanar groups the user marked take part", "[core][distortion]") {
  const auto model = latest("brown_conrady");
  std::vector<double> truth = model->default_parameters();
  set(*model, truth, "k1", -0.1);
  const Project p = shot_through(model, truth, 63);
  DistortionAdjustOptions options;
  CoplanarConstraint group;
  for (int id = 0; id < 6; ++id) {
    group.tracks.push_back(p.tracks.at(static_cast<std::size_t>(id)).id);
  }
  options.coplanar.push_back(group);
  const auto fast = adjust_distortion(p, options);
  const auto thorough = adjust_distortion_thorough(p, options);
  REQUIRE(fast.ok());
  REQUIRE(thorough.ok());
  CHECK(thorough.value().rms_px < thorough.value().rms_pinhole_px);
}
