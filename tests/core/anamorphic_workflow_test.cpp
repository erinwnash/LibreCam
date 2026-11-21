// Anamorphic plates in the solve: the pixel aspect (the squeeze) is part of the camera, survives project files, steers
// the square-pixel constraint, and the distortion adjustment works with it and with the anamorphic lens model.

#include <cmath>
#include <cstddef>
#include <memory>
#include <utility>

#include "lens/anamorphic.hpp"
#include "librecam/distortion_adjust.hpp"
#include "librecam/focal_init.hpp"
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

std::shared_ptr<const LensModel> model_named(const char* id) {
  auto m = make_lens_model(id);
  REQUIRE(m.ok());
  return std::shared_ptr<const LensModel>(std::move(m.value()));
}

// A project as an initial pinhole solve leaves it, for a camera whose pixels were squeezed horizontally by
// `squeeze` (fx = f / squeeze, fy = f): the observations of the unsqueezed shot, with x pulled in about the centre.
// `declare` says whether the project knows the squeeze.
Project squeezed_shot(const std::shared_ptr<const LensModel>& model, const std::vector<double>& truth, double squeeze,
                      bool declare, std::uint64_t seed) {
  const SolveProblem sp = make_lens_shot(model, truth, 8, 50, 0.2, seed);
  REQUIRE_FALSE(sp.observations.empty());
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  const std::vector<double>& k = sp.intrinsics.values;
  // A project that knows the squeeze starts with the squeezed camera; one that does not starts square, as an ingest
  // that found nothing in the file would.
  p.camera.fx = declare ? k[0] / squeeze : k[1];
  p.camera.fy = k[1];
  p.camera.cx = k[2];
  p.camera.cy = k[3];
  if (declare) {
    set_camera_pixel_aspect(p.camera, squeeze);
  }
  for (std::size_t i = 0; i < sp.frames.size(); ++i) {
    p.poses.push_back(FramePose{sp.frames[i], sp.cameras[i]});
  }
  for (std::size_t i = 0; i < sp.track_ids.size(); ++i) {
    p.points.push_back(PointEntry{sp.track_ids[i], sp.points[i]});
    p.tracks.push_back(Track{sp.track_ids[i], {}});
  }
  for (const ProblemObservation& o : sp.observations) {
    Vec2 uv = o.uv;
    uv.x() = k[2] + ((uv.x() - k[2]) / squeeze);
    p.tracks.at(static_cast<std::size_t>(o.point_index))
        .observations.push_back(Observation{sp.frames.at(static_cast<std::size_t>(o.camera_index)), uv});
  }
  return p;
}

}  // namespace

TEST_CASE("anamorphic: the pixel aspect is kept in the camera and round trips through the project file",
          "[core][anamorphic]") {
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = 500.0;
  p.camera.fy = 1000.0;
  p.camera.cx = 960.0;
  p.camera.cy = 540.0;
  CHECK(camera_pixel_aspect(p.camera) == 1.0);  // nothing declared: square pixels
  set_camera_pixel_aspect(p.camera, 2.0);
  CHECK(camera_pixel_aspect(p.camera) == 2.0);
  const auto back = parse_project(serialize_project(p));
  REQUIRE(back.ok());
  CHECK(camera_pixel_aspect(back.value().camera) == 2.0);
  set_camera_pixel_aspect(p.camera, 1.0);  // back to square: the entry goes away
  CHECK(camera_pixel_aspect(p.camera) == 1.0);
  CHECK_FALSE(p.camera.extra.contains("pixel_aspect"));
  set_camera_pixel_aspect(p.camera, 17.0);  // not a sensible value: ignored
  CHECK(camera_pixel_aspect(p.camera) == 1.0);
}

TEST_CASE("anamorphic: the solve's problem carries the squeeze as the pixel aspect", "[core][anamorphic]") {
  const auto model = model_named("brown_conrady");
  const Project p = squeezed_shot(model, model->default_parameters(), 2.0, true, 31);
  const auto sp = build_problem(p);
  REQUIRE(sp.ok());
  CHECK(sp.value().pixel_aspect == 2.0);
  const Project plain = squeezed_shot(model, model->default_parameters(), 1.0, true, 32);
  CHECK(build_problem(plain).value().pixel_aspect == 1.0);
}

TEST_CASE("anamorphic: a 2x squeezed plate is fitted when the squeeze is known, and is not when it is ignored",
          "[core][anamorphic][distortion]") {
  const auto model = model_named("brown_conrady");
  std::vector<double> truth = model->default_parameters();
  truth[static_cast<std::size_t>(lens_param_index(*model, "k1"))] = -0.1;

  const Project aware = squeezed_shot(model, truth, 2.0, true, 33);
  const auto fitted = adjust_distortion(aware);
  REQUIRE(fitted.ok());
  CHECK_THAT(fitted.value().params[0], Catch::Matchers::WithinAbs(-0.1, 0.03));
  CHECK(fitted.value().rms_px < 1.0);
  // The camera keeps the squeeze: fy / fx is 2, not pulled to 1.
  const CameraDef& cam = fitted.value().project.camera;
  CHECK_THAT(cam.fy / cam.fx, Catch::Matchers::WithinRel(2.0, 0.02));
  CHECK(camera_pixel_aspect(cam) == 2.0);

  // The same plate with the squeeze left undeclared: the square-pixel constraint forces fx = fy, so the camera comes
  // out wrong (the residual alone hides it, because a square camera can absorb much of a squeeze by bending the
  // structure).
  const Project unaware = squeezed_shot(model, truth, 2.0, false, 33);
  const auto ignored = adjust_distortion(unaware);
  if (ignored.ok()) {
    const CameraDef& wrong = ignored.value().project.camera;
    CHECK_THAT(wrong.fy / wrong.fx, Catch::Matchers::WithinRel(1.0, 0.15));  // pulled square: not the 2.0 it is
    CHECK(ignored.value().rms_px > 2.0 * fitted.value().rms_px);
  }
}

TEST_CASE("anamorphic: the focal length of a squeezed plate is estimated on the desqueezed picture",
          "[core][anamorphic]") {
  const auto model = model_named("brown_conrady");
  const Project p = squeezed_shot(model, model->default_parameters(), 2.0, true, 34);
  const auto estimate = estimate_focal_from_project(p);
  REQUIRE(estimate.ok());
  if (!estimate.value().low_confidence) {
    // The vertical focal length (fy), which is the spherical-equivalent one.
    CHECK_THAT(estimate.value().focal_px, Catch::Matchers::WithinRel(p.camera.fy, 0.08));
  }
}

TEST_CASE("anamorphic: the anamorphic lens model's per-axis radial terms are found from the tracks",
          "[core][anamorphic][distortion]") {
  const auto model = model_named("anamorphic");
  std::vector<double> truth = model->default_parameters();
  truth[static_cast<std::size_t>(lens_param_index(*model, "kx1"))] = -0.10;
  truth[static_cast<std::size_t>(lens_param_index(*model, "ky1"))] = -0.03;
  const SolveProblem sp = make_lens_shot(model, truth, 8, 50, 0.2, 35);
  REQUIRE_FALSE(sp.observations.empty());
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = sp.intrinsics.values[0];
  p.camera.fy = sp.intrinsics.values[1];
  p.camera.cx = sp.intrinsics.values[2];
  p.camera.cy = sp.intrinsics.values[3];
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

  DistortionAdjustOptions options;
  options.model = "anamorphic";  // default states: kx1 and ky1 are the unknowns
  const auto fitted = adjust_distortion(p, options);
  REQUIRE(fitted.ok());
  const auto at = [&](const char* name) { return fitted.value().params[static_cast<std::size_t>(lens_param_index(*model, name))]; };
  CHECK_THAT(at("kx1"), Catch::Matchers::WithinAbs(-0.10, 0.03));
  CHECK_THAT(at("ky1"), Catch::Matchers::WithinAbs(-0.03, 0.03));
  CHECK(at("squeeze") == 1.0);  // the squeeze lives in the camera's pixel aspect: the lens does not count it twice
  CHECK(fitted.value().rms_px < 1.0);
}
