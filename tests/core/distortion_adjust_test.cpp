// Lens distortion from the tracks with a rough start: the three states, the coarse scan then the joint pass,
// and the check of any lens against the tracks.

#include "librecam/distortion_adjust.hpp"

#include <atomic>
#include <cmath>
#include <cstddef>
#include <limits>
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

// A project as an initial pinhole solve leaves it: slightly off poses and points, observations seen through a
// lens with `k1`, `k2`, no lens recorded, the focal length the shot was made with.
Project shot_through_lens(double k1, double k2, std::uint64_t seed) {
  const auto model = brown();
  std::vector<double> truth = model->default_parameters();
  truth[static_cast<std::size_t>(lens_param_index(*model, "k1"))] = k1;
  truth[static_cast<std::size_t>(lens_param_index(*model, "k2"))] = k2;
  const SolveProblem sp = make_lens_shot(model, truth, 8, 50, 0.2, seed);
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

}  // namespace

TEST_CASE("distortion: a rough start of nothing finds the main term from the tracks", "[core][distortion]") {
  const Project p = shot_through_lens(-0.12, 0.0, 21);
  std::vector<DistortionAttempt> seen;
  DistortionAdjustOptions options;
  options.on_attempt = [&seen](const DistortionAttempt& a) { seen.push_back(a); };
  const auto r = adjust_distortion(p, options);
  REQUIRE(r.ok());
  REQUIRE(r.value().params.size() >= 2);
  CHECK_THAT(r.value().params[0], Catch::Matchers::WithinAbs(-0.12, 0.02));
  CHECK(r.value().rms_px < r.value().rms_pinhole_px);
  CHECK(r.value().rms_px < 1.0);
  // Progress was reported, coarse before fine, and the best never got worse.
  REQUIRE(seen.size() > 10);
  CHECK(seen.size() == r.value().attempts.size());
  CHECK(seen.front().level == DistortionLevel::kCoarse);
  CHECK(seen.back().level == DistortionLevel::kFine);
  for (std::size_t i = 1; i < seen.size(); ++i) {
    CHECK(seen[i].best_rms_px <= seen[i - 1].best_rms_px);
  }
  // The lens is stored on the project as an estimate, and the tracks support it.
  REQUIRE(r.value().project.lens.has_value());
  CHECK(r.value().project.lens->source == ParamSource::kEstimated);
  CHECK(r.value().check.verdict == DistortionVerdict::kSupported);
  CHECK(r.value().check.monotonic);
}

TEST_CASE("distortion: a long shot is scanned on a sample and still finds the lens", "[core][distortion]") {
  // 60 frames of 80 points is far over the sampling threshold: the scan ranks lenses on a subset, the best one is
  // refitted on the whole shot, and the result is as good as the full problem would give.
  const auto model = brown();
  std::vector<double> truth = model->default_parameters();
  truth[static_cast<std::size_t>(lens_param_index(*model, "k1"))] = -0.12;
  const SolveProblem sp = make_lens_shot(model, truth, 60, 80, 0.2, 41);
  REQUIRE(sp.observations.size() > 4000);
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
  const auto r = adjust_distortion(p);
  REQUIRE(r.ok());
  CHECK_THAT(r.value().params[0], Catch::Matchers::WithinAbs(-0.12, 0.02));
  CHECK(r.value().rms_px < 1.0);
  CHECK(r.value().project.poses.size() == p.poses.size());  // the fit covers every frame, not just the sample
  for (std::size_t i = 1; i < r.value().attempts.size(); ++i) {
    CHECK(r.value().attempts[i].best_rms_px <= r.value().attempts[i - 1].best_rms_px);
  }
}

TEST_CASE("distortion: a shot with no distortion keeps the lens near zero and the check says so",
          "[core][distortion]") {
  const Project p = shot_through_lens(0.0, 0.0, 22);
  const auto r = adjust_distortion(p);
  REQUIRE(r.ok());
  CHECK_THAT(r.value().params[0], Catch::Matchers::WithinAbs(0.0, 0.02));
  CHECK(r.value().check.verdict != DistortionVerdict::kContradicted);
}

TEST_CASE("distortion: a fine-adjust start is refined near the value given", "[core][distortion]") {
  const Project p = shot_through_lens(0.08, 0.0, 23);
  DistortionAdjustOptions options;
  options.start = {0.05, 0.0, 0.0, 0.0};
  options.states = {ParamPreset::kFineAdjust, ParamPreset::kFixed, ParamPreset::kFixed, ParamPreset::kFixed};
  const auto r = adjust_distortion(p, options);
  REQUIRE(r.ok());
  CHECK_THAT(r.value().params[0], Catch::Matchers::WithinAbs(0.08, 0.02));
  CHECK(r.value().params[1] == 0.0);  // fixed terms stay as given
  for (const DistortionAttempt& a : r.value().attempts) {
    CHECK(a.level == DistortionLevel::kFine);  // nothing was Unknown: no coarse scan
  }
}

TEST_CASE("distortion: a given focal length is held through the adjustment", "[core][distortion]") {
  Project p = shot_through_lens(-0.1, 0.0, 24);
  p.camera.fx *= 1.03;
  p.camera.fy = p.camera.fx;
  p.camera.source = ParamSource::kKnown;
  const double typed = p.camera.fx;
  const auto r = adjust_distortion(p);
  REQUIRE(r.ok());
  CHECK(r.value().project.camera.fx == typed);
  CHECK(r.value().project.camera.fy == typed);
  CHECK(r.value().project.camera.source == ParamSource::kKnown);
}

TEST_CASE("distortion: a given (measured) lens is not overwritten", "[core][distortion]") {
  Project p = shot_through_lens(-0.1, 0.0, 25);
  p.lens = ProjectLens{"brown_conrady", brown()->version(), brown()->default_parameters(), ParamSource::kKnown};
  CHECK_FALSE(adjust_distortion(p).ok());
}

TEST_CASE("distortion: cancelling keeps the best attempt so far", "[core][distortion]") {
  const Project p = shot_through_lens(-0.12, 0.0, 26);
  std::atomic<bool> stop{false};
  int count = 0;
  DistortionAdjustOptions options;
  options.solver.cancel = &stop;
  options.on_attempt = [&](const DistortionAttempt&) {
    if (++count == 5) {
      stop = true;
    }
  };
  const auto r = adjust_distortion(p, options);
  REQUIRE(r.ok());
  CHECK(r.value().cancelled);
  CHECK(r.value().attempts.size() >= 5);
  CHECK(r.value().project.lens.has_value());
}

TEST_CASE("distortion: the check finds a lens that does not belong to the shot", "[core][distortion]") {
  Project p = shot_through_lens(-0.1, 0.0, 27);
  std::vector<double> wrong = brown()->default_parameters();
  wrong[static_cast<std::size_t>(lens_param_index(*brown(), "k1"))] = 0.2;  // the opposite bend
  p.lens = ProjectLens{"brown_conrady", brown()->version(), wrong, ParamSource::kEstimated};
  const auto c = check_distortion(p);
  REQUIRE(c.ok());
  CHECK(c.value().rms_with_px > c.value().rms_without_px);
  CHECK(c.value().verdict == DistortionVerdict::kContradicted);
}

TEST_CASE("distortion: the check shows where the lens helps, ring by ring", "[core][distortion]") {
  Project p = shot_through_lens(-0.12, 0.0, 28);
  std::vector<double> right = brown()->default_parameters();
  right[static_cast<std::size_t>(lens_param_index(*brown(), "k1"))] = -0.12;
  p.lens = ProjectLens{"brown_conrady", brown()->version(), right, ParamSource::kEstimated};
  const auto c = check_distortion(p);
  REQUIRE(c.ok());
  CHECK(c.value().verdict == DistortionVerdict::kSupported);
  REQUIRE(c.value().bins.size() >= 3);
  // Distortion grows with distance from the centre, so the outermost ring gains the most.
  const DistortionBin& outer = c.value().bins.back();
  const DistortionBin& inner = c.value().bins.front();
  if (outer.count > 0 && inner.count > 0) {
    CHECK((outer.rms_without_px - outer.rms_with_px) > (inner.rms_without_px - inner.rms_with_px));
  }
  CHECK(c.value().observations > 0);
}

TEST_CASE("distortion: a lens that folds back before the corners is flagged", "[core][distortion]") {
  Project p = shot_through_lens(-0.05, 0.0, 29);
  std::vector<double> folded = brown()->default_parameters();
  folded[static_cast<std::size_t>(lens_param_index(*brown(), "k1"))] = 0.9;
  folded[static_cast<std::size_t>(lens_param_index(*brown(), "k2"))] = -1.4;  // opposite signs, large
  p.lens = ProjectLens{"brown_conrady", brown()->version(), folded, ParamSource::kEstimated};
  const auto c = check_distortion(p);
  if (c.ok()) {
    CHECK_FALSE(c.value().monotonic);
  }
}
