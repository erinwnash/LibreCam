#include "librecam/identifiability.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <numbers>
#include <vector>

#include "librecam/problem.hpp"
#include "support/scene.hpp"

using Catch::Approx;
using namespace librecam;
using librecam::testing::make_scene;
using librecam::testing::Scene;
using librecam::testing::TestRng;

namespace {

Scene make_pure_pan_scene(int frames, int points, double noise_px = 0.5, std::uint64_t seed = 42) {
  TestRng rng(seed);
  TestRng noise_rng(seed + 1000);
  Scene s;
  s.truth.intrinsics = Intrinsics{.fx = 1200.0, .fy = 1200.0, .cx = 960.0, .cy = 540.0};

  // Generate 3D points in front of the camera (Z between 5 and 10 meters).
  for (int i = 0; i < points; ++i) {
    s.truth.points[i] =
        Vec3(rng.uniform(-2.5, 2.5), rng.uniform(-1.5, 1.5), rng.uniform(5.0, 10.0));
  }

  // Pure rotational pan around Y-axis (yaw from -15 deg to +15 deg), camera center fixed at origin.
  for (int f = 0; f < frames; ++f) {
    const double u = static_cast<double>(f) / std::max(frames - 1, 1);
    const double yaw_rad = (-15.0 + 30.0 * u) * (std::numbers::pi / 180.0);
    const Sophus::SO3d rot = Sophus::SO3d::exp(Vec3(0.0, yaw_rad, 0.0));
    // Translation is identically zero: camera center is (0, 0, 0).
    s.truth.poses[f] = Sophus::SE3d(rot, Vec3::Zero());
  }

  Project& p = s.project;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = s.truth.intrinsics.fx;
  p.camera.fy = s.truth.intrinsics.fy;
  p.camera.cx = s.truth.intrinsics.cx;
  p.camera.cy = s.truth.intrinsics.cy;
  p.camera.source = ParamSource::kEstimated;

  for (const auto& [frame, pose] : s.truth.poses) {
    p.poses.push_back(FramePose{.frame = frame, .camera_from_world = pose});
  }

  for (const auto& [id, x] : s.truth.points) {
    Track t;
    t.id = id;
    for (const auto& [frame, pose] : s.truth.poses) {
      const auto uv = project(Pose{pose}, s.truth.intrinsics, x);
      if (!uv || uv->x() < 0 || uv->x() >= 1920 || uv->y() < 0 || uv->y() >= 1080) {
        continue;
      }
      t.observations.push_back(Observation{
          .frame = frame, .uv = *uv + noise_px * Vec2(noise_rng.normal(), noise_rng.normal())});
    }
    if (t.observations.size() >= 2) {
      p.tracks.push_back(t);
      p.points.push_back(PointEntry{.track_id = id, .position = x});
    }
  }

  return s;
}

}  // namespace

TEST_CASE("identifiability: pure-pan synthetic shot flags focal/depth ambiguity",
          "[core][identifiability]") {
  const Scene scene = make_pure_pan_scene(/*frames=*/8, /*points=*/40, /*noise_px=*/0.5);
  const auto sp = build_problem(scene.project);
  REQUIRE(sp.ok());

  const auto report = analyze_identifiability(sp.value());
  REQUIRE(report.ok());

  // 1. Median parallax must be zero (pure pan).
  CHECK(report.value().median_parallax_deg == Approx(0.0).margin(1e-6));

  // 2. Structured warnings must flag focal/depth ambiguity.
  CHECK(report.value().has_warning("focal_depth_ambiguity"));
  const auto* warn = report.value().find_warning("focal_depth_ambiguity");
  REQUIRE(warn != nullptr);
  CHECK(warn->severity == Severity::kCritical);
  CHECK_FALSE(warn->message.empty());
  CHECK_FALSE(warn->capture_improvement.empty());
  CHECK(warn->suggested_improvement() == warn->capture_improvement);

  // Suggested capture improvement should advise adding lateral movement / dolly or fixing focal.
  CHECK((warn->capture_improvement.find("lateral") != std::string::npos ||
         warn->capture_improvement.find("dolly") != std::string::npos ||
         warn->capture_improvement.find("fix") != std::string::npos));

  // 3. Parameter correlation matrix shows high coupling between focal and distance.
  const double focal_dist_corr = std::abs(report.value().correlation.at("fx", "distance"));
  CHECK(focal_dist_corr > 0.95);

  // Canonical alias "focal" and "depth" should match.
  CHECK(report.value().correlation.at("focal", "depth") ==
        report.value().correlation.at("fx", "distance"));

  // 4. Weakest direction has dominant weights in focal and distance.
  const auto& weakest = report.value().weakest_direction;
  CHECK(weakest.condition_number > 100.0);
  CHECK(std::abs(weakest.coefficient("fx")) > 0.2);
  CHECK(std::abs(weakest.coefficient("distance")) > 0.2);
}

TEST_CASE("identifiability: structured warnings provide severity and capture improvements",
          "[core][identifiability]") {
  const Scene scene = make_pure_pan_scene(6, 30, 0.5);
  const auto sp = build_problem(scene.project);
  REQUIRE(sp.ok());

  const auto report = analyze_identifiability(sp.value());
  REQUIRE(report.ok());

  REQUIRE_FALSE(report.value().warnings.empty());
  for (const IdentifiabilityWarning& w : report.value().warnings) {
    CHECK_FALSE(w.code.empty());
    CHECK_FALSE(w.message.empty());
    CHECK_FALSE(w.capture_improvement.empty());
    const char* sev_str = to_string(w.severity);
    CHECK(sev_str != nullptr);
  }
}

TEST_CASE(
    "identifiability: well-conditioned dolly shot has adequate parallax and no focal/depth "
    "ambiguity",
    "[core][identifiability]") {
  const auto scene = make_scene(/*frames=*/8, /*points=*/40, /*noise_px=*/0.5,
                                /*pose_noise=*/0.02, /*point_noise=*/0.05, /*seed=*/2,
                                /*noise_seed=*/0, /*path_length=*/3.0);
  const auto sp = build_problem(scene.project);
  REQUIRE(sp.ok());

  const auto report = analyze_identifiability(sp.value());
  REQUIRE(report.ok());

  // Parallax should be substantial for a 3-metre dolly shot.
  CHECK(report.value().median_parallax_deg > 5.0);

  // No focal/depth ambiguity or low parallax warnings should be flagged.
  CHECK_FALSE(report.value().has_warning("focal_depth_ambiguity"));
  CHECK_FALSE(report.value().has_warning("low_parallax"));

  // Correlation between focal and distance should be well below 0.85.
  const double focal_dist_corr = std::abs(report.value().correlation.at("fx", "distance"));
  CHECK(focal_dist_corr < 0.85);
}

TEST_CASE("identifiability: fixed intrinsics in pure pan flags low parallax but not focal drift",
          "[core][identifiability]") {
  const Scene scene = make_pure_pan_scene(8, 40, 0.5);
  auto sp = build_problem(scene.project);
  REQUIRE(sp.ok());

  // Hold all intrinsics fixed.
  for (int i = 0; i < 4; ++i) {
    sp.value().intrinsics.fix(i);
  }

  const auto report = analyze_identifiability(sp.value());
  REQUIRE(report.ok());

  // Focal is fixed, so focal/depth ambiguity cannot occur.
  CHECK_FALSE(report.value().has_warning("focal_depth_ambiguity"));

  // But low parallax / pure pan is still flagged because depths are unconstrained.
  CHECK(report.value().has_warning("low_parallax"));
}

TEST_CASE("identifiability: near-planar scene triggers near_planar warning",
          "[core][identifiability]") {
  Scene scene = make_scene(8, 40, 0.5, 0.02, 0.05, 3);
  // Force all 3D points to lie in a plane (Z = constant).
  for (auto& [id, pt] : scene.truth.points) {
    pt.z() = 6.0;
  }
  for (PointEntry& p : scene.project.points) {
    p.position.z() = 6.0;
  }

  const auto sp = build_problem(scene.project);
  REQUIRE(sp.ok());

  const auto report = analyze_identifiability(sp.value());
  REQUIRE(report.ok());

  CHECK(report.value().has_warning("near_planar"));
  const auto* warn = report.value().find_warning("near_planar");
  REQUIRE(warn != nullptr);
  CHECK(warn->severity == Severity::kWarning);
  CHECK_FALSE(warn->capture_improvement.empty());
}

TEST_CASE("identifiability: correlation matrix and weakest direction satisfy algebraic invariants",
          "[core][identifiability]") {
  const auto scene = make_scene(8, 40, 0.5, 0.02, 0.05, 4);
  const auto sp = build_problem(scene.project);
  REQUIRE(sp.ok());

  const auto report = analyze_identifiability(sp.value());
  REQUIRE(report.ok());

  const auto& corr = report.value().correlation;
  REQUIRE(corr.matrix.rows() == corr.matrix.cols());
  REQUIRE(corr.matrix.rows() == static_cast<Eigen::Index>(corr.names.size()));

  // Diagonal elements must be 1.0.
  for (Eigen::Index i = 0; i < corr.matrix.rows(); ++i) {
    CHECK(corr.matrix(i, i) == Approx(1.0).margin(1e-6));
  }

  // Symmetry: R(i, j) == R(j, i).
  for (Eigen::Index i = 0; i < corr.matrix.rows(); ++i) {
    for (Eigen::Index j = 0; j < corr.matrix.cols(); ++j) {
      CHECK(corr.matrix(i, j) == Approx(corr.matrix(j, i)).margin(1e-6));
      CHECK(corr.matrix(i, j) >= -1.0 - 1e-6);
      CHECK(corr.matrix(i, j) <= 1.0 + 1e-6);
    }
  }

  // Lookup by name.
  CHECK(corr.at("fx", "fy") == Approx(corr.at("fy", "fx")));
  CHECK(corr.at("unknown_param", "fx") == 0.0);

  // Weakest direction invariants.
  const auto& weakest = report.value().weakest_direction;
  CHECK(weakest.eigenvalue >= 0.0);
  CHECK(weakest.condition_number >= 1.0);
  CHECK(weakest.coefficients.norm() == Approx(1.0).margin(1e-5));
}
