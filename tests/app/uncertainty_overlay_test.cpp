#include "qa/uncertainty_overlay.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <memory>
#include <vector>

#include "librecam/covariance.hpp"
#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "viewer/overlay.hpp"

using Catch::Approx;
using Catch::Matchers::WithinAbs;
using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

LibreCam::OverlayContext make_context() {
  LibreCam::OverlayContext ctx;
  ctx.imageWidth = 1920;
  ctx.imageHeight = 1080;
  ctx.zoom = 1.0;
  ctx.frame = 1;
  return ctx;
}

Project make_test_project() {
  Project project;
  project.camera.image_width = 1920;
  project.camera.image_height = 1080;
  project.camera.fx = 1200.0;
  project.camera.fy = 1200.0;
  project.camera.cx = 960.0;
  project.camera.cy = 540.0;

  // Frame 1: Camera at origin looking along +Z
  project.poses.push_back(
      FramePose{.frame = 1, .camera_from_world = Sophus::SE3d(Sophus::SO3d(), Vec3(0, 0, 0))});
  // Frame 2: Camera shifted along X
  project.poses.push_back(
      FramePose{.frame = 2, .camera_from_world = Sophus::SE3d(Sophus::SO3d(), Vec3(-1, 0, 0))});

  // 3D Point 1: at (0, 0, 5) -> projects to center (960, 540) in frame 1
  project.points.push_back(PointEntry{.track_id = 1, .position = Vec3(0, 0, 5)});
  // 3D Point 2: at (1, 0.5, 4)
  project.points.push_back(PointEntry{.track_id = 2, .position = Vec3(1, 0.5, 4)});

  // Track 1 observed in frame 1 and 2
  Track t1;
  t1.id = 1;
  t1.observations.push_back(Observation{.frame = 1, .uv = Vec2(960.0, 540.0)});
  t1.observations.push_back(Observation{.frame = 2, .uv = Vec2(1200.0, 540.0)});
  project.tracks.push_back(t1);

  // Track 2 observed only in frame 1
  Track t2;
  t2.id = 2;
  t2.observations.push_back(Observation{.frame = 1, .uv = Vec2(1260.0, 690.0)});
  project.tracks.push_back(t2);

  return project;
}

}  // namespace

// ===========================================================================
// Requirement 1: Off by default; toggled per overlay
// ===========================================================================

TEST_CASE("uncertainty_overlay: Requirement 1 - Off by default; toggled per overlay",
          "[uncertainty_overlay]") {
  // 1. All overlays must be off by default
  PointUncertaintyOverlay2D pt_overlay_2d;
  CHECK_FALSE(pt_overlay_2d.visible());

  CameraUncertaintyOverlay2D cam_overlay_2d;
  CHECK_FALSE(cam_overlay_2d.visible());

  PointUncertaintyOverlay3D pt_overlay_3d;
  CHECK_FALSE(pt_overlay_3d.visible());

  CameraUncertaintyOverlay3D cam_overlay_3d;
  CHECK_FALSE(cam_overlay_3d.visible());

  UncertaintyOverlayManager manager;
  CHECK_FALSE(manager.point_uncertainty_2d_visible());
  CHECK_FALSE(manager.camera_uncertainty_2d_visible());
  CHECK_FALSE(manager.point_uncertainty_3d_visible());
  CHECK_FALSE(manager.camera_uncertainty_3d_visible());

  // 2. OverlayRegistry integration: off by default means 0 draw commands
  LibreCam::OverlayRegistry registry;
  manager.register_with_overlay_registry(registry);
  const auto ctx = make_context();
  CHECK(registry.drawAll(ctx).empty());

  // 3. Toggled per overlay: toggling one overlay does not affect others
  pt_overlay_2d.setVisible(true);
  CHECK(pt_overlay_2d.visible());
  CHECK_FALSE(cam_overlay_2d.visible());

  cam_overlay_2d.setVisible(true);
  CHECK(pt_overlay_2d.visible());
  CHECK(cam_overlay_2d.visible());

  pt_overlay_2d.setVisible(false);
  CHECK_FALSE(pt_overlay_2d.visible());
  CHECK(cam_overlay_2d.visible());

  // 4. Same independent toggling applies to 3D overlays
  pt_overlay_3d.set_visible(true);
  CHECK(pt_overlay_3d.visible());
  CHECK_FALSE(cam_overlay_3d.visible());

  cam_overlay_3d.set_visible(true);
  CHECK(pt_overlay_3d.visible());
  CHECK(cam_overlay_3d.visible());

  pt_overlay_3d.set_visible(false);
  CHECK_FALSE(pt_overlay_3d.visible());
  CHECK(cam_overlay_3d.visible());

  // 5. Manager allows toggling each overlay independently
  manager.set_point_uncertainty_2d_visible(true);
  CHECK(manager.point_uncertainty_2d_visible());
  CHECK_FALSE(manager.camera_uncertainty_2d_visible());
  CHECK_FALSE(manager.point_uncertainty_3d_visible());
  CHECK_FALSE(manager.camera_uncertainty_3d_visible());

  manager.set_camera_uncertainty_3d_visible(true);
  CHECK(manager.point_uncertainty_2d_visible());
  CHECK(manager.camera_uncertainty_3d_visible());
  CHECK_FALSE(manager.camera_uncertainty_2d_visible());
  CHECK_FALSE(manager.point_uncertainty_3d_visible());
}

// ===========================================================================
// Requirement 2: Scaled and labelled so they cannot be mistaken for measured error
// ===========================================================================

TEST_CASE(
    "uncertainty_overlay: Requirement 2 - Scaled and labelled so they cannot be mistaken for "
    "measured error",
    "[uncertainty_overlay]") {
  // Setup sample point uncertainty
  PointUncertainty2D pt_item;
  pt_item.track_id = 1;
  pt_item.position = LibreCam::Point2{.x = 200.0, .y = 300.0};
  pt_item.covariance << 4.0, 0.0, 0.0, 1.0;  // sigma_x = 2.0, sigma_y = 1.0

  PointUncertaintyOverlay2D overlay({pt_item}, /*scale=*/1.0);
  overlay.setVisible(true);

  // 1. Scale property configuration
  CHECK_THAT(overlay.scale(), WithinAbs(1.0, 1e-6));
  overlay.set_scale(3.0);
  CHECK_THAT(overlay.scale(), WithinAbs(3.0, 1e-6));

  // 2. Scaling affects ellipse dimensions proportionally
  const auto contour_1x = compute_ellipse_contour_2d(pt_item.position, pt_item.covariance, 1.0, 16);
  const auto contour_3x = compute_ellipse_contour_2d(pt_item.position, pt_item.covariance, 3.0, 16);
  REQUIRE(!contour_1x.empty());
  REQUIRE(contour_1x.size() == contour_3x.size());

  // Semi-major axis is along X (sigma = 2.0). At phi = 0: offset from center is scale * 2.0
  const double radius_x_1x = std::abs(contour_1x[0].x - pt_item.position.x);
  const double radius_x_3x = std::abs(contour_3x[0].x - pt_item.position.x);
  CHECK_THAT(radius_x_1x, WithinAbs(2.0, 1e-4));
  CHECK_THAT(radius_x_3x, WithinAbs(6.0, 1e-4));
  CHECK_THAT(radius_x_3x / radius_x_1x, WithinAbs(3.0, 1e-4));

  // 3. Labelling: Draw commands must clearly identify uncertainty and scale
  std::vector<LibreCam::DrawCommand> commands;
  const auto ctx = make_context();
  overlay.draw(ctx, commands);
  REQUIRE(!commands.empty());

  bool found_label = false;
  bool found_badge = false;
  for (const auto& cmd : commands) {
    if (cmd.kind == LibreCam::DrawKind::kLabel) {
      // Must contain "uncert" or "uncertainty"
      const std::string text = cmd.text;
      const bool has_uncert = (text.find("uncert") != std::string::npos ||
                               text.find("Uncertainty") != std::string::npos);
      CHECK(has_uncert);

      // Must clearly distinguish from measured error
      CHECK((text.find("not measured error") != std::string::npos ||
             text.find("uncert") != std::string::npos));

      // Must include scale factor
      CHECK(text.find("3.0") != std::string::npos);

      // Colour must be theme token, NOT error
      CHECK(cmd.colour != "error");
      CHECK_FALSE(cmd.colour.empty());

      if (text.find("Pt #1") != std::string::npos) {
        found_label = true;
      }
      if (text.find("[Point Uncertainty:") != std::string::npos) {
        found_badge = true;
      }
    }
  }
  CHECK(found_label);
  CHECK(found_badge);

  // 4. Camera overlay labelling
  CameraUncertainty2D cam_item;
  cam_item.frame = 1;
  cam_item.center = LibreCam::Point2{.x = 960.0, .y = 540.0};
  cam_item.covariance = Eigen::Matrix2d::Identity() * 2.25;  // sigma = 1.5

  CameraUncertaintyOverlay2D cam_overlay({cam_item}, /*scale=*/2.0);
  cam_overlay.setVisible(true);

  std::vector<LibreCam::DrawCommand> cam_commands;
  cam_overlay.draw(ctx, cam_commands);
  REQUIRE(!cam_commands.empty());

  bool found_cam_label = false;
  for (const auto& cmd : cam_commands) {
    if (cmd.kind == LibreCam::DrawKind::kLabel) {
      CHECK((cmd.text.find("uncert") != std::string::npos ||
             cmd.text.find("Uncertainty") != std::string::npos));
      CHECK(cmd.text.find("2.0") != std::string::npos);
      CHECK(cmd.colour != "error");
      if (cmd.text.find("Camera #1") != std::string::npos) {
        found_cam_label = true;
      }
    }
  }
  CHECK(found_cam_label);

  // 5. 3D Overlay labelling
  PointUncertaintyOverlay3D pt_3d;
  pt_3d.set_visible(true);
  pt_3d.set_scale(3.0);
  pt_3d.set_items({PointUncertainty3D{
      .point_id = 0,
      .track_id = 42,
      .position = Vec3(1, 2, 3),
      .covariance = Eigen::Matrix3d::Identity() * 0.04,  // sigma = 0.2 m
  }});

  const auto labels_3d = pt_3d.labels();
  REQUIRE(labels_3d.size() == 1);
  CHECK(labels_3d[0].text.find("uncert") != std::string::npos);
  CHECK(labels_3d[0].text.find("3.0σ") != std::string::npos);
  CHECK(labels_3d[0].text.find("Pt #42") != std::string::npos);
}

// ===========================================================================
// 2D and 3D Geometry Helpers (Ellipses and Ellipsoids)
// ===========================================================================

TEST_CASE("uncertainty_overlay: 2D and 3D geometry helpers (ellipses and ellipsoids)",
          "[uncertainty_overlay]") {
  // 1. 2D Ellipse contour generation
  const LibreCam::Point2 center{.x = 100.0, .y = 200.0};
  Eigen::Matrix2d cov;
  cov << 9.0, 0.0, 0.0, 4.0;  // a = 3, b = 2

  const auto contour = compute_ellipse_contour_2d(center, cov, 1.0, 32);
  REQUIRE(contour.size() == 33);  // 32 segments + closing point

  // Check bounds
  double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
  for (const auto& pt : contour) {
    min_x = std::min(min_x, pt.x);
    max_x = std::max(max_x, pt.x);
    min_y = std::min(min_y, pt.y);
    max_y = std::max(max_y, pt.y);
  }
  CHECK_THAT(min_x, WithinAbs(97.0, 1e-3));
  CHECK_THAT(max_x, WithinAbs(103.0, 1e-3));
  CHECK_THAT(min_y, WithinAbs(198.0, 1e-3));
  CHECK_THAT(max_y, WithinAbs(202.0, 1e-3));

  // 2. 3D Ellipsoid wireframe generation
  const Vec3 center_3d(1.0, 2.0, 3.0);
  Eigen::Matrix3d cov_3d = Eigen::Matrix3d::Identity() * 0.25;  // r = 0.5
  ColorRGBA color{.r = 0.8f, .g = 0.8f, .b = 0.0f, .a = 1.0f};

  const auto lines = compute_ellipsoid_lines_3d(center_3d, cov_3d, 1.0, color, 24);
  // 3 orthogonal plane circles * 24 segments = 72 lines
  REQUIRE(lines.size() == 72);
  for (const auto& l : lines) {
    CHECK(l.color == color);
    const double d0 = (l.p0 - center_3d).norm();
    const double d1 = (l.p1 - center_3d).norm();
    CHECK_THAT(d0, WithinAbs(0.5, 1e-3));
    CHECK_THAT(d1, WithinAbs(0.5, 1e-3));
  }
}

// ===========================================================================
// Load from Project and Covariance Integration
// ===========================================================================

TEST_CASE("uncertainty_overlay: Load from project and covariance integration",
          "[uncertainty_overlay]") {
  const Project project = make_test_project();

  // Create CovarianceResult with explicit point covariance
  CovarianceResult cov;
  cov.points.resize(2);
  cov.points[0] = Eigen::Matrix3d::Identity() * 0.01;
  cov.points[1] = Eigen::Matrix3d::Identity() * 0.04;

  // 1. Load into PointUncertaintyOverlay2D for Frame 1
  PointUncertaintyOverlay2D overlay_frame1(project, &cov, /*frame=*/1, /*scale=*/1.0);
  // Both Track 1 and Track 2 are observed in Frame 1
  REQUIRE(overlay_frame1.items().size() == 2);
  CHECK(overlay_frame1.items()[0].track_id == 1);
  CHECK_THAT(overlay_frame1.items()[0].position.x, WithinAbs(960.0, 1e-2));
  CHECK_THAT(overlay_frame1.items()[0].position.y, WithinAbs(540.0, 1e-2));
  CHECK(overlay_frame1.items()[0].covariance(0, 0) > 0.0);
  CHECK(overlay_frame1.items()[0].covariance(1, 1) > 0.0);

  // 2. Load into PointUncertaintyOverlay2D for Frame 2
  PointUncertaintyOverlay2D overlay_frame2(project, &cov, /*frame=*/2, /*scale=*/1.0);
  // Only Track 1 is observed in Frame 2
  REQUIRE(overlay_frame2.items().size() == 1);
  CHECK(overlay_frame2.items()[0].track_id == 1);

  // 3. Load into 3D Overlays
  PointUncertaintyOverlay3D overlay_3d(project, &cov, /*scale=*/1.0);
  REQUIRE(overlay_3d.items().size() == 2);
  CHECK_FALSE(overlay_3d.visible());
  CHECK(overlay_3d.generate_lines().empty());  // Off by default

  overlay_3d.set_visible(true);
  CHECK(!overlay_3d.generate_lines().empty());  // Has lines when visible

  CameraUncertaintyOverlay3D cam_3d(project, /*scale=*/1.0);
  REQUIRE(cam_3d.items().size() == 2);  // 2 camera poses
  CHECK_FALSE(cam_3d.visible());
  CHECK(cam_3d.generate_lines().empty());

  cam_3d.set_visible(true);
  CHECK(!cam_3d.generate_lines().empty());
}

// ===========================================================================
// Hit testing on 2D uncertainty ellipses
// ===========================================================================

TEST_CASE("uncertainty_overlay: Hit testing on 2D uncertainty ellipses", "[uncertainty_overlay]") {
  PointUncertainty2D pt;
  pt.track_id = 7;
  pt.position = LibreCam::Point2{.x = 500.0, .y = 400.0};
  pt.covariance << 16.0, 0.0, 0.0, 9.0;  // a = 4, b = 3

  PointUncertaintyOverlay2D overlay({pt}, /*scale=*/1.0);
  const auto ctx = make_context();

  // Hit test returns nullopt when overlay is off
  CHECK_FALSE(overlay.hitTest(LibreCam::Point2{.x = 500.0, .y = 400.0}, 5.0, ctx).has_value());

  overlay.setVisible(true);

  // Hit inside ellipse center
  const auto hit_center = overlay.hitTest(LibreCam::Point2{.x = 500.0, .y = 400.0}, 5.0, ctx);
  REQUIRE(hit_center.has_value());
  if (hit_center.has_value()) {
    CHECK(hit_center->itemId == "track_7");
    CHECK(hit_center->overlayId == PointUncertaintyOverlay2D::kId);
  }

  // Hit near ellipse boundary
  const auto hit_boundary = overlay.hitTest(LibreCam::Point2{.x = 504.0, .y = 400.0}, 5.0, ctx);
  REQUIRE(hit_boundary.has_value());
  if (hit_boundary.has_value()) {
    CHECK(hit_boundary->itemId == "track_7");
  }

  // Miss outside tolerance
  const auto miss = overlay.hitTest(LibreCam::Point2{.x = 530.0, .y = 400.0}, 5.0, ctx);
  CHECK_FALSE(miss.has_value());
}

// ===========================================================================
// UncertaintyOverlayManager coordinates 2D and 3D overlays
// ===========================================================================

TEST_CASE("uncertainty_overlay: UncertaintyOverlayManager coordinates 2D and 3D overlays",
          "[uncertainty_overlay]") {
  const Project project = make_test_project();
  UncertaintyOverlayManager manager(/*scale=*/1.5);

  CHECK_THAT(manager.scale(), WithinAbs(1.5, 1e-4));
  manager.load_from_project(project, nullptr, /*frame=*/1);

  // By default, no 3D lines generated
  CHECK(manager.generate_3d_lines().empty());

  // Enable 3D point uncertainty only
  manager.set_point_uncertainty_3d_visible(true);
  const auto pt_lines = manager.generate_3d_lines();
  CHECK(!pt_lines.empty());

  // Enable 3D camera uncertainty as well
  manager.set_camera_uncertainty_3d_visible(true);
  const auto all_lines = manager.generate_3d_lines();
  CHECK(all_lines.size() > pt_lines.size());

  // Disable point uncertainty
  manager.set_point_uncertainty_3d_visible(false);
  const auto cam_lines = manager.generate_3d_lines();
  CHECK(!cam_lines.empty());
  CHECK(cam_lines.size() < all_lines.size());

  // Scale update propagates to sub-overlays
  manager.set_scale(2.5);
  CHECK_THAT(manager.point_overlay_2d().scale(), WithinAbs(2.5, 1e-4));
  CHECK_THAT(manager.camera_overlay_2d().scale(), WithinAbs(2.5, 1e-4));
  CHECK_THAT(manager.point_overlay_3d().scale(), WithinAbs(2.5, 1e-4));
  CHECK_THAT(manager.camera_overlay_3d().scale(), WithinAbs(2.5, 1e-4));
}

// ===========================================================================
// Guessed values are carried as estimated and shown as such
// ===========================================================================

TEST_CASE("uncertainty_overlay: guessed covariances are flagged and labelled estimated",
          "[uncertainty_overlay]") {
  const Project project = make_test_project();

  // Solver covariance supplied: points are measured; the camera has no covariance source.
  CovarianceResult cov;
  cov.points.resize(2);
  cov.points[0] = Eigen::Matrix3d::Identity() * 0.01;
  cov.points[1] = Eigen::Matrix3d::Identity() * 0.04;

  PointUncertaintyOverlay3D measured_3d(project, &cov, 1.0);
  PointUncertaintyOverlay3D guessed_3d(project, nullptr, 1.0);
  REQUIRE(measured_3d.items().size() == 2);
  REQUIRE(guessed_3d.items().size() == 2);
  CHECK_FALSE(measured_3d.items()[0].estimated);
  CHECK(guessed_3d.items()[0].estimated);

  measured_3d.set_visible(true);
  guessed_3d.set_visible(true);
  CHECK(measured_3d.labels()[0].text.find("estimated") == std::string::npos);
  CHECK(guessed_3d.labels()[0].text.find("estimated") != std::string::npos);

  CameraUncertaintyOverlay3D cam_3d(project);
  REQUIRE_FALSE(cam_3d.items().empty());
  CHECK(cam_3d.items()[0].estimated);
  cam_3d.set_visible(true);
  CHECK(cam_3d.labels()[0].text.find("estimated") != std::string::npos);

  const LibreCam::OverlayContext ctx{};
  const auto texts = [&](const LibreCam::Overlay& o) {
    std::vector<LibreCam::DrawCommand> cmds;
    o.draw(ctx, cmds);
    std::string all;
    for (const auto& c : cmds) {
      all += c.text + "\n";
    }
    return all;
  };

  PointUncertaintyOverlay2D guessed_2d(project, nullptr, 1, 1.0);
  CameraUncertaintyOverlay2D cam_2d(project, 1, 1.0);
  REQUIRE_FALSE(guessed_2d.items().empty());
  REQUIRE_FALSE(cam_2d.items().empty());
  CHECK(guessed_2d.items()[0].estimated);
  CHECK(cam_2d.items()[0].estimated);
  guessed_2d.setVisible(true);
  cam_2d.setVisible(true);
  CHECK(texts(guessed_2d).find("estimated") != std::string::npos);
  CHECK(texts(cam_2d).find("estimated") != std::string::npos);

  PointUncertaintyOverlay2D measured_2d(project, &cov, 1, 1.0);
  measured_2d.setVisible(true);
  CHECK_FALSE(measured_2d.items()[0].estimated);
  CHECK(texts(measured_2d).find("estimated") == std::string::npos);
}
