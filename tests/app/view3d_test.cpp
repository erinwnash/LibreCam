#include "view3d/view3d.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <memory>
#include <numbers>
#include <vector>

#include "librecam/alignment.hpp"
#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "model/selection.hpp"
#include "panes/panel_registry.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

Project make_test_scene(int num_frames = 10, int num_points = 20) {
  Project project;
  project.camera.image_width = 1920;
  project.camera.image_height = 1080;
  project.camera.fx = 1500.0;
  project.camera.fy = 1500.0;
  project.camera.cx = 960.0;
  project.camera.cy = 540.0;

  // Orbit camera trajectory around origin (0, 0, 0)
  for (int f = 1; f <= num_frames; ++f) {
    const double angle = static_cast<double>(f - 1) * 0.1;
    const double cam_x = 5.0 * std::sin(angle);
    const double cam_y = 1.5;
    const double cam_z = 5.0 * std::cos(angle);
    const Vec3 eye(cam_x, cam_y, cam_z);

    // Look at origin
    const Vec3 fwd = (-eye).normalized();
    const Vec3 up_ref = Vec3::UnitY();
    const Vec3 right = (fwd.cross(up_ref)).normalized();
    const Vec3 up = (right.cross(fwd)).normalized();

    Eigen::Matrix3d r_wc;
    r_wc.row(0) = right.transpose();
    r_wc.row(1) = (-up).transpose();
    r_wc.row(2) = fwd.transpose();
    const Vec3 t_wc = -r_wc * eye;

    project.poses.push_back(FramePose{
        .frame = f,
        .camera_from_world = Sophus::SE3d(Sophus::SO3d(r_wc), t_wc),
    });
  }

  // 3D points on ground and slightly elevated
  for (int i = 0; i < num_points; ++i) {
    const double angle = static_cast<double>(i) * (2.0 * std::numbers::pi / num_points);
    const double r = 1.0 + static_cast<double>(i % 3) * 0.5;
    const Vec3 pt3d(r * std::cos(angle), static_cast<double>(i % 4) * 0.2, r * std::sin(angle));

    project.points.push_back(PointEntry{.track_id = i + 1, .position = pt3d});

    // Create track with observations from each camera pose
    std::vector<Observation> obs;
    for (const auto& pose : project.poses) {
      const Pose p{.camera_from_world = pose.camera_from_world};
      const Intrinsics k{
          .fx = project.camera.fx,
          .fy = project.camera.fy,
          .cx = project.camera.cx,
          .cy = project.camera.cy,
      };
      const auto uv = ::librecam::project(p, k, pt3d);
      if (uv.has_value()) {
        // Add a small synthetic error on some points
        const double err = (i % 5 == 0) ? 2.5 : 0.1;
        obs.push_back(Observation{
            .frame = pose.frame,
            .uv = Vec2(uv->x() + err, uv->y()),
        });
      }
    }
    project.tracks.push_back(Track{.id = i + 1, .observations = std::move(obs)});
  }

  // Add dummy objects
  std::vector<Dummy> dummies;
  dummies.push_back(Dummy{
      .name = "Origin_Locator",
      .kind = "locator",
      .world_from_dummy = Sophus::SE3d(),
      .size = Vec3(0.5, 0.5, 0.5),
  });
  dummies.push_back(Dummy{
      .name = "Ground_Target",
      .kind = "plane",
      .world_from_dummy = Sophus::SE3d(Sophus::SO3d(), Vec3(1.0, 0.0, 1.0)),
      .size = Vec3(2.0, 1.0, 2.0),
  });
  dummies.push_back(Dummy{
      .name = "Bounding_Dummy",
      .kind = "box",
      .world_from_dummy = Sophus::SE3d(Sophus::SO3d(), Vec3(-1.0, 0.5, -1.0)),
      .size = Vec3(1.0, 1.0, 1.0),
  });
  set_dummies(project, dummies);

  return project;
}

}  // namespace

// ===========================================================================
// Requirement 1: Orbit / Pan / Zoom & View-From-Camera
// ===========================================================================

TEST_CASE("view3d: Requirement 1 - Orbit / pan / zoom navigation controls", "[view3d]") {
  View3D view;
  view.set_viewport_size(1280, 720);
  view.set_pivot(Vec3(0.0, 1.0, 0.0));
  view.set_camera_distance(10.0);
  view.set_camera_angles(0.0, 0.0);

  // 1. Initial eye position along +Z
  Vec3 eye = view.eye_position();
  CHECK_THAT(eye.x(), WithinAbs(0.0, 1e-4));
  CHECK_THAT(eye.y(), WithinAbs(1.0, 1e-4));
  CHECK_THAT(eye.z(), WithinAbs(10.0, 1e-4));

  // 2. Orbit 90 degrees around Y axis
  view.orbit(std::numbers::pi * 0.5, 0.0);
  eye = view.eye_position();
  CHECK_THAT(eye.x(), WithinAbs(10.0, 1e-4));
  CHECK_THAT(eye.y(), WithinAbs(1.0, 1e-4));
  CHECK_THAT(eye.z(), WithinAbs(0.0, 1e-4));

  // 3. Orbit pitch up
  view.orbit(0.0, 0.5);
  eye = view.eye_position();
  CHECK(eye.y() > 1.0);
  CHECK(eye.x() < 10.0);

  // 4. Pitch limits prevent gimbal lock / inversion
  view.orbit(0.0, 10.0);  // Try extreme pitch
  CHECK(view.camera_pitch() <= 1.55);
  view.orbit(0.0, -20.0);
  CHECK(view.camera_pitch() >= -1.55);

  // 5. Pan shifts pivot and eye in screen plane
  view.set_camera_angles(0.0, 0.0);
  const Vec3 pre_pan_pivot = view.pivot();
  view.pan(50.0, -30.0);
  CHECK(view.pivot() != pre_pan_pivot);

  // 6. Zoom scales camera distance
  view.set_camera_distance(10.0);
  view.zoom(0.5);
  CHECK_THAT(view.camera_distance(), WithinAbs(5.0, 1e-4));
  view.zoom(2.0);
  CHECK_THAT(view.camera_distance(), WithinAbs(10.0, 1e-4));

  // 7. Dolly shifts distance linearly
  view.dolly(-3.0);
  CHECK_THAT(view.camera_distance(), WithinAbs(7.0, 1e-4));
  view.dolly(5.0);
  CHECK_THAT(view.camera_distance(), WithinAbs(12.0, 1e-4));

  // 8. Unproject ray shoots through screen center along view forward
  view.set_camera_angles(0.0, 0.0);
  view.set_pivot(Vec3::Zero());
  view.set_camera_distance(10.0);
  const Ray3D center_ray = view.unproject_ray(Vec2(640.0, 360.0));
  CHECK_THAT(center_ray.direction.z(), WithinAbs(-1.0, 1e-3));
  CHECK_THAT(center_ray.direction.x(), WithinAbs(0.0, 1e-3));
  CHECK_THAT(center_ray.direction.y(), WithinAbs(0.0, 1e-3));

  // 9. Frame all fits bounding sphere
  std::vector<Point3D> pts;
  pts.push_back(Point3D{.id = 1, .position = Vec3(-10.0, -5.0, -10.0)});
  pts.push_back(Point3D{.id = 2, .position = Vec3(10.0, 5.0, 10.0)});
  view.set_points(pts);
  view.frame_all();
  CHECK_THAT(view.pivot().x(), WithinAbs(0.0, 1e-3));
  CHECK_THAT(view.pivot().y(), WithinAbs(0.0, 1e-3));
  CHECK_THAT(view.pivot().z(), WithinAbs(0.0, 1e-3));
  CHECK(view.camera_distance() > 20.0);
}

TEST_CASE("view3d: Requirement 1 - View-from-camera mode matches shot camera", "[view3d]") {
  Project project = make_test_scene(5, 10);
  View3D view(&project);
  view.set_viewport_size(1920, 1080);

  // Switch to View-from-camera for frame 3
  view.set_view_from_camera(3);
  CHECK(view.is_view_from_camera());
  CHECK(view.view_camera_frame() == 3);
  CHECK(view.current_frame() == 3);

  // Camera pose matches project camera pose exactly
  const auto* node = view.camera_path_node(3);
  REQUIRE(node != nullptr);
  const Sophus::SE3d view_cam = view.camera_from_world();
  const Sophus::SE3d true_cam = project.poses[2].camera_from_world;
  CHECK_THAT((view_cam.translation() - true_cam.translation()).norm(), WithinAbs(0.0, 1e-6));
  CHECK_THAT((view_cam.rotationMatrix() - true_cam.rotationMatrix()).norm(), WithinAbs(0.0, 1e-6));
  CHECK_THAT((view.eye_position() - node->position).norm(), WithinAbs(0.0, 1e-6));

  // Switching frame in camera view updates camera pose
  view.set_current_frame(5);
  CHECK(view.view_camera_frame() == 5);
  const Sophus::SE3d cam5 = view.camera_from_world();
  const Sophus::SE3d true_cam5 = project.poses[4].camera_from_world;
  CHECK_THAT((cam5.translation() - true_cam5.translation()).norm(), WithinAbs(0.0, 1e-6));

  // Orbit action transitions smoothly back to Orbit mode
  view.orbit(0.1, 0.05);
  CHECK(view.navigation_mode() == NavigationMode::kOrbit);
  CHECK(!view.is_view_from_camera());
}

// ===========================================================================
// Requirement 2: 100k points at 60 fps
// ===========================================================================

TEST_CASE("view3d: Requirement 2 - 100k points at 60 fps", "[view3d]") {
  View3D view;
  view.set_viewport_size(1920, 1080);
  view.set_pivot(Vec3(0.0, 0.0, 0.0));
  view.set_camera_distance(25.0);

  // Generate 100,000 points
  constexpr std::size_t kPointCount = 100000;
  std::vector<Point3D> points;
  points.reserve(kPointCount);

  for (std::size_t i = 0; i < kPointCount; ++i) {
    const auto di = static_cast<double>(i);
    const double angle = di * 0.005;
    const double r = 2.0 + static_cast<double>(i % 1000) * 0.015;
    Point3D pt;
    pt.id = static_cast<int>(i);
    pt.track_id = static_cast<int>(i);
    pt.position =
        Vec3(r * std::cos(angle), static_cast<double>(i % 300) * 0.03 - 4.5, r * std::sin(angle));
    pt.deviation = 0.2 + static_cast<double>(i % 100) * 0.025;
    points.push_back(pt);
  }
  view.set_points(std::move(points));
  REQUIRE(view.point_count() == kPointCount);

  // 1. Fast batch projection test
  std::vector<ProjectedPoint> projected;
  view.project_points_fast(projected);
  REQUIRE(projected.size() == kPointCount);

  std::size_t visible_count = 0;
  for (const auto& p : projected) {
    if (p.visible) {
      ++visible_count;
      CHECK(p.x >= 0.0f);
      CHECK(p.x <= 1920.0f);
      CHECK(p.y >= 0.0f);
      CHECK(p.y <= 1080.0f);
      CHECK(p.depth > 0.0f);
    }
  }
  CHECK(visible_count > 10000);

  // 2. Performance benchmark: 100k points over 60 frames must meet 60 fps (< 16.6 ms per frame)
  const BenchmarkReport report = view.benchmark_render_100k(/*frames=*/60);
  CHECK(report.num_points == kPointCount);
  CHECK(report.frames == 60);
  CHECK(report.fps >= 60.0);
  CHECK(report.ms_per_frame < 16.666);
  CHECK(report.meets_60fps);
}

// ===========================================================================
// Goal: Camera Path, Frustum, Points Coloured by Deviation, Ground Plane, Dummies
// ===========================================================================

TEST_CASE("view3d: Camera path and frustum generation", "[view3d]") {
  Project project = make_test_scene(10, 20);
  View3D view(&project);

  // 1. Camera path
  const auto& path = view.camera_path();
  REQUIRE(path.size() == 10);
  for (std::size_t i = 0; i < path.size(); ++i) {
    CHECK(path[i].frame == static_cast<int>(i + 1));
    CHECK(path[i].position.norm() > 0.0);
  }
  CHECK(view.path_length() > 0.0);

  const auto path_lines = view.camera_path_lines();
  CHECK(path_lines.size() == 9);

  // 2. Frustum for current frame
  view.set_current_frame(1);
  const auto frustum_opt = view.current_frustum(2.0);
  REQUIRE(frustum_opt.has_value());
  if (frustum_opt.has_value()) {
    const auto& fc = *frustum_opt;
    CHECK_THAT((fc.apex - path[0].position).norm(), WithinAbs(0.0, 1e-4));
    CHECK((fc.top_left - fc.apex).norm() > 0.0);
    CHECK((fc.top_right - fc.apex).norm() > 0.0);
    CHECK((fc.bottom_right - fc.apex).norm() > 0.0);
    CHECK((fc.bottom_left - fc.apex).norm() > 0.0);

    // Up marker is positioned above the top edge
    CHECK(fc.up_marker.y() > fc.top_left.y());
  }

  // Frustum lines comprise apex rays, perimeter, and up marker
  const auto f_lines = view.current_frustum_lines(2.0);
  CHECK(f_lines.size() == 10);  // 4 rays + 4 edges + 2 up indicator lines
}

TEST_CASE("view3d: Points coloured by deviation and uncertainty", "[view3d]") {
  Project project = make_test_scene(5, 20);
  View3D view(&project);
  view.set_deviation_range(0.5, 3.0);

  REQUIRE(view.point_count() == 20);

  // Points with low error should have green component dominant
  // Points with high error should have red component dominant
  const auto& pts = view.points();
  bool found_green = false;
  bool found_red = false;

  for (const auto& pt : pts) {
    if (pt.deviation < 0.5) {
      if (pt.color.g > 0.7f && pt.color.r < 0.3f) {
        found_green = true;
      }
    } else if (pt.deviation > 2.0) {
      if (pt.color.r > 0.8f && pt.color.g < 0.5f) {
        found_red = true;
      }
    }
  }
  CHECK(found_green);
  CHECK(found_red);

  // Uncertainty coloring mode
  view.set_point_color_mode(PointColorMode::kUncertainty);
  const ColorRGBA unc_color = view.points().front().color;
  CHECK(unc_color.a == 1.0f);

  // Height coloring mode
  view.set_point_color_mode(PointColorMode::kHeight);
  const ColorRGBA height_color = view.points().front().color;
  CHECK(height_color.a == 1.0f);
}

TEST_CASE("view3d: Ground plane and grid lines", "[view3d]") {
  View3D view;
  auto& cfg = view.ground_plane_config();
  cfg.extent = 5.0;
  cfg.spacing = 1.0;
  cfg.y_level = 0.0;

  const auto lines = view.ground_plane_lines();
  CHECK(!lines.empty());

  // Grid lines are located on ground y = 0
  for (const auto& l : lines) {
    CHECK_THAT(l.p0.y(), WithinAbs(0.0, 1e-4));
    if (l.color != cfg.y_axis_color) {
      CHECK_THAT(l.p1.y(), WithinAbs(0.0, 1e-4));
    }
  }

  // Toggling visibility hides ground plane lines
  view.set_ground_plane_visible(false);
  CHECK(view.ground_plane_lines().empty());
}

TEST_CASE("view3d: Dummy scene objects (locator, plane, box)", "[view3d]") {
  Project project = make_test_scene(5, 10);
  View3D view(&project);

  const auto& dummies = view.dummies();
  REQUIRE(dummies.size() == 3);

  const auto* loc = view.find_dummy("Origin_Locator");
  REQUIRE(loc != nullptr);
  CHECK(loc->kind == "locator");
  const auto loc_lines = view.dummy_lines(*loc);
  CHECK(loc_lines.size() == 3);  // 3 axis lines

  const auto* plane = view.find_dummy("Ground_Target");
  REQUIRE(plane != nullptr);
  CHECK(plane->kind == "plane");
  const auto plane_lines = view.dummy_lines(*plane);
  CHECK(plane_lines.size() == 6);  // 4 perimeter + 2 diagonals

  const auto* box = view.find_dummy("Bounding_Dummy");
  REQUIRE(box != nullptr);
  CHECK(box->kind == "box");
  const auto box_lines = view.dummy_lines(*box);
  CHECK(box_lines.size() == 12);  // 12 edges of cuboid
}

// ===========================================================================
// Goal: Selection Tools Synced with Shared Selection
// ===========================================================================

TEST_CASE("view3d: Selection tools synced with shared selection", "[view3d]") {
  Project project = make_test_scene(10, 20);
  SelectionModel shared_selection;
  View3D view(&project, &shared_selection);
  view.set_viewport_size(1920, 1080);
  view.set_pivot(Vec3::Zero());
  view.set_camera_distance(10.0);

  // 1. Selecting point in View3D updates shared SelectionModel
  view.select_point(2);
  CHECK(view.find_point(2)->selected);
  CHECK(shared_selection.selected_point() == std::optional<int>(2));

  // 2. Selecting point in shared SelectionModel updates View3D
  shared_selection.select_point(5);
  CHECK(view.find_point(5)->selected);
  CHECK(!view.find_point(2)->selected);

  // 3. Selecting track in shared SelectionModel highlights corresponding point
  shared_selection.select_track(4);
  const auto* pt4 = view.find_point(3);  // track_id 4 corresponds to point id 3
  REQUIRE(pt4 != nullptr);
  CHECK(pt4->selected);

  // 4. Selecting camera frame in View3D syncs to shared SelectionModel
  view.select_camera_frame(7);
  CHECK(view.selected_camera_frame() == std::optional<int>(7));
  CHECK(shared_selection.selected_frame() == std::optional<int>(7));

  // 5. Selecting frame in shared SelectionModel updates View3D frame
  shared_selection.select_frame(4);
  CHECK(view.current_frame() == 4);

  // 6. Box selection selects multiple points inside screen rectangle
  const auto selected_ids = view.box_select_points(0.0, 0.0, 1920.0, 1080.0);
  CHECK(!selected_ids.empty());
  CHECK(view.has_selected_points());
  CHECK(shared_selection.selected_point().has_value());

  // 7. Clear selection in View3D clears shared SelectionModel
  view.clear_selection();
  CHECK(!view.has_selected_points());
  CHECK(!shared_selection.has_selection());

  // 8. Clear selection in shared SelectionModel clears View3D
  view.select_point(1);
  CHECK(view.has_selected_points());
  shared_selection.clear();
  CHECK(!view.has_selected_points());
}

TEST_CASE("view3d: Hit testing and picking", "[view3d]") {
  Project project = make_test_scene(5, 10);
  View3D view(&project);
  view.set_viewport_size(1920, 1080);
  view.set_pivot(Vec3::Zero());
  view.set_camera_distance(8.0);
  view.set_camera_angles(0.0, 0.0);

  // Project point 0 to screen
  const auto& pt0 = view.points().front();
  Vec2 screen_pos;
  double depth = 0.0;
  REQUIRE(view.project_to_screen(pt0.position, screen_pos, depth));

  // Pick point at exact screen position
  const auto picked = view.pick_point(screen_pos, 5.0);
  REQUIRE(picked.has_value());
  if (picked.has_value()) {
    CHECK(*picked == pt0.id);
  }

  // Hit test returns point type
  const auto hit = view.hit_test(screen_pos, 5.0);
  CHECK(hit.type == HitType::kPoint);
  CHECK(hit.id == pt0.id);
}

TEST_CASE("view3d: Software rasterization frame render", "[view3d]") {
  Project project = make_test_scene(5, 10);
  View3D view(&project);
  view.set_viewport_size(320, 240);

  std::vector<uint32_t> color_buf;
  std::vector<float> depth_buf;
  view.render_frame(color_buf, depth_buf);

  REQUIRE(color_buf.size() == 320 * 240);
  REQUIRE(depth_buf.size() == 320 * 240);

  // Verify that frame is rendered and not blank background
  bool has_foreground_pixel = false;
  for (uint32_t c : color_buf) {
    if (c != 0xFF181818) {
      has_foreground_pixel = true;
      break;
    }
  }
  CHECK(has_foreground_pixel);
}

TEST_CASE("view3d: Panel descriptor and registration", "[view3d]") {
  CHECK(std::string(View3D::panel_id()) == "pointCloud");
  const auto desc = View3D::descriptor();
  CHECK(desc.id == "pointCloud");
  CHECK(desc.name == "3D point cloud");

  LibreCam::PanelRegistry registry;
  registry.registerPanel(desc);
  CHECK(registry.isRegistered("pointCloud"));
  CHECK(registry.titleOf("pointCloud") == "3D point cloud");
}
