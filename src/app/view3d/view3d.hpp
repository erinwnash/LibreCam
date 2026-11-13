#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <sophus/se3.hpp>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/alignment.hpp"
#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "model/selection.hpp"
#include "panes/panel_registry.hpp"

namespace librecam {

/// RGBA float color representation.
struct ColorRGBA {
  float r = 1.0f;
  float g = 1.0f;
  float b = 1.0f;
  float a = 1.0f;

  bool operator==(const ColorRGBA& other) const = default;

  [[nodiscard]] uint32_t to_rgba_u32() const noexcept {
    const auto ur = static_cast<uint32_t>(std::clamp(r * 255.0f + 0.5f, 0.0f, 255.0f));
    const auto ug = static_cast<uint32_t>(std::clamp(g * 255.0f + 0.5f, 0.0f, 255.0f));
    const auto ub = static_cast<uint32_t>(std::clamp(b * 255.0f + 0.5f, 0.0f, 255.0f));
    const auto ua = static_cast<uint32_t>(std::clamp(a * 255.0f + 0.5f, 0.0f, 255.0f));
    return (ua << 24u) | (ub << 16u) | (ug << 8u) | ur;
  }

  [[nodiscard]] static ColorRGBA from_rgba_u32(uint32_t val) noexcept {
    return ColorRGBA{
        .r = static_cast<float>(val & 0xFFu) / 255.0f,
        .g = static_cast<float>((val >> 8u) & 0xFFu) / 255.0f,
        .b = static_cast<float>((val >> 16u) & 0xFFu) / 255.0f,
        .a = static_cast<float>((val >> 24u) & 0xFFu) / 255.0f,
    };
  }
};

/// Coloring mode for 3D points.
enum class PointColorMode : uint8_t {
  kDeviation = 0,
  kUncertainty = 1,
  kSolid = 2,
  kHeight = 3,
};

/// Navigation camera mode.
enum class NavigationMode : uint8_t {
  kOrbit = 0,
  kViewFromCamera = 1,
};

/// A 3D reconstructed or surveyed landmark point.
struct Point3D {
  int id = 0;
  int track_id = -1;
  Vec3 position = Vec3::Zero();
  double deviation = 0.0;    ///< Reprojection error in pixels.
  double uncertainty = 0.0;  ///< Positional / depth uncertainty.
  ColorRGBA color{.r = 1.0f, .g = 1.0f, .b = 1.0f, .a = 1.0f};
  bool selected = false;
  bool visible = true;
};

/// A node on the camera trajectory path.
struct CameraPathNode {
  int frame = 0;
  Sophus::SE3d camera_from_world;
  Vec3 position = Vec3::Zero();  ///< Camera eye in world space.
  Vec3 forward = Vec3::UnitZ();  ///< Optical axis forward direction.
  Vec3 up = -Vec3::UnitY();      ///< Up direction in world space.
  bool is_keyframe = false;
  bool selected = false;
};

/// 3D wireframe / frustum geometry.
struct FrustumCorners {
  Vec3 apex = Vec3::Zero();
  Vec3 top_left = Vec3::Zero();
  Vec3 top_right = Vec3::Zero();
  Vec3 bottom_right = Vec3::Zero();
  Vec3 bottom_left = Vec3::Zero();
  Vec3 up_marker = Vec3::Zero();
};

/// 3D line segment for wireframes (path, frustum, grid, dummies).
struct LineSegment3D {
  Vec3 p0 = Vec3::Zero();
  Vec3 p1 = Vec3::Zero();
  ColorRGBA color{.r = 0.5f, .g = 0.5f, .b = 0.5f, .a = 1.0f};
  float width = 1.0f;
};

/// Ground plane / grid configuration at y = 0 (+Y up).
struct GroundPlaneConfig {
  bool visible = true;
  double y_level = 0.0;
  double extent = 10.0;
  double spacing = 1.0;
  ColorRGBA grid_color{.r = 0.3f, .g = 0.35f, .b = 0.4f, .a = 0.5f};
  ColorRGBA x_axis_color{.r = 0.9f, .g = 0.2f, .b = 0.2f, .a = 0.9f};
  ColorRGBA z_axis_color{.r = 0.2f, .g = 0.4f, .b = 0.9f, .a = 0.9f};
  ColorRGBA y_axis_color{.r = 0.2f, .g = 0.8f, .b = 0.2f, .a = 0.9f};
};

/// 3D dummy scene object (locator, plane, box).
struct Dummy3D {
  std::string name;
  std::string kind;  ///< "locator", "plane", or "box".
  Sophus::SE3d world_from_dummy;
  Vec3 size = Vec3::Ones();
  bool selected = false;
};

/// 3D ray for picking.
struct Ray3D {
  Vec3 origin = Vec3::Zero();
  Vec3 direction = Vec3::UnitZ();
};

/// Hit testing entity kind.
enum class HitType : uint8_t {
  kNone = 0,
  kPoint = 1,
  kCamera = 2,
  kDummy = 3,
};

/// Hit testing result.
struct HitResult {
  HitType type = HitType::kNone;
  int id = -1;
  std::string name;
  double distance = 0.0;
  Vec3 world_pos = Vec3::Zero();
};

/// High-performance projected point for SIMD/fast viewport transforms.
struct ProjectedPoint {
  float x = 0.0f;
  float y = 0.0f;
  float depth = 0.0f;
  uint32_t color = 0xFFFFFFFF;
  int id = 0;
  bool visible = false;
};

/// Performance benchmark report (Requirement 2: 100k points at 60 fps).
struct BenchmarkReport {
  std::size_t num_points = 0;
  int frames = 0;
  double total_ms = 0.0;
  double ms_per_frame = 0.0;
  double fps = 0.0;
  bool meets_60fps = false;
};

/// 3D Viewport engine managing camera navigation, point cloud, camera path, frustum,
/// ground plane, dummies, and shared selection synchronization.
class View3D {
 public:
  explicit View3D(Project* project = nullptr, SelectionModel* selection_model = nullptr);
  ~View3D();

  View3D(const View3D&) = delete;
  View3D& operator=(const View3D&) = delete;
  View3D(View3D&&) noexcept;
  View3D& operator=(View3D&&) noexcept;

  // -------------------------------------------------------------------------
  // Project & SelectionModel binding
  // -------------------------------------------------------------------------
  void set_project(Project* project);
  [[nodiscard]] Project* project() const noexcept {
    return project_;
  }

  void set_selection_model(SelectionModel* selection_model);
  [[nodiscard]] SelectionModel* selection_model() const noexcept {
    return selection_model_;
  }

  /// Reloads points, camera poses, tracks, and dummies from the bound Project.
  void load_from_project();
  void compute_deviations_from_project();

  // -------------------------------------------------------------------------
  // Requirement 1: Orbit / Pan / Zoom & View-From-Camera Navigation
  // -------------------------------------------------------------------------
  void orbit(double delta_yaw_rad, double delta_pitch_rad);
  void pan(double delta_screen_x, double delta_screen_y);
  void zoom(double factor);
  void dolly(double delta_distance);
  void frame_all();
  void frame_selection();

  void set_navigation_mode(NavigationMode mode);
  [[nodiscard]] NavigationMode navigation_mode() const noexcept {
    return nav_mode_;
  }

  void set_view_from_camera(int frame);
  [[nodiscard]] bool is_view_from_camera() const noexcept {
    return nav_mode_ == NavigationMode::kViewFromCamera;
  }
  [[nodiscard]] int view_camera_frame() const noexcept {
    return view_camera_frame_;
  }

  void set_viewport_size(int width, int height);
  [[nodiscard]] int viewport_width() const noexcept {
    return viewport_width_;
  }
  [[nodiscard]] int viewport_height() const noexcept {
    return viewport_height_;
  }

  void set_fov(double fov_vertical_deg);
  [[nodiscard]] double fov() const noexcept {
    return fov_vertical_deg_;
  }

  void set_near_far(double near_plane, double far_plane);
  [[nodiscard]] double near_plane() const noexcept {
    return near_plane_;
  }
  [[nodiscard]] double far_plane() const noexcept {
    return far_plane_;
  }

  [[nodiscard]] Vec3 eye_position() const;
  [[nodiscard]] Vec3 pivot() const noexcept {
    return pivot_;
  }
  void set_pivot(const Vec3& pivot) {
    pivot_ = pivot;
  }
  [[nodiscard]] double camera_distance() const noexcept {
    return camera_distance_;
  }
  void set_camera_distance(double dist) {
    camera_distance_ = std::max(dist, 0.001);
  }
  [[nodiscard]] double camera_yaw() const noexcept {
    return yaw_rad_;
  }
  [[nodiscard]] double camera_pitch() const noexcept {
    return pitch_rad_;
  }
  void set_camera_angles(double yaw_rad, double pitch_rad);

  [[nodiscard]] Sophus::SE3d camera_from_world() const;
  [[nodiscard]] Eigen::Matrix4d view_matrix() const;
  [[nodiscard]] Eigen::Matrix4d projection_matrix() const;
  [[nodiscard]] Eigen::Matrix4d view_projection_matrix() const;

  [[nodiscard]] bool project_to_screen(const Vec3& world_point, Vec2& screen_pos,
                                       double& depth) const;
  [[nodiscard]] Ray3D unproject_ray(const Vec2& screen_pos) const;

  // -------------------------------------------------------------------------
  // Point Cloud & Deviation/Uncertainty Colouring
  // -------------------------------------------------------------------------
  void set_points(std::vector<Point3D> points);
  [[nodiscard]] const std::vector<Point3D>& points() const noexcept {
    return points_;
  }
  [[nodiscard]] std::vector<Point3D>& points_mut() noexcept {
    return points_;
  }
  [[nodiscard]] std::size_t point_count() const noexcept {
    return points_.size();
  }
  [[nodiscard]] const Point3D* find_point(int id) const noexcept;

  void set_point_color_mode(PointColorMode mode);
  [[nodiscard]] PointColorMode point_color_mode() const noexcept {
    return color_mode_;
  }

  void set_deviation_range(double min_dev_px, double max_dev_px);
  [[nodiscard]] double min_deviation() const noexcept {
    return min_dev_px_;
  }
  [[nodiscard]] double max_deviation() const noexcept {
    return max_dev_px_;
  }

  void set_uncertainty_range(double min_unc, double max_unc);
  [[nodiscard]] double min_uncertainty() const noexcept {
    return min_unc_;
  }
  [[nodiscard]] double max_uncertainty() const noexcept {
    return max_unc_;
  }

  void update_colors();

  // -------------------------------------------------------------------------
  // Requirement 2: 100k points at 60 fps
  // -------------------------------------------------------------------------
  void project_points_fast(std::vector<ProjectedPoint>& out_projected) const;
  [[nodiscard]] BenchmarkReport benchmark_render_100k(int frames = 60);

  // -------------------------------------------------------------------------
  // Camera Path & Frustum
  // -------------------------------------------------------------------------
  [[nodiscard]] const std::vector<CameraPathNode>& camera_path() const noexcept {
    return camera_path_;
  }
  [[nodiscard]] const CameraPathNode* camera_path_node(int frame) const noexcept;
  [[nodiscard]] double path_length() const;
  [[nodiscard]] int current_frame() const noexcept {
    return current_frame_;
  }
  void set_current_frame(int frame);

  [[nodiscard]] std::optional<FrustumCorners> frustum_for_frame(int frame,
                                                                double depth = 1.0) const;
  [[nodiscard]] std::optional<FrustumCorners> current_frustum(double depth = 1.0) const;

  [[nodiscard]] std::vector<LineSegment3D> camera_path_lines() const;
  [[nodiscard]] std::vector<LineSegment3D> frustum_lines(int frame, double depth = 1.0) const;
  [[nodiscard]] std::vector<LineSegment3D> current_frustum_lines(double depth = 1.0) const;
  [[nodiscard]] std::vector<LineSegment3D> all_frustum_lines(double depth = 1.0) const;

  // -------------------------------------------------------------------------
  // Ground Plane & Grid
  // -------------------------------------------------------------------------
  [[nodiscard]] GroundPlaneConfig& ground_plane_config() noexcept {
    return ground_config_;
  }
  [[nodiscard]] const GroundPlaneConfig& ground_plane_config() const noexcept {
    return ground_config_;
  }
  void set_ground_plane_visible(bool visible) noexcept {
    ground_config_.visible = visible;
  }
  [[nodiscard]] bool is_ground_plane_visible() const noexcept {
    return ground_config_.visible;
  }
  [[nodiscard]] std::vector<LineSegment3D> ground_plane_lines() const;

  // -------------------------------------------------------------------------
  // Dummies
  // -------------------------------------------------------------------------
  void set_dummies(std::vector<Dummy3D> dummies);
  [[nodiscard]] const std::vector<Dummy3D>& dummies() const noexcept {
    return dummies_;
  }
  [[nodiscard]] const Dummy3D* find_dummy(std::string_view name) const noexcept;
  [[nodiscard]] std::vector<LineSegment3D> dummy_lines(const Dummy3D& dummy) const;
  [[nodiscard]] std::vector<LineSegment3D> all_dummy_lines() const;

  // -------------------------------------------------------------------------
  // Selection Tools Synced with Shared Selection
  // -------------------------------------------------------------------------
  void select_point(int id, bool append = false);
  void deselect_point(int id);
  std::vector<int> box_select_points(double x0, double y0, double x1, double y1,
                                     bool append = false);
  [[nodiscard]] std::vector<int> selected_point_ids() const;
  [[nodiscard]] bool has_selected_points() const;
  void clear_selection();

  void select_camera_frame(int frame);
  [[nodiscard]] std::optional<int> selected_camera_frame() const noexcept {
    return selected_camera_frame_;
  }

  void select_dummy(std::string_view name);
  [[nodiscard]] std::optional<std::string> selected_dummy_name() const noexcept {
    return selected_dummy_name_;
  }

  // -------------------------------------------------------------------------
  // Picking & Hit Testing
  // -------------------------------------------------------------------------
  [[nodiscard]] HitResult hit_test(const Vec2& screen_pos, double tolerance_px = 8.0) const;
  [[nodiscard]] std::optional<int> pick_point(const Vec2& screen_pos,
                                              double tolerance_px = 8.0) const;
  [[nodiscard]] std::optional<int> pick_camera(const Vec2& screen_pos,
                                               double tolerance_px = 12.0) const;
  [[nodiscard]] std::optional<std::string> pick_dummy(const Vec2& screen_pos,
                                                      double tolerance_px = 10.0) const;

  // -------------------------------------------------------------------------
  // Frame Rendering / Rasterization (Verification & Visual tests)
  // -------------------------------------------------------------------------
  void render_frame(std::vector<uint32_t>& color_buffer, std::vector<float>& depth_buffer) const;

  // -------------------------------------------------------------------------
  // Panel Registry Registration
  // -------------------------------------------------------------------------
  [[nodiscard]] static const char* panel_id() noexcept {
    return "pointCloud";
  }
  [[nodiscard]] static LibreCam::PanelRegistry::Descriptor descriptor() {
    return LibreCam::PanelRegistry::Descriptor{.id = "pointCloud", .name = "3D point cloud"};
  }

 private:
  void sync_from_shared_selection();
  void apply_color_mapping(Point3D& pt) const;

  Project* project_ = nullptr;
  SelectionModel* selection_model_ = nullptr;
  bool syncing_selection_ = false;

  // Camera navigation
  NavigationMode nav_mode_ = NavigationMode::kOrbit;
  int view_camera_frame_ = -1;
  int current_frame_ = 0;

  Vec3 pivot_ = Vec3::Zero();
  double yaw_rad_ = 0.0;
  double pitch_rad_ = 0.35;
  double camera_distance_ = 10.0;
  double fov_vertical_deg_ = 50.0;
  double near_plane_ = 0.01;
  double far_plane_ = 2000.0;
  int viewport_width_ = 1280;
  int viewport_height_ = 720;

  // Data
  std::vector<Point3D> points_;
  std::vector<CameraPathNode> camera_path_;
  std::vector<Dummy3D> dummies_;
  GroundPlaneConfig ground_config_;

  // Visual parameters
  PointColorMode color_mode_ = PointColorMode::kDeviation;
  double min_dev_px_ = 0.5;
  double max_dev_px_ = 3.0;
  double min_unc_ = 0.0;
  double max_unc_ = 1.0;

  // Selection state
  std::optional<int> selected_camera_frame_;
  std::optional<std::string> selected_dummy_name_;
};

}  // namespace librecam
