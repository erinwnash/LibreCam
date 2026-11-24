#include "view3d/view3d.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "librecam/alignment.hpp"
#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "model/selection.hpp"

namespace librecam {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kMaxPitch = 1.55;  // ~88.8 degrees to prevent gimbal lock

void bresenham_line(int x0, int y0, int x1, int y1, float z0, float z1, uint32_t color, int width,
                    int height, std::vector<uint32_t>& color_buf, std::vector<float>& depth_buf) {
  const int dx = std::abs(x1 - x0);
  const int dy = -std::abs(y1 - y0);
  const int sx = x0 < x1 ? 1 : -1;
  const int sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;

  const double total_dist = std::hypot(x1 - x0, y1 - y0);
  const double inv_dist = total_dist > 1e-4 ? 1.0 / total_dist : 0.0;

  int cx = x0;
  int cy = y0;

  while (true) {
    if (cx >= 0 && cx < width && cy >= 0 && cy < height) {
      const double d = std::hypot(cx - x0, cy - y0);
      const float t = static_cast<float>(std::clamp(d * inv_dist, 0.0, 1.0));
      const float z = z0 + (z1 - z0) * t;
      const auto idx = static_cast<std::size_t>(cy) * static_cast<std::size_t>(width) +
                       static_cast<std::size_t>(cx);
      if (z < depth_buf[idx]) {
        depth_buf[idx] = z;
        color_buf[idx] = color;
      }
    }
    if (cx == x1 && cy == y1) {
      break;
    }
    const int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      cx += sx;
    }
    if (e2 <= dx) {
      err += dx;
      cy += sy;
    }
  }
}

}  // namespace

View3D::View3D(Project* project, SelectionModel* selection_model)
    : project_(project), selection_model_(selection_model) {
  if (selection_model_ != nullptr) {
    selection_model_->observe([this]() { sync_from_shared_selection(); });
  }
  if (project_ != nullptr) {
    load_from_project();
  }
}

View3D::~View3D() = default;

View3D::View3D(View3D&&) noexcept = default;
View3D& View3D::operator=(View3D&&) noexcept = default;

void View3D::set_project(Project* project) {
  project_ = project;
  if (project_ != nullptr) {
    load_from_project();
  }
}

void View3D::set_selection_model(SelectionModel* selection_model) {
  selection_model_ = selection_model;
  if (selection_model_ != nullptr) {
    selection_model_->observe([this]() { sync_from_shared_selection(); });
    sync_from_shared_selection();
  }
}

void View3D::set_viewport_size(int width, int height) {
  viewport_width_ = std::max(width, 1);
  viewport_height_ = std::max(height, 1);
}

void View3D::set_fov(double fov_vertical_deg) {
  fov_vertical_deg_ = std::clamp(fov_vertical_deg, 5.0, 160.0);
}

void View3D::set_near_far(double near_plane, double far_plane) {
  near_plane_ = std::max(near_plane, 1e-4);
  far_plane_ = std::max(far_plane, near_plane_ + 0.1);
}

void View3D::set_camera_angles(double yaw_rad, double pitch_rad) {
  yaw_rad_ = yaw_rad;
  pitch_rad_ = std::clamp(pitch_rad, -kMaxPitch, kMaxPitch);
}

void View3D::set_current_frame(int frame) {
  current_frame_ = frame;
  if (nav_mode_ == NavigationMode::kViewFromCamera) {
    view_camera_frame_ = frame;
  }
}

void View3D::set_navigation_mode(NavigationMode mode) {
  if (nav_mode_ == mode) {
    return;
  }
  if (mode == NavigationMode::kOrbit && nav_mode_ == NavigationMode::kViewFromCamera) {
    // Transition smoothly from camera view to orbit
    const auto* node = camera_path_node(view_camera_frame_);
    if (node != nullptr) {
      const Vec3 eye = node->position;
      const Vec3 fwd = node->forward;
      pivot_ = eye + fwd * camera_distance_;
      const Vec3 d = (eye - pivot_).normalized();
      pitch_rad_ = std::clamp(std::asin(std::clamp(d.y(), -1.0, 1.0)), -kMaxPitch, kMaxPitch);
      yaw_rad_ = std::atan2(d.x(), d.z());
    }
  }
  nav_mode_ = mode;
}

void View3D::set_view_from_camera(int frame) {
  view_camera_frame_ = frame;
  current_frame_ = frame;
  nav_mode_ = NavigationMode::kViewFromCamera;
}

void View3D::orbit(double delta_yaw_rad, double delta_pitch_rad) {
  if (nav_mode_ == NavigationMode::kViewFromCamera) {
    set_navigation_mode(NavigationMode::kOrbit);
  }
  yaw_rad_ += delta_yaw_rad;
  pitch_rad_ = std::clamp(pitch_rad_ + delta_pitch_rad, -kMaxPitch, kMaxPitch);
}

void View3D::pan(double delta_screen_x, double delta_screen_y) {
  if (nav_mode_ == NavigationMode::kViewFromCamera) {
    set_navigation_mode(NavigationMode::kOrbit);
  }
  const double fov_rad = fov_vertical_deg_ * kDegToRad;
  const double scale =
      2.0 * camera_distance_ * std::tan(fov_rad * 0.5) / static_cast<double>(viewport_height_);

  const Sophus::SE3d c_from_w = camera_from_world();
  const Eigen::Matrix3d r_wc = c_from_w.rotationMatrix();
  const Vec3 cam_right = r_wc.row(0).transpose();
  const Vec3 cam_up = -r_wc.row(1).transpose();

  pivot_ -= cam_right * (delta_screen_x * scale);
  pivot_ += cam_up * (delta_screen_y * scale);
}

void View3D::zoom(double factor) {
  if (factor > 0.0) {
    camera_distance_ = std::clamp(camera_distance_ * factor, 0.001, 100000.0);
  }
}

void View3D::dolly(double delta_distance) {
  camera_distance_ = std::clamp(camera_distance_ + delta_distance, 0.001, 100000.0);
}

void View3D::frame_all() {
  if (points_.empty() && camera_path_.empty()) {
    pivot_ = Vec3::Zero();
    camera_distance_ = 10.0;
    return;
  }

  Vec3 min_pt = Vec3::Constant(std::numeric_limits<double>::infinity());
  Vec3 max_pt = Vec3::Constant(-std::numeric_limits<double>::infinity());

  for (const auto& pt : points_) {
    min_pt = min_pt.cwiseMin(pt.position);
    max_pt = max_pt.cwiseMax(pt.position);
  }
  for (const auto& node : camera_path_) {
    min_pt = min_pt.cwiseMin(node.position);
    max_pt = max_pt.cwiseMax(node.position);
  }

  pivot_ = (min_pt + max_pt) * 0.5;
  const double radius = (max_pt - min_pt).norm() * 0.5;
  const double fov_rad = fov_vertical_deg_ * kDegToRad;
  camera_distance_ = std::max(radius / std::sin(fov_rad * 0.5) * 1.25, 1.0);
}

void View3D::frame_selection() {
  std::vector<Vec3> sel_positions;
  for (const auto& pt : points_) {
    if (pt.selected) {
      sel_positions.push_back(pt.position);
    }
  }
  if (selected_camera_frame_.has_value()) {
    const auto* node = camera_path_node(selected_camera_frame_.value());
    if (node != nullptr) {
      sel_positions.push_back(node->position);
    }
  }
  if (selected_dummy_name_.has_value()) {
    const auto* dummy = find_dummy(selected_dummy_name_.value());
    if (dummy != nullptr) {
      sel_positions.push_back(dummy->world_from_dummy.translation());
    }
  }

  if (sel_positions.empty()) {
    frame_all();
    return;
  }

  Vec3 min_pt = Vec3::Constant(std::numeric_limits<double>::infinity());
  Vec3 max_pt = Vec3::Constant(-std::numeric_limits<double>::infinity());
  for (const auto& pos : sel_positions) {
    min_pt = min_pt.cwiseMin(pos);
    max_pt = max_pt.cwiseMax(pos);
  }

  pivot_ = (min_pt + max_pt) * 0.5;
  const double radius = std::max((max_pt - min_pt).norm() * 0.5, 0.5);
  const double fov_rad = fov_vertical_deg_ * kDegToRad;
  camera_distance_ = std::max(radius / std::sin(fov_rad * 0.5) * 1.5, 1.0);
}

Vec3 View3D::eye_position() const {
  if (nav_mode_ == NavigationMode::kViewFromCamera) {
    const auto* node = camera_path_node(view_camera_frame_);
    if (node != nullptr) {
      return node->position;
    }
  }
  const double cos_pitch = std::cos(pitch_rad_);
  const double sin_pitch = std::sin(pitch_rad_);
  const double cos_yaw = std::cos(yaw_rad_);
  const double sin_yaw = std::sin(yaw_rad_);

  return {pivot_.x() + camera_distance_ * cos_pitch * sin_yaw,
          pivot_.y() + camera_distance_ * sin_pitch,
          pivot_.z() + camera_distance_ * cos_pitch * cos_yaw};
}

Sophus::SE3d View3D::camera_from_world() const {
  if (nav_mode_ == NavigationMode::kViewFromCamera) {
    const auto* node = camera_path_node(view_camera_frame_);
    if (node != nullptr) {
      return node->camera_from_world;
    }
  }

  const Vec3 eye = eye_position();
  Vec3 fwd = (pivot_ - eye).normalized();
  if (fwd.norm() < 1e-6) {
    fwd = Vec3::UnitZ();
  }

  Vec3 up_ref = Vec3::UnitY();
  if (std::abs(fwd.y()) > 0.999) {
    up_ref = Vec3::UnitZ();
  }

  const Vec3 right = (fwd.cross(up_ref)).normalized();
  const Vec3 up = (right.cross(fwd)).normalized();

  // In LibreCam camera space: +X is right, +Y is down, +Z is forward
  Eigen::Matrix3d r_wc;
  r_wc.row(0) = right.transpose();
  r_wc.row(1) = (-up).transpose();
  r_wc.row(2) = fwd.transpose();

  const Vec3 t_wc = -r_wc * eye;
  return {rotation_from_matrix(r_wc), t_wc};
}

Eigen::Matrix4d View3D::view_matrix() const {
  const Sophus::SE3d c_from_w = camera_from_world();
  Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
  m.block<3, 3>(0, 0) = c_from_w.rotationMatrix();
  m.block<3, 1>(0, 3) = c_from_w.translation();
  return m;
}

Eigen::Matrix4d View3D::projection_matrix() const {
  Eigen::Matrix4d m = Eigen::Matrix4d::Zero();
  const auto w_val = static_cast<double>(viewport_width_);
  const auto h_val = static_cast<double>(viewport_height_);

  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;

  if (nav_mode_ == NavigationMode::kViewFromCamera && project_ != nullptr &&
      project_->camera.fx > 0.0) {
    const double pw = project_->camera.image_width > 0
                          ? static_cast<double>(project_->camera.image_width)
                          : w_val;
    const double ph = project_->camera.image_height > 0
                          ? static_cast<double>(project_->camera.image_height)
                          : h_val;
    const double s = std::min(w_val / pw, h_val / ph);
    fx = project_->camera.fx * s;
    fy = project_->camera.fy * s;
    cx = w_val * 0.5 + (project_->camera.cx - pw * 0.5) * s;
    cy = h_val * 0.5 + (project_->camera.cy - ph * 0.5) * s;
  } else {
    const double fov_rad = fov_vertical_deg_ * kDegToRad;
    fy = (h_val * 0.5) / std::tan(fov_rad * 0.5);
    fx = fy;
    cx = w_val * 0.5;
    cy = h_val * 0.5;
  }

  m(0, 0) = 2.0 * fx / w_val;
  m(0, 2) = (2.0 * cx - w_val) / w_val;
  m(1, 1) = 2.0 * fy / h_val;
  m(1, 2) = (2.0 * cy - h_val) / h_val;
  m(2, 2) = (far_plane_ + near_plane_) / (far_plane_ - near_plane_);
  m(2, 3) = -2.0 * far_plane_ * near_plane_ / (far_plane_ - near_plane_);
  m(3, 2) = 1.0;
  return m;
}

Eigen::Matrix4d View3D::view_projection_matrix() const {
  return projection_matrix() * view_matrix();
}

bool View3D::project_to_screen(const Vec3& world_point, Vec2& screen_pos, double& depth) const {
  const Sophus::SE3d c_from_w = camera_from_world();
  const Vec3 cam_pt = c_from_w * world_point;
  depth = cam_pt.z();

  if (depth <= near_plane_ || depth >= far_plane_) {
    return false;
  }

  const auto w_val = static_cast<double>(viewport_width_);
  const auto h_val = static_cast<double>(viewport_height_);

  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;

  if (nav_mode_ == NavigationMode::kViewFromCamera && project_ != nullptr &&
      project_->camera.fx > 0.0) {
    const double pw = project_->camera.image_width > 0
                          ? static_cast<double>(project_->camera.image_width)
                          : w_val;
    const double ph = project_->camera.image_height > 0
                          ? static_cast<double>(project_->camera.image_height)
                          : h_val;
    const double s = std::min(w_val / pw, h_val / ph);
    fx = project_->camera.fx * s;
    fy = project_->camera.fy * s;
    cx = w_val * 0.5 + (project_->camera.cx - pw * 0.5) * s;
    cy = h_val * 0.5 + (project_->camera.cy - ph * 0.5) * s;
  } else {
    const double fov_rad = fov_vertical_deg_ * kDegToRad;
    fy = (h_val * 0.5) / std::tan(fov_rad * 0.5);
    fx = fy;
    cx = w_val * 0.5;
    cy = h_val * 0.5;
  }

  screen_pos.x() = fx * cam_pt.x() / depth + cx;
  screen_pos.y() = fy * cam_pt.y() / depth + cy;

  return (screen_pos.x() >= 0.0 && screen_pos.x() <= w_val && screen_pos.y() >= 0.0 &&
          screen_pos.y() <= h_val);
}

Ray3D View3D::unproject_ray(const Vec2& screen_pos) const {
  const auto w_val = static_cast<double>(viewport_width_);
  const auto h_val = static_cast<double>(viewport_height_);

  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;

  if (nav_mode_ == NavigationMode::kViewFromCamera && project_ != nullptr &&
      project_->camera.fx > 0.0) {
    const double pw = project_->camera.image_width > 0
                          ? static_cast<double>(project_->camera.image_width)
                          : w_val;
    const double ph = project_->camera.image_height > 0
                          ? static_cast<double>(project_->camera.image_height)
                          : h_val;
    const double s = std::min(w_val / pw, h_val / ph);
    fx = project_->camera.fx * s;
    fy = project_->camera.fy * s;
    cx = w_val * 0.5 + (project_->camera.cx - pw * 0.5) * s;
    cy = h_val * 0.5 + (project_->camera.cy - ph * 0.5) * s;
  } else {
    const double fov_rad = fov_vertical_deg_ * kDegToRad;
    fy = (h_val * 0.5) / std::tan(fov_rad * 0.5);
    fx = fy;
    cx = w_val * 0.5;
    cy = h_val * 0.5;
  }

  const Vec3 cam_dir((screen_pos.x() - cx) / fx, (screen_pos.y() - cy) / fy, 1.0);
  const Sophus::SE3d w_from_c = camera_from_world().inverse();

  Ray3D ray;
  ray.origin = w_from_c.translation();
  ray.direction = (w_from_c.rotationMatrix() * cam_dir).normalized();
  return ray;
}

// ---------------------------------------------------------------------------
// Point Cloud & Colouring
// ---------------------------------------------------------------------------

void View3D::set_points(std::vector<Point3D> points) {
  points_ = std::move(points);
  update_colors();
}

const Point3D* View3D::find_point(int id) const noexcept {
  for (const auto& pt : points_) {
    if (pt.id == id) {
      return &pt;
    }
  }
  return nullptr;
}

void View3D::set_point_color_mode(PointColorMode mode) {
  color_mode_ = mode;
  update_colors();
}

void View3D::set_deviation_range(double min_dev_px, double max_dev_px) {
  min_dev_px_ = min_dev_px;
  max_dev_px_ = std::max(max_dev_px, min_dev_px_ + 1e-3);
  update_colors();
}

void View3D::set_uncertainty_range(double min_unc, double max_unc) {
  min_unc_ = min_unc;
  max_unc_ = std::max(max_unc, min_unc_ + 1e-3);
  update_colors();
}

void View3D::apply_color_mapping(Point3D& pt) const {
  if (pt.selected) {
    pt.color = ColorRGBA{0.2f, 1.0f, 1.0f, 1.0f};  // Bright cyan selection
    return;
  }

  switch (color_mode_) {
    case PointColorMode::kDeviation: {
      const double span = std::max(max_dev_px_ - min_dev_px_, 1e-6);
      const float t = static_cast<float>(std::clamp((pt.deviation - min_dev_px_) / span, 0.0, 1.0));
      if (t < 0.5f) {
        const float u = t * 2.0f;
        pt.color = ColorRGBA{
            .r = 0.1f + 0.85f * u,
            .g = 0.85f,
            .b = 0.2f - 0.1f * u,
            .a = 1.0f,
        };
      } else {
        const float u = (t - 0.5f) * 2.0f;
        pt.color = ColorRGBA{
            .r = 0.95f,
            .g = 0.85f - 0.65f * u,
            .b = 0.1f,
            .a = 1.0f,
        };
      }
      break;
    }
    case PointColorMode::kUncertainty: {
      const double span = std::max(max_unc_ - min_unc_, 1e-6);
      const float t = static_cast<float>(std::clamp((pt.uncertainty - min_unc_) / span, 0.0, 1.0));
      pt.color = ColorRGBA{
          .r = 0.1f + 0.85f * t,
          .g = 0.7f - 0.5f * t,
          .b = 0.9f - 0.6f * t,
          .a = 1.0f,
      };
      break;
    }
    case PointColorMode::kSolid: {
      pt.color = ColorRGBA{0.8f, 0.8f, 0.85f, 1.0f};
      break;
    }
    case PointColorMode::kHeight: {
      const float t = static_cast<float>(std::clamp(pt.position.y() * 0.2 + 0.5, 0.0, 1.0));
      pt.color = ColorRGBA{
          .r = 0.2f + 0.6f * t,
          .g = 0.8f - 0.4f * t,
          .b = 0.3f + 0.6f * (1.0f - t),
          .a = 1.0f,
      };
      break;
    }
  }
}

void View3D::update_colors() {
  for (auto& pt : points_) {
    apply_color_mapping(pt);
  }
}

// ---------------------------------------------------------------------------
// Requirement 2: 100k points at 60 fps
// ---------------------------------------------------------------------------

void View3D::project_points_fast(std::vector<ProjectedPoint>& out_projected) const {
  const std::size_t n = points_.size();
  if (out_projected.size() < n) {
    out_projected.resize(n);
  }

  const Sophus::SE3d c_from_w = camera_from_world();
  const Eigen::Matrix3d r = c_from_w.rotationMatrix();
  const Vec3 t = c_from_w.translation();

  const auto w_val = static_cast<double>(viewport_width_);
  const auto h_val = static_cast<double>(viewport_height_);

  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;

  if (nav_mode_ == NavigationMode::kViewFromCamera && project_ != nullptr &&
      project_->camera.fx > 0.0) {
    const double pw = project_->camera.image_width > 0
                          ? static_cast<double>(project_->camera.image_width)
                          : w_val;
    const double ph = project_->camera.image_height > 0
                          ? static_cast<double>(project_->camera.image_height)
                          : h_val;
    const double s = std::min(w_val / pw, h_val / ph);
    fx = project_->camera.fx * s;
    fy = project_->camera.fy * s;
    cx = w_val * 0.5 + (project_->camera.cx - pw * 0.5) * s;
    cy = h_val * 0.5 + (project_->camera.cy - ph * 0.5) * s;
  } else {
    const double fov_rad = fov_vertical_deg_ * kDegToRad;
    fy = (h_val * 0.5) / std::tan(fov_rad * 0.5);
    fx = fy;
    cx = w_val * 0.5;
    cy = h_val * 0.5;
  }

  const double near_val = near_plane_;
  const double far_val = far_plane_;

  const double r00 = r(0, 0);
  const double r01 = r(0, 1);
  const double r02 = r(0, 2);
  const double r10 = r(1, 0);
  const double r11 = r(1, 1);
  const double r12 = r(1, 2);
  const double r20 = r(2, 0);
  const double r21 = r(2, 1);
  const double r22 = r(2, 2);
  const double tx = t.x();
  const double ty = t.y();
  const double tz = t.z();

  for (std::size_t i = 0; i < n; ++i) {
    const auto& pt = points_[i];
    auto& out = out_projected[i];
    out.id = pt.id;
    out.color = pt.color.to_rgba_u32();

    const double px = pt.position.x();
    const double py = pt.position.y();
    const double pz = pt.position.z();

    const double cz = r20 * px + r21 * py + r22 * pz + tz;
    if (cz <= near_val || cz >= far_val) {
      out.visible = false;
      continue;
    }

    const double inv_z = 1.0 / cz;
    const double cx_cam = r00 * px + r01 * py + r02 * pz + tx;
    const double cy_cam = r10 * px + r11 * py + r12 * pz + ty;

    const double sx = fx * cx_cam * inv_z + cx;
    const double sy = fy * cy_cam * inv_z + cy;

    if (sx >= 0.0 && sx <= w_val && sy >= 0.0 && sy <= h_val) {
      out.x = static_cast<float>(sx);
      out.y = static_cast<float>(sy);
      out.depth = static_cast<float>(cz);
      out.visible = true;
    } else {
      out.visible = false;
    }
  }
}

BenchmarkReport View3D::benchmark_render_100k(int frames) {
  constexpr std::size_t kTargetCount = 100000;
  std::vector<Point3D> original_points;
  bool restored = false;

  if (points_.size() < kTargetCount) {
    original_points = std::move(points_);
    restored = true;
    points_.reserve(kTargetCount);
    for (std::size_t i = 0; i < kTargetCount; ++i) {
      Point3D pt;
      pt.id = static_cast<int>(i);
      pt.track_id = static_cast<int>(i);
      const auto di = static_cast<double>(i);
      const double angle = di * 0.01;
      const double radius = 1.0 + static_cast<double>(i % 500) * 0.02;
      pt.position = Vec3(radius * std::cos(angle), static_cast<double>(i % 200) * 0.05 - 5.0,
                         radius * std::sin(angle));
      pt.deviation = 0.1 + static_cast<double>(i % 100) * 0.03;
      apply_color_mapping(pt);
      points_.push_back(pt);
    }
  }

  std::vector<ProjectedPoint> projected_buf;
  projected_buf.resize(points_.size());

  const auto start = std::chrono::steady_clock::now();
  for (int f = 0; f < frames; ++f) {
    orbit(0.005, 0.001);
    project_points_fast(projected_buf);
  }
  const auto end = std::chrono::steady_clock::now();
  const double total_ms = std::chrono::duration<double, std::milli>(end - start).count();
  const double ms_per_frame = total_ms / static_cast<double>(frames);
  const double fps = 1000.0 / std::max(ms_per_frame, 1e-6);

  BenchmarkReport report;
  report.num_points = points_.size();
  report.frames = frames;
  report.total_ms = total_ms;
  report.ms_per_frame = ms_per_frame;
  report.fps = fps;
  report.meets_60fps = (fps >= 60.0);

  if (restored) {
    points_ = std::move(original_points);
  }

  return report;
}

// ---------------------------------------------------------------------------
// Camera Path & Frustum
// ---------------------------------------------------------------------------

const CameraPathNode* View3D::camera_path_node(int frame) const noexcept {
  for (const auto& node : camera_path_) {
    if (node.frame == frame) {
      return &node;
    }
  }
  return nullptr;
}

double View3D::path_length() const {
  if (camera_path_.size() < 2) {
    return 0.0;
  }
  double total = 0.0;
  for (std::size_t i = 1; i < camera_path_.size(); ++i) {
    total += (camera_path_[i].position - camera_path_[i - 1].position).norm();
  }
  return total;
}

std::optional<FrustumCorners> View3D::frustum_for_frame(int frame, double depth) const {
  const auto* node = camera_path_node(frame);
  if (node == nullptr) {
    return std::nullopt;
  }

  FrustumCorners fc;
  const Sophus::SE3d w_from_c = node->camera_from_world.inverse();
  fc.apex = w_from_c.translation();

  const double w_val = (project_ != nullptr && project_->camera.image_width > 0)
                           ? static_cast<double>(project_->camera.image_width)
                           : static_cast<double>(viewport_width_);
  const double h_val = (project_ != nullptr && project_->camera.image_height > 0)
                           ? static_cast<double>(project_->camera.image_height)
                           : static_cast<double>(viewport_height_);

  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;

  if (project_ != nullptr && project_->camera.fx > 0.0) {
    fx = project_->camera.fx;
    fy = project_->camera.fy;
    cx = project_->camera.cx;
    cy = project_->camera.cy;
  } else {
    const double fov_rad = fov_vertical_deg_ * kDegToRad;
    fy = (h_val * 0.5) / std::tan(fov_rad * 0.5);
    fx = fy;
    cx = w_val * 0.5;
    cy = h_val * 0.5;
  }

  const double d = (depth > 0.0) ? depth : 1.0;
  const Vec3 tl_cam((-cx / fx) * d, (-cy / fy) * d, d);
  const Vec3 tr_cam(((w_val - cx) / fx) * d, (-cy / fy) * d, d);
  const Vec3 br_cam(((w_val - cx) / fx) * d, ((h_val - cy) / fy) * d, d);
  const Vec3 bl_cam((-cx / fx) * d, ((h_val - cy) / fy) * d, d);

  const Eigen::Matrix3d r_wc = w_from_c.rotationMatrix();
  fc.top_left = fc.apex + r_wc * tl_cam;
  fc.top_right = fc.apex + r_wc * tr_cam;
  fc.bottom_right = fc.apex + r_wc * br_cam;
  fc.bottom_left = fc.apex + r_wc * bl_cam;

  const Vec3 top_mid = (fc.top_left + fc.top_right) * 0.5;
  const Vec3 up_dir = -r_wc.col(1);
  fc.up_marker = top_mid + up_dir * (0.25 * d);

  return fc;
}

std::optional<FrustumCorners> View3D::current_frustum(double depth) const {
  return frustum_for_frame(current_frame_, depth);
}

std::vector<LineSegment3D> View3D::camera_path_lines() const {
  std::vector<LineSegment3D> lines;
  if (camera_path_.size() < 2) {
    return lines;
  }
  lines.reserve(camera_path_.size() - 1);
  for (std::size_t i = 1; i < camera_path_.size(); ++i) {
    lines.push_back(LineSegment3D{
        .p0 = camera_path_[i - 1].position,
        .p1 = camera_path_[i].position,
        .color = ColorRGBA{0.3f, 0.7f, 1.0f, 0.85f},
        .width = 1.5f,
    });
  }
  return lines;
}

std::vector<LineSegment3D> View3D::frustum_lines(int frame, double depth) const {
  std::vector<LineSegment3D> lines;
  const auto corners_opt = frustum_for_frame(frame, depth);
  if (!corners_opt.has_value()) {
    return lines;
  }

  const auto& fc = corners_opt.value();
  const ColorRGBA color = (frame == current_frame_) ? ColorRGBA{1.0f, 0.85f, 0.15f, 0.95f}
                                                    : ColorRGBA{0.6f, 0.6f, 0.65f, 0.6f};

  // 4 corner rays from apex
  lines.push_back(LineSegment3D{.p0 = fc.apex, .p1 = fc.top_left, .color = color});
  lines.push_back(LineSegment3D{.p0 = fc.apex, .p1 = fc.top_right, .color = color});
  lines.push_back(LineSegment3D{.p0 = fc.apex, .p1 = fc.bottom_right, .color = color});
  lines.push_back(LineSegment3D{.p0 = fc.apex, .p1 = fc.bottom_left, .color = color});

  // 4 perimeter lines
  lines.push_back(LineSegment3D{.p0 = fc.top_left, .p1 = fc.top_right, .color = color});
  lines.push_back(LineSegment3D{.p0 = fc.top_right, .p1 = fc.bottom_right, .color = color});
  lines.push_back(LineSegment3D{.p0 = fc.bottom_right, .p1 = fc.bottom_left, .color = color});
  lines.push_back(LineSegment3D{.p0 = fc.bottom_left, .p1 = fc.top_left, .color = color});

  // Up marker triangle
  const Vec3 top_mid = (fc.top_left + fc.top_right) * 0.5;
  const Vec3 side = (fc.top_right - fc.top_left).normalized() * (0.15 * depth);
  lines.push_back(LineSegment3D{.p0 = top_mid - side, .p1 = fc.up_marker, .color = color});
  lines.push_back(LineSegment3D{.p0 = top_mid + side, .p1 = fc.up_marker, .color = color});

  return lines;
}

std::vector<LineSegment3D> View3D::current_frustum_lines(double depth) const {
  return frustum_lines(current_frame_, depth);
}

std::vector<LineSegment3D> View3D::all_frustum_lines(double depth) const {
  std::vector<LineSegment3D> all;
  for (const auto& node : camera_path_) {
    const auto lines = frustum_lines(node.frame, depth);
    all.insert(all.end(), lines.begin(), lines.end());
  }
  return all;
}

// ---------------------------------------------------------------------------
// Ground Plane & Grid
// ---------------------------------------------------------------------------

std::vector<LineSegment3D> View3D::ground_plane_lines() const {
  std::vector<LineSegment3D> lines;
  if (!ground_config_.visible) {
    return lines;
  }

  const double extent = ground_config_.extent;
  const double spacing = ground_config_.spacing > 0.0 ? ground_config_.spacing : 1.0;
  const double y = ground_config_.y_level;
  const int steps = static_cast<int>(std::ceil(extent / spacing));

  for (int i = -steps; i <= steps; ++i) {
    const double pos = static_cast<double>(i) * spacing;
    // Line parallel to Z
    if (i != 0) {
      lines.push_back(LineSegment3D{
          .p0 = Vec3(pos, y, -extent),
          .p1 = Vec3(pos, y, extent),
          .color = ground_config_.grid_color,
      });
      // Line parallel to X
      lines.push_back(LineSegment3D{
          .p0 = Vec3(-extent, y, pos),
          .p1 = Vec3(extent, y, pos),
          .color = ground_config_.grid_color,
      });
    }
  }

  // Primary ground axes
  lines.push_back(LineSegment3D{
      .p0 = Vec3(0.0, y, 0.0),
      .p1 = Vec3(extent, y, 0.0),
      .color = ground_config_.x_axis_color,
      .width = 2.0f,
  });
  lines.push_back(LineSegment3D{
      .p0 = Vec3(0.0, y, 0.0),
      .p1 = Vec3(0.0, y, extent),
      .color = ground_config_.z_axis_color,
      .width = 2.0f,
  });
  lines.push_back(LineSegment3D{
      .p0 = Vec3(0.0, y, 0.0),
      .p1 = Vec3(0.0, y + extent * 0.5, 0.0),
      .color = ground_config_.y_axis_color,
      .width = 2.0f,
  });

  return lines;
}

// ---------------------------------------------------------------------------
// Dummies
// ---------------------------------------------------------------------------

void View3D::set_dummies(std::vector<Dummy3D> dummies) {
  dummies_ = std::move(dummies);
}

const Dummy3D* View3D::find_dummy(std::string_view name) const noexcept {
  for (const auto& dummy : dummies_) {
    if (dummy.name == name) {
      return &dummy;
    }
  }
  return nullptr;
}

std::vector<LineSegment3D> View3D::dummy_lines(const Dummy3D& dummy) const {
  std::vector<LineSegment3D> lines;
  const ColorRGBA color =
      dummy.selected ? ColorRGBA{0.2f, 1.0f, 1.0f, 1.0f} : ColorRGBA{0.9f, 0.6f, 0.2f, 0.9f};

  const Vec3 origin = dummy.world_from_dummy.translation();
  const Eigen::Matrix3d rot = dummy.world_from_dummy.rotationMatrix();

  if (dummy.kind == "locator") {
    const double sz = std::max(dummy.size.x(), 0.2);
    lines.push_back(LineSegment3D{
        .p0 = origin - rot.col(0) * sz, .p1 = origin + rot.col(0) * sz, .color = color});
    lines.push_back(LineSegment3D{
        .p0 = origin - rot.col(1) * sz, .p1 = origin + rot.col(1) * sz, .color = color});
    lines.push_back(LineSegment3D{
        .p0 = origin - rot.col(2) * sz, .p1 = origin + rot.col(2) * sz, .color = color});
  } else if (dummy.kind == "plane") {
    const double hx = dummy.size.x() * 0.5;
    const double hz = dummy.size.z() * 0.5;
    const Vec3 v0 = origin + rot * Vec3(-hx, 0.0, -hz);
    const Vec3 v1 = origin + rot * Vec3(hx, 0.0, -hz);
    const Vec3 v2 = origin + rot * Vec3(hx, 0.0, hz);
    const Vec3 v3 = origin + rot * Vec3(-hx, 0.0, hz);

    lines.push_back(LineSegment3D{.p0 = v0, .p1 = v1, .color = color});
    lines.push_back(LineSegment3D{.p0 = v1, .p1 = v2, .color = color});
    lines.push_back(LineSegment3D{.p0 = v2, .p1 = v3, .color = color});
    lines.push_back(LineSegment3D{.p0 = v3, .p1 = v0, .color = color});
    lines.push_back(LineSegment3D{.p0 = v0, .p1 = v2, .color = color});
    lines.push_back(LineSegment3D{.p0 = v1, .p1 = v3, .color = color});
  } else {
    // "box" or default cuboid
    const double hx = dummy.size.x() * 0.5;
    const double hy = dummy.size.y() * 0.5;
    const double hz = dummy.size.z() * 0.5;

    std::array<Vec3, 8> corners{};
    int c = 0;
    for (int sx : {-1, 1}) {
      for (int sy : {-1, 1}) {
        for (int sz : {-1, 1}) {
          corners[static_cast<std::size_t>(c++)] = origin + rot * Vec3(sx * hx, sy * hy, sz * hz);
        }
      }
    }

    // 12 edges
    constexpr std::pair<int, int> kEdges[12] = {
        {0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3},
        {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7},
    };
    for (const auto& [i0, i1] : kEdges) {
      lines.push_back(LineSegment3D{
          .p0 = corners[static_cast<std::size_t>(i0)],
          .p1 = corners[static_cast<std::size_t>(i1)],
          .color = color,
      });
    }
  }

  return lines;
}

std::vector<LineSegment3D> View3D::all_dummy_lines() const {
  std::vector<LineSegment3D> all;
  for (const auto& dummy : dummies_) {
    const auto lines = dummy_lines(dummy);
    all.insert(all.end(), lines.begin(), lines.end());
  }
  return all;
}

// ---------------------------------------------------------------------------
// Selection Tools Synced with Shared Selection
// ---------------------------------------------------------------------------

void View3D::select_point(int id, bool append) {
  if (!append) {
    for (auto& pt : points_) {
      pt.selected = (pt.id == id);
    }
  } else {
    for (auto& pt : points_) {
      if (pt.id == id) {
        pt.selected = true;
      }
    }
  }
  update_colors();

  if (selection_model_ != nullptr && !syncing_selection_) {
    syncing_selection_ = true;
    selection_model_->select_point(id);
    syncing_selection_ = false;
  }
}

void View3D::deselect_point(int id) {
  for (auto& pt : points_) {
    if (pt.id == id) {
      pt.selected = false;
    }
  }
  update_colors();
}

std::vector<int> View3D::box_select_points(double x0, double y0, double x1, double y1,
                                           bool append) {
  const double min_x = std::min(x0, x1);
  const double max_x = std::max(x0, x1);
  const double min_y = std::min(y0, y1);
  const double max_y = std::max(y0, y1);

  if (!append) {
    for (auto& pt : points_) {
      pt.selected = false;
    }
  }

  std::vector<int> selected_ids;
  Vec2 screen_pos;
  double depth = 0.0;

  for (auto& pt : points_) {
    if (project_to_screen(pt.position, screen_pos, depth)) {
      if (screen_pos.x() >= min_x && screen_pos.x() <= max_x && screen_pos.y() >= min_y &&
          screen_pos.y() <= max_y) {
        pt.selected = true;
        selected_ids.push_back(pt.id);
      }
    }
  }

  update_colors();

  if (!selected_ids.empty() && selection_model_ != nullptr && !syncing_selection_) {
    syncing_selection_ = true;
    selection_model_->select_point(selected_ids.front());
    syncing_selection_ = false;
  }

  return selected_ids;
}

std::vector<int> View3D::selected_point_ids() const {
  std::vector<int> ids;
  for (const auto& pt : points_) {
    if (pt.selected) {
      ids.push_back(pt.id);
    }
  }
  return ids;
}

bool View3D::has_selected_points() const {
  return std::any_of(points_.begin(), points_.end(), [](const Point3D& pt) { return pt.selected; });
}

void View3D::clear_selection() {
  for (auto& pt : points_) {
    pt.selected = false;
  }
  for (auto& node : camera_path_) {
    node.selected = false;
  }
  for (auto& dummy : dummies_) {
    dummy.selected = false;
  }
  selected_camera_frame_.reset();
  selected_dummy_name_.reset();
  update_colors();

  if (selection_model_ != nullptr && !syncing_selection_) {
    syncing_selection_ = true;
    selection_model_->clear();
    syncing_selection_ = false;
  }
}

void View3D::select_camera_frame(int frame) {
  selected_camera_frame_ = frame;
  current_frame_ = frame;
  for (auto& node : camera_path_) {
    node.selected = (node.frame == frame);
  }
  if (nav_mode_ == NavigationMode::kViewFromCamera) {
    view_camera_frame_ = frame;
  }
  if (selection_model_ != nullptr && !syncing_selection_) {
    syncing_selection_ = true;
    selection_model_->select_frame(frame);
    syncing_selection_ = false;
  }
}

void View3D::select_dummy(std::string_view name) {
  selected_dummy_name_ = std::string(name);
  for (auto& dummy : dummies_) {
    dummy.selected = (dummy.name == name);
  }
}

void View3D::sync_from_shared_selection() {
  if (syncing_selection_ || selection_model_ == nullptr) {
    return;
  }
  syncing_selection_ = true;

  if (selection_model_->selected_point().has_value()) {
    const int pt_id = selection_model_->selected_point().value();
    for (auto& pt : points_) {
      pt.selected = (pt.id == pt_id);
    }
    update_colors();
  } else if (selection_model_->selected_track().has_value()) {
    const int trk_id = selection_model_->selected_track().value();
    for (auto& pt : points_) {
      pt.selected = (pt.track_id == trk_id);
    }
    update_colors();
  } else if (selection_model_->selected_frame().has_value()) {
    const int frame = selection_model_->selected_frame().value();
    selected_camera_frame_ = frame;
    current_frame_ = frame;
    for (auto& node : camera_path_) {
      node.selected = (node.frame == frame);
    }
    if (nav_mode_ == NavigationMode::kViewFromCamera) {
      view_camera_frame_ = frame;
    }
  } else {
    for (auto& pt : points_) {
      pt.selected = false;
    }
    update_colors();
  }

  syncing_selection_ = false;
}

// ---------------------------------------------------------------------------
// Picking & Hit Testing
// ---------------------------------------------------------------------------

HitResult View3D::hit_test(const Vec2& screen_pos, double tolerance_px) const {
  HitResult best;
  best.distance = std::numeric_limits<double>::infinity();

  // 1. Hit test points
  Vec2 proj_pos;
  double depth = 0.0;
  for (const auto& pt : points_) {
    if (project_to_screen(pt.position, proj_pos, depth)) {
      const double dist_px = (proj_pos - screen_pos).norm();
      if (dist_px <= tolerance_px && depth < best.distance) {
        best.type = HitType::kPoint;
        best.id = pt.id;
        best.distance = depth;
        best.world_pos = pt.position;
      }
    }
  }

  // 2. Hit test camera path nodes
  for (const auto& node : camera_path_) {
    if (project_to_screen(node.position, proj_pos, depth)) {
      const double dist_px = (proj_pos - screen_pos).norm();
      if (dist_px <= tolerance_px * 1.5 && depth < best.distance) {
        best.type = HitType::kCamera;
        best.id = node.frame;
        best.distance = depth;
        best.world_pos = node.position;
      }
    }
  }

  // 3. Hit test dummies
  for (const auto& dummy : dummies_) {
    const Vec3 pos = dummy.world_from_dummy.translation();
    if (project_to_screen(pos, proj_pos, depth)) {
      const double dist_px = (proj_pos - screen_pos).norm();
      if (dist_px <= tolerance_px * 1.5 && depth < best.distance) {
        best.type = HitType::kDummy;
        best.id = -1;
        best.name = dummy.name;
        best.distance = depth;
        best.world_pos = pos;
      }
    }
  }

  return best;
}

std::optional<int> View3D::pick_point(const Vec2& screen_pos, double tolerance_px) const {
  int best_id = -1;
  double best_dist = std::numeric_limits<double>::infinity();
  Vec2 proj_pos;
  double depth = 0.0;

  for (const auto& pt : points_) {
    if (project_to_screen(pt.position, proj_pos, depth)) {
      const double dist_px = (proj_pos - screen_pos).norm();
      if (dist_px <= tolerance_px && depth < best_dist) {
        best_dist = depth;
        best_id = pt.id;
      }
    }
  }

  if (best_id >= 0) {
    return best_id;
  }
  return std::nullopt;
}

std::optional<int> View3D::pick_camera(const Vec2& screen_pos, double tolerance_px) const {
  int best_frame = -1;
  double best_dist = std::numeric_limits<double>::infinity();
  Vec2 proj_pos;
  double depth = 0.0;

  for (const auto& node : camera_path_) {
    if (project_to_screen(node.position, proj_pos, depth)) {
      const double dist_px = (proj_pos - screen_pos).norm();
      if (dist_px <= tolerance_px && depth < best_dist) {
        best_dist = depth;
        best_frame = node.frame;
      }
    }
  }

  if (best_frame >= 0) {
    return best_frame;
  }
  return std::nullopt;
}

std::optional<std::string> View3D::pick_dummy(const Vec2& screen_pos, double tolerance_px) const {
  std::string best_name;
  double best_dist = std::numeric_limits<double>::infinity();
  Vec2 proj_pos;
  double depth = 0.0;

  for (const auto& dummy : dummies_) {
    const Vec3 pos = dummy.world_from_dummy.translation();
    if (project_to_screen(pos, proj_pos, depth)) {
      const double dist_px = (proj_pos - screen_pos).norm();
      if (dist_px <= tolerance_px && depth < best_dist) {
        best_dist = depth;
        best_name = dummy.name;
      }
    }
  }

  if (!best_name.empty()) {
    return best_name;
  }
  return std::nullopt;
}

// ---------------------------------------------------------------------------
// Project Sync
// ---------------------------------------------------------------------------

void View3D::load_from_project() {
  if (project_ == nullptr) {
    return;
  }

  // Load points
  points_.clear();
  points_.reserve(project_->points.size());
  for (std::size_t i = 0; i < project_->points.size(); ++i) {
    const auto& entry = project_->points[i];
    Point3D pt;
    pt.id = static_cast<int>(i);
    pt.track_id = entry.track_id;
    pt.position = entry.position;
    pt.deviation = 0.0;
    pt.uncertainty = 0.0;
    pt.selected = false;
    points_.push_back(pt);
  }

  // Load camera trajectory
  camera_path_.clear();
  camera_path_.reserve(project_->poses.size());
  for (const auto& pose : project_->poses) {
    CameraPathNode node;
    node.frame = pose.frame;
    node.camera_from_world = pose.camera_from_world;
    const Sophus::SE3d w_from_c = pose.camera_from_world.inverse();
    node.position = w_from_c.translation();
    node.forward = w_from_c.rotationMatrix().col(2);
    node.up = -w_from_c.rotationMatrix().col(1);
    node.is_keyframe = true;
    node.selected = (pose.frame == current_frame_);
    camera_path_.push_back(node);
  }

  std::sort(camera_path_.begin(), camera_path_.end(),
            [](const CameraPathNode& a, const CameraPathNode& b) { return a.frame < b.frame; });

  if (!camera_path_.empty() && current_frame_ == 0) {
    current_frame_ = camera_path_.front().frame;
    view_camera_frame_ = current_frame_;
  }

  // Load dummies
  const auto project_dummies = dummies_of(*project_);
  dummies_.clear();
  dummies_.reserve(project_dummies.size());
  for (const auto& dummy : project_dummies) {
    Dummy3D d;
    d.name = dummy.name;
    d.kind = dummy.kind;
    d.world_from_dummy = dummy.world_from_dummy;
    d.size = dummy.size;
    d.selected = false;
    dummies_.push_back(d);
  }

  compute_deviations_from_project();
}

void View3D::compute_deviations_from_project() {
  if (project_ == nullptr) {
    return;
  }

  std::unordered_map<int, Sophus::SE3d> poses_by_frame;
  for (const auto& p : project_->poses) {
    poses_by_frame[p.frame] = p.camera_from_world;
  }

  std::unordered_map<int, const Track*> tracks_by_id;
  for (const auto& t : project_->tracks) {
    tracks_by_id[t.id] = &t;
  }

  Intrinsics k;
  k.fx = project_->camera.fx > 0.0 ? project_->camera.fx : 1000.0;
  k.fy = project_->camera.fy > 0.0 ? project_->camera.fy : 1000.0;
  k.cx = project_->camera.cx > 0.0 ? project_->camera.cx : 640.0;
  k.cy = project_->camera.cy > 0.0 ? project_->camera.cy : 360.0;

  for (auto& pt : points_) {
    const auto it = tracks_by_id.find(pt.track_id);
    if (it == tracks_by_id.end() || it->second->observations.empty()) {
      continue;
    }
    const auto& track = *it->second;
    double sum_sq_err = 0.0;
    std::size_t valid_obs = 0;
    std::vector<Vec3> ray_dirs;

    for (const auto& obs : track.observations) {
      const auto pose_it = poses_by_frame.find(obs.frame);
      if (pose_it == poses_by_frame.end()) {
        continue;
      }
      const Pose pose{.camera_from_world = pose_it->second};
      const auto proj = ::librecam::project(pose, k, pt.position);
      if (proj.has_value()) {
        const double err = (obs.uv - proj.value()).norm();
        sum_sq_err += err * err;
        ++valid_obs;
      }
      const Vec3 cam_pos = pose_it->second.inverse().translation();
      ray_dirs.push_back((pt.position - cam_pos).normalized());
    }

    if (valid_obs > 0) {
      pt.deviation = std::sqrt(sum_sq_err / static_cast<double>(valid_obs));
    }

    // Estimate uncertainty from ray angle parallax
    double max_parallax = 0.0;
    for (std::size_t i = 0; i < ray_dirs.size(); ++i) {
      for (std::size_t j = i + 1; j < ray_dirs.size(); ++j) {
        const double dot = std::clamp(ray_dirs[i].dot(ray_dirs[j]), -1.0, 1.0);
        const double angle = std::acos(dot);
        if (angle > max_parallax) {
          max_parallax = angle;
        }
      }
    }
    pt.uncertainty = 1.0 / (std::max(max_parallax, 0.02) * 5.0);
  }

  update_colors();
}

// ---------------------------------------------------------------------------
// Software Rasterization for Verification
// ---------------------------------------------------------------------------

void View3D::render_frame(std::vector<uint32_t>& color_buffer,
                          std::vector<float>& depth_buffer) const {
  const int w = viewport_width_;
  const int h = viewport_height_;
  const auto total_pixels = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);

  if (color_buffer.size() < total_pixels) {
    color_buffer.resize(total_pixels);
  }
  if (depth_buffer.size() < total_pixels) {
    depth_buffer.resize(total_pixels);
  }

  // Clear buffers
  constexpr uint32_t kBgColor = 0xFF181818;  // Dark background
  std::fill(color_buffer.begin(), color_buffer.end(), kBgColor);
  std::fill(depth_buffer.begin(), depth_buffer.end(), static_cast<float>(far_plane_));

  // Render ground plane
  const auto grid_lines = ground_plane_lines();
  for (const auto& line : grid_lines) {
    Vec2 s0;
    double d0 = 0.0;
    Vec2 s1;
    double d1 = 0.0;
    if (project_to_screen(line.p0, s0, d0) && project_to_screen(line.p1, s1, d1)) {
      bresenham_line(static_cast<int>(s0.x()), static_cast<int>(s0.y()), static_cast<int>(s1.x()),
                     static_cast<int>(s1.y()), static_cast<float>(d0), static_cast<float>(d1),
                     line.color.to_rgba_u32(), w, h, color_buffer, depth_buffer);
    }
  }

  // Render camera path
  const auto path_lines = camera_path_lines();
  for (const auto& line : path_lines) {
    Vec2 s0;
    double d0 = 0.0;
    Vec2 s1;
    double d1 = 0.0;
    if (project_to_screen(line.p0, s0, d0) && project_to_screen(line.p1, s1, d1)) {
      bresenham_line(static_cast<int>(s0.x()), static_cast<int>(s0.y()), static_cast<int>(s1.x()),
                     static_cast<int>(s1.y()), static_cast<float>(d0), static_cast<float>(d1),
                     line.color.to_rgba_u32(), w, h, color_buffer, depth_buffer);
    }
  }

  // Render current camera frustum
  const auto frust_lines = current_frustum_lines();
  for (const auto& line : frust_lines) {
    Vec2 s0;
    double d0 = 0.0;
    Vec2 s1;
    double d1 = 0.0;
    if (project_to_screen(line.p0, s0, d0) && project_to_screen(line.p1, s1, d1)) {
      bresenham_line(static_cast<int>(s0.x()), static_cast<int>(s0.y()), static_cast<int>(s1.x()),
                     static_cast<int>(s1.y()), static_cast<float>(d0), static_cast<float>(d1),
                     line.color.to_rgba_u32(), w, h, color_buffer, depth_buffer);
    }
  }

  // Render dummies
  const auto d_lines = all_dummy_lines();
  for (const auto& line : d_lines) {
    Vec2 s0;
    double d0 = 0.0;
    Vec2 s1;
    double d1 = 0.0;
    if (project_to_screen(line.p0, s0, d0) && project_to_screen(line.p1, s1, d1)) {
      bresenham_line(static_cast<int>(s0.x()), static_cast<int>(s0.y()), static_cast<int>(s1.x()),
                     static_cast<int>(s1.y()), static_cast<float>(d0), static_cast<float>(d1),
                     line.color.to_rgba_u32(), w, h, color_buffer, depth_buffer);
    }
  }

  // Render points
  Vec2 pt_screen;
  double pt_depth = 0.0;
  for (const auto& pt : points_) {
    if (project_to_screen(pt.position, pt_screen, pt_depth)) {
      const int px = static_cast<int>(pt_screen.x());
      const int py = static_cast<int>(pt_screen.y());
      const int radius = pt.selected ? 2 : 1;
      const uint32_t col = pt.color.to_rgba_u32();

      for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
          const int x = px + dx;
          const int y = py + dy;
          if (x >= 0 && x < w && y >= 0 && y < h) {
            const auto idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(w) +
                             static_cast<std::size_t>(x);
            if (static_cast<float>(pt_depth) < depth_buffer[idx]) {
              depth_buffer[idx] = static_cast<float>(pt_depth);
              color_buffer[idx] = col;
            }
          }
        }
      }
    }
  }
}

}  // namespace librecam
