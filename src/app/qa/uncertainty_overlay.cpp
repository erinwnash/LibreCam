#include "qa/uncertainty_overlay.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <numbers>
#include <sstream>

namespace librecam {

namespace {

// Appended to any label whose covariance was guessed rather than taken from the solver.
constexpr const char* kEstimatedTag = " (estimated)";

std::string format_double(double val, int precision = 2) {
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(precision) << val;
  return ss.str();
}

std::string format_scale(double scale) {
  if (std::abs(scale - std::round(scale)) < 1e-4) {
    return std::to_string(static_cast<int>(std::round(scale))) + ".0";
  }
  return format_double(scale, 1);
}

}  // namespace

// ===========================================================================
// Geometry Helpers
// ===========================================================================

std::vector<LibreCam::Point2> compute_ellipse_contour_2d(const LibreCam::Point2& center,
                                                         const Eigen::Matrix2d& cov, double scale,
                                                         int segments) {
  if (segments < 3) {
    segments = 32;
  }

  const double sxx = std::max(0.0, cov(0, 0));
  const double syy = std::max(0.0, cov(1, 1));
  const double sxy = cov(0, 1);

  const double diff = (sxx - syy) * 0.5;
  const double delta = std::sqrt(std::max(0.0, diff * diff + sxy * sxy));
  const double l1 = (sxx + syy) * 0.5 + delta;
  const double l2 = std::max(0.0, (sxx + syy) * 0.5 - delta);

  const double a = scale * std::sqrt(std::max(0.0, l1));
  const double b = scale * std::sqrt(std::max(0.0, l2));

  if (a < 1e-6 && b < 1e-6) {
    return {};
  }

  const double theta = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
  const double cos_th = std::cos(theta);
  const double sin_th = std::sin(theta);

  std::vector<LibreCam::Point2> contour;
  contour.reserve(static_cast<std::size_t>(segments) + 1);

  for (int i = 0; i <= segments; ++i) {
    const double phi =
        2.0 * std::numbers::pi * static_cast<double>(i) / static_cast<double>(segments);
    const double u = a * std::cos(phi);
    const double v = b * std::sin(phi);

    LibreCam::Point2 pt{.x = center.x + u * cos_th - v * sin_th,
                        .y = center.y + u * sin_th + v * cos_th};
    contour.push_back(pt);
  }

  return contour;
}

std::vector<LineSegment3D> compute_ellipsoid_lines_3d(const Vec3& center,
                                                      const Eigen::Matrix3d& cov, double scale,
                                                      const ColorRGBA& color, int segments) {
  if (segments < 4) {
    segments = 24;
  }

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
  if (es.info() != Eigen::Success) {
    return {};
  }

  const auto& ev = es.eigenvalues();
  const auto& evec = es.eigenvectors();

  const double r0 = scale * std::sqrt(std::max(0.0, ev(0)));
  const double r1 = scale * std::sqrt(std::max(0.0, ev(1)));
  const double r2 = scale * std::sqrt(std::max(0.0, ev(2)));

  if (r0 < 1e-6 && r1 < 1e-6 && r2 < 1e-6) {
    return {};
  }

  const Vec3 v0 = evec.col(0);
  const Vec3 v1 = evec.col(1);
  const Vec3 v2 = evec.col(2);

  std::vector<LineSegment3D> lines;
  lines.reserve(static_cast<std::size_t>(segments) * 3);

  auto add_plane_circle = [&](double ra, const Vec3& va, double rb, const Vec3& vb) {
    Vec3 prev = center + ra * va;
    for (int i = 1; i <= segments; ++i) {
      const double phi =
          2.0 * std::numbers::pi * static_cast<double>(i) / static_cast<double>(segments);
      const Vec3 curr = center + ra * std::cos(phi) * va + rb * std::sin(phi) * vb;
      lines.push_back(LineSegment3D{.p0 = prev, .p1 = curr, .color = color, .width = 1.0f});
      prev = curr;
    }
  };

  add_plane_circle(r0, v0, r1, v1);
  add_plane_circle(r0, v0, r2, v2);
  add_plane_circle(r1, v1, r2, v2);

  return lines;
}

// ===========================================================================
// PointUncertaintyOverlay2D
// ===========================================================================

PointUncertaintyOverlay2D::PointUncertaintyOverlay2D(double scale) : scale_(scale) {
  // Requirement 1: Off by default; toggled per overlay
  setVisible(false);
}

PointUncertaintyOverlay2D::PointUncertaintyOverlay2D(std::vector<PointUncertainty2D> items,
                                                     double scale)
    : items_(std::move(items)), scale_(scale) {
  // Requirement 1: Off by default; toggled per overlay
  setVisible(false);
}

PointUncertaintyOverlay2D::PointUncertaintyOverlay2D(const Project& project,
                                                     const CovarianceResult* cov, int frame,
                                                     double scale)
    : scale_(scale), frame_(frame) {
  // Requirement 1: Off by default; toggled per overlay
  setVisible(false);
  load_from_project(project, cov, frame);
}

void PointUncertaintyOverlay2D::load_from_project(const Project& project,
                                                  const CovarianceResult* cov, int frame) {
  items_.clear();
  frame_ = frame;

  // Find camera pose for this frame
  const auto pose_it = std::ranges::find_if(
      project.poses, [frame](const FramePose& fp) { return fp.frame == frame; });
  if (pose_it == project.poses.end()) {
    return;
  }

  const Sophus::SE3d& c_from_w = pose_it->camera_from_world;
  const Eigen::Matrix3d r = c_from_w.rotationMatrix();
  const Vec3 t = c_from_w.translation();

  const double fx = (project.camera.fx > 0.0) ? project.camera.fx : 1000.0;
  const double fy = (project.camera.fy > 0.0) ? project.camera.fy : fx;
  const double cx = (project.camera.cx > 0.0)
                        ? project.camera.cx
                        : (static_cast<double>(project.camera.image_width) * 0.5);
  const double cy = (project.camera.cy > 0.0)
                        ? project.camera.cy
                        : (static_cast<double>(project.camera.image_height) * 0.5);

  // Map 3D points by track_id
  std::map<int, std::size_t> point_indices;
  for (std::size_t i = 0; i < project.points.size(); ++i) {
    point_indices[project.points[i].track_id] = i;
  }

  // Find observations for this frame
  for (const auto& track : project.tracks) {
    const auto obs_it = std::ranges::find_if(
        track.observations, [frame](const Observation& obs) { return obs.frame == frame; });
    if (obs_it == track.observations.end()) {
      continue;
    }

    const auto pt_it = point_indices.find(track.id);
    if (pt_it == point_indices.end()) {
      continue;
    }

    const std::size_t pt_idx = pt_it->second;
    const Vec3& p_world = project.points[pt_idx].position;
    const Vec3 p_cam = r * p_world + t;
    if (p_cam.z() <= 0.001) {
      continue;
    }

    const double inv_z = 1.0 / p_cam.z();
    const double inv_z2 = inv_z * inv_z;

    // Jacobian of pinhole projection w.r.t camera coordinates: 2x3
    Eigen::Matrix<double, 2, 3> j_cam;
    j_cam(0, 0) = fx * inv_z;
    j_cam(0, 1) = 0.0;
    j_cam(0, 2) = -fx * p_cam.x() * inv_z2;

    j_cam(1, 0) = 0.0;
    j_cam(1, 1) = fy * inv_z;
    j_cam(1, 2) = -fy * p_cam.y() * inv_z2;

    // Jacobian w.r.t world coordinates: 2x3
    const Eigen::Matrix<double, 2, 3> j_world = j_cam * r;

    // 3D covariance matrix
    Eigen::Matrix3d cov_3d = Eigen::Matrix3d::Identity() * 0.01;
    bool estimated = true;
    if (cov != nullptr && pt_idx < cov->points.size()) {
      cov_3d = cov->points[pt_idx];
      estimated = false;
    } else {
      // Parallax-based physical depth uncertainty estimate
      const double depth = p_cam.z();
      constexpr double kParallaxRad = 0.087;  // ~5 deg default baseline
      const double sigma_depth = (1.0 * depth) / (fx * kParallaxRad);
      const double sigma_lat = (1.0 * depth) / fx;
      const Vec3 view_dir = (p_world - c_from_w.inverse().translation()).normalized();
      cov_3d =
          (sigma_depth * sigma_depth) * (view_dir * view_dir.transpose()) +
          (sigma_lat * sigma_lat) * (Eigen::Matrix3d::Identity() - view_dir * view_dir.transpose());
    }

    // 2D image pixel covariance: J * Sigma_3D * J^T
    Eigen::Matrix2d cov_2d = j_world * cov_3d * j_world.transpose();

    // Floor variance to 0.25 px^2 for visibility; a floored value is no longer the solver's.
    if (cov_2d(0, 0) < 0.25 || cov_2d(1, 1) < 0.25) {
      estimated = true;
    }
    cov_2d(0, 0) = std::max(cov_2d(0, 0), 0.25);
    cov_2d(1, 1) = std::max(cov_2d(1, 1), 0.25);

    PointUncertainty2D item;
    item.track_id = track.id;
    item.position =
        LibreCam::Point2{.x = fx * p_cam.x() * inv_z + cx, .y = fy * p_cam.y() * inv_z + cy};
    item.covariance = cov_2d;
    item.estimated = estimated;
    items_.push_back(std::move(item));
  }
}

void PointUncertaintyOverlay2D::draw(const LibreCam::OverlayContext&,
                                     std::vector<LibreCam::DrawCommand>& out) const {
  if (!visible()) {
    return;
  }

  // Draw overlay badge / legend
  if (!items_.empty()) {
    LibreCam::DrawCommand badge;
    badge.kind = LibreCam::DrawKind::kLabel;
    badge.a = LibreCam::Point2{.x = 20.0, .y = 30.0};
    badge.colour = colour_;
    badge.text = "[Point Uncertainty: " + format_scale(scale_) +
                 "σ confidence interval (statistical bound, not measured error)]";
    out.push_back(std::move(badge));
  }

  for (const auto& item : items_) {
    const auto contour = compute_ellipse_contour_2d(item.position, item.covariance, scale_, 32);
    if (contour.size() < 2) {
      continue;
    }

    // Ellipse boundary lines
    for (std::size_t i = 0; i + 1 < contour.size(); ++i) {
      LibreCam::DrawCommand line;
      line.kind = LibreCam::DrawKind::kLine;
      line.a = contour[i];
      line.b = contour[i + 1];
      line.colour = colour_;
      out.push_back(std::move(line));
    }

    // Principal axes info
    const double sxx = std::max(0.0, item.covariance(0, 0));
    const double syy = std::max(0.0, item.covariance(1, 1));
    const double sxy = item.covariance(0, 1);
    const double diff = (sxx - syy) * 0.5;
    const double delta = std::sqrt(std::max(0.0, diff * diff + sxy * sxy));
    const double l1 = (sxx + syy) * 0.5 + delta;
    const double a = scale_ * std::sqrt(std::max(0.0, l1));

    // Label: Requirement 2: Scaled and labelled so they cannot be mistaken for measured error
    LibreCam::DrawCommand label;
    label.kind = LibreCam::DrawKind::kLabel;
    label.a = LibreCam::Point2{.x = item.position.x + a + 4.0, .y = item.position.y};
    label.colour = colour_;
    if (!item.label.empty()) {
      label.text =
          item.label + " [uncert " + format_scale(scale_) + "σ: ±" + format_double(a, 2) + " px]";
    } else {
      label.text = "Pt #" + std::to_string(item.track_id) + " uncert (" + format_scale(scale_) +
                   "σ): ±" + format_double(a, 2) + " px";
    }
    if (item.estimated) {
      label.text += kEstimatedTag;
    }
    out.push_back(std::move(label));
  }
}

std::optional<LibreCam::Hit> PointUncertaintyOverlay2D::hitTest(
    const LibreCam::Point2& point, double tolerance_px, const LibreCam::OverlayContext&) const {
  if (!visible()) {
    return std::nullopt;
  }

  for (const auto& item : items_) {
    const double sxx = std::max(0.0, item.covariance(0, 0));
    const double syy = std::max(0.0, item.covariance(1, 1));
    const double sxy = item.covariance(0, 1);
    const double diff = (sxx - syy) * 0.5;
    const double delta = std::sqrt(std::max(0.0, diff * diff + sxy * sxy));
    const double l1 = (sxx + syy) * 0.5 + delta;
    const double l2 = std::max(0.0, (sxx + syy) * 0.5 - delta);

    const double a = scale_ * std::sqrt(std::max(0.0, l1));
    const double b = scale_ * std::sqrt(std::max(0.0, l2));
    if (a < 1e-4) {
      continue;
    }

    const double theta = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
    const double dx = point.x - item.position.x;
    const double dy = point.y - item.position.y;
    const double cos_th = std::cos(theta);
    const double sin_th = std::sin(theta);

    const double u = dx * cos_th + dy * sin_th;
    const double v = -dx * sin_th + dy * cos_th;

    const double norm_r =
        std::sqrt((u * u) / (a * a) + (v * v) / (std::max(b, 1e-4) * std::max(b, 1e-4)));
    const double dist_px = std::abs(norm_r - 1.0) * a;

    if (norm_r <= 1.0 || dist_px <= tolerance_px) {
      return LibreCam::Hit{
          .overlayId = id(),
          .itemId = "track_" + std::to_string(item.track_id),
          .handleId = "",
          .distancePx = dist_px,
      };
    }
  }

  return std::nullopt;
}

// ===========================================================================
// CameraUncertaintyOverlay2D
// ===========================================================================

CameraUncertaintyOverlay2D::CameraUncertaintyOverlay2D(double scale) : scale_(scale) {
  // Requirement 1: Off by default; toggled per overlay
  setVisible(false);
}

CameraUncertaintyOverlay2D::CameraUncertaintyOverlay2D(std::vector<CameraUncertainty2D> items,
                                                       double scale)
    : items_(std::move(items)), scale_(scale) {
  // Requirement 1: Off by default; toggled per overlay
  setVisible(false);
}

CameraUncertaintyOverlay2D::CameraUncertaintyOverlay2D(const Project& project, int frame,
                                                       double scale)
    : scale_(scale), frame_(frame) {
  // Requirement 1: Off by default; toggled per overlay
  setVisible(false);
  load_from_project(project, frame);
}

void CameraUncertaintyOverlay2D::load_from_project(const Project& project, int frame) {
  items_.clear();
  frame_ = frame;

  const auto pose_it = std::ranges::find_if(
      project.poses, [frame](const FramePose& fp) { return fp.frame == frame; });
  if (pose_it == project.poses.end()) {
    return;
  }

  const double cx = (project.camera.cx > 0.0)
                        ? project.camera.cx
                        : (static_cast<double>(project.camera.image_width) * 0.5);
  const double cy = (project.camera.cy > 0.0)
                        ? project.camera.cy
                        : (static_cast<double>(project.camera.image_height) * 0.5);

  // Estimate camera pointing/position uncertainty in image pixels
  CameraUncertainty2D item;
  item.frame = frame;
  item.center = LibreCam::Point2{.x = cx, .y = cy};

  // Base pointing variance from project observation density
  const std::size_t n_obs = project.tracks.size();
  const double sigma_cam_px = 1.5 / std::sqrt(std::max<double>(1.0, static_cast<double>(n_obs)));
  item.covariance = Eigen::Matrix2d::Identity() * (sigma_cam_px * sigma_cam_px);
  item.estimated = true;  // No solver covariance feeds the camera overlays.
  items_.push_back(std::move(item));
}

void CameraUncertaintyOverlay2D::draw(const LibreCam::OverlayContext&,
                                      std::vector<LibreCam::DrawCommand>& out) const {
  if (!visible()) {
    return;
  }

  if (!items_.empty()) {
    LibreCam::DrawCommand badge;
    badge.kind = LibreCam::DrawKind::kLabel;
    badge.a = LibreCam::Point2{.x = 20.0, .y = 50.0};
    badge.colour = colour_;
    badge.text = "[Camera Pose Uncertainty: " + format_scale(scale_) +
                 "σ pointing bounds (not measured error)]";
    out.push_back(std::move(badge));
  }

  for (const auto& item : items_) {
    const auto contour = compute_ellipse_contour_2d(item.center, item.covariance, scale_, 32);
    if (contour.size() < 2) {
      continue;
    }

    for (std::size_t i = 0; i + 1 < contour.size(); ++i) {
      LibreCam::DrawCommand line;
      line.kind = LibreCam::DrawKind::kLine;
      line.a = contour[i];
      line.b = contour[i + 1];
      line.colour = colour_;
      out.push_back(std::move(line));
    }

    // Crosshair through camera center
    const double a = scale_ * std::sqrt(std::max(0.0, item.covariance(0, 0)));
    LibreCam::DrawCommand ch_h;
    ch_h.kind = LibreCam::DrawKind::kLine;
    ch_h.a = LibreCam::Point2{.x = item.center.x - a * 1.3, .y = item.center.y};
    ch_h.b = LibreCam::Point2{.x = item.center.x + a * 1.3, .y = item.center.y};
    ch_h.colour = colour_;
    out.push_back(std::move(ch_h));

    LibreCam::DrawCommand ch_v;
    ch_v.kind = LibreCam::DrawKind::kLine;
    ch_v.a = LibreCam::Point2{.x = item.center.x, .y = item.center.y - a * 1.3};
    ch_v.b = LibreCam::Point2{.x = item.center.x, .y = item.center.y + a * 1.3};
    ch_v.colour = colour_;
    out.push_back(std::move(ch_v));

    // Label: Requirement 2: Scaled and labelled so they cannot be mistaken for measured error
    LibreCam::DrawCommand label;
    label.kind = LibreCam::DrawKind::kLabel;
    label.a = LibreCam::Point2{.x = item.center.x + a * 1.3 + 6.0, .y = item.center.y};
    label.colour = colour_;
    if (!item.label.empty()) {
      label.text =
          item.label + " [uncert " + format_scale(scale_) + "σ: ±" + format_double(a, 2) + " px]";
    } else {
      label.text = "Camera #" + std::to_string(item.frame) + " pose uncert (" +
                   format_scale(scale_) + "σ): ±" + format_double(a, 2) + " px";
    }
    if (item.estimated) {
      label.text += kEstimatedTag;
    }
    out.push_back(std::move(label));
  }
}

std::optional<LibreCam::Hit> CameraUncertaintyOverlay2D::hitTest(
    const LibreCam::Point2& point, double tolerance_px, const LibreCam::OverlayContext&) const {
  if (!visible()) {
    return std::nullopt;
  }

  for (const auto& item : items_) {
    const double a = scale_ * std::sqrt(std::max(0.0, item.covariance(0, 0)));
    const double dx = point.x - item.center.x;
    const double dy = point.y - item.center.y;
    const double dist = std::hypot(dx, dy);

    if (dist <= a || std::abs(dist - a) <= tolerance_px) {
      return LibreCam::Hit{
          .overlayId = id(),
          .itemId = "camera_frame_" + std::to_string(item.frame),
          .handleId = "",
          .distancePx = std::abs(dist - a),
      };
    }
  }

  return std::nullopt;
}

// ===========================================================================
// PointUncertaintyOverlay3D
// ===========================================================================

PointUncertaintyOverlay3D::PointUncertaintyOverlay3D(double scale) : scale_(scale) {
  // Requirement 1: Off by default
}

PointUncertaintyOverlay3D::PointUncertaintyOverlay3D(std::vector<PointUncertainty3D> items,
                                                     double scale)
    : items_(std::move(items)), scale_(scale) {
  // Requirement 1: Off by default
}

PointUncertaintyOverlay3D::PointUncertaintyOverlay3D(const Project& project,
                                                     const CovarianceResult* cov, double scale)
    : scale_(scale) {
  // Requirement 1: Off by default
  load_from_project(project, cov);
}

void PointUncertaintyOverlay3D::load_from_project(const Project& project,
                                                  const CovarianceResult* cov) {
  items_.clear();

  for (std::size_t i = 0; i < project.points.size(); ++i) {
    const auto& pt = project.points[i];
    PointUncertainty3D item;
    item.point_id = static_cast<int>(i);
    item.track_id = pt.track_id;
    item.position = pt.position;

    if (cov != nullptr && i < cov->points.size()) {
      item.covariance = cov->points[i];
    } else {
      // Approximate physical baseline covariance
      item.covariance = Eigen::Matrix3d::Identity() * 0.0025;
      item.estimated = true;
    }

    items_.push_back(std::move(item));
  }
}

std::vector<LineSegment3D> PointUncertaintyOverlay3D::generate_lines(int segments) const {
  if (!visible_) {
    return {};
  }

  std::vector<LineSegment3D> lines;
  for (const auto& item : items_) {
    auto sub = compute_ellipsoid_lines_3d(item.position, item.covariance, scale_, color_, segments);
    lines.insert(lines.end(), sub.begin(), sub.end());
  }

  return lines;
}

std::vector<Annotation3D> PointUncertaintyOverlay3D::labels() const {
  if (!visible_) {
    return {};
  }

  std::vector<Annotation3D> out;
  out.reserve(items_.size());

  for (const auto& item : items_) {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(item.covariance);
    const double max_ev = (es.info() == Eigen::Success) ? es.eigenvalues().maxCoeff() : 0.01;
    const double radius = scale_ * std::sqrt(std::max(0.0, max_ev));

    Annotation3D ann;
    ann.position = item.position + Vec3(radius, 0.0, 0.0);
    ann.color = color_;
    if (!item.label.empty()) {
      ann.text = item.label + " [uncert " + format_scale(scale_) + "σ: ±" +
                 format_double(radius, 3) + " m]";
    } else {
      ann.text = "Pt #" + std::to_string(item.track_id) + " uncert (" + format_scale(scale_) +
                 "σ): ±" + format_double(radius, 3) + " m";
    }
    if (item.estimated) {
      ann.text += kEstimatedTag;
    }
    out.push_back(std::move(ann));
  }

  return out;
}

// ===========================================================================
// CameraUncertaintyOverlay3D
// ===========================================================================

CameraUncertaintyOverlay3D::CameraUncertaintyOverlay3D(double scale) : scale_(scale) {
  // Requirement 1: Off by default
}

CameraUncertaintyOverlay3D::CameraUncertaintyOverlay3D(std::vector<CameraUncertainty3D> items,
                                                       double scale)
    : items_(std::move(items)), scale_(scale) {
  // Requirement 1: Off by default
}

CameraUncertaintyOverlay3D::CameraUncertaintyOverlay3D(const Project& project, double scale)
    : scale_(scale) {
  // Requirement 1: Off by default
  load_from_project(project);
}

void CameraUncertaintyOverlay3D::load_from_project(const Project& project) {
  items_.clear();

  for (const auto& pose : project.poses) {
    CameraUncertainty3D item;
    item.frame = pose.frame;
    item.position = pose.camera_from_world.inverse().translation();

    // Default physical camera pose position covariance (e.g. 2 cm std dev)
    item.position_covariance = Eigen::Matrix3d::Identity() * (0.02 * 0.02);
    item.estimated = true;
    items_.push_back(std::move(item));
  }
}

std::vector<LineSegment3D> CameraUncertaintyOverlay3D::generate_lines(int segments) const {
  if (!visible_) {
    return {};
  }

  std::vector<LineSegment3D> lines;
  for (const auto& item : items_) {
    auto sub = compute_ellipsoid_lines_3d(item.position, item.position_covariance, scale_, color_,
                                          segments);
    lines.insert(lines.end(), sub.begin(), sub.end());
  }

  return lines;
}

std::vector<Annotation3D> CameraUncertaintyOverlay3D::labels() const {
  if (!visible_) {
    return {};
  }

  std::vector<Annotation3D> out;
  out.reserve(items_.size());

  for (const auto& item : items_) {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(item.position_covariance);
    const double max_ev = (es.info() == Eigen::Success) ? es.eigenvalues().maxCoeff() : 0.01;
    const double radius = scale_ * std::sqrt(std::max(0.0, max_ev));

    Annotation3D ann;
    ann.position = item.position + Vec3(0.0, radius, 0.0);
    ann.color = color_;
    if (!item.label.empty()) {
      ann.text = item.label + " [uncert " + format_scale(scale_) + "σ: ±" +
                 format_double(radius, 3) + " m]";
    } else {
      ann.text = "Camera #" + std::to_string(item.frame) + " uncert (" + format_scale(scale_) +
                 "σ): ±" + format_double(radius, 3) + " m";
    }
    if (item.estimated) {
      ann.text += kEstimatedTag;
    }
    out.push_back(std::move(ann));
  }

  return out;
}

// ===========================================================================
// UncertaintyOverlayManager
// ===========================================================================

UncertaintyOverlayManager::UncertaintyOverlayManager() = default;

UncertaintyOverlayManager::UncertaintyOverlayManager(double scale) : scale_(scale) {
  set_scale(scale);
}

void UncertaintyOverlayManager::set_scale(double scale) {
  scale_ = (scale > 0.0) ? scale : 1.0;
  point_overlay_2d_.set_scale(scale_);
  camera_overlay_2d_.set_scale(scale_);
  point_overlay_3d_.set_scale(scale_);
  camera_overlay_3d_.set_scale(scale_);
}

void UncertaintyOverlayManager::load_from_project(const Project& project,
                                                  const CovarianceResult* cov, int frame) {
  point_overlay_2d_.load_from_project(project, cov, frame);
  camera_overlay_2d_.load_from_project(project, frame);
  point_overlay_3d_.load_from_project(project, cov);
  camera_overlay_3d_.load_from_project(project);
}

std::vector<LineSegment3D> UncertaintyOverlayManager::generate_3d_lines() const {
  std::vector<LineSegment3D> lines;
  if (point_overlay_3d_.visible()) {
    auto pts = point_overlay_3d_.generate_lines();
    lines.insert(lines.end(), pts.begin(), pts.end());
  }
  if (camera_overlay_3d_.visible()) {
    auto cams = camera_overlay_3d_.generate_lines();
    lines.insert(lines.end(), cams.begin(), cams.end());
  }
  return lines;
}

void UncertaintyOverlayManager::register_with_overlay_registry(
    LibreCam::OverlayRegistry& registry) {
  registry.registerOverlay(
      std::make_unique<PointUncertaintyOverlay2D>(point_overlay_2d_.items(), scale_));
  registry.registerOverlay(
      std::make_unique<CameraUncertaintyOverlay2D>(camera_overlay_2d_.items(), scale_));
}

// ===========================================================================
// Factory functions
// ===========================================================================

std::unique_ptr<LibreCam::Overlay> make_point_uncertainty_overlay(
    std::vector<PointUncertainty2D> points, double scale) {
  return std::make_unique<PointUncertaintyOverlay2D>(std::move(points), scale);
}

std::unique_ptr<LibreCam::Overlay> make_camera_uncertainty_overlay(
    std::vector<CameraUncertainty2D> cameras, double scale) {
  return std::make_unique<CameraUncertaintyOverlay2D>(std::move(cameras), scale);
}

}  // namespace librecam
