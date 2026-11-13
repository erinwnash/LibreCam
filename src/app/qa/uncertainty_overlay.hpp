#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/covariance.hpp"
#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "view3d/view3d.hpp"
#include "viewer/overlay.hpp"

namespace librecam {

/// 2D uncertainty entity for a point or tracker in image space.
struct PointUncertainty2D {
  int track_id = 0;
  LibreCam::Point2 position;                                 ///< Center in image pixels.
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Identity();  ///< 2x2 covariance in pixels^2.
  std::string label;                                         ///< Optional custom label.
  bool estimated = false;  ///< Guessed, not from the solver; labelled "estimated".
};

/// 2D uncertainty entity for camera pose in image space.
struct CameraUncertainty2D {
  int frame = 0;
  LibreCam::Point2 center;  ///< Image position (principal point or reticle).
  Eigen::Matrix2d covariance =
      Eigen::Matrix2d::Identity();  ///< Projected camera pointing/position covariance in pixels^2.
  std::string label;
  bool estimated = false;  ///< Guessed, not from the solver; labelled "estimated".
};

/// 3D uncertainty entity for a landmark point in world space.
struct PointUncertainty3D {
  int point_id = 0;
  int track_id = 0;
  Vec3 position = Vec3::Zero();                              ///< 3D position in world units.
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity();  ///< 3x3 covariance in world units^2.
  std::string label;
  bool estimated = false;  ///< Guessed, not from the solver; labelled "estimated".
};

/// 3D uncertainty entity for a camera in world space.
struct CameraUncertainty3D {
  int frame = 0;
  Vec3 position = Vec3::Zero();  ///< Camera optical center in world coords.
  Eigen::Matrix3d position_covariance =
      Eigen::Matrix3d::Identity();  ///< 3x3 position covariance in world units^2.
  std::string label;
  bool estimated = false;  ///< Guessed, not from the solver; labelled "estimated".
};

/// 3D label/annotation.
struct Annotation3D {
  Vec3 position = Vec3::Zero();
  std::string text;
  ColorRGBA color{.r = 1.0f, .g = 0.8f, .b = 0.2f, .a = 1.0f};
};

/// 2D Point Uncertainty Overlay (inherits LibreCam::Overlay).
/// Requirement 1: Off by default; toggled per overlay.
/// Requirement 2: Scaled and labelled so they cannot be mistaken for measured error.
class PointUncertaintyOverlay2D final : public LibreCam::Overlay {
 public:
  static constexpr const char* kId = "point_uncertainty_2d";
  static constexpr const char* kTitle = "Point Uncertainty (2D)";

  explicit PointUncertaintyOverlay2D(double scale = 1.0);
  PointUncertaintyOverlay2D(std::vector<PointUncertainty2D> items, double scale = 1.0);
  PointUncertaintyOverlay2D(const Project& project, const CovarianceResult* cov = nullptr,
                            int frame = 0, double scale = 1.0);
  ~PointUncertaintyOverlay2D() override = default;

  [[nodiscard]] std::string id() const override {
    return kId;
  }
  [[nodiscard]] std::string title() const override {
    return kTitle;
  }

  [[nodiscard]] double scale() const noexcept {
    return scale_;
  }
  void set_scale(double scale) noexcept {
    scale_ = (scale > 0.0) ? scale : 1.0;
  }

  [[nodiscard]] const std::string& colour_token() const noexcept {
    return colour_;
  }
  void set_colour_token(std::string colour) {
    colour_ = std::move(colour);
  }

  [[nodiscard]] int frame() const noexcept {
    return frame_;
  }
  void set_frame(int frame) noexcept {
    frame_ = frame;
  }

  [[nodiscard]] const std::vector<PointUncertainty2D>& items() const noexcept {
    return items_;
  }
  void set_items(std::vector<PointUncertainty2D> items) {
    items_ = std::move(items);
  }

  void load_from_project(const Project& project, const CovarianceResult* cov = nullptr,
                         int frame = 0);

  void draw(const LibreCam::OverlayContext& context,
            std::vector<LibreCam::DrawCommand>& out) const override;

  [[nodiscard]] std::optional<LibreCam::Hit> hitTest(
      const LibreCam::Point2& point, double tolerance_px,
      const LibreCam::OverlayContext& context) const override;

 private:
  std::vector<PointUncertainty2D> items_;
  double scale_ = 1.0;
  std::string colour_ = "warning";
  int frame_ = 0;
};

/// 2D Camera Uncertainty Overlay (inherits LibreCam::Overlay).
/// Requirement 1: Off by default; toggled per overlay.
/// Requirement 2: Scaled and labelled so they cannot be mistaken for measured error.
class CameraUncertaintyOverlay2D final : public LibreCam::Overlay {
 public:
  static constexpr const char* kId = "camera_uncertainty_2d";
  static constexpr const char* kTitle = "Camera Uncertainty (2D)";

  explicit CameraUncertaintyOverlay2D(double scale = 1.0);
  CameraUncertaintyOverlay2D(std::vector<CameraUncertainty2D> items, double scale = 1.0);
  CameraUncertaintyOverlay2D(const Project& project, int frame = 0, double scale = 1.0);
  ~CameraUncertaintyOverlay2D() override = default;

  [[nodiscard]] std::string id() const override {
    return kId;
  }
  [[nodiscard]] std::string title() const override {
    return kTitle;
  }

  [[nodiscard]] double scale() const noexcept {
    return scale_;
  }
  void set_scale(double scale) noexcept {
    scale_ = (scale > 0.0) ? scale : 1.0;
  }

  [[nodiscard]] const std::string& colour_token() const noexcept {
    return colour_;
  }
  void set_colour_token(std::string colour) {
    colour_ = std::move(colour);
  }

  [[nodiscard]] int frame() const noexcept {
    return frame_;
  }
  void set_frame(int frame) noexcept {
    frame_ = frame;
  }

  [[nodiscard]] const std::vector<CameraUncertainty2D>& items() const noexcept {
    return items_;
  }
  void set_items(std::vector<CameraUncertainty2D> items) {
    items_ = std::move(items);
  }

  void load_from_project(const Project& project, int frame = 0);

  void draw(const LibreCam::OverlayContext& context,
            std::vector<LibreCam::DrawCommand>& out) const override;

  [[nodiscard]] std::optional<LibreCam::Hit> hitTest(
      const LibreCam::Point2& point, double tolerance_px,
      const LibreCam::OverlayContext& context) const override;

 private:
  std::vector<CameraUncertainty2D> items_;
  double scale_ = 1.0;
  std::string colour_ = "accent";
  int frame_ = 0;
};

/// 3D Point Uncertainty Overlay.
/// Requirement 1: Off by default; toggled per overlay.
/// Requirement 2: Scaled and labelled so they cannot be mistaken for measured error.
class PointUncertaintyOverlay3D {
 public:
  static constexpr const char* kId = "point_uncertainty_3d";
  static constexpr const char* kTitle = "3D Point Uncertainty";

  explicit PointUncertaintyOverlay3D(double scale = 1.0);
  PointUncertaintyOverlay3D(std::vector<PointUncertainty3D> items, double scale = 1.0);
  PointUncertaintyOverlay3D(const Project& project, const CovarianceResult* cov = nullptr,
                            double scale = 1.0);

  [[nodiscard]] const char* id() const noexcept {
    return kId;
  }
  [[nodiscard]] const char* title() const noexcept {
    return kTitle;
  }

  [[nodiscard]] bool visible() const noexcept {
    return visible_;
  }
  void set_visible(bool visible) noexcept {
    visible_ = visible;
  }

  [[nodiscard]] double scale() const noexcept {
    return scale_;
  }
  void set_scale(double scale) noexcept {
    scale_ = (scale > 0.0) ? scale : 1.0;
  }

  [[nodiscard]] ColorRGBA color() const noexcept {
    return color_;
  }
  void set_color(ColorRGBA color) noexcept {
    color_ = color;
  }

  [[nodiscard]] const std::vector<PointUncertainty3D>& items() const noexcept {
    return items_;
  }
  void set_items(std::vector<PointUncertainty3D> items) {
    items_ = std::move(items);
  }

  void load_from_project(const Project& project, const CovarianceResult* cov = nullptr);

  [[nodiscard]] std::vector<LineSegment3D> generate_lines(int segments = 24) const;
  [[nodiscard]] std::vector<Annotation3D> labels() const;

 private:
  std::vector<PointUncertainty3D> items_;
  bool visible_ = false;  // Off by default!
  double scale_ = 1.0;
  ColorRGBA color_{.r = 0.95f, .g = 0.7f, .b = 0.2f, .a = 0.85f};
};

/// 3D Camera Uncertainty Overlay.
/// Requirement 1: Off by default; toggled per overlay.
/// Requirement 2: Scaled and labelled so they cannot be mistaken for measured error.
class CameraUncertaintyOverlay3D {
 public:
  static constexpr const char* kId = "camera_uncertainty_3d";
  static constexpr const char* kTitle = "3D Camera Uncertainty";

  explicit CameraUncertaintyOverlay3D(double scale = 1.0);
  CameraUncertaintyOverlay3D(std::vector<CameraUncertainty3D> items, double scale = 1.0);
  CameraUncertaintyOverlay3D(const Project& project, double scale = 1.0);

  [[nodiscard]] const char* id() const noexcept {
    return kId;
  }
  [[nodiscard]] const char* title() const noexcept {
    return kTitle;
  }

  [[nodiscard]] bool visible() const noexcept {
    return visible_;
  }
  void set_visible(bool visible) noexcept {
    visible_ = visible;
  }

  [[nodiscard]] double scale() const noexcept {
    return scale_;
  }
  void set_scale(double scale) noexcept {
    scale_ = (scale > 0.0) ? scale : 1.0;
  }

  [[nodiscard]] ColorRGBA color() const noexcept {
    return color_;
  }
  void set_color(ColorRGBA color) noexcept {
    color_ = color;
  }

  [[nodiscard]] const std::vector<CameraUncertainty3D>& items() const noexcept {
    return items_;
  }
  void set_items(std::vector<CameraUncertainty3D> items) {
    items_ = std::move(items);
  }

  void load_from_project(const Project& project);

  [[nodiscard]] std::vector<LineSegment3D> generate_lines(int segments = 24) const;
  [[nodiscard]] std::vector<Annotation3D> labels() const;

 private:
  std::vector<CameraUncertainty3D> items_;
  bool visible_ = false;  // Off by default!
  double scale_ = 1.0;
  ColorRGBA color_{.r = 0.3f, .g = 0.75f, .b = 0.95f, .a = 0.85f};
};

/// Master coordinator managing 2D and 3D uncertainty overlays.
class UncertaintyOverlayManager {
 public:
  UncertaintyOverlayManager();
  explicit UncertaintyOverlayManager(double scale);

  void set_scale(double scale);
  [[nodiscard]] double scale() const noexcept {
    return scale_;
  }

  // Requirement 1: Off by default; toggled per overlay
  [[nodiscard]] bool point_uncertainty_2d_visible() const noexcept {
    return point_overlay_2d_.visible();
  }
  void set_point_uncertainty_2d_visible(bool visible) noexcept {
    point_overlay_2d_.setVisible(visible);
  }

  [[nodiscard]] bool camera_uncertainty_2d_visible() const noexcept {
    return camera_overlay_2d_.visible();
  }
  void set_camera_uncertainty_2d_visible(bool visible) noexcept {
    camera_overlay_2d_.setVisible(visible);
  }

  [[nodiscard]] bool point_uncertainty_3d_visible() const noexcept {
    return point_overlay_3d_.visible();
  }
  void set_point_uncertainty_3d_visible(bool visible) noexcept {
    point_overlay_3d_.set_visible(visible);
  }

  [[nodiscard]] bool camera_uncertainty_3d_visible() const noexcept {
    return camera_overlay_3d_.visible();
  }
  void set_camera_uncertainty_3d_visible(bool visible) noexcept {
    camera_overlay_3d_.set_visible(visible);
  }

  void load_from_project(const Project& project, const CovarianceResult* cov = nullptr,
                         int frame = 0);

  [[nodiscard]] PointUncertaintyOverlay2D& point_overlay_2d() noexcept {
    return point_overlay_2d_;
  }
  [[nodiscard]] const PointUncertaintyOverlay2D& point_overlay_2d() const noexcept {
    return point_overlay_2d_;
  }

  [[nodiscard]] CameraUncertaintyOverlay2D& camera_overlay_2d() noexcept {
    return camera_overlay_2d_;
  }
  [[nodiscard]] const CameraUncertaintyOverlay2D& camera_overlay_2d() const noexcept {
    return camera_overlay_2d_;
  }

  [[nodiscard]] PointUncertaintyOverlay3D& point_overlay_3d() noexcept {
    return point_overlay_3d_;
  }
  [[nodiscard]] const PointUncertaintyOverlay3D& point_overlay_3d() const noexcept {
    return point_overlay_3d_;
  }

  [[nodiscard]] CameraUncertaintyOverlay3D& camera_overlay_3d() noexcept {
    return camera_overlay_3d_;
  }
  [[nodiscard]] const CameraUncertaintyOverlay3D& camera_overlay_3d() const noexcept {
    return camera_overlay_3d_;
  }

  [[nodiscard]] std::vector<LineSegment3D> generate_3d_lines() const;
  void register_with_overlay_registry(LibreCam::OverlayRegistry& registry);

 private:
  PointUncertaintyOverlay2D point_overlay_2d_;
  CameraUncertaintyOverlay2D camera_overlay_2d_;
  PointUncertaintyOverlay3D point_overlay_3d_;
  CameraUncertaintyOverlay3D camera_overlay_3d_;
  double scale_ = 1.0;
};

// Standalone factory functions matching overlay convention
[[nodiscard]] std::unique_ptr<LibreCam::Overlay> make_point_uncertainty_overlay(
    std::vector<PointUncertainty2D> points, double scale = 1.0);

[[nodiscard]] std::unique_ptr<LibreCam::Overlay> make_camera_uncertainty_overlay(
    std::vector<CameraUncertainty2D> cameras, double scale = 1.0);

// Geometry helpers
[[nodiscard]] std::vector<LibreCam::Point2> compute_ellipse_contour_2d(
    const LibreCam::Point2& center, const Eigen::Matrix2d& cov, double scale, int segments = 32);

[[nodiscard]] std::vector<LineSegment3D> compute_ellipsoid_lines_3d(const Vec3& center,
                                                                    const Eigen::Matrix3d& cov,
                                                                    double scale,
                                                                    const ColorRGBA& color,
                                                                    int segments = 24);

}  // namespace librecam

namespace LibreCam {
using librecam::Annotation3D;
using librecam::CameraUncertainty2D;
using librecam::CameraUncertainty3D;
using librecam::CameraUncertaintyOverlay2D;
using librecam::CameraUncertaintyOverlay3D;
using librecam::compute_ellipse_contour_2d;
using librecam::compute_ellipsoid_lines_3d;
using librecam::make_camera_uncertainty_overlay;
using librecam::make_point_uncertainty_overlay;
using librecam::PointUncertainty2D;
using librecam::PointUncertainty3D;
using librecam::PointUncertaintyOverlay2D;
using librecam::PointUncertaintyOverlay3D;
using librecam::UncertaintyOverlayManager;
}  // namespace LibreCam
