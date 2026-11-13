#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/alignment.hpp"
#include "librecam/camera_model.hpp"
#include "librecam/geometry.hpp"
#include "librecam/image_source.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "view3d/view3d.hpp"

namespace librecam {

/// Configuration for ground plane grid in preview overlay.
struct PreviewGridConfig {
  bool visible = true;
  double extent = 10.0;
  double spacing = 1.0;
  double y_level = 0.0;
  ColorRGBA grid_color{.r = 0.35f, .g = 0.35f, .b = 0.4f, .a = 0.6f};
  ColorRGBA x_axis_color{.r = 0.9f, .g = 0.2f, .b = 0.2f, .a = 0.9f};
  ColorRGBA z_axis_color{.r = 0.2f, .g = 0.4f, .b = 0.9f, .a = 0.9f};
  ColorRGBA y_axis_color{.r = 0.2f, .g = 0.8f, .b = 0.2f, .a = 0.9f};
  int subdivision_steps = 16;  ///< Subdivisions per line to capture lens distortion curvature.
};

/// Configuration for dummy geometry in preview overlay.
struct PreviewDummyConfig {
  bool visible = true;
  ColorRGBA default_color{.r = 0.95f, .g = 0.65f, .b = 0.2f, .a = 0.9f};
  ColorRGBA selected_color{.r = 0.2f, .g = 1.0f, .b = 1.0f, .a = 1.0f};
  int subdivision_steps = 8;
  float line_width = 1.5f;
};

/// 2D projected line segment in image pixel space.
struct ProjectedSegment2D {
  Vec2 p0 = Vec2::Zero();
  Vec2 p1 = Vec2::Zero();
  ColorRGBA color;
  float width = 1.0f;
};

/// General preview rendering options.
struct PreviewOptions {
  PreviewGridConfig grid;
  PreviewDummyConfig dummies;
  std::vector<Dummy>
      custom_dummies;  ///< Additional or override dummies (if empty, uses project's).
  bool show_points = false;
  ColorRGBA background_color{.r = 0.08f, .g = 0.08f, .b = 0.08f, .a = 1.0f};

  /// Explicit lens distortion model override. If null, resolved from project camera definition.
  std::shared_ptr<const LensModel> lens_model;
  std::vector<double> lens_params;

  float line_width = 1.2f;
  double near_clip = 0.01;
};

/// Options for exporting preview frames as an image sequence.
struct PreviewExportOptions {
  std::filesystem::path output_directory;
  std::string filename_pattern = "preview_%04d.png";
  std::optional<int> start_frame;
  std::optional<int> end_frame;
  std::vector<int> explicit_frames;
  std::shared_ptr<const ImageSource> image_source;
  bool overwrite = true;

  /// Progress callback: (current_frame, completed_count, total_count) -> keep_going
  std::function<bool(int, int, int)> progress_callback;
};

/// Result summary of preview sequence export.
struct PreviewExportResult {
  int frames_exported = 0;
  std::vector<std::filesystem::path> exported_files;
  double elapsed_seconds = 0.0;
};

/// Renderer that overlays dummy geometry and ground grid onto plates through the solved camera.
class PreviewRenderer {
 public:
  explicit PreviewRenderer(const Project* project = nullptr, PreviewOptions options = {});

  void set_project(const Project* project);
  [[nodiscard]] const Project* project() const noexcept {
    return project_;
  }

  void set_options(PreviewOptions options);
  [[nodiscard]] const PreviewOptions& options() const noexcept {
    return options_;
  }
  [[nodiscard]] PreviewOptions& mutable_options() noexcept {
    return options_;
  }

  /// Set background image source.
  void set_image_source(std::shared_ptr<const ImageSource> source);
  [[nodiscard]] const std::shared_ptr<const ImageSource>& image_source() const noexcept {
    return image_source_;
  }

  /// Resolve the active lens model and parameters (Requirement 1: matches export distortion model).
  [[nodiscard]] std::pair<std::shared_ptr<const LensModel>, std::vector<double>>
  resolve_lens_model() const;

  /// Project a 3D world coordinate to image pixels through the solved camera with lens distortion.
  [[nodiscard]] bool project_world_point(const Vec3& world_point,
                                         const Sophus::SE3d& camera_from_world,
                                         const Intrinsics& intrinsics, const LensModel* lens,
                                         std::span<const double> lens_params, Vec2& out_pixel,
                                         double& out_depth) const;

  /// Generate 3D line segments for the ground grid.
  [[nodiscard]] std::vector<LineSegment3D> generate_grid_lines() const;

  /// Generate 3D line segments for all dummy objects.
  [[nodiscard]] std::vector<LineSegment3D> generate_dummy_lines() const;

  /// Project 3D line segments onto the image plate for a specific frame, applying lens distortion.
  [[nodiscard]] std::vector<ProjectedSegment2D> project_lines_for_frame(int frame) const;

  /// Render the preview overlay for a single frame onto an existing plate, or a newly created
  /// plate.
  [[nodiscard]] Result<ImageFrame> render_frame(int frame, const ImageFrame* plate = nullptr) const;

  /// Export preview as an image sequence.
  [[nodiscard]] Result<PreviewExportResult> export_sequence(
      const PreviewExportOptions& export_opts) const;

 private:
  const Project* project_ = nullptr;
  PreviewOptions options_;
  std::shared_ptr<const ImageSource> image_source_;
};

/// Write an ImageFrame to an image file via OpenImageIO.
Status write_preview_image(const std::filesystem::path& path, const ImageFrame& frame);

/// Free function to export preview sequence.
Result<PreviewExportResult> export_preview_sequence(const Project& project,
                                                    const PreviewOptions& preview_opts,
                                                    const PreviewExportOptions& export_opts);

}  // namespace librecam
