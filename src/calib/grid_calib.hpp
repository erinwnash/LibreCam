#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/lens_profile.hpp"
#include "librecam/result.hpp"

namespace librecam {

enum class GridKind {
  kCheckerboard,  ///< `columns` x `rows` inner corners.
  kCharuco,       ///< `columns` x `rows` squares with coded markers in the white ones.
  kDots,          ///< `columns` x `rows` dark dots on a regular grid.
};

/// A flat calibration target. Target coordinates are in the units of `spacing`, x to the right
/// and y down as printed.
struct GridSpec {
  GridKind kind = GridKind::kCheckerboard;
  int columns = 9;
  int rows = 6;
  double spacing = 1.0;       ///< Square side, or distance between dot centres.
  double marker_ratio = 0.7;  ///< ChArUco: marker side over square side.
};

/// 8-bit single-channel image, row-major. Pixel (x, y) is centred on coordinate (x, y).
struct GridImage {
  int width = 0;
  int height = 0;
  std::vector<std::uint8_t> pixels;
};

/// The target drawn flat, for printing and for rendering test views.
struct GridPattern {
  GridImage image;
  double pixels_per_unit = 0.0;  ///< Pattern pixels per target unit.
  Vec2 origin = Vec2::Zero();    ///< Pattern pixel coordinate of target point (0, 0).
};

/// Target points seen in one image. `ids` index `grid_point`.
struct GridDetection {
  bool found = false;
  std::vector<int> ids;
  std::vector<Vec2> corners;  ///< Pixels, same order as `ids`.
};

/// Number of identifiable points: inner corners or dots.
[[nodiscard]] int grid_point_count(const GridSpec& spec);
/// Target coordinates of point `id`. Row-major; a ChArUco target's origin is its top-left corner,
/// the others' is their first point.
[[nodiscard]] Vec2 grid_point(const GridSpec& spec, int id);

[[nodiscard]] Result<GridPattern> render_grid_pattern(const GridSpec& spec, int pixels_per_spacing);

/// Find the target in an image. A checkerboard or dot grid must be seen whole; a ChArUco target
/// may be partly out of frame. A checkerboard that looks the same turned by half a turn may be
/// reported either way round, which is an equally valid view for calibration.
[[nodiscard]] GridDetection detect_grid(const GridImage& image, const GridSpec& spec);

struct GridCalibOptions {
  /// The two-term Brown-Conrady lens (version 1) unless asked: what the grid gates were measured with.
  std::string model_id = "brown_conrady@v1";
  int min_points_per_view = 8;  ///< Views with fewer points are left out.
  int max_iterations = 200;
};

struct GridCalibration {
  /// Lens model parameters with covariance, provenance measured. `extra["calibration"]` records
  /// the image size, intrinsics and fit quality.
  LensProfile profile;
  Intrinsics intrinsics;
  Eigen::Matrix4d intrinsics_covariance = Eigen::Matrix4d::Zero();  ///< [fx, fy, cx, cy].
  double rms_px = 0.0;
  double noise_sigma_px = 0.0;      ///< Estimated from the residuals; scales the covariances.
  std::vector<double> view_rms_px;  ///< One per view used, input order.
  int views_used = 0;
  int observation_count = 0;
  /// True for a single view: the principal point is held at the image centre and the pixels
  /// are taken as square, since one view of a flat target cannot tell those apart from pose.
  bool single_view = false;
};

/// Fit intrinsics, lens parameters and one target pose per view to the detections. One view is
/// enough when the target is seen at an angle; several views at different angles are far better.
[[nodiscard]] Result<GridCalibration> calibrate_grid(const std::vector<GridDetection>& views,
                                                     const GridSpec& spec, int image_width,
                                                     int image_height,
                                                     const GridCalibOptions& options = {});

/// Views shot at one setting of a zoom or focus ring.
struct GridSweepSample {
  double value = 0.0;  ///< Ring setting: focal length in mm, focus distance in m, or a mark.
  std::vector<GridDetection> views;
};

struct GridSweepCalibration {
  double value = 0.0;
  GridCalibration calibration;
};

/// One independent calibration per sweep sample, in input order. Fails when any sample does.
[[nodiscard]] Result<std::vector<GridSweepCalibration>> calibrate_grid_sweep(
    const std::vector<GridSweepSample>& samples, const GridSpec& spec, int image_width,
    int image_height, const GridCalibOptions& options = {});

}  // namespace librecam
