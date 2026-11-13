#pragma once

// Lens calibration UI model (chunk 11E): the virtual grid, the centre and main-distortion handles,
// the straight-line tool and grid detection, with the live residual. Everything the panel does is
// here without Qt so it can be tested headless and driven from Python.
//
// Manual and automatic modes end in the same thing: a `CalibrationProfile`. The manual handles
// alone give an `estimated` profile; a fit (grid views, a refined manual view or lines) gives a
// `measured` one. The starting focal length (the longer image side, in pixels) is a guess and is
// `estimated` until a fit replaces it.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "calib/grid_calib.hpp"
#include "librecam/calib_profile.hpp"
#include "librecam/geometry.hpp"
#include "librecam/line_constraint.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Where the virtual grid sits in the undistorted image: target point g lands at
/// scale * R(rotation) * g + (tx, ty), in pixels. These are the nuisance transforms: the grid
/// moves, turns and scales freely so that only the lens has to explain what is left over.
struct GridPlacement {
  double tx = 0.0;
  double ty = 0.0;
  double rotation_rad = 0.0;
  double scale = 1.0;  ///< Pixels per target unit.
};

/// Distances in pixels between the virtual grid through the current lens and the observed points.
struct GridResidual {
  double rms_px = 0.0;
  double max_px = 0.0;
  int count = 0;                     ///< Points compared.
  std::vector<double> per_point_px;  ///< Same order as the detection's ids.
};

/// A flat grid that is perpendicular to the optical axis, as a similarity of the target.
class GridTool {
 public:
  explicit GridTool(GridSpec spec) : spec_(spec) {}

  [[nodiscard]] const GridSpec& spec() const {
    return spec_;
  }
  [[nodiscard]] const GridPlacement& placement() const {
    return placement_;
  }
  void set_placement(const GridPlacement& placement) {
    placement_ = placement;
  }

  void translate(double dx, double dy);
  /// Turns the grid by `radians` about a point of the image; that point stays where it is.
  void rotate_about(const Vec2& pivot, double radians);
  void scale_about(const Vec2& pivot, double factor);

  /// Grid point `id` in the undistorted image, in pixels.
  [[nodiscard]] Vec2 undistorted_point(int id) const;

  /// Compares each observed point with the same grid point pushed through the lens. Points the
  /// lens cannot map are left out of the count.
  [[nodiscard]] GridResidual residual(const GridDetection& observed, const LensModel& model,
                                      const std::vector<double>& params,
                                      const Intrinsics& intrinsics) const;

  /// The placement that best explains the observed points for this lens: the observed points are
  /// undistorted and a similarity is fitted to them in closed form. Fails with fewer than 3 points.
  [[nodiscard]] Result<GridPlacement> fit_placement(const GridDetection& observed,
                                                    const LensModel& model,
                                                    const std::vector<double>& params,
                                                    const Intrinsics& intrinsics) const;

 private:
  GridSpec spec_;
  GridPlacement placement_;
};

enum class LensMode : std::uint8_t { kManual, kAuto };

class LensPanelModel {
 public:
  /// Fails for an unknown lens model or a non-positive image size.
  [[nodiscard]] static Result<LensPanelModel> create(const GridSpec& spec, int image_width,
                                                     int image_height,
                                                     const std::string& model_id = "brown_conrady");

  [[nodiscard]] LensMode mode() const {
    return mode_;
  }
  void set_mode(LensMode mode) {
    mode_ = mode;
  }

  // --- Handles ---
  [[nodiscard]] const Intrinsics& intrinsics() const {
    return intrinsics_;
  }
  [[nodiscard]] const std::vector<double>& params() const {
    return params_;
  }
  void set_centre(double cx, double cy);
  /// Focal length in pixels, both axes.
  void set_focal(double focal_px);
  [[nodiscard]] Status set_param(int index, double value);
  /// The first lens parameter, the one that bends the most: k1 for the radial models.
  [[nodiscard]] Status set_main_distortion(double value) {
    return set_param(0, value);
  }
  [[nodiscard]] double main_distortion() const {
    return params_.empty() ? 0.0 : params_[0];
  }

  // --- Grid views and the virtual grid ---
  [[nodiscard]] GridTool& grid() {
    return grid_;
  }
  [[nodiscard]] const GridTool& grid() const {
    return grid_;
  }
  /// Adds an observed grid (found or marked by hand) and makes it the active view.
  std::size_t add_view(GridDetection detection);
  /// Detects the grid in an image; fails with the reason when none is found.
  [[nodiscard]] Result<std::size_t> detect_view(const GridImage& image);
  [[nodiscard]] const std::vector<GridDetection>& views() const {
    return views_;
  }
  [[nodiscard]] Status set_active_view(std::size_t index);
  /// Live residual of the active view for the current handles and grid placement.
  [[nodiscard]] GridResidual residual() const;
  /// Moves, turns and scales the grid to the active view for the current lens.
  [[nodiscard]] Status fit_grid_to_view();

  // --- Straight lines ---
  void add_line(LineConstraint line);
  [[nodiscard]] Status remove_line(std::size_t index);
  [[nodiscard]] const std::vector<LineConstraint>& lines() const {
    return lines_;
  }
  /// One entry per line: whether it can inform the lens (not through the centre) and why not.
  [[nodiscard]] std::vector<LineDiagnostics> line_diagnostics() const;
  /// RMS distance from straight, in pixels, of the informative lines after undistorting with the
  /// current handles; 0 when there are none.
  [[nodiscard]] double line_rms() const;

  // --- Results. Each fit also moves the handles to the solved values. ---
  [[nodiscard]] Result<CalibrationProfile> calibrate_grid_views();
  [[nodiscard]] Result<CalibrationProfile> refine_manual();
  [[nodiscard]] Result<CalibrationProfile> calibrate_lines();
  /// The handles as they stand: an `estimated` profile.
  [[nodiscard]] CalibrationProfile current_profile() const;

  /// Plain-language rules for getting a good calibration.
  [[nodiscard]] static std::vector<std::string> guidance();

 private:
  LensPanelModel(GridSpec spec, int width, int height, std::shared_ptr<const LensModel> model);

  [[nodiscard]] CalibrationProfile make_profile(Provenance provenance, const std::string& mode,
                                                const nlohmann::json& fit) const;
  [[nodiscard]] Result<CalibrationProfile> fit_views(const std::vector<GridDetection>& views,
                                                     const std::string& mode);

  GridSpec spec_;
  int width_;
  int height_;
  std::shared_ptr<const LensModel> model_;
  Intrinsics intrinsics_;
  std::vector<double> params_;
  LensMode mode_ = LensMode::kManual;
  GridTool grid_;
  std::vector<GridDetection> views_;
  std::size_t active_ = 0;
  std::vector<LineConstraint> lines_;
};

}  // namespace librecam
