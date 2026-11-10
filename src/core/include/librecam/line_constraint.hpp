#pragma once

#include <ceres/ceres.h>

#include <memory>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/lens_block.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// A polyline the user drew along something that is straight in the scene (a wall edge, a
/// horizon), in distorted image pixels. At least 3 points.
struct LineConstraint {
  std::vector<Vec2> points;
  double sigma_px = 1.0;  ///< How accurately the points were placed.
};

/// What one line can tell the solver.
struct LineDiagnostics {
  double centre_distance_px = 0.0;  ///< Distance from the principal point to the fitted line.
  double length_px = 0.0;           ///< Extent of the points along the line.
  double bow_px = 0.0;              ///< Largest deviation of the drawn points from straight.
  /// False when the line passes (nearly) through the centre: radial distortion maps such a line
  /// onto itself, so it says nothing about the lens. Also false for a line with no extent.
  bool informative = false;
  std::string note;  ///< Plain-language reason when not informative.
};

/// Inspect a line as drawn. `min_centre_offset` is the smallest centre distance, as a fraction of
/// the line length, that counts as informative.
LineDiagnostics analyse_line(const LineConstraint& line, const Vec2& principal_point,
                             double min_centre_offset = 0.05);

/// Residual block penalising curvature of the line after undistortion. Parameter blocks:
/// intrinsics [fx, fy, cx, cy] (4) and the lens parameters (model->parameter_count()). There is
/// one residual per point: its perpendicular distance, in pixels of the undistorted image divided
/// by `sigma_px`, from the best-fit straight line through the undistorted points. Distances are
/// in pixels, so a line far from the centre, which bends more for the same lens, weighs more
/// without any hand-set weight. Jacobians are central differences.
/// Fails for fewer than 3 points, a null model or a non-positive sigma.
Result<std::unique_ptr<ceres::CostFunction>> make_line_cost(std::shared_ptr<const LensModel> model,
                                                            const LineConstraint& line);

struct LineCalibrationOptions {
  int max_iterations = 100;
  double min_centre_offset = 0.05;
};

struct LineCalibration {
  LensBlock lens;                      ///< Start block with the solved values.
  std::vector<LineDiagnostics> lines;  ///< One per input line, same order.
  int informative_lines = 0;
  double rms_px = 0.0;  ///< Root mean square distance from straight after undistortion.
  int iterations = 0;
  bool converged = false;
};

/// Solve the adjustable lens parameters from straight-line constraints alone, with the pinhole
/// intrinsics held at the given values. Fails when no line is informative.
Result<LineCalibration> calibrate_lens_from_lines(const std::vector<LineConstraint>& lines,
                                                  const Intrinsics& intrinsics,
                                                  const LensBlock& start,
                                                  const LineCalibrationOptions& options = {});

}  // namespace librecam
