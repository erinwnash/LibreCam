// Extra residual terms for the bundle adjustment: survey points, constraints, smoothness priors,
// surfaces. A term adds named residual blocks over the solver's own variables; with no terms the
// solve is exactly the point-only solve.

#pragma once

#include <ceres/ceres.h>

#include <string>
#include <vector>

#include "librecam/gauge.hpp"
#include "librecam/geometry.hpp"

namespace librecam {

/// What a term may attach residuals to. Indices follow SolveProblem: `cameras[i]` belongs to
/// frame `frames[i]`, `points[j]` to track `track_ids[j]`.
struct TermContext {
  ceres::Problem& problem;
  std::vector<CameraParams>& cameras;
  std::vector<Vec3>& points;
  std::vector<double>& intrinsics;                     ///< Main set [fx, fy, cx, cy]
  std::vector<std::vector<double>>& extra_intrinsics;  ///< Sets 1.. in the same layout.
  const std::vector<int>& camera_intrinsics;           ///< Per camera: 0 main, k extra set k - 1.
  const std::vector<int>& frames;
  const std::vector<int>& track_ids;

  /// Camera index of a frame id, or -1.
  [[nodiscard]] int camera_of(int frame) const;
  /// The intrinsics block a camera uses.
  [[nodiscard]] double* intrinsics_of(int camera) const;
  /// Point index of a track id, or -1.
  [[nodiscard]] int point_of(int track) const;
};

class SolveTerm {
 public:
  virtual ~SolveTerm() = default;
  /// Short name for diagnostics, e.g. "survey point 12".
  [[nodiscard]] virtual std::string name() const = 0;
  /// Add the residual blocks and return their ids (empty when the term refers to nothing in this
  /// problem, e.g. a track that was never triangulated).
  virtual std::vector<ceres::ResidualBlockId> add_to(TermContext& context) const = 0;
};

}  // namespace librecam
