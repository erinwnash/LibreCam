#pragma once

#include <Eigen/Core>
#include <vector>

#include "librecam/focal_init.hpp"

namespace librecam::detail {

/// Two-view geometry of the frame pairs focal initialisation uses.
struct PairGeometry {
  /// Fundamental matrices (b^T F a = 0) in pixels about the image centre, one per frame pair whose
  /// robust fit succeeded.
  std::vector<Eigen::Matrix3d> fundamentals;
  int frame_count = 0;  ///< Frames that carry tracks.
  int pairs_tried = 0;
};

/// Pick frame pairs and fit their fundamental matrices. Deterministic given `options.seed`.
PairGeometry pair_fundamentals(const std::vector<Track>& tracks, int image_width, int image_height,
                               const FocalInitOptions& options);

}  // namespace librecam::detail
