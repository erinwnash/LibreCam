#pragma once

// Warp an image through a lens: remove the distortion (the plate as an ideal pinhole saw it) or put
// it back (a CG render matched to the plate). Both directions use the same lens parameters; solve
// on the undistorted image, render, redistort to match the plate.

#include <vector>

#include "librecam/image_source.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/result.hpp"
#include "librecam/stmap.hpp"

namespace librecam {

struct LensWarp {
  const LensModel* model = nullptr;
  std::vector<double> params;
  StmapKind kind = StmapKind::kUndistort;
  Intrinsics source;  ///< The distorted frame's intrinsics.
  Intrinsics output;  ///< The undistorted image's intrinsics (relative to the plate); usually the same as `source`.
  /// Overscan of the undistorted image. Undistort: the output is the plate plus these margins. Redistort: the
  /// input is an undistorted image that size (a render made with the overscan) and the output is the plate.
  Overscan overscan;
};

/// Undistort: the input is the plate, the output the plate plus the overscan. Redistort: the input is the
/// plate plus the overscan, the output the plate. Samples with no source are transparent black.
[[nodiscard]] Result<ImageFrame> warp_with_lens(const ImageFrame& image, const LensWarp& warp);

}  // namespace librecam
