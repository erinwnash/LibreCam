#pragma once

// STMap export: per-pixel sample-position tables written as 32-bit float EXR (via OpenImageIO).
//
// Layout of a written file: RGBA float32, R = U, G = V, B = 0, A = 1 where the entry is valid and
// 0 where it is not (U and V are NaN there). U, V are normalised coordinates of the *sampled*
// image in the continuous pixel-centre convention with the origin at the top-left: the centre of
// sampled pixel (i, j) is ((i + 0.5) / W, (j + 0.5) / H).
//
//   Undistort map: grid = rectified image. For each rectified pixel p, u = K_out^-1 p,
//     d = lens.distort(u), the entry addresses K_src d in the distorted source frame.
//   Redistort map: grid = distorted frame. For each distorted pixel q, d = K_src^-1 q,
//     u = lens.undistort(d), the entry addresses K_out u in the rectified image.
//
// Overscan grows the grid by `overscan` pixels on every side; pixel (0, 0) of the file is the
// pixel at (-overscan, -overscan) relative to the base frame, and overscan entries are computed
// exactly like any other (they sample outside the base frame).

#include <cstdint>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/result.hpp"

namespace librecam {

enum class StmapKind : std::uint8_t { kUndistort, kRedistort };

/// One lens parameter as recorded in the file. `estimated` is true for guessed or solved values and
/// false for values known from a calibration; unknown provenance must be recorded as estimated.
struct StmapParam {
  std::string name;
  double value = 0.0;
  bool estimated = true;
};

struct StmapMetadata {
  std::string lens_model_id;
  int lens_model_version = 1;
  std::vector<StmapParam> parameters;
  StmapKind kind = StmapKind::kUndistort;
  int base_width = 0;  ///< Map grid size without overscan.
  int base_height = 0;
  int overscan = 0;
  Intrinsics source_intrinsics;  ///< Distorted frame.
  Intrinsics output_intrinsics;  ///< Rectified image.
  int source_width = 0;          ///< Size of the distorted frame.
  int source_height = 0;
  int output_width = 0;  ///< Size of the rectified image.
  int output_height = 0;
};

struct StmapRequest {
  const LensModel* model = nullptr;
  std::vector<double> params;   ///< Length model->parameter_count().
  std::vector<bool> estimated;  ///< Per parameter; empty means all estimated.
  StmapKind kind = StmapKind::kUndistort;
  int width = 0;                 ///< Base grid size (the rectified image for Undistort, the
  int height = 0;                ///< distorted frame for Redistort).
  int overscan = 0;              ///< >= 0.
  Intrinsics source_intrinsics;  ///< Distorted frame; always required.
  Intrinsics output_intrinsics;  ///< Rectified image; always required.
  int source_width = 0;          ///< 0 means "same as width" (Redistort) / required (Undistort).
  int source_height = 0;
  int output_width = 0;  ///< 0 means "same as width" (Undistort) / required (Redistort).
  int output_height = 0;
};

/// The map in memory: RGBA float32 in the layout described at the top (R = U, G = V, A = valid),
/// `width` x `height` including overscan.
struct StmapGrid {
  StmapMetadata metadata;
  int width = 0;
  int height = 0;
  std::vector<float> rgba;
};

[[nodiscard]] Result<StmapGrid> build_stmap(const StmapRequest& request);

/// Write the map to `path` (extension .exr).
Status write_stmap(const StmapRequest& request, const std::string& path);

/// Read back the metadata embedded by write_stmap.
Result<StmapMetadata> read_stmap_metadata(const std::string& path);

}  // namespace librecam
