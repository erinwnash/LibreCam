#pragma once

// STMap export: per-pixel sample-position tables written as 32-bit float EXR (via OpenImageIO).
//
// Layout of the grid in memory (StmapGrid): RGBA float32, R = U, G = V, B = 0, A = 1 where the entry is
// valid and 0 where it is not (U and V are NaN there). U, V are normalised coordinates of the *sampled*
// image in the continuous pixel-centre convention with the origin at the top-left: the centre of
// sampled pixel (i, j) is ((i + 0.5) / W, (j + 0.5) / H).
//
// A written file follows the compositors' STMap convention instead: G = 1 - V, so t counts up from the
// bottom of the sampled image (the centre of pixel (i, j) is ((i + 0.5) / W, 1 - (j + 0.5) / H)). Rows
// are in the usual file order, top row first.
//
//   Undistort map: grid = rectified image. For each rectified pixel p, u = K_out^-1 p,
//     d = lens.distort(u), the entry addresses K_src d in the distorted source frame.
//   Redistort map: grid = distorted frame. For each distorted pixel q, d = K_src^-1 q,
//     u = lens.undistort(d), the entry addresses K_out u in the rectified image.
//
// Overscan grows the grid by its margins (left, top, right, bottom); pixel (0, 0) of the file is the
// pixel at (-left, -top) relative to the base frame, and overscan entries are computed exactly like
// any other (they sample outside the base frame).
//
// In a pipeline the overscan belongs to the undistort map only: the straight image is the plate plus
// the margins, and a CG render is made at that size. The redistort map stays the plate's size; its
// entries address that overscanned straight image (output intrinsics shifted by the left and top
// margins, output size the plate plus the margins). See `overscanned`.

#include <cstdint>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/result.hpp"

namespace librecam {

enum class StmapKind : std::uint8_t { kUndistort, kRedistort };

/// Pixels added outside the base frame on each side. A single number is the same on every side.
struct Overscan {
  int left = 0;
  int top = 0;
  int right = 0;
  int bottom = 0;
  constexpr Overscan() = default;
  constexpr Overscan(int all)  // NOLINT(google-explicit-constructor): "overscan = 8" reads as every side
      : left(all), top(all), right(all), bottom(all) {}
  constexpr Overscan(int l, int t, int r, int b) : left(l), top(t), right(r), bottom(b) {}
  [[nodiscard]] constexpr bool valid() const noexcept {
    return left >= 0 && top >= 0 && right >= 0 && bottom >= 0;
  }
  [[nodiscard]] constexpr bool none() const noexcept {
    return left == 0 && top == 0 && right == 0 && bottom == 0;
  }
  constexpr bool operator==(const Overscan&) const = default;
};

/// How the user asked for overscan: pixels on every side, a share of the plate (10 makes the straight image
/// 1.1 times the plate across and down, half on each side), or the final size of the straight image.
enum class OverscanMode : std::uint8_t { kPixels, kPercent, kSize };
struct OverscanSpec {
  OverscanMode mode = OverscanMode::kPixels;
  double amount = 0.0;  ///< pixels (kPixels) or percent (kPercent)
  int width = 0;        ///< final size (kSize); at least the plate's
  int height = 0;
};

/// The margins for a plate of `width` x `height`. Odd differences put the extra pixel right and down, so a
/// final size is met exactly. Refuses negative amounts and a final size smaller than the plate.
[[nodiscard]] Result<Overscan> resolve_overscan(const OverscanSpec& spec, int width, int height);

/// The intrinsics of the overscanned image: the same lens, the centre moved by the left and top margins.
[[nodiscard]] Intrinsics overscanned(const Intrinsics& k, const Overscan& margins);

/// The least overscan that keeps every pixel of a `width` x `height` plate in its undistorted image, with the
/// undistorted image's intrinsics `k` (the plate's): the plate's outline is taken through the lens, and the margins
/// are how far it reaches past the plate on each side, rounded up to whole pixels. A lens that pulls the edges in
/// (pincushion) needs none. An error when part of the outline cannot be undistorted (outside the lens's validity).
[[nodiscard]] Result<Overscan> overscan_for_plate(const LensModel& model, const std::vector<double>& params,
                                                  const Intrinsics& k, int width, int height);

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
  int overscan = 0;   ///< The left margin (the overscan on every side when it is even); for older readers.
  Overscan margins;   ///< The overscan on each side.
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
  Overscan overscan;             ///< Margins, each >= 0.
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
