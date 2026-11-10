#pragma once

// ---------------------------------------------------------------------------
// librecam::STMap export / import
//
// An STMap (sample-to map) is a per-pixel displacement table describing where the
// value at each rectified pixel comes from (or the reverse): a single RGBA float32
// EXR holding two channels:
//     R = stU   G = stV    (pixel coordinate to sample in the source frame)
// Channels are written with the names "stU"/"stV" so downstream tools (Nuke, OFX,
// custom shaders) read the map without a separate lookup table.
//
// Semantics used here (normalised image space throughout):
//   * Undistort map  (kind == StmapKind::Undistort):
//       for each output (rectified) pixel p:
//           u      = normalised point of p under the OUTPUT intrinsics
//           d      = model.distort(params, u)            -- lens distortion applied
//           entry  = K_SOURCE * d                        -- position in the distorted capture
//       Sampling the source image at the stored entries yields an undistorted view.
//   * Redistort map  (kind == StmapKind::Redistort):
//       for each source pixel q in the DISTORTED capture:
//           d      = normalised point under K_SOURCE
//           u      = model.undistort(params, d)          -- inverse lens mapping
//           entry  = K_OUTPUT * u                        -- position on the rectified grid
//       Applying this to a rectified image warps it back into the raw sensor frame.
//
// Overscan: the EXR is sized (out_width + 2*overscan) x (out_height + 2*overscan).
// The extra ring around the base `out_width x out_height` rectangle is filled by
// clamping the nearest valid base entry, which lets neighbouring pixels in
// post-production be read without recomputing the map for out-of-frame taps.
// ---------------------------------------------------------------------------

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "librecam/camera_model.hpp"
#include "librecam/lens_model.hpp"

namespace librecam {

/// One recorded lens parameter carried inside the STMap metadata.
struct StmapParam {
  std::string name;        ///< Parameter identifier within the model ("k1", "p1", ...).
  double value = 0.0;      ///< Recorded parameter value.
  bool estimated = false;  ///< True when the value is produced by an estimator (unknown);
                           ///< false when measured/known from a calibration.
};

/// Provenance carried by the STMap: the model used, its parameters with flags and
/// the two intrinsics that tie pixels to normalised coordinates.
struct StmapMetadata {
  std::string lens_model_id;  ///< Registered model id (e.g. "brown_conrady").
  int version = 1;            ///< Formulation version of the model in use.
  std::vector<StmapParam> parameters;
  Intrinsics source_intrinsics{};   ///< Pinhole intrinsics of the distorted capture (K_SOURCE).
  Intrinsics output_intrinsics{};   ///< Pinhole intrinsics of the rectified grid (K_OUTPUT).
  int overscan = 0;                 ///< Border padding in pixels on every side of the base grid.
  std::uint32_t stmap_version = 1;  ///< Version of this on-disk STMap schema.

  [[nodiscard]] bool is_fully_estimated() const {
    return std::all_of(parameters.begin(), parameters.end(),
                       [](const StmapParam& p) { return p.estimated; });
  }
};

enum class StmapKind : int {
  Undistort = 0,  ///< Distorted frame -> rectified view (inverse warping of the source).
  Redistort = 1   ///< Rectified view -> distorted frame (forward warping).
};

[[nodiscard]] const char* stmap_kind_name(StmapKind kind);

/// Geometry of the written map.
struct StmapOptions {
  int width = 0;     ///< Base rectified grid width in pixels (excluded from overscan).
  int height = 0;    ///< Base rectified grid height in pixels.
  int overscan = 0;  ///< Extra pixels added to each side of the base rectangle (>= 0).
};

/// Source/target framing for one STMap variant.
struct StmapFraming {
  Intrinsics source_intrinsics{};
  Intrinsics output_intrinsics{};
  int source_width = 0;   ///< Width of the distorted capture referenced by source_intrinsics.
  int source_height = 0;  ///< Height of the distorted capture.
};

/// Serialisable descriptor of an STMap write request.
struct StmapWriteConfig {
  const LensModel* model = nullptr;       ///< Model that produced the mapping.
  std::vector<double> params{};           ///< Length must equal model->parameter_count().
  StmapMetadata meta{};                   ///< Metadata embedded in the output file.
  StmapOptions geometry{};                ///< Grid dimensions and overscan margin.
  StmapFraming framing{};                 ///< Source vs output intrinsics/resolutions.
  StmapKind kind = StmapKind::Undistort;  ///< Variant to export.
};

/// Reads back the embedded metadata of an EXR written by these writers.
Result<StmapMetadata> read_stmap_metadata(const std::string& path);

/// Writes `config.kind` as an RGBA Float32 EXR at `path`:
///  - channel names 'stU'/'stV', alpha channel left zeroed;
///  - non-finite/out-of-domain samples are stored as NaN rather than aborting;
///  - embedded attributes include lens model id, version and per-parameter values
///    with their estimated/known flags (see THIRD_PARTY_NOTICES for OIIO licence).
Result<void> write_stmap(const StmapWriteConfig& config, const std::string& path);

}  // namespace librecam
