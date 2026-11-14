#pragma once

// The OFX plugin's work, free of any host (chunk 15D): read the lens parameter file written by the
// lens exporter (`lens.ofx.json`, format "librecam.ofx_params" version 1), find the lens at a
// frame, and warp an image with it. `plugin.cpp` and `params.cpp` are a thin OFX layer over this.
//
// The warp is `warp_with_lens`, the same resample the STMaps describe, so the plugin and the maps
// agree. For a zoom or focus shot the file lists several frames; between two listed frames the
// intrinsics and parameters are interpolated linearly, outside them the nearest is held. When the
// host renders at another size (a proxy resolution), the intrinsics are scaled with the image.

#include <string>
#include <string_view>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/image_source.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/result.hpp"

namespace librecam::ofx {

enum class Direction : std::uint8_t { kUndistort, kRedistort };

struct LensFrame {
  int frame = 0;
  Intrinsics k;
  std::vector<double> params;  ///< In the model's parameter order.
};

struct LensFile {
  std::string model_id;
  int model_version = 1;
  int width = 0;  ///< The size the intrinsics refer to.
  int height = 0;
  bool animated = false;
  std::vector<LensFrame> frames;             ///< Sorted by frame; never empty.
  std::vector<std::string> estimated_names;  ///< Parameters that were guessed.
};

/// Fails for a wrong format or version, an unknown lens model or version, a missing or non-finite
/// number, or an empty frame list.
[[nodiscard]] Result<LensFile> parse_lens_file(std::string_view text);

/// The lens at `frame`: interpolated between listed frames, held outside them.
[[nodiscard]] LensFrame lens_at(const LensFile& file, double frame);

/// Warps `image` with the lens at `frame`. The image may be any size; the intrinsics are scaled
/// from the file's size to the image's.
[[nodiscard]] Result<ImageFrame> render(const LensFile& file, double frame, Direction direction,
                                        const ImageFrame& image);

}  // namespace librecam::ofx
