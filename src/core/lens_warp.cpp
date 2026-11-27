#include "librecam/lens_warp.hpp"

#include <cstddef>

#include "librecam/parallel.hpp"
#include "nodes/node_util.hpp"

namespace librecam {

Result<StmapGrid> lens_warp_map(const LensWarp& warp, int image_width, int image_height) {
  if (warp.model == nullptr) {
    return Error{"no lens model to warp with"};
  }
  if (!warp.overscan.valid()) {
    return Error{"the overscan must be 0 or more on every side"};
  }
  const Overscan& o = warp.overscan;
  const bool undistort = warp.kind == StmapKind::kUndistort;
  // The plate's size: the input when undistorting, the input less the overscan when redistorting a render.
  const int plate_w = undistort ? image_width : image_width - o.left - o.right;
  const int plate_h = undistort ? image_height : image_height - o.top - o.bottom;
  if (plate_w <= 0 || plate_h <= 0) {
    return Error{"the image is smaller than its overscan"};
  }
  StmapRequest request;
  request.model = warp.model;
  request.params = warp.params;
  request.kind = warp.kind;
  request.width = plate_w;
  request.height = plate_h;
  request.source_intrinsics = warp.source;
  request.source_width = plate_w;
  request.source_height = plate_h;
  if (undistort) {
    request.overscan = o;  // the straight image grows; its intrinsics stay relative to the plate
    request.output_intrinsics = warp.output;
    request.output_width = plate_w;
    request.output_height = plate_h;
  } else {
    // The plate's grid, reading the overscanned straight image (the input) through its shifted centre.
    request.output_intrinsics = overscanned(warp.output, o);
    request.output_width = image_width;
    request.output_height = image_height;
  }
  return build_stmap(request);
}

ImageFrame apply_lens_map(const ImageFrame& image, const StmapGrid& grid) {
  ImageFrame out = nodes::blank_like(image);  // keeps what the file carries (metadata, timecode)
  out.width = grid.width;
  out.height = grid.height;
  out.rgba.assign(static_cast<std::size_t>(out.width) * static_cast<std::size_t>(out.height) * 4U, 0.0F);
  parallel_for(static_cast<std::size_t>(out.height), [&](std::size_t row) {
    const int y = static_cast<int>(row);
    for (int x = 0; x < out.width; ++x) {
      const float* m = &grid.rgba[(static_cast<std::size_t>(y) * grid.width + x) * 4];
      if (m[3] < 0.5F) {
        continue;
      }
      nodes::sample_bilinear(image, static_cast<double>(m[0]) * image.width, static_cast<double>(m[1]) * image.height,
                             out.rgba.data() + 4 * (static_cast<std::size_t>(y) * out.width + x));
    }
  });
  return out;
}

Result<ImageFrame> warp_with_lens(const ImageFrame& image, const LensWarp& warp) {
  auto map = lens_warp_map(warp, image.width, image.height);
  if (!map.ok()) {
    return map.error();
  }
  return apply_lens_map(image, map.value());
}

}  // namespace librecam
