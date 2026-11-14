#include "librecam/lens_warp.hpp"

#include <cstddef>

#include "nodes/node_util.hpp"

namespace librecam {

Result<ImageFrame> warp_with_lens(const ImageFrame& image, const LensWarp& warp) {
  if (warp.model == nullptr) {
    return Error{"no lens model to warp with"};
  }
  StmapRequest request;
  request.model = warp.model;
  request.params = warp.params;
  request.kind = warp.kind;
  request.width = image.width;
  request.height = image.height;
  request.source_intrinsics = warp.source;
  request.output_intrinsics = warp.output;
  request.source_width = image.width;
  request.source_height = image.height;
  request.output_width = image.width;
  request.output_height = image.height;
  const auto map = build_stmap(request);
  if (!map.ok()) {
    return map.error();
  }
  ImageFrame out = nodes::blank_like(image);
  const StmapGrid& grid = map.value();
  for (int y = 0; y < out.height; ++y) {
    for (int x = 0; x < out.width; ++x) {
      const float* m = &grid.rgba[(static_cast<std::size_t>(y) * grid.width + x) * 4];
      if (m[3] < 0.5F) {
        continue;
      }
      nodes::sample_bilinear(image, static_cast<double>(m[0]) * image.width,
                             static_cast<double>(m[1]) * image.height,
                             out.rgba.data() + 4 * (static_cast<std::size_t>(y) * out.width + x));
    }
  }
  return out;
}

}  // namespace librecam
