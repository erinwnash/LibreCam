#pragma once

#include <memory>
#include <utility>

#include "librecam/graph.hpp"
#include "librecam/image_source.hpp"
#include "librecam/proxy.hpp"

namespace librecam {

/// Port types of the v1 node library. "image" carries a shared `ImageFrame` (float RGBA,
/// premultiplied, top-left origin); "proxy" a shared `ProxyImage`; "path" a `std::string`.
using ImagePtr = std::shared_ptr<const ImageFrame>;
using ProxyPtr = std::shared_ptr<const ProxyImage>;

inline GraphValue image_value(ImageFrame frame) {
  return GraphValue{.type = "image",
                    .data = ImagePtr(std::make_shared<const ImageFrame>(std::move(frame)))};
}

/// Adds the v1 nodes. Each is deterministic in its params and inputs; versions start at 1.
///
///   read        params {path, frame = 0}; path is anything `open_image_source` takes. -> image
///   proxy       params as `ProxySpec::to_json`; image -> proxy
///   undistort   params {lens_model, params[], source{fx,fy,cx,cy}, output{...}, kind}; image ->
///               image. Samples the image at exactly the positions `build_stmap` gives for the
///               same lens, bilinearly; pixels with no valid sample are transparent black.
///   stabilize   params {dx, dy, roll_deg}; image -> image. Moves the image by (dx, dy) pixels,
///               then rolls it about its centre (positive rolls +x towards +y).
///   write       params {path}; image -> path. Writes a float EXR (or any format the extension
///               names) and returns the path. The write is skipped when the result is cached.
void register_v1_nodes(NodeRegistry& registry);

}  // namespace librecam
