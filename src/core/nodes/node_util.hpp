#pragma once

// Helpers shared by the v1 graph nodes. Private to the core library.

#include <any>
#include <cmath>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>

#include "librecam/graph_nodes.hpp"

namespace librecam::nodes {

using Outputs = std::map<std::string, GraphValue>;
using Inputs = std::map<std::string, GraphValue>;

inline Result<Outputs> fail(const std::string& node, const std::string& message) {
  return Error{node + ": " + message};
}

inline PortSpec port(const char* name, const char* type) {
  return PortSpec{.name = name, .type = type};
}

inline Outputs single(const char* type, std::any data) {
  return Outputs{{"out", GraphValue{.type = type, .data = std::move(data)}}};
}

inline ImagePtr input_image(const Inputs& inputs) {
  return std::any_cast<ImagePtr>(inputs.at("in").data);
}

/// A finite number under `key`, or `fallback` when the key is absent. False when it is present
/// and not a finite number.
inline bool number_param(const nlohmann::json& params, const char* key, double fallback,
                         double& out) {
  out = fallback;
  if (!params.contains(key)) {
    return true;
  }
  const nlohmann::json& v = params[key];
  if (!v.is_number()) {
    return false;
  }
  out = v.get<double>();
  return std::isfinite(out);
}

/// Premultiplied RGBA, bilinear, pixel centres at i + 0.5, taps outside the image count as zero.
inline void sample_bilinear(const ImageFrame& image, double x, double y, float* rgba) {
  const double fx = x - 0.5;
  const double fy = y - 0.5;
  const int x0 = static_cast<int>(std::floor(fx));
  const int y0 = static_cast<int>(std::floor(fy));
  const double tx = fx - x0;
  const double ty = fy - y0;
  for (int c = 0; c < 4; ++c) {
    rgba[c] = 0.0F;
  }
  for (int j = 0; j < 2; ++j) {
    for (int i = 0; i < 2; ++i) {
      const int px = x0 + i;
      const int py = y0 + j;
      if (px < 0 || py < 0 || px >= image.width || py >= image.height) {
        continue;
      }
      const double weight = (i == 0 ? 1.0 - tx : tx) * (j == 0 ? 1.0 - ty : ty);
      const float* p = image.pixel(px, py);
      for (int c = 0; c < 4; ++c) {
        rgba[c] += static_cast<float>(weight * p[c]);
      }
    }
  }
}

inline ImageFrame blank_like(const ImageFrame& image) {
  ImageFrame out;
  out.width = image.width;
  out.height = image.height;
  out.rgba.assign(image.rgba.size(), 0.0F);
  out.metadata = image.metadata;
  return out;
}

void add_read_node(NodeRegistry& registry);
void add_proxy_node(NodeRegistry& registry);
void add_undistort_node(NodeRegistry& registry);
void add_stabilize_node(NodeRegistry& registry);
void add_write_node(NodeRegistry& registry);

}  // namespace librecam::nodes
