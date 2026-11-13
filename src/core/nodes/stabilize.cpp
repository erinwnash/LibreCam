#include <numbers>

#include "nodes/node_util.hpp"

namespace librecam::nodes {

void add_stabilize_node(NodeRegistry& registry) {
  NodeType type;
  type.name = "stabilize";
  type.inputs = {port("in", "image")};
  type.outputs = {port("out", "image")};
  type.eval = [](const nlohmann::json& params, const Inputs& inputs) -> Result<Outputs> {
    double dx = 0.0;
    double dy = 0.0;
    double roll_deg = 0.0;
    if (!number_param(params, "dx", 0.0, dx) || !number_param(params, "dy", 0.0, dy) ||
        !number_param(params, "roll_deg", 0.0, roll_deg)) {
      return fail("stabilize", "dx, dy and roll_deg must be finite numbers");
    }
    const ImagePtr in = input_image(inputs);
    ImageFrame out = blank_like(*in);
    const double theta = roll_deg * std::numbers::pi / 180.0;
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    const double cx = in->width / 2.0;
    const double cy = in->height / 2.0;
    // Output pixel q samples the input at R(-theta)(q - centre) + centre - d.
    for (int y = 0; y < out.height; ++y) {
      for (int x = 0; x < out.width; ++x) {
        const double rx = x + 0.5 - cx;
        const double ry = y + 0.5 - cy;
        const double sx = c * rx + s * ry + cx - dx;
        const double sy = -s * rx + c * ry + cy - dy;
        sample_bilinear(*in, sx, sy,
                        out.rgba.data() + 4 * (static_cast<std::size_t>(y) * out.width + x));
      }
    }
    return single("image", ImagePtr(std::make_shared<const ImageFrame>(std::move(out))));
  };
  registry.add(std::move(type));
}

}  // namespace librecam::nodes
