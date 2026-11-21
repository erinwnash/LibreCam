#include "librecam/output_guard.hpp"
#include "nodes/node_util.hpp"

namespace librecam::nodes {

void add_write_node(NodeRegistry& registry) {
  NodeType type;
  type.name = "write";
  type.inputs = {port("in", "image")};
  type.outputs = {port("out", "path")};
  type.eval = [](const nlohmann::json& params, const Inputs& inputs) -> Result<Outputs> {
    if (!params.contains("path") || !params["path"].is_string() ||
        params["path"].get<std::string>().empty()) {
      return fail("write", "params.path is required");
    }
    const std::string path = params["path"].get<std::string>();
    const ImagePtr in = input_image(inputs);
    // Through the output guard: tagged as ours, never over an input or an image LibreCam did not make.
    const Status written = write_tagged_pixels(path, in->width, in->height, in->rgba);
    if (!written.ok()) {
      return fail("write", written.error().message);
    }
    return single("path", path);
  };
  registry.add(std::move(type));
}

}  // namespace librecam::nodes
