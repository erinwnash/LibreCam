#include <OpenImageIO/imageio.h>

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
    OIIO::ImageSpec spec(in->width, in->height, 4, OIIO::TypeDesc::FLOAT);
    spec.channelnames = {"R", "G", "B", "A"};
    spec.alpha_channel = 3;
    std::unique_ptr<OIIO::ImageOutput> out = OIIO::ImageOutput::create(path);
    if (!out) {
      return fail("write", "cannot create writer for '" + path + "': " + OIIO::geterror());
    }
    if (!out->open(path, spec)) {
      return fail("write", "cannot open '" + path + "': " + out->geterror());
    }
    if (!out->write_image(OIIO::TypeDesc::FLOAT, in->rgba.data())) {
      const std::string err = out->geterror();
      out->close();
      return fail("write", "write failed for '" + path + "': " + err);
    }
    if (!out->close()) {
      return fail("write", "close failed for '" + path + "': " + out->geterror());
    }
    return single("path", path);
  };
  registry.add(std::move(type));
}

}  // namespace librecam::nodes
