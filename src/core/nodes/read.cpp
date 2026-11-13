#include <filesystem>

#include "nodes/node_util.hpp"

namespace librecam {

namespace nodes {

void add_read_node(NodeRegistry& registry) {
  NodeType type;
  type.name = "read";
  type.outputs = {port("out", "image")};
  type.eval = [](const nlohmann::json& params, const Inputs&) -> Result<Outputs> {
    if (!params.contains("path") || !params["path"].is_string()) {
      return fail("read", "params.path is required");
    }
    double frame = 0.0;
    if (!number_param(params, "frame", 0.0, frame)) {
      return fail("read", "params.frame must be a number");
    }
    auto source = open_image_source(std::filesystem::path(params["path"].get<std::string>()));
    if (!source.ok()) {
      return fail("read", source.error().message);
    }
    auto loaded = source.value()->frame(static_cast<int>(frame));
    if (!loaded.ok()) {
      return fail("read", loaded.error().message);
    }
    return single("image", ImagePtr(loaded.value()));
  };
  registry.add(std::move(type));
}

}  // namespace nodes

void register_v1_nodes(NodeRegistry& registry) {
  nodes::add_read_node(registry);
  nodes::add_proxy_node(registry);
  nodes::add_undistort_node(registry);
  nodes::add_stabilize_node(registry);
  nodes::add_write_node(registry);
}

}  // namespace librecam
