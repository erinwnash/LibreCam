#include "nodes/node_util.hpp"

namespace librecam::nodes {

void add_proxy_node(NodeRegistry& registry) {
  NodeType type;
  type.name = "proxy";
  type.inputs = {port("in", "image")};
  type.outputs = {port("out", "proxy")};
  type.eval = [](const nlohmann::json& params, const Inputs& inputs) -> Result<Outputs> {
    auto spec = ProxySpec::from_json(params);
    if (!spec.ok()) {
      return fail("proxy", spec.error().message);
    }
    const std::string problem = spec.value().validate();
    if (!problem.empty()) {
      return fail("proxy", problem);
    }
    auto maker = ProxyMaker::create(spec.value());
    if (!maker.ok()) {
      return fail("proxy", maker.error().message);
    }
    return single(
        "proxy",
        ProxyPtr(std::make_shared<const ProxyImage>(maker.value().make(*input_image(inputs)))));
  };
  registry.add(std::move(type));
}

}  // namespace librecam::nodes
