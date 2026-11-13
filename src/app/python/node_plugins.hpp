#pragma once

// Python node plugins (chunk 11I): the host side of registering graph nodes from plugins. A plugin
// describes a node (ports, a parameter schema, an image operation); the host checks the
// description, adds the node to a `NodeRegistry` and wraps the operation so that bad parameters,
// exceptions and malformed results come back as ordinary errors and are recorded, never thrown
// into the application. The operation itself is a callback: the Python binding supplies one that
// passes images to the plugin as NumPy arrays of shape (height, width, 4), float32, premultiplied
// RGBA, and takes the same back.

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "librecam/graph.hpp"
#include "librecam/graph_nodes.hpp"
#include "librecam/result.hpp"

namespace librecam {

enum class ParamType : std::uint8_t { kFloat, kInt, kBool, kString, kChoice };

[[nodiscard]] const char* to_string(ParamType type);

struct ParamSchema {
  std::string name;
  ParamType type = ParamType::kFloat;
  nlohmann::json default_value;      ///< Used when a graph does not set the parameter.
  std::optional<double> min;         ///< Numbers only.
  std::optional<double> max;         ///< Numbers only.
  std::vector<std::string> choices;  ///< kChoice only.
  std::string doc;
};

/// One image op: parameters (already checked and completed) and the input images, in port order,
/// to the output images, in port order.
using ImageOpFn = std::function<std::vector<ImageFrame>(const nlohmann::json& params,
                                                        const std::vector<ImageFrame>& inputs)>;

struct PluginNodeSpec {
  std::string name;  ///< Unique across the registry; plugins should namespace it, "plugin.gamma".
  int version = 1;
  std::vector<std::string> input_names;   ///< Image inputs, in order.
  std::vector<std::string> output_names;  ///< Image outputs, in order; at least one.
  std::vector<ParamSchema> params;
  ImageOpFn op;
  std::string source;  ///< The plugin file, for messages.
};

/// An error from loading a plugin or running one of its nodes.
struct NodePluginError {
  std::string source;
  std::string message;
};

class NodePluginHost {
 public:
  explicit NodePluginHost(NodeRegistry& registry) : registry_(&registry) {}

  /// Adds the node. Fails, and records why, for a bad name, a duplicate, a malformed schema or a
  /// missing op; the registry is left as it was.
  [[nodiscard]] Status register_node(PluginNodeSpec spec);

  /// The parameter schema of a registered plugin node as JSON (name, version, ports, params), or
  /// null when it is not one.
  [[nodiscard]] nlohmann::json schema_of(const std::string& name) const;
  [[nodiscard]] std::vector<std::string> node_names() const;

  /// Checks `params` against the schema and fills defaults; the result is what the op receives.
  [[nodiscard]] Result<nlohmann::json> complete_params(const std::string& name,
                                                       const nlohmann::json& params) const;

  /// Errors so far, oldest first. Shown to the user; never fatal.
  [[nodiscard]] const std::vector<NodePluginError>& errors() const {
    return *errors_;
  }
  /// Called for a failure with no better place to go (a plugin file that did not load).
  void record_error(const std::string& source, const std::string& message);

 private:
  NodeRegistry* registry_;
  std::map<std::string, PluginNodeSpec> specs_;
  // Shared with the wrapped ops, which outlive any move of the host.
  std::shared_ptr<std::vector<NodePluginError>> errors_ =
      std::make_shared<std::vector<NodePluginError>>();
};

}  // namespace librecam
