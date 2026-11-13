#pragma once

#include <any>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "librecam/result.hpp"

namespace librecam {

/// A value on a port. `type` names the port type ("image", "number", ...); `data` holds the
/// payload and is only read by node implementations that declared that type.
struct GraphValue {
  std::string type;
  std::any data;
};

struct PortSpec {
  std::string name;
  std::string type;
};

/// What a kind of node takes and gives. The `version` is part of every cache key, so changing a
/// node's behaviour means bumping it.
struct NodeType {
  std::string name;
  int version = 1;
  std::vector<PortSpec> inputs;
  std::vector<PortSpec> outputs;
  /// Inputs by port name in, outputs by port name out. Must be deterministic in its arguments.
  using Eval = std::function<Result<std::map<std::string, GraphValue>>(
      const nlohmann::json& params, const std::map<std::string, GraphValue>& inputs)>;
  Eval eval;
};

/// The node kinds a graph may use.
class NodeRegistry {
 public:
  /// False when a type of that name is already registered.
  bool add(NodeType type);
  [[nodiscard]] const NodeType* find(const std::string& name) const;
  /// Registered type names, alphabetical.
  [[nodiscard]] std::vector<std::string> names() const;

 private:
  std::map<std::string, NodeType> types_;
};

struct GraphNode {
  std::string id;
  std::string type;
  nlohmann::json params = nlohmann::json::object();
};

/// Output port `from_port` of `from_node` feeds input port `to_port` of `to_node`.
struct GraphEdge {
  std::string from_node;
  std::string from_port;
  std::string to_node;
  std::string to_port;
};

struct GraphStats {
  std::size_t evaluated = 0;  ///< Node evaluations run (cache misses).
  std::size_t cache_hits = 0;
};

/// Directed acyclic graph of processing nodes with typed ports. Evaluation is deterministic:
/// nodes run in topological order with ties broken by node id, and results are cached by a digest
/// of the node type, its version, its params and the digests of its inputs, so an unchanged
/// subgraph is not run again. Not thread safe; use one Graph per thread.
class Graph {
 public:
  explicit Graph(const NodeRegistry& registry);

  /// Fails on a duplicate id or an unknown type.
  [[nodiscard]] Status add_node(GraphNode node);
  /// Fails on unknown nodes or ports, a port type mismatch, an input that is already fed, or an
  /// edge that would close a cycle (the graph is left unchanged).
  [[nodiscard]] Status connect(const GraphEdge& edge);
  /// Drops the edge feeding input `to_port` of `to_node`.
  [[nodiscard]] Status disconnect(const std::string& to_node, const std::string& to_port);
  /// Drops a node and every edge that touches it.
  [[nodiscard]] Status remove_node(const std::string& node_id);
  [[nodiscard]] Status set_params(const std::string& node_id, nlohmann::json params);

  [[nodiscard]] const std::vector<GraphNode>& nodes() const {
    return nodes_;
  }
  [[nodiscard]] const std::vector<GraphEdge>& edges() const {
    return edges_;
  }

  /// Node ids in evaluation order.
  [[nodiscard]] std::vector<std::string> topological_order() const;

  /// Runs `node_id` and everything it depends on; returns its outputs by port name.
  [[nodiscard]] Result<std::map<std::string, GraphValue>> evaluate(const std::string& node_id);

  /// Digest that identifies what `node_id` would compute. Equal digests, equal results.
  [[nodiscard]] Result<std::string> digest(const std::string& node_id) const;

  [[nodiscard]] const GraphStats& stats() const {
    return stats_;
  }
  void clear_cache();

  /// {"nodes": [{id, type, version, params}], "edges": [...]}, sorted by id so equal graphs give
  /// equal text. For the project file.
  [[nodiscard]] nlohmann::json to_json() const;
  /// Rebuilds a graph; rejects unknown types, a version newer than the registry's, and cycles.
  [[nodiscard]] static Result<Graph> from_json(const NodeRegistry& registry,
                                               const nlohmann::json& json);

 private:
  [[nodiscard]] bool reaches(const std::string& from, const std::string& to) const;
  [[nodiscard]] const GraphNode* find_node(const std::string& id) const;
  Result<std::string> digest_impl(const std::string& id,
                                  std::map<std::string, std::string>& memo) const;

  const NodeRegistry* registry_;
  std::vector<GraphNode> nodes_;
  std::vector<GraphEdge> edges_;
  std::map<std::string, std::map<std::string, GraphValue>> cache_;  ///< By digest.
  GraphStats stats_;
};

}  // namespace librecam
