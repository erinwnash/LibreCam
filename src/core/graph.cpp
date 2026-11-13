#include "librecam/graph.hpp"

#include <picosha2.h>

#include <algorithm>
#include <iterator>
#include <set>
#include <tuple>
#include <utility>

namespace librecam {

namespace {

const PortSpec* find_port(const std::vector<PortSpec>& ports, const std::string& name) {
  for (const PortSpec& p : ports) {
    if (p.name == name) {
      return &p;
    }
  }
  return nullptr;
}

std::string sha256(const std::string& text) {
  return picosha2::hash256_hex_string(text.begin(), text.end());
}

}  // namespace

bool NodeRegistry::add(NodeType type) {
  const std::string name = type.name;
  return types_.emplace(name, std::move(type)).second;
}

const NodeType* NodeRegistry::find(const std::string& name) const {
  const auto it = types_.find(name);
  return it == types_.end() ? nullptr : &it->second;
}

std::vector<std::string> NodeRegistry::names() const {
  std::vector<std::string> out;
  out.reserve(types_.size());
  for (const auto& entry : types_) {
    out.push_back(entry.first);
  }
  return out;
}

Graph::Graph(const NodeRegistry& registry) : registry_(&registry) {}

const GraphNode* Graph::find_node(const std::string& id) const {
  for (const GraphNode& n : nodes_) {
    if (n.id == id) {
      return &n;
    }
  }
  return nullptr;
}

Status Graph::add_node(GraphNode node) {
  if (node.id.empty()) {
    return Error{"A node needs an id."};
  }
  if (find_node(node.id) != nullptr) {
    return Error{"Node '" + node.id + "' already exists."};
  }
  if (registry_->find(node.type) == nullptr) {
    return Error{"Node '" + node.id + "' has unknown type '" + node.type + "'."};
  }
  if (node.params.is_null()) {
    node.params = nlohmann::json::object();
  }
  if (!node.params.is_object()) {
    return Error{"Node '" + node.id + "' params must be an object."};
  }
  nodes_.push_back(std::move(node));
  return ok_status();
}

bool Graph::reaches(const std::string& from, const std::string& to) const {
  std::set<std::string> seen;
  std::vector<std::string> stack{from};
  while (!stack.empty()) {
    const std::string cur = stack.back();
    stack.pop_back();
    if (cur == to) {
      return true;
    }
    if (!seen.insert(cur).second) {
      continue;
    }
    for (const GraphEdge& e : edges_) {
      if (e.from_node == cur) {
        stack.push_back(e.to_node);
      }
    }
  }
  return false;
}

Status Graph::connect(const GraphEdge& edge) {
  const GraphNode* from = find_node(edge.from_node);
  const GraphNode* to = find_node(edge.to_node);
  if (from == nullptr || to == nullptr) {
    return Error{"Edge names a node that does not exist."};
  }
  const PortSpec* out = find_port(registry_->find(from->type)->outputs, edge.from_port);
  const PortSpec* in = find_port(registry_->find(to->type)->inputs, edge.to_port);
  if (out == nullptr) {
    return Error{"Node '" + from->id + "' has no output '" + edge.from_port + "'."};
  }
  if (in == nullptr) {
    return Error{"Node '" + to->id + "' has no input '" + edge.to_port + "'."};
  }
  if (out->type != in->type) {
    return Error{"Cannot connect " + out->type + " output to " + in->type + " input."};
  }
  for (const GraphEdge& e : edges_) {
    if (e.to_node == edge.to_node && e.to_port == edge.to_port) {
      return Error{"Input '" + edge.to_port + "' of '" + to->id + "' is already connected."};
    }
  }
  if (reaches(edge.to_node, edge.from_node)) {
    return Error{"Connecting '" + from->id + "' to '" + to->id + "' would make a cycle."};
  }
  edges_.push_back(edge);
  return ok_status();
}

Status Graph::disconnect(const std::string& to_node, const std::string& to_port) {
  const auto it = std::ranges::find_if(
      edges_, [&](const GraphEdge& e) { return e.to_node == to_node && e.to_port == to_port; });
  if (it == edges_.end()) {
    return Error{"Input '" + to_port + "' of '" + to_node + "' is not connected."};
  }
  edges_.erase(it);
  return ok_status();
}

Status Graph::remove_node(const std::string& node_id) {
  const auto it = std::ranges::find_if(nodes_, [&](const GraphNode& n) { return n.id == node_id; });
  if (it == nodes_.end()) {
    return Error{"Unknown node '" + node_id + "'."};
  }
  nodes_.erase(it);
  std::erase_if(edges_,
                [&](const GraphEdge& e) { return e.from_node == node_id || e.to_node == node_id; });
  return ok_status();
}

Status Graph::set_params(const std::string& node_id, nlohmann::json params) {
  for (GraphNode& n : nodes_) {
    if (n.id == node_id) {
      if (params.is_null()) {
        params = nlohmann::json::object();
      }
      if (!params.is_object()) {
        return Error{"Node params must be an object."};
      }
      n.params = std::move(params);
      return ok_status();
    }
  }
  return Error{"Unknown node '" + node_id + "'."};
}

std::vector<std::string> Graph::topological_order() const {
  std::map<std::string, int> pending;
  for (const GraphNode& n : nodes_) {
    pending[n.id] = 0;
  }
  for (const GraphEdge& e : edges_) {
    ++pending[e.to_node];
  }
  std::set<std::string> ready;  // sorted, so ties break by id
  for (const auto& [id, count] : pending) {
    if (count == 0) {
      ready.insert(id);
    }
  }
  std::vector<std::string> order;
  while (!ready.empty()) {
    const std::string id = *ready.begin();
    ready.erase(ready.begin());
    order.push_back(id);
    for (const GraphEdge& e : edges_) {
      if (e.from_node == id && --pending[e.to_node] == 0) {
        ready.insert(e.to_node);
      }
    }
  }
  return order;
}

Result<std::string> Graph::digest_impl(const std::string& id,
                                       std::map<std::string, std::string>& memo) const {
  const auto hit = memo.find(id);
  if (hit != memo.end()) {
    return hit->second;
  }
  const GraphNode* node = find_node(id);
  if (node == nullptr) {
    return Error{"Unknown node '" + id + "'."};
  }
  const NodeType* type = registry_->find(node->type);
  std::string text = type->name + "@" + std::to_string(type->version) + "|" + node->params.dump();
  for (const PortSpec& port : type->inputs) {  // declared order keeps the digest stable
    text += "|" + port.name + "=";
    for (const GraphEdge& e : edges_) {
      if (e.to_node == id && e.to_port == port.name) {
        const Result<std::string> up = digest_impl(e.from_node, memo);
        if (!up.ok()) {
          return up;
        }
        text += up.value() + ":" + e.from_port;
      }
    }
  }
  std::string out = sha256(text);
  memo[id] = out;
  return out;
}

Result<std::string> Graph::digest(const std::string& node_id) const {
  std::map<std::string, std::string> memo;
  return digest_impl(node_id, memo);
}

Result<std::map<std::string, GraphValue>> Graph::evaluate(const std::string& node_id) {
  if (find_node(node_id) == nullptr) {
    return Error{"Unknown node '" + node_id + "'."};
  }
  std::map<std::string, std::string> memo;
  std::map<std::string, std::map<std::string, GraphValue>> results;
  // Only the nodes `node_id` depends on, in topological order.
  for (const std::string& id : topological_order()) {
    if (!reaches(id, node_id)) {
      continue;
    }
    const Result<std::string> key = digest_impl(id, memo);
    if (!key.ok()) {
      return Error{key.error().message};
    }
    const auto cached = cache_.find(key.value());
    if (cached != cache_.end()) {
      ++stats_.cache_hits;
      results[id] = cached->second;
      continue;
    }
    const GraphNode* node = find_node(id);
    const NodeType* type = registry_->find(node->type);
    std::map<std::string, GraphValue> inputs;
    for (const PortSpec& port : type->inputs) {
      bool fed = false;
      for (const GraphEdge& e : edges_) {
        if (e.to_node == id && e.to_port == port.name) {
          inputs[port.name] = results.at(e.from_node).at(e.from_port);
          fed = true;
        }
      }
      if (!fed) {
        return Error{"Node '" + id + "' input '" + port.name + "' is not connected."};
      }
    }
    if (!type->eval) {
      return Error{"Node type '" + type->name + "' has no implementation."};
    }
    auto out = type->eval(node->params, inputs);
    if (!out.ok()) {
      return Error{"Node '" + id + "': " + out.error().message};
    }
    ++stats_.evaluated;
    cache_[key.value()] = out.value();
    results[id] = std::move(out.value());
  }
  return results.at(node_id);
}

void Graph::clear_cache() {
  cache_.clear();
}

nlohmann::json Graph::to_json() const {
  std::vector<const GraphNode*> sorted_nodes;
  sorted_nodes.reserve(nodes_.size());
  std::ranges::transform(nodes_, std::back_inserter(sorted_nodes),
                         [](const GraphNode& n) { return &n; });
  std::ranges::sort(sorted_nodes,
                    [](const GraphNode* a, const GraphNode* b) { return a->id < b->id; });
  nlohmann::json nodes = nlohmann::json::array();
  for (const GraphNode* n : sorted_nodes) {
    nodes.push_back({{"id", n->id},
                     {"type", n->type},
                     {"version", registry_->find(n->type)->version},
                     {"params", n->params}});
  }
  std::vector<GraphEdge> sorted_edges = edges_;
  std::ranges::sort(sorted_edges, [](const GraphEdge& a, const GraphEdge& b) {
    return std::tie(a.to_node, a.to_port) < std::tie(b.to_node, b.to_port);
  });
  nlohmann::json edges = nlohmann::json::array();
  for (const GraphEdge& e : sorted_edges) {
    edges.push_back({{"from_node", e.from_node},
                     {"from_port", e.from_port},
                     {"to_node", e.to_node},
                     {"to_port", e.to_port}});
  }
  return {{"nodes", nodes}, {"edges", edges}};
}

Result<Graph> Graph::from_json(const NodeRegistry& registry, const nlohmann::json& json) {
  if (!json.is_object() || !json.contains("nodes") || !json["nodes"].is_array() ||
      !json.contains("edges") || !json["edges"].is_array()) {
    return Error{"A graph needs 'nodes' and 'edges' arrays."};
  }
  Graph graph(registry);
  for (const nlohmann::json& n : json["nodes"]) {
    if (!n.is_object() || !n.contains("id") || !n["id"].is_string() || !n.contains("type") ||
        !n["type"].is_string()) {
      return Error{"A graph node needs string 'id' and 'type'."};
    }
    if (n.contains("version") && !n["version"].is_number_integer()) {
      return Error{"A graph node's version must be a whole number."};
    }
    const NodeType* type = registry.find(n["type"].get<std::string>());
    if (type != nullptr && n.value("version", type->version) > type->version) {
      return Error{"Node '" + n["id"].get<std::string>() + "' was saved by a newer version of '" +
                   type->name + "'."};
    }
    const Status added = graph.add_node({.id = n["id"].get<std::string>(),
                                         .type = n["type"].get<std::string>(),
                                         .params = n.value("params", nlohmann::json::object())});
    if (!added.ok()) {
      return Error{added.error().message};
    }
  }
  for (const nlohmann::json& e : json["edges"]) {
    for (const char* key : {"from_node", "from_port", "to_node", "to_port"}) {
      if (!e.is_object() || !e.contains(key) || !e[key].is_string()) {
        return Error{"A graph edge needs string from_node, from_port, to_node and to_port."};
      }
    }
    const Status connected = graph.connect({.from_node = e["from_node"].get<std::string>(),
                                            .from_port = e["from_port"].get<std::string>(),
                                            .to_node = e["to_node"].get<std::string>(),
                                            .to_port = e["to_port"].get<std::string>()});
    if (!connected.ok()) {
      return Error{connected.error().message};
    }
  }
  return graph;
}

}  // namespace librecam
