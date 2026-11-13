#include "graph/tracking_bridge.hpp"

#include <algorithm>
#include <utility>

namespace librecam {

namespace {

constexpr const char* kReadType = "read";

/// A copy of the graph as JSON with `frame` taken off every reader.
nlohmann::json without_frames(nlohmann::json graph) {
  if (graph.contains("nodes") && graph["nodes"].is_array()) {
    for (nlohmann::json& n : graph["nodes"]) {
      if (n.value("type", std::string()) == kReadType && n.contains("params") &&
          n["params"].is_object()) {
        n["params"].erase("frame");
      }
    }
  }
  return graph;
}

const PortSpec* output_of_type(const NodeType& type, const char* port_type) {
  const auto it =
      std::ranges::find_if(type.outputs, [&](const PortSpec& p) { return p.type == port_type; });
  return it == type.outputs.end() ? nullptr : &*it;
}

}  // namespace

TrackingBridge::TrackingBridge(const NodeRegistry& registry)
    : registry_(&registry), canonical_(registry), working_(registry) {}

Status TrackingBridge::set_graph(const nlohmann::json& graph_json) {
  auto built = Graph::from_json(*registry_, without_frames(graph_json));
  if (!built.ok()) {
    return Error{built.error().message};
  }
  working_ = built.value();
  canonical_ = std::move(built.value());
  return ok_status();
}

bool TrackingBridge::source_usable() const {
  return !source_.empty() && canonical_.digest(source_).ok();
}

Status TrackingBridge::set_source(const std::string& node_id) {
  const auto& nodes = canonical_.nodes();
  const auto node =
      std::ranges::find_if(nodes, [&](const GraphNode& n) { return n.id == node_id; });
  if (node == nodes.end()) {
    return Error{"The graph has no node '" + node_id + "'."};
  }
  const NodeType* type = registry_->find(node->type);
  if (output_of_type(*type, "proxy") == nullptr && output_of_type(*type, "image") == nullptr) {
    return Error{"Node '" + node_id + "' has no image or proxy output to track from."};
  }
  source_ = node_id;
  return ok_status();
}

Result<ProxyImage> TrackingBridge::proxy_for_frame(int frame) {
  if (source_.empty()) {
    return Error{"No graph output is chosen for tracking."};
  }
  if (!source_usable()) {
    return Error{"The graph output chosen for tracking, '" + source_ + "', no longer exists."};
  }
  for (const GraphNode& n : std::vector<GraphNode>(working_.nodes())) {
    if (n.type == kReadType) {
      nlohmann::json params = n.params;
      params["frame"] = frame;
      if (const Status s = working_.set_params(n.id, std::move(params)); !s.ok()) {
        return Error{s.error().message};
      }
    }
  }
  const auto out = working_.evaluate(source_);
  if (!out.ok()) {
    return Error{out.error().message};
  }
  const auto& nodes = working_.nodes();
  const auto node =
      std::ranges::find_if(nodes, [&](const GraphNode& n) { return n.id == source_; });
  const NodeType& type = *registry_->find(node->type);
  if (const PortSpec* proxy = output_of_type(type, "proxy"); proxy != nullptr) {
    return *std::any_cast<ProxyPtr>(out.value().at(proxy->name).data);
  }
  const PortSpec* image = output_of_type(type, "image");
  auto maker = ProxyMaker::create(ProxySpec{});
  if (!maker.ok()) {
    return Error{maker.error().message};
  }
  return maker.value().make(*std::any_cast<ImagePtr>(out.value().at(image->name).data));
}

std::string TrackingBridge::source_digest() const {
  if (source_.empty()) {
    return {};
  }
  const auto digest = canonical_.digest(source_);
  return digest.ok() ? digest.value() : std::string();
}

void TrackingBridge::record_tracked(int tracker_id) {
  tracked_[tracker_id] = source_digest();
}

void TrackingBridge::forget(int tracker_id) {
  tracked_.erase(tracker_id);
}

std::optional<InvalidationPrompt> TrackingBridge::pending_prompt() const {
  const std::string current = source_digest();
  InvalidationPrompt prompt;
  for (const auto& [id, digest] : tracked_) {
    if (digest != current) {
      prompt.tracker_ids.push_back(id);
    }
  }
  if (prompt.tracker_ids.empty()) {
    return std::nullopt;
  }
  const std::size_t n = prompt.tracker_ids.size();
  prompt.message = "The graph changed. " + std::to_string(n) +
                   (n == 1 ? " tracker was" : " trackers were") +
                   " tracked on the previous output, so " + (n == 1 ? "its" : "their") +
                   " results may no longer match. Keep them or clear them?";
  return prompt;
}

void TrackingBridge::accept_changes() {
  const std::string current = source_digest();
  for (auto& entry : tracked_) {
    entry.second = current;
  }
}

std::vector<int> TrackingBridge::invalidate_stale() {
  std::vector<int> dropped;
  if (const auto prompt = pending_prompt(); prompt.has_value()) {
    dropped = prompt->tracker_ids;
  }
  for (const int id : dropped) {
    tracked_.erase(id);
  }
  return dropped;
}

const GraphStats& TrackingBridge::stats() const {
  return working_.stats();
}

}  // namespace librecam
