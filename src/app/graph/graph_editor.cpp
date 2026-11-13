#include "graph/graph_editor.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <utility>

namespace librecam {

namespace {

std::string lower(std::string text) {
  std::ranges::transform(text, text.begin(),
                         [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return text;
}

/// 0 when `query` does not match `name`. Prefix beats substring beats subsequence.
int match_score(const std::string& name, const std::string& query) {
  const std::string n = lower(name);
  const std::string q = lower(query);
  if (q.empty()) {
    return 1;
  }
  const int length_penalty = static_cast<int>(n.size() - std::min(n.size(), q.size()));
  if (n.starts_with(q)) {
    return 1000 - length_penalty;
  }
  if (n.find(q) != std::string::npos) {
    return 500 - length_penalty;
  }
  std::size_t at = 0;
  std::size_t first = std::string::npos;
  std::size_t last = 0;
  for (const char c : q) {
    at = n.find(c, at);
    if (at == std::string::npos) {
      return 0;
    }
    first = first == std::string::npos ? at : first;
    last = at++;
  }
  return std::max(1, 100 - static_cast<int>(last - first));
}

NodePosition position_from(const nlohmann::json& j) {
  return NodePosition{.x = j.value("x", 0.0), .y = j.value("y", 0.0)};
}

}  // namespace

GraphEditorModel::GraphEditorModel(const NodeRegistry& registry)
    : registry_(&registry), graph_(registry) {}

// --- history ---------------------------------------------------------------------------------

GraphEditorModel::Snapshot GraphEditorModel::snapshot() const {
  return Snapshot{.graph = graph_.to_json(), .positions = positions_, .selection = selection_};
}

void GraphEditorModel::restore(const Snapshot& snap) {
  auto rebuilt = Graph::from_json(*registry_, snap.graph);
  if (rebuilt.ok()) {  // a snapshot we wrote ourselves; failing here would be a bug
    graph_ = std::move(rebuilt.value());
  }
  positions_ = snap.positions;
  selection_ = snap.selection;
}

void GraphEditorModel::commit(Snapshot before, const std::string& merge_key) {
  redo_.clear();
  const bool continues = !merge_key.empty() && merge_key == last_merge_key_ && !undo_.empty();
  last_merge_key_ = merge_key;
  if (continues) {
    return;
  }
  undo_.push_back(std::move(before));
  if (undo_.size() > kUndoLimit) {
    undo_.erase(undo_.begin());
  }
}

std::string GraphEditorModel::fresh_id(const std::string& base) const {
  for (int n = 1;; ++n) {
    std::string id = base + "_" + std::to_string(n);
    const auto& nodes = graph_.nodes();
    if (std::ranges::none_of(nodes, [&](const GraphNode& g) { return g.id == id; })) {
      return id;
    }
  }
}

bool GraphEditorModel::undo() {
  if (undo_.empty()) {
    return false;
  }
  redo_.push_back(snapshot());
  restore(undo_.back());
  undo_.pop_back();
  last_merge_key_.clear();
  return true;
}

bool GraphEditorModel::redo() {
  if (redo_.empty()) {
    return false;
  }
  undo_.push_back(snapshot());
  restore(redo_.back());
  redo_.pop_back();
  last_merge_key_.clear();
  return true;
}

// --- creation --------------------------------------------------------------------------------

std::vector<NodeTypeMatch> GraphEditorModel::search_types(const std::string& query) const {
  std::vector<NodeTypeMatch> hits;
  for (const std::string& name : registry_->names()) {
    const int score = match_score(name, query);
    if (score > 0) {
      hits.push_back({.name = name, .score = score});
    }
  }
  std::ranges::sort(hits, [](const NodeTypeMatch& a, const NodeTypeMatch& b) {
    return a.score != b.score ? a.score > b.score : a.name < b.name;
  });
  return hits;
}

Result<std::string> GraphEditorModel::create_from_query(const std::string& query, double x,
                                                        double y) {
  const auto hits = search_types(query);
  if (hits.empty()) {
    return Error{"No node type matches '" + query + "'."};
  }
  return create_node(hits.front().name, x, y);
}

Result<std::string> GraphEditorModel::create_node(const std::string& type, double x, double y) {
  if (registry_->find(type) == nullptr) {
    return Error{"Unknown node type '" + type + "'."};
  }
  Snapshot before = snapshot();
  const std::string id = fresh_id(type);
  const Status added = graph_.add_node({.id = id, .type = type, .params = {}});
  if (!added.ok()) {
    return Error{added.error().message};
  }
  positions_[id] = {.x = x, .y = y};
  commit(std::move(before));
  return id;
}

// --- editing ---------------------------------------------------------------------------------

Status GraphEditorModel::connect(const GraphEdge& edge) {
  Snapshot before = snapshot();
  const Status s = graph_.connect(edge);
  if (s.ok()) {
    commit(std::move(before));
  }
  return s;
}

Status GraphEditorModel::disconnect(const std::string& to_node, const std::string& to_port) {
  Snapshot before = snapshot();
  const Status s = graph_.disconnect(to_node, to_port);
  if (s.ok()) {
    commit(std::move(before));
  }
  return s;
}

Status GraphEditorModel::remove_node(const std::string& id) {
  Snapshot before = snapshot();
  const Status s = graph_.remove_node(id);
  if (s.ok()) {
    positions_.erase(id);
    selection_.erase(id);
    commit(std::move(before));
  }
  return s;
}

Status GraphEditorModel::remove_selected() {
  if (selection_.empty()) {
    return Error{"Nothing is selected."};
  }
  Snapshot before = snapshot();
  for (const std::string& id : std::set<std::string>(selection_)) {
    const Status s = graph_.remove_node(id);
    if (!s.ok()) {
      restore(before);
      return s;
    }
    positions_.erase(id);
  }
  selection_.clear();
  commit(std::move(before));
  return ok_status();
}

Status GraphEditorModel::move_node(const std::string& id, double x, double y) {
  const auto it = positions_.find(id);
  if (it == positions_.end()) {
    return Error{"Unknown node '" + id + "'."};
  }
  Snapshot before = snapshot();
  it->second = {.x = x, .y = y};
  commit(std::move(before), "move:" + id);
  return ok_status();
}

Status GraphEditorModel::set_param(const std::string& id, const std::string& key,
                                   const nlohmann::json& value) {
  const auto& nodes = graph_.nodes();
  const auto it = std::ranges::find_if(nodes, [&](const GraphNode& n) { return n.id == id; });
  if (it == nodes.end()) {
    return Error{"Unknown node '" + id + "'."};
  }
  Snapshot before = snapshot();
  nlohmann::json params = it->params;
  params[key] = value;
  const Status s = graph_.set_params(id, std::move(params));
  if (s.ok()) {
    commit(std::move(before), "param:" + id + ":" + key);
  }
  return s;
}

// --- selection -------------------------------------------------------------------------------

void GraphEditorModel::select(const std::string& id, bool additive) {
  if (!positions_.contains(id)) {
    return;
  }
  if (!additive) {
    selection_.clear();
  }
  selection_.insert(id);
}

std::optional<NodePosition> GraphEditorModel::position(const std::string& id) const {
  const auto it = positions_.find(id);
  return it == positions_.end() ? std::nullopt : std::optional<NodePosition>(it->second);
}

std::optional<NodeRect> GraphEditorModel::node_rect(const std::string& id) const {
  const auto pos = positions_.find(id);
  const auto& nodes = graph_.nodes();
  const auto node = std::ranges::find_if(nodes, [&](const GraphNode& n) { return n.id == id; });
  if (pos == positions_.end() || node == nodes.end()) {
    return std::nullopt;
  }
  const NodeType* type = registry_->find(node->type);
  const std::size_t rows = std::max(type->inputs.size(), type->outputs.size());
  return NodeRect{.x = pos->second.x,
                  .y = pos->second.y,
                  .width = kNodeWidth,
                  .height = kNodeHeaderHeight + kPortRowHeight * static_cast<double>(rows)};
}

void GraphEditorModel::select_in_rect(const NodeRect& rect, bool additive) {
  if (!additive) {
    selection_.clear();
  }
  for (const GraphNode& n : graph_.nodes()) {
    const auto r = node_rect(n.id);
    if (r && r->x < rect.x + rect.width && r->x + r->width > rect.x &&
        r->y < rect.y + rect.height && r->y + r->height > rect.y) {
      selection_.insert(n.id);
    }
  }
}

void GraphEditorModel::clear_selection() {
  selection_.clear();
}

// --- copy and paste --------------------------------------------------------------------------

std::string GraphEditorModel::copy_selection() const {
  nlohmann::json nodes = nlohmann::json::array();
  for (const GraphNode& n : graph_.nodes()) {
    if (!selection_.contains(n.id)) {
      continue;
    }
    const NodePosition pos = positions_.at(n.id);
    nodes.push_back(
        {{"id", n.id}, {"type", n.type}, {"params", n.params}, {"x", pos.x}, {"y", pos.y}});
  }
  nlohmann::json edges = nlohmann::json::array();
  for (const GraphEdge& e : graph_.edges()) {
    if (selection_.contains(e.from_node) && selection_.contains(e.to_node)) {
      edges.push_back({{"from_node", e.from_node},
                       {"from_port", e.from_port},
                       {"to_node", e.to_node},
                       {"to_port", e.to_port}});
    }
  }
  return nlohmann::json{{"nodes", nodes}, {"edges", edges}}.dump();
}

Result<std::vector<std::string>> GraphEditorModel::paste(const std::string& clipboard, double dx,
                                                         double dy) {
  const nlohmann::json clip = nlohmann::json::parse(clipboard, nullptr, false);
  if (!clip.is_object() || !clip.contains("nodes") || !clip["nodes"].is_array() ||
      !clip.contains("edges") || !clip["edges"].is_array()) {
    return Error{"The clipboard does not hold copied nodes."};
  }
  Snapshot before = snapshot();
  const auto fail = [&](const std::string& message) -> Result<std::vector<std::string>> {
    restore(before);
    return Error{message};
  };
  std::map<std::string, std::string> renamed;
  std::vector<std::string> created;
  for (const nlohmann::json& n : clip["nodes"]) {
    if (!n.is_object() || n.value("id", std::string()).empty() || !n.contains("type") ||
        !n["type"].is_string()) {
      return fail("A copied node needs an id and a type.");
    }
    const std::string type = n["type"].get<std::string>();
    const std::string id = fresh_id(type);
    const Status added = graph_.add_node(
        {.id = id, .type = type, .params = n.value("params", nlohmann::json::object())});
    if (!added.ok()) {
      return fail(added.error().message);
    }
    positions_[id] = {.x = n.value("x", 0.0) + dx, .y = n.value("y", 0.0) + dy};
    renamed[n["id"].get<std::string>()] = id;
    created.push_back(id);
  }
  for (const nlohmann::json& e : clip["edges"]) {
    const auto from = renamed.find(e.value("from_node", std::string()));
    const auto to = renamed.find(e.value("to_node", std::string()));
    if (from == renamed.end() || to == renamed.end()) {
      return fail("A copied edge names a node that was not copied.");
    }
    const Status linked = graph_.connect({.from_node = from->second,
                                          .from_port = e.value("from_port", std::string()),
                                          .to_node = to->second,
                                          .to_port = e.value("to_port", std::string())});
    if (!linked.ok()) {
      return fail(linked.error().message);
    }
  }
  selection_ = std::set<std::string>(created.begin(), created.end());
  commit(std::move(before));
  return created;
}

// --- inspector and previews ------------------------------------------------------------------

Result<NodeInfo> GraphEditorModel::inspect(const std::string& id) const {
  const auto& nodes = graph_.nodes();
  const auto node = std::ranges::find_if(nodes, [&](const GraphNode& n) { return n.id == id; });
  if (node == nodes.end()) {
    return Error{"Unknown node '" + id + "'."};
  }
  const NodeType* type = registry_->find(node->type);
  NodeInfo info{.id = id,
                .type = node->type,
                .version = type->version,
                .params = node->params,
                .inputs = type->inputs,
                .outputs = type->outputs,
                .fed_by = {}};
  for (const GraphEdge& e : graph_.edges()) {
    if (e.to_node == id) {
      info.fed_by[e.to_port] = e.from_node + "." + e.from_port;
    }
  }
  return info;
}

std::optional<ImageFrame> GraphEditorModel::preview(const std::string& id, int max_edge) {
  preview_error_.clear();
  const auto& nodes = graph_.nodes();
  const auto node = std::ranges::find_if(nodes, [&](const GraphNode& n) { return n.id == id; });
  if (node == nodes.end() || max_edge < 1) {
    preview_error_ = "Unknown node or size.";
    return std::nullopt;
  }
  const NodeType* type = registry_->find(node->type);
  const auto port =
      std::ranges::find_if(type->outputs, [](const PortSpec& p) { return p.type == "image"; });
  if (port == type->outputs.end()) {
    preview_error_ = "This node has no image output.";
    return std::nullopt;
  }
  const auto out = graph_.evaluate(id);
  if (!out.ok()) {
    preview_error_ = out.error().message;
    return std::nullopt;
  }
  const auto image = std::any_cast<ImagePtr>(out.value().at(port->name).data);
  const double scale =
      std::min(1.0, static_cast<double>(max_edge) / std::max(image->width, image->height));
  ImageFrame small;
  small.width = std::max(1, static_cast<int>(std::lround(image->width * scale)));
  small.height = std::max(1, static_cast<int>(std::lround(image->height * scale)));
  small.rgba.assign(static_cast<std::size_t>(small.width) * small.height * 4, 0.0F);
  for (int y = 0; y < small.height; ++y) {
    const int y0 =
        static_cast<int>(std::floor(y * image->height / static_cast<double>(small.height)));
    const int y1 = std::max(
        y0 + 1,
        static_cast<int>(std::floor((y + 1) * image->height / static_cast<double>(small.height))));
    for (int x = 0; x < small.width; ++x) {
      const int x0 =
          static_cast<int>(std::floor(x * image->width / static_cast<double>(small.width)));
      const int x1 = std::max(
          x0 + 1,
          static_cast<int>(std::floor((x + 1) * image->width / static_cast<double>(small.width))));
      float* dst = small.rgba.data() + 4 * (static_cast<std::size_t>(y) * small.width + x);
      int count = 0;
      for (int sy = y0; sy < std::min(y1, image->height); ++sy) {
        for (int sx = x0; sx < std::min(x1, image->width); ++sx) {
          const float* src = image->pixel(sx, sy);
          for (int c = 0; c < 4; ++c) {
            dst[c] += src[c];
          }
          ++count;
        }
      }
      for (int c = 0; c < 4 && count > 0; ++c) {
        dst[c] /= static_cast<float>(count);
      }
    }
  }
  return small;
}

// --- view ------------------------------------------------------------------------------------

void GraphEditorModel::pan(double dx, double dy) {
  view_.pan_x += dx;
  view_.pan_y += dy;
}

void GraphEditorModel::zoom_at(double factor, double sx, double sy) {
  const NodePosition scene = to_scene(sx, sy);
  view_.zoom = std::clamp(view_.zoom * factor, EditorView::kMinZoom, EditorView::kMaxZoom);
  view_.pan_x = sx - scene.x * view_.zoom;
  view_.pan_y = sy - scene.y * view_.zoom;
}

NodePosition GraphEditorModel::to_scene(double sx, double sy) const {
  return {.x = (sx - view_.pan_x) / view_.zoom, .y = (sy - view_.pan_y) / view_.zoom};
}

NodePosition GraphEditorModel::to_screen(double x, double y) const {
  return {.x = x * view_.zoom + view_.pan_x, .y = y * view_.zoom + view_.pan_y};
}

// --- persistence -----------------------------------------------------------------------------

nlohmann::json GraphEditorModel::layout_json() const {
  nlohmann::json positions = nlohmann::json::object();
  for (const auto& [id, p] : positions_) {
    positions[id] = {{"x", p.x}, {"y", p.y}};
  }
  return {{"positions", positions},
          {"view", {{"pan_x", view_.pan_x}, {"pan_y", view_.pan_y}, {"zoom", view_.zoom}}}};
}

void GraphEditorModel::load_layout(const nlohmann::json& layout) {
  if (layout.contains("positions") && layout["positions"].is_object()) {
    for (const GraphNode& n : graph_.nodes()) {
      if (layout["positions"].contains(n.id)) {
        positions_[n.id] = position_from(layout["positions"][n.id]);
      }
    }
  }
  if (layout.contains("view") && layout["view"].is_object()) {
    const nlohmann::json& v = layout["view"];
    view_.pan_x = v.value("pan_x", 0.0);
    view_.pan_y = v.value("pan_y", 0.0);
    view_.zoom = std::clamp(v.value("zoom", 1.0), EditorView::kMinZoom, EditorView::kMaxZoom);
  }
}

nlohmann::json GraphEditorModel::to_json() const {
  nlohmann::json out = layout_json();
  out["graph"] = graph_.to_json();
  return out;
}

Result<GraphEditorModel> GraphEditorModel::from_json(const NodeRegistry& registry,
                                                     const nlohmann::json& json) {
  if (!json.is_object() || !json.contains("graph")) {
    return Error{"An editor file needs a 'graph'."};
  }
  auto graph = Graph::from_json(registry, json["graph"]);
  if (!graph.ok()) {
    return Error{graph.error().message};
  }
  GraphEditorModel model(registry);
  model.graph_ = std::move(graph.value());
  for (const GraphNode& n : model.graph_.nodes()) {
    model.positions_[n.id] = {};  // nodes with no saved position start at the origin
  }
  model.load_layout(json);
  return model;
}

}  // namespace librecam
