#pragma once

// Node graph editor model (chunk 11C). Everything the editor panel does lives here, without Qt,
// so it is testable headless and scriptable from Python: create, connect, move, select, copy and
// paste, inspect and edit parameters, previews on nodes, undo and layout save.
//
// Library choice (GUI ADR, 0001): custom. The editor is a thin view over this model, so no node
// editor library is bundled and nothing is added to THIRD_PARTY_NOTICES.md.

#include <cstddef>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "librecam/graph.hpp"
#include "librecam/graph_nodes.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct NodePosition {
  double x = 0.0;
  double y = 0.0;
};

struct NodeRect {
  double x = 0.0;
  double y = 0.0;
  double width = 0.0;
  double height = 0.0;
};

/// A node type that matches a creation query, best first.
struct NodeTypeMatch {
  std::string name;
  int score = 0;
};

/// Pan and zoom of the canvas. Scene coordinates are what node positions use.
struct EditorView {
  double pan_x = 0.0;  ///< Screen position of the scene origin.
  double pan_y = 0.0;
  double zoom = 1.0;
  static constexpr double kMinZoom = 0.1;
  static constexpr double kMaxZoom = 8.0;
};

/// What the inspector shows for one node.
struct NodeInfo {
  std::string id;
  std::string type;
  int version = 1;
  nlohmann::json params;
  std::vector<PortSpec> inputs;
  std::vector<PortSpec> outputs;
  std::map<std::string, std::string> fed_by;  ///< Input port -> "node.port".
};

class GraphEditorModel {
 public:
  static constexpr double kNodeWidth = 160.0;
  static constexpr double kNodeHeaderHeight = 28.0;
  static constexpr double kPortRowHeight = 20.0;
  static constexpr std::size_t kUndoLimit = 100;

  explicit GraphEditorModel(const NodeRegistry& registry);

  [[nodiscard]] const Graph& graph() const {
    return graph_;
  }

  // --- Creation (keyboard first: type a few letters, take the top match) ---
  [[nodiscard]] std::vector<NodeTypeMatch> search_types(const std::string& query) const;
  /// Creates the best match for `query` at (x, y); returns the new node id.
  [[nodiscard]] Result<std::string> create_from_query(const std::string& query, double x, double y);
  [[nodiscard]] Result<std::string> create_node(const std::string& type, double x, double y);

  // --- Editing. Every call that succeeds is one undo step. ---
  [[nodiscard]] Status connect(const GraphEdge& edge);
  [[nodiscard]] Status disconnect(const std::string& to_node, const std::string& to_port);
  [[nodiscard]] Status remove_node(const std::string& id);
  [[nodiscard]] Status remove_selected();
  [[nodiscard]] Status move_node(const std::string& id, double x, double y);
  /// Sets one parameter (merging into the node's params). Moving through several values of the
  /// same parameter in a row, such as a slider drag, is one undo step.
  [[nodiscard]] Status set_param(const std::string& id, const std::string& key,
                                 const nlohmann::json& value);
  [[nodiscard]] bool undo();
  [[nodiscard]] bool redo();
  [[nodiscard]] bool can_undo() const {
    return !undo_.empty();
  }
  [[nodiscard]] bool can_redo() const {
    return !redo_.empty();
  }

  // --- Selection ---
  void select(const std::string& id, bool additive = false);
  void select_in_rect(const NodeRect& rect, bool additive = false);
  void clear_selection();
  [[nodiscard]] const std::set<std::string>& selection() const {
    return selection_;
  }
  [[nodiscard]] std::optional<NodeRect> node_rect(const std::string& id) const;
  [[nodiscard]] std::optional<NodePosition> position(const std::string& id) const;

  // --- Copy and paste. The clipboard text is JSON: the selected nodes and the edges between them.
  // ---
  [[nodiscard]] std::string copy_selection() const;
  /// Adds copies with new ids, offset by (dx, dy), and selects them; returns their ids.
  [[nodiscard]] Result<std::vector<std::string>> paste(const std::string& clipboard, double dx,
                                                       double dy);

  // --- Inspector and previews ---
  [[nodiscard]] Result<NodeInfo> inspect(const std::string& id) const;
  /// The first image output of `id`, shrunk to fit `max_edge` pixels; nullopt when the node has no
  /// image output or does not evaluate. Evaluation is cached by the graph.
  [[nodiscard]] std::optional<ImageFrame> preview(const std::string& id, int max_edge);
  /// Why the last preview did not work.
  [[nodiscard]] const std::string& preview_error() const {
    return preview_error_;
  }

  // --- View ---
  [[nodiscard]] const EditorView& view() const {
    return view_;
  }
  void pan(double dx, double dy);
  /// Zooms by `factor` keeping the scene point under screen position (sx, sy) fixed.
  void zoom_at(double factor, double sx, double sy);
  [[nodiscard]] NodePosition to_scene(double sx, double sy) const;
  [[nodiscard]] NodePosition to_screen(double x, double y) const;

  // --- Persistence: the graph, node positions and the view ---
  [[nodiscard]] nlohmann::json to_json() const;
  [[nodiscard]] static Result<GraphEditorModel> from_json(const NodeRegistry& registry,
                                                          const nlohmann::json& json);
  /// Layout alone, so a graph edited elsewhere can keep its positions.
  [[nodiscard]] nlohmann::json layout_json() const;
  void load_layout(const nlohmann::json& layout);

 private:
  struct Snapshot {
    nlohmann::json graph;
    std::map<std::string, NodePosition> positions;
    std::set<std::string> selection;
  };

  [[nodiscard]] Snapshot snapshot() const;
  void restore(const Snapshot& snap);
  /// Keeps `before` as an undo step unless `merge_key` continues the previous edit.
  void commit(Snapshot before, const std::string& merge_key = {});
  [[nodiscard]] std::string fresh_id(const std::string& base) const;

  const NodeRegistry* registry_;
  Graph graph_;
  std::map<std::string, NodePosition> positions_;
  std::set<std::string> selection_;
  EditorView view_;
  std::vector<Snapshot> undo_;
  std::vector<Snapshot> redo_;
  std::string last_merge_key_;
  std::string preview_error_;
};

}  // namespace librecam
