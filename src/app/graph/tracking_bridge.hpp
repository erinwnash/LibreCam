#pragma once

// Tracking reads from a graph output (chunk 11D). The tracker asks for the proxy of a frame; the
// bridge evaluates the chosen node of a working copy of the graph with that frame number. When the
// graph is changed in a way that alters what the chosen node produces, trackers whose results came
// from the old output are reported in a prompt, and the user decides whether to keep or drop them.

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "librecam/graph.hpp"
#include "librecam/graph_nodes.hpp"
#include "librecam/proxy.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Shown when results exist that the current graph would no longer produce.
struct InvalidationPrompt {
  std::vector<int> tracker_ids;  ///< Trackers whose results are stale, ascending.
  std::string message;           ///< Plain language, ready to show.
};

class TrackingBridge {
 public:
  explicit TrackingBridge(const NodeRegistry& registry);

  /// Replaces the graph (the "graph" part of `GraphEditorModel::to_json()`, or `Graph::to_json()`).
  /// Fails on a graph the registry cannot build; the old graph is kept then.
  [[nodiscard]] Status set_graph(const nlohmann::json& graph_json);

  /// Chooses the node tracking reads from. It needs an "image" or "proxy" output.
  [[nodiscard]] Status set_source(const std::string& node_id);
  [[nodiscard]] const std::string& source() const {
    return source_;
  }

  /// The single-channel image the trackers see for `frame`. A "proxy" output is used as it is; an
  /// "image" output goes through the default `ProxySpec`. Every `read` node is given `frame`.
  [[nodiscard]] Result<ProxyImage> proxy_for_frame(int frame);

  /// Identifies what the source produces, ignoring the frame number. Equal digests, equal
  /// pipeline; empty when no source is chosen or it does not exist.
  [[nodiscard]] std::string source_digest() const;

  /// Notes that `tracker_id`'s results were made from the source as it is now.
  void record_tracked(int tracker_id);
  void forget(int tracker_id);

  /// Set when recorded trackers no longer match the source; empty otherwise.
  [[nodiscard]] std::optional<InvalidationPrompt> pending_prompt() const;
  /// "Keep them": the recorded trackers are stamped with the current source, no prompt remains.
  void accept_changes();
  /// "Drop them": returns the stale tracker ids, which the caller clears, and forgets them.
  [[nodiscard]] std::vector<int> invalidate_stale();

  [[nodiscard]] const GraphStats& stats() const;

 private:
  [[nodiscard]] bool source_usable() const;

  const NodeRegistry* registry_;
  Graph canonical_;  ///< As given, with no frame numbers: its digests are frame independent.
  Graph working_;    ///< Same graph with the frame set on the readers; keeps the frame cache.
  std::string source_;
  std::map<int, std::string> tracked_;  ///< Tracker id -> source digest its results came from.
};

}  // namespace librecam
