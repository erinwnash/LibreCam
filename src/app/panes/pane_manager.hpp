#pragma once

#include <cstddef>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "panel_registry.hpp"

namespace LibreCam {

// ---------------------------------------------------------------------------
// S08 08D - pane system.
//
// Splitting/tabbing/floating of panes is done with the native Qt6 Widgets dock
// machinery (QMainWindow/QDockWidget, LGPL v3, ADR 0001 decision #2 +
// THIRD_PARTY_NOTICES.md notices). This module mirrors that shell state as a
// tree of registered panel types so that it can be persisted as JSON workspaces
// (#08E follows this module). Restoring a layout referencing an unregistered
// panel yields a placeholder instead of failing to load.
// ---------------------------------------------------------------------------

enum class Orientation {
  Horizontal,
  Vertical,
};

[[nodiscard]] std::string orientationName(Orientation o);
[[nodiscard]] Orientation parseOrientation(const std::string& name);

struct PaneRef {
  std::string id;
};

// A column sharing a single strip of tabbed panels.
struct TabbedGroup {
  std::vector<PaneRef> panels;
  std::size_t activeTab = 0;
};

// A splitter dividing its descendants along one axis.
struct SplitArea {
  Orientation orientation;
  std::vector<std::unique_ptr<LayoutNode>> children;
};

// One panel parked outside the main window (free window).
struct FloatingPane {
  PaneRef panel;
};

using LayoutNode = std::variant<TabbedGroup, SplitArea, FloatingPane>;

// Depth first panel id listing matches the order of appearance inside a saved
// document and therefore doubles as the comparison key for round trips.
[[nodiscard]] std::vector<std::string> flattenPanelIds(const LayoutNode& root);

// Walks the tree and pushes every still-missing type description onto out.
void collectPlaceholders(LayoutNode& root, const PanelRegistry& registry,
                         std::vector<std::string>& placeholders);

// Serialises a node into a compact tagged JSON object plus a root envelope.
[[nodiscard]] nlohmann::json nodeToJson(const LayoutNode& node);
[[nodiscard]] bool parseNode(const nlohmann::json& j, LayoutNode& out, std::string& error);

}  // namespace LibreCam
