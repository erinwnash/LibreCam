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
// Splitting, tabbing and floating of panes is done with the native Qt6 Widgets dock machinery
// (QMainWindow / QDockWidget, LGPL, ADR 0001). This module mirrors that shell state as a tree of
// registered panel types so it can be persisted as JSON workspaces (08E) and tested without Qt.
// Restoring a layout that names an unregistered panel yields a placeholder instead of failing.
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

struct LayoutNode;

// A column sharing a single strip of tabbed panels.
struct TabbedGroup {
  std::vector<PaneRef> panels;
  std::size_t activeTab = 0;
};

// A splitter dividing its children along one axis.
struct SplitArea {
  Orientation orientation = Orientation::Horizontal;
  std::vector<std::unique_ptr<LayoutNode>> children;
};

// One panel parked outside the main window (a free window).
struct FloatingPane {
  PaneRef panel;
};

// A node of the layout tree. It derives from the variant so a SplitArea can hold LayoutNodes (a
// variant alias cannot name itself).
struct LayoutNode : std::variant<TabbedGroup, SplitArea, FloatingPane> {
  using variant::variant;
};

// Depth first panel ids in order of appearance; the comparison key for round trips.
[[nodiscard]] std::vector<std::string> flattenPanelIds(const LayoutNode& root);

// Adds the placeholder caption of every panel in the tree that the registry does not know.
void collectPlaceholders(const LayoutNode& root, const PanelRegistry& registry,
                         std::vector<std::string>& placeholders);

// The tree as tagged JSON, and back. parseNode returns false and sets `error` on bad input.
[[nodiscard]] nlohmann::json nodeToJson(const LayoutNode& node);
[[nodiscard]] bool parseNode(const nlohmann::json& j, LayoutNode& out, std::string& error);

// Owns the layout tree of the main window.
class PaneManager {
 public:
  explicit PaneManager(PanelRegistry& registry);

  // Registers the shipped panel types (viewer, timeline, properties, tracker list, ...).
  void registerDefaults();

  [[nodiscard]] const std::vector<std::string>& placeholders() const noexcept {
    return m_placeholders;
  }
  [[nodiscard]] const LayoutNode* root() const noexcept {
    return m_root.get();
  }

  // Hosts the panel in the first column that does not have it. False for an empty id or a panel
  // that is already somewhere in the layout.
  bool addPanel(const std::string& panelId);
  // Starts a new empty column next to the active one, along `orientation`.
  bool splitActive(Orientation orientation);
  bool removePanel(const std::string& panelId);
  // Moves a panel out of its column into a free window.
  bool floatPanel(const std::string& panelId);

  [[nodiscard]] std::string layoutToJson() const;
  // False with `error` set on malformed input; the layout is untouched then.
  bool loadLayoutFromJson(const std::string& text, std::string& error);

 private:
  PanelRegistry* m_registry;
  std::unique_ptr<LayoutNode> m_root;
  std::vector<std::string> m_placeholders;
};

}  // namespace LibreCam
