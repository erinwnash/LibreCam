#include "pane_manager.hpp"

#include <algorithm>

namespace LibreCam {

namespace {

using Json = nlohmann::json;

// The variant behind a node.
using NodeVariant = std::variant<TabbedGroup, SplitArea, FloatingPane>;

const NodeVariant& asVariant(const LayoutNode& node) {
  return node;
}
NodeVariant& asVariant(LayoutNode& node) {
  return node;
}

void collectGroups(LayoutNode& node, std::vector<TabbedGroup*>& out) {
  if (auto* group = std::get_if<TabbedGroup>(&asVariant(node))) {
    out.push_back(group);
  } else if (auto* split = std::get_if<SplitArea>(&asVariant(node))) {
    for (auto& child : split->children) {
      if (child) collectGroups(*child, out);
    }
  }
}

}  // namespace

std::string orientationName(Orientation o) {
  return o == Orientation::Horizontal ? "horizontal" : "vertical";
}

Orientation parseOrientation(const std::string& name) {
  return name == "vertical" ? Orientation::Vertical : Orientation::Horizontal;
}

std::vector<std::string> flattenPanelIds(const LayoutNode& root) {
  std::vector<std::string> result;
  if (const auto* group = std::get_if<TabbedGroup>(&asVariant(root))) {
    for (const PaneRef& ref : group->panels) result.push_back(ref.id);
  } else if (const auto* split = std::get_if<SplitArea>(&asVariant(root))) {
    for (const auto& child : split->children) {
      if (!child) continue;
      const std::vector<std::string> nested = flattenPanelIds(*child);
      result.insert(result.end(), nested.begin(), nested.end());
    }
  } else if (const auto* floating = std::get_if<FloatingPane>(&asVariant(root))) {
    result.push_back(floating->panel.id);
  }
  return result;
}

void collectPlaceholders(const LayoutNode& root, const PanelRegistry& registry,
                         std::vector<std::string>& placeholders) {
  for (const std::string& id : flattenPanelIds(root)) {
    if (!registry.isRegistered(id)) placeholders.push_back(placeholderTitle(id));
  }
}

Json nodeToJson(const LayoutNode& node) {
  Json obj;
  if (const auto* group = std::get_if<TabbedGroup>(&asVariant(node))) {
    obj["type"] = "tab";
    Json panels = Json::array();
    for (const PaneRef& ref : group->panels) panels.push_back(Json{{"id", ref.id}});
    obj["panels"] = std::move(panels);
    obj["activeTab"] = static_cast<int>(group->activeTab);
  } else if (const auto* split = std::get_if<SplitArea>(&asVariant(node))) {
    obj["type"] = "split";
    obj["orientation"] = orientationName(split->orientation);
    Json children = Json::array();
    for (const auto& child : split->children) {
      if (child) children.push_back(nodeToJson(*child));
    }
    obj["children"] = std::move(children);
  } else if (const auto* floating = std::get_if<FloatingPane>(&asVariant(node))) {
    obj["type"] = "float";
    obj["id"] = floating->panel.id;
  }
  return obj;
}

bool parseNode(const Json& j, LayoutNode& out, std::string& error) {
  error.clear();
  if (!j.is_object()) {
    error = "layout node is not an object";
    return false;
  }
  const std::string type = j.value("type", "");
  if (type == "tab") {
    TabbedGroup group;
    group.activeTab = static_cast<std::size_t>(std::max(0, j.value("activeTab", 0)));
    if (j.contains("panels") && j["panels"].is_array()) {
      for (const Json& p : j["panels"]) {
        if (!p.is_object() || !p.contains("id") || !p["id"].is_string()) {
          error = "malformed tab entries";
          return false;
        }
        group.panels.push_back(PaneRef{p["id"].get<std::string>()});
      }
    }
    if (!group.panels.empty() && group.activeTab >= group.panels.size()) group.activeTab = 0;
    out = LayoutNode{std::move(group)};
    return true;
  }
  if (type == "split") {
    SplitArea area;
    area.orientation = parseOrientation(j.value("orientation", ""));
    if (j.contains("children") && j["children"].is_array()) {
      for (const Json& child : j["children"]) {
        auto node = std::make_unique<LayoutNode>();
        if (!parseNode(child, *node, error)) return false;
        area.children.push_back(std::move(node));
      }
    }
    out = LayoutNode{std::move(area)};
    return true;
  }
  if (type == "float") {
    if (!j.contains("id") || !j["id"].is_string()) {
      error = "float pane missing its panel id";
      return false;
    }
    out = LayoutNode{FloatingPane{PaneRef{j["id"].get<std::string>()}}};
    return true;
  }
  error = "unknown pane node type '" + type + "'";
  return false;
}

PaneManager::PaneManager(PanelRegistry& registry)
    : m_registry(&registry), m_root(std::make_unique<LayoutNode>(TabbedGroup{})) {}

void PaneManager::registerDefaults() {
  static const std::pair<const char*, const char*> kDefaults[] = {
      {"viewer", "Image Viewer"},
      {"timeline", "Timeline"},
      {"properties", "Properties"},
      {"trackerList", "Tracker list"},
      {"deviationBrowser", "Deviation browser"},
      {"pointCloud", "3D point cloud"},
      {"scriptConsole", "Script console"},
  };
  for (const auto& [id, name] : kDefaults) {
    m_registry->registerPanel(PanelRegistry::Descriptor{id, name});
  }
}

bool PaneManager::addPanel(const std::string& panelId) {
  if (panelId.empty()) return false;
  const std::vector<std::string> present = flattenPanelIds(*m_root);
  if (std::find(present.begin(), present.end(), panelId) != present.end()) return false;
  std::vector<TabbedGroup*> groups;
  collectGroups(*m_root, groups);
  if (groups.empty()) {  // Only floating panes so far: start a column beside them.
    auto split = SplitArea{Orientation::Vertical, {}};
    split.children.push_back(std::move(m_root));
    split.children.push_back(std::make_unique<LayoutNode>(TabbedGroup{}));
    m_root = std::make_unique<LayoutNode>(std::move(split));
    collectGroups(*m_root, groups);
  }
  groups.front()->panels.push_back(PaneRef{panelId});
  return true;
}

bool PaneManager::splitActive(Orientation orientation) {
  if (auto* split = std::get_if<SplitArea>(&asVariant(*m_root))) {
    split->children.push_back(std::make_unique<LayoutNode>(TabbedGroup{}));
    return true;
  }
  SplitArea area;
  area.orientation = orientation;
  area.children.push_back(std::move(m_root));
  area.children.push_back(std::make_unique<LayoutNode>(TabbedGroup{}));
  m_root = std::make_unique<LayoutNode>(std::move(area));
  return true;
}

bool PaneManager::removePanel(const std::string& panelId) {
  bool erased = false;
  std::vector<TabbedGroup*> groups;
  collectGroups(*m_root, groups);
  for (TabbedGroup* group : groups) {
    const auto before = group->panels.size();
    group->panels.erase(std::remove_if(group->panels.begin(), group->panels.end(),
                                       [&](const PaneRef& r) { return r.id == panelId; }),
                        group->panels.end());
    if (group->panels.size() != before) {
      erased = true;
      if (group->activeTab >= group->panels.size()) group->activeTab = 0;
    }
  }
  return erased;
}

bool PaneManager::floatPanel(const std::string& panelId) {
  if (!removePanel(panelId)) return false;
  auto split = SplitArea{Orientation::Horizontal, {}};
  split.children.push_back(std::move(m_root));
  split.children.push_back(std::make_unique<LayoutNode>(FloatingPane{PaneRef{panelId}}));
  m_root = std::make_unique<LayoutNode>(std::move(split));
  return true;
}

std::string PaneManager::layoutToJson() const {
  Json envelope;
  envelope["version"] = 1;
  envelope["root"] = nodeToJson(*m_root);
  return envelope.dump();
}

bool PaneManager::loadLayoutFromJson(const std::string& text, std::string& error) {
  Json document;
  try {
    document = Json::parse(text);
  } catch (const Json::exception& ex) {
    error = std::string("malformed JSON: ") + ex.what();
    return false;
  }
  if (!document.is_object() || document.value("version", -1) != 1 || !document.contains("root")) {
    error = "not a version 1 layout document";
    return false;
  }
  auto restored = std::make_unique<LayoutNode>();
  if (!parseNode(document["root"], *restored, error)) return false;
  m_root = std::move(restored);
  m_placeholders.clear();
  collectPlaceholders(*m_root, *m_registry, m_placeholders);
  return true;
}

}  // namespace LibreCam
