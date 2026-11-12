#include "pane_manager.hpp"

#include <algorithm>
#include <functional>

namespace LibreCam {

std::string orientationName(Orientation o) {
  return o == Orientation::Horizontal ? "horizontal" : "vertical";
}

Orientation parseOrientation(const std::string& name) {
  return name == "vertical" ? Orientation::Vertical : Orientation::Horizontal;
}

// ---------------------------------------------------------------------------
// Free traversal / serialisation of the layout tree.
// ---------------------------------------------------------------------------
[[nodiscard]] std::vector<std::string> flattenPanelIds(const LayoutNode& root) {
  std::vector<std::string> result;
  std::visit(
      [&](const auto& shape) {
        using Shape = std::decay_t<decltype(shape)>;
        if constexpr (std::is_same_v<Shape, TabbedGroup>) {
          for (const auto& ref : shape.panels) result.push_back(ref.id);
        } else if constexpr (std::is_same_v<Shape, SplitArea>) {
          for (const auto& child : shape.children) {
            if (child) {
              const auto nested = flattenPanelIds(*child);
              result.insert(result.end(), nested.begin(), nested.end());
            }
          }
        } else {  // FloatingPane
          result.push_back(shape.panel.id);
        }
      },
      root);
  return result;
}

void collectPlaceholders(LayoutNode& node, const PanelRegistry& registry,
                         std::vector<std::string>& out) {
  std::visit(
      [&](auto& shape) {
        using Shape = std::decay_t<decltype(shape)>;
        if constexpr (std::is_same_v<Shape, TabbedGroup>) {
          for (auto& ref : shape.panels) {
            if (!registry.isRegistered(ref.id)) out.push_back(placeholderTitle(ref.id));
          }
        } else if constexpr (std::is_same_v<Shape, SplitArea>) {
          for (auto& child : shape.children) {
            if (child) collectPlaceholders(*child, registry, out);
          }
        } else {  // FloatingPane
          if (!registry.isRegistered(shape.panel.id))
            out.push_back(placeholderTitle(shape.panel.id));
        }
      },
      node);
}

namespace jsondetail {

[[nodiscard]] bool parseNode(const nlohmann::json& value, LayoutNode& out, std::string& error) {
  error.clear();
  if (!value.is_object()) {
    error = "layout node is not an object";
    return false;
  }
  const std::string type = value.value("type", "");
  if (type == "tab") {
    TabbedGroup group;
    group.activeTab = static_cast<std::size_t>(value.value("activeTab", 0));
    if (value.contains("panels") && value["panels"].is_array()) {
      for (const auto& p : value["panels"]) {
        if (p.is_object() && p.contains("id") && p["id"].is_string()) {
          group.panels.push_back(PaneRef{p["id"].get<std::string>()});
        } else {
          error = "malformed tab entries";
          return false;
        }
      }
    }
    out = LayoutNode{group};
    return true;
  }
  if (type == "split") {
    SplitArea area{parseOrientation(value.value("orientation", "")), {}};
    if (value.contains("children") && value["children"].is_array()) {
      for (const auto& child : value["children"]) {
        LayoutNode childNode{};
        if (!parseNode(child, childNode, error)) return false;
        area.children.emplace_back(std::make_unique<LayoutNode>(std::move(childNode)));
      }
    }
    out = LayoutNode{area};
    return true;
  }
  if (type == "float") {
    if (!value.contains("id") || !value["id"].is_string()) {
      error = "float pane missing its panel id";
      return false;
    }
    out = LayoutNode{FloatingPane{PaneRef{value["id"].get<std::string>()}}};
    return true;
  }
  error = "unknown pane node type '" + type + "'";
  return false;
}

[[nodiscard]] Json toJsonValue(const LayoutNode& node) {
  return std::visit(
      [](const auto& shape) -> Json {
        using Shape = std::decay_t<decltype(shape)>;
        if constexpr (std::is_same_v<Shape, TabbedGroup>) {
          Json obj;
          obj["type"] = "tab";
          Json panels = Json::array();
          for (const auto& ref : shape.panels) panels.push_back(Json{{"id", ref.id}});
          obj["panels"] = std::move(panels);
          obj["activeTab"] = static_cast<int>(shape.activeTab);
          return obj;
        } else if constexpr (std::is_same_v<Shape, SplitArea>) {
          Json obj;
          obj["type"] = "split";
          obj["orientation"] = orientationName(shape.orientation);
          Json children = Json::array();
          for (const auto& c : shape.children)
            children.push_back(c ? toJsonValue(*c) : Json::object());
          obj["children"] = std::move(children);
          return obj;
        } else {
          Json obj;
          obj["type"] = "float";
          obj["id"] = shape.panel.id;
          return obj;
        }
      },
      node);
}

}  // namespace jsondetail

[[nodiscard]] nlohmann::json layoutEnvelope(const LayoutNode& root) {
  nlohmann::json envelope;
  envelope["version"] = 1;
  envelope["root"] = jsondetail::toJsonValue(root);
  return envelope;
}

class PaneManager {
 public:
  explicit PaneManager(PanelRegistry& registry) : m_registry(&registry) {
    m_root = std::make_unique<LayoutNode>(TabbedGroup{});
  }

  void registerDefaults() {
    static const char* kIds[] = {"viewer",           "timeline",   "properties",   "trackerList",
                                 "deviationBrowser", "pointCloud", "scriptConsole"};
    static const char* kNames[] = {"Image Viewer",  "Timeline",          "Properties",
                                   "Tracker list",  "Deviation browser", "3D point cloud",
                                   "Script console"};
    const std::size_t n = sizeof(kIds) / sizeof(kIds[0]);
    for (std::size_t i = 0; i < n; ++i) {
      PanelRegistry::Descriptor descriptor{kIds[i], kNames[i]};
      m_registry->registerPanel(descriptor);
    }
  }

  [[nodiscard]] const std::vector<std::string>& placeholders() const noexcept {
    return m_placeholders;
  }

  [[nodiscard]] const LayoutNode* root() const noexcept {
    return m_root.get();
  }

  // Hosts the panel inside an existing column or starts a fresh one.
  bool addPanel(const std::string& panelId) {
    if (panelId.empty()) return false;
    auto groups = allTabGroups();
    for (auto* group : groups) {
      const bool present = std::any_of(group->panels.begin(), group->panels.end(),
                                       [&](const PaneRef& r) { return r.id == panelId; });
      if (!present) {
        group->panels.push_back(PaneRef{panelId});
        return true;
      }
    }
    auto freshColumn =
        std::make_unique<LayoutNode>(TabbedGroup{std::vector<PaneRef>{PaneRef{panelId}}, 0});
    auto splitter = wrapExistingVertically(std::move(m_root), std::move(freshColumn));
    m_root = std::move(splitter);
    return true;
  }

  // Duplicates the active column into a splitter with two neighbouring columns.
  bool splitActive(Orientation orientation) {
    m_root = duplicateEveryTabIntoSplit(std::move(m_root), orientation);
    return m_root != nullptr;
  }

  bool removePanel(const std::string& panelId) {
    bool erasedAny = false;
    for (auto* group : allTabGroups()) {
      auto before = group->panels.size();
      group->panels.erase(std::remove_if(group->panels.begin(), group->panels.end(),
                                         [&](const PaneRef& r) { return r.id == panelId; }),
                          group->panels.end());
      if (group->panels.size() != before) erasedAny = true;
    }
    return erasedAny;
  }

  bool floatPanel(const std::string& panelId) {
    bool detached = false;
    for (auto* group : allTabGroups()) {
      for (auto it = group->panels.begin(); it != group->panels.end(); ++it) {
        if (it->id == panelId) {
          m_floatingPanels.push_back(*it);
          group->panels.erase(it);
          detached = true;
          break;
        }
      }
      if (detached) break;
    }
    return detached;
  }

  std::string layoutToJson() const {
    return layoutEnvelope(*m_root).dump(-1, ' ', false);
  }

  bool loadLayoutFromJson(const std::string& text, std::string& error) {
    m_placeholders.clear();
    nlohmann::json document;
    try {
      document = nlohmann::json::parse(text);
    } catch (const nlohmann::json::exception& ex) {
      error = std::string("malformed JSON: ") + ex.what();
      return false;
    }
    if (!document.is_object()) {
      error = "top level document is not an object";
      return false;
    }
    const int version = document.value("version", -1);
    if (version != 1) {
      error = "unsupported layout version";
      return false;
    }
    if (!document.contains("root")) {
      error = "missing root node";
      return false;
    }
    LayoutNode restored{};
    if (!parseNode(document["root"], restored, error)) return false;
    m_root = std::make_unique<LayoutNode>(std::move(restored));
    collectPlaceholders(*m_root, *m_registry, m_placeholders);
    return true;
  }

 private:
  struct AllGroupsVisitor;

  [[nodiscard]] std::vector<TabbedGroup*> allTabGroups() {
    std::vector<TabbedGroup*> collected;
    std::visit(
        [&collected](auto&& arg) {
          using T = std::decay_t<decltype(arg)>;
          if constexpr (std::is_same_v<T, TabbedGroup>)
            collected.push_back(&arg);
          else if constexpr (std::is_same_v<T, SplitArea>)
            for (auto& child : arg.children)
              if (child) {
                const auto nested = visitTabGroupsFrom(*child);
                collected.insert(collected.end(), nested.begin(), nested.end());
              }
        },
        *m_root);
    return collected;
  }

  static std::vector<TabbedGroup*> visitTabGroupsFrom(LayoutNode& node) {
    std::vector<TabbedGroup*> out;
    std::visit(
        [&out](auto&& inner) {
          using T = std::decay_t<decltype(inner)>;
          if constexpr (std::is_same_v<T, TabbedGroup>)
            out.push_back(&inner);
          else if constexpr (std::is_same_v<T, SplitArea>)
            for (auto& c : inner.children)
              if (c) {
                const auto sub = visitTabGroupsFrom(*c);
                out.insert(out.end(), sub.begin(), sub.end());
              }
        },
        node);
    return out;
  }

  [[nodiscard]] static std::unique_ptr<LayoutNode> wrapExistingVertically(
      std::unique_ptr<LayoutNode> existing, std::unique_ptr<LayoutNode> fresh) {
    auto splitter = std::make_unique<SplitArea>();
    splitter->orientation = Orientation::Vertical;
    splitter->children.reserve(2);
    splitter->children.push_back(std::move(existing));
    splitter->children.push_back(std::move(fresh));
    return splitter;
  }

  [[nodiscard]] static std::unique_ptr<LayoutNode> duplicateEveryTabIntoSplit(
      std::unique_ptr<LayoutNode> node, Orientation orientation) {
    if (!node) return nullptr;
    return std::visit(
        [=](auto&& shape) -> std::unique_ptr<LayoutNode> {
          using T = std::decay_t<decltype(shape)>;
          if constexpr (std::is_same_v<T, TabbedGroup>) {
            auto copyOfOriginal = cloneVariantAsUnique(shape);
            auto spare = std::make_unique<LayoutNode>(TabbedGroup{});
            auto splitter = std::make_unique<SplitArea>();
            splitter->orientation = orientation;
            splitter->children.push_back(std::move(copyOfOriginal));
            splitter->children.push_back(std::move(spare));
            return splitter;
          } else if constexpr (std::is_same_v<T, SplitArea>) {
            for (auto& slot : shape.children) {
              if (slot) {
                *slot = *duplicateEveryTabIntoSplit(std::move(*slot), orientation);
              }
            }
            return node;
          } else {
            return node;
          }
        },
        std::move(node));
  }

  template <typename VariantType>
  [[nodiscard]] static std::unique_ptr<LayoutNode> cloneVariantAsUnique(const VariantType& shape) {
    return std::make_unique<LayoutNode>(shape);
  }

  PanelRegistry* m_registry = nullptr;
  std::unique_ptr<LayoutNode> m_root;
  std::vector<std::string> m_placeholders;
  std::vector<PaneRef> m_floatingPanels;
};

}  // namespace LibreCam
