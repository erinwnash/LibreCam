#pragma once

#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "panes/panel_registry.hpp"
#include "viewer/overlay.hpp"

namespace LibreCam {

/// Result of evaluating or executing a Python script.
struct ScriptResult {
  bool success = true;
  std::string output;
  std::string error;
};

/// A registered tool action that can be invoked from menus, toolbars, or keyboard shortcuts.
struct ToolDescriptor {
  std::string id;
  std::string name;
  std::string shortcut;
  std::function<void()> callback;
};

/// An error captured during plugin loading, panel instantiation, overlay draw, or tool execution.
/// Requirement 2: Errors in plugins are contained and shown, never crash the app.
struct PluginError {
  std::string source;
  std::string message;
};

/// An overlay whose drawing and interaction can be backed by user code or callbacks.
/// Exceptions thrown by user callbacks are caught and contained, preventing crashes.
class PythonOverlay final : public Overlay {
 public:
  using DrawFn = std::function<void(const OverlayContext&, std::vector<DrawCommand>&)>;
  using HitTestFn = std::function<std::optional<Hit>(const Point2&, double, const OverlayContext&)>;
  using HandlesFn = std::function<std::vector<Handle>(const std::string&)>;
  using DragHandleFn = std::function<bool(const std::string&, const std::string&, const Point2&)>;

  PythonOverlay(std::string id, std::string title, DrawFn drawFn, HitTestFn hitTestFn = nullptr,
                HandlesFn handlesFn = nullptr, DragHandleFn dragHandleFn = nullptr);

  [[nodiscard]] std::string id() const override;
  [[nodiscard]] std::string title() const override;
  void draw(const OverlayContext& context, std::vector<DrawCommand>& out) const override;
  [[nodiscard]] std::optional<Hit> hitTest(const Point2& point, double tolerancePx,
                                           const OverlayContext& context) const override;
  [[nodiscard]] std::vector<Handle> handlesOf(const std::string& itemId) const override;
  bool dragHandle(const std::string& itemId, const std::string& handleId,
                  const Point2& to) override;

  [[nodiscard]] std::string lastError() const;

 private:
  std::string m_id;
  std::string m_title;
  DrawFn m_drawFn;
  HitTestFn m_hitTestFn;
  HandlesFn m_handlesFn;
  DragHandleFn m_dragHandleFn;
  mutable std::string m_lastError;
};

/// Python panel, overlay, and tool host (chunk S08 08J).
///
/// Coordinates user-authored extension points. Errors in plugin code are captured,
/// recorded, and reported without crashing the host application.
class PanelHost {
 public:
  using PanelWidgetFactory = std::function<void*()>;

  PanelHost(PanelRegistry& panelRegistry, OverlayRegistry& overlayRegistry);
  ~PanelHost();

  PanelHost(const PanelHost&) = delete;
  PanelHost& operator=(const PanelHost&) = delete;

  // --- Panels ---
  bool registerPanel(const std::string& id, const std::string& name,
                     PanelWidgetFactory factory = nullptr);
  [[nodiscard]] bool isPanelRegistered(const std::string& id) const;
  void* createPanelWidget(const std::string& id);

  // --- Overlays ---
  bool registerOverlay(std::unique_ptr<Overlay> overlay);
  bool registerOverlay(const std::string& id, const std::string& title,
                       PythonOverlay::DrawFn drawFn, PythonOverlay::HitTestFn hitTestFn = nullptr,
                       PythonOverlay::HandlesFn handlesFn = nullptr,
                       PythonOverlay::DragHandleFn dragHandleFn = nullptr);
  [[nodiscard]] bool isOverlayRegistered(const std::string& id) const;
  bool unregisterOverlay(const std::string& id);

  // --- Tools ---
  bool registerTool(const std::string& id, const std::string& name, std::function<void()> callback,
                    const std::string& shortcut = "");
  [[nodiscard]] bool isToolRegistered(const std::string& id) const;
  [[nodiscard]] const ToolDescriptor* findTool(const std::string& id) const;
  [[nodiscard]] std::vector<std::string> toolIds() const;
  bool executeTool(const std::string& id);

  // --- Script editor / script execution ---
  ScriptResult executeScript(const std::string& code);
  [[nodiscard]] const std::vector<std::string>& scriptHistory() const noexcept {
    return m_scriptHistory;
  }

  // --- Plugin loading ---
  bool loadPluginFile(const std::string& filePath);
  bool loadPluginScript(const std::string& scriptSource, const std::string& pluginName = "");

  // --- Error containment (Requirement 2) ---
  void recordError(const std::string& source, const std::string& message);
  [[nodiscard]] const std::vector<PluginError>& errors() const noexcept {
    return m_errors;
  }
  [[nodiscard]] bool hasErrors() const noexcept {
    return !m_errors.empty();
  }
  [[nodiscard]] std::string lastError() const;
  void clearErrors() noexcept {
    m_errors.clear();
  }

  [[nodiscard]] PanelRegistry& panelRegistry() noexcept {
    return *m_panelRegistry;
  }
  [[nodiscard]] OverlayRegistry& overlayRegistry() noexcept {
    return *m_overlayRegistry;
  }

 private:
  PanelRegistry* m_panelRegistry = nullptr;
  OverlayRegistry* m_overlayRegistry = nullptr;
  std::unordered_map<std::string, PanelWidgetFactory> m_panelFactories;
  std::unordered_map<std::string, ToolDescriptor> m_tools;
  std::vector<std::string> m_toolOrder;
  std::vector<PluginError> m_errors;
  std::vector<std::string> m_scriptHistory;
};

}  // namespace LibreCam
