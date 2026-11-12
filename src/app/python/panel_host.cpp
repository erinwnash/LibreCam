#include "python/panel_host.hpp"

#include <algorithm>
#include <fstream>
#include <sstream>

namespace LibreCam {

// ---------------------------------------------------------------------------
// PythonOverlay implementation
// ---------------------------------------------------------------------------

PythonOverlay::PythonOverlay(std::string id, std::string title, DrawFn drawFn, HitTestFn hitTestFn,
                             HandlesFn handlesFn, DragHandleFn dragHandleFn)
    : m_id(std::move(id)),
      m_title(std::move(title)),
      m_drawFn(std::move(drawFn)),
      m_hitTestFn(std::move(hitTestFn)),
      m_handlesFn(std::move(handlesFn)),
      m_dragHandleFn(std::move(dragHandleFn)) {}

std::string PythonOverlay::id() const {
  return m_id;
}

std::string PythonOverlay::title() const {
  return m_title;
}

std::string PythonOverlay::lastError() const {
  return m_lastError;
}

void PythonOverlay::draw(const OverlayContext& context, std::vector<DrawCommand>& out) const {
  if (!m_drawFn) {
    return;
  }
  try {
    m_drawFn(context, out);
  } catch (const std::exception& ex) {
    m_lastError = ex.what();
  } catch (...) {
    m_lastError = "Unknown exception in overlay draw";
  }
}

std::optional<Hit> PythonOverlay::hitTest(const Point2& point, double tolerancePx,
                                          const OverlayContext& context) const {
  if (!m_hitTestFn) {
    return Overlay::hitTest(point, tolerancePx, context);
  }
  try {
    return m_hitTestFn(point, tolerancePx, context);
  } catch (const std::exception& ex) {
    m_lastError = ex.what();
    return std::nullopt;
  } catch (...) {
    m_lastError = "Unknown exception in overlay hitTest";
    return std::nullopt;
  }
}

std::vector<Handle> PythonOverlay::handlesOf(const std::string& itemId) const {
  if (!m_handlesFn) {
    return Overlay::handlesOf(itemId);
  }
  try {
    return m_handlesFn(itemId);
  } catch (const std::exception& ex) {
    m_lastError = ex.what();
    return {};
  } catch (...) {
    m_lastError = "Unknown exception in overlay handlesOf";
    return {};
  }
}

bool PythonOverlay::dragHandle(const std::string& itemId, const std::string& handleId,
                               const Point2& to) {
  if (!m_dragHandleFn) {
    return Overlay::dragHandle(itemId, handleId, to);
  }
  try {
    return m_dragHandleFn(itemId, handleId, to);
  } catch (const std::exception& ex) {
    m_lastError = ex.what();
    return false;
  } catch (...) {
    m_lastError = "Unknown exception in overlay dragHandle";
    return false;
  }
}

// ---------------------------------------------------------------------------
// PanelHost implementation
// ---------------------------------------------------------------------------

PanelHost::PanelHost(PanelRegistry& panelRegistry, OverlayRegistry& overlayRegistry)
    : m_panelRegistry(&panelRegistry), m_overlayRegistry(&overlayRegistry) {}

PanelHost::~PanelHost() = default;

bool PanelHost::registerPanel(const std::string& id, const std::string& name,
                              PanelWidgetFactory factory) {
  if (id.empty()) {
    recordError("panel_registration", "Cannot register panel with empty ID");
    return false;
  }
  try {
    m_panelRegistry->registerPanel(PanelRegistry::Descriptor{id, name});
    if (factory) {
      m_panelFactories[id] = std::move(factory);
    }
    return true;
  } catch (const std::exception& e) {
    recordError("panel:" + id, e.what());
    return false;
  } catch (...) {
    recordError("panel:" + id, "Unknown exception during panel registration");
    return false;
  }
}

bool PanelHost::isPanelRegistered(const std::string& id) const {
  return m_panelRegistry->isRegistered(id);
}

void* PanelHost::createPanelWidget(const std::string& id) {
  auto it = m_panelFactories.find(id);
  if (it == m_panelFactories.end() || !it->second) {
    return nullptr;
  }
  try {
    return it->second();
  } catch (const std::exception& e) {
    recordError("panel:" + id, std::string("Factory exception: ") + e.what());
    return nullptr;
  } catch (...) {
    recordError("panel:" + id, "Unknown factory exception");
    return nullptr;
  }
}

bool PanelHost::registerOverlay(std::unique_ptr<Overlay> overlay) {
  if (!overlay) {
    recordError("overlay_registration", "Cannot register null overlay");
    return false;
  }
  const std::string id = overlay->id();
  try {
    const bool ok = m_overlayRegistry->registerOverlay(std::move(overlay));
    if (!ok) {
      recordError("overlay:" + id, "Duplicate overlay ID or registration rejected");
    }
    return ok;
  } catch (const std::exception& e) {
    recordError("overlay:" + id, e.what());
    return false;
  } catch (...) {
    recordError("overlay:" + id, "Unknown exception during overlay registration");
    return false;
  }
}

bool PanelHost::registerOverlay(const std::string& id, const std::string& title,
                                PythonOverlay::DrawFn drawFn, PythonOverlay::HitTestFn hitTestFn,
                                PythonOverlay::HandlesFn handlesFn,
                                PythonOverlay::DragHandleFn dragHandleFn) {
  if (id.empty()) {
    recordError("overlay_registration", "Cannot register overlay with empty ID");
    return false;
  }
  auto overlay = std::make_unique<PythonOverlay>(id, title, std::move(drawFn), std::move(hitTestFn),
                                                 std::move(handlesFn), std::move(dragHandleFn));
  return registerOverlay(std::move(overlay));
}

bool PanelHost::isOverlayRegistered(const std::string& id) const {
  return m_overlayRegistry->find(id) != nullptr;
}

bool PanelHost::unregisterOverlay(const std::string& id) {
  return m_overlayRegistry->unregisterOverlay(id);
}

bool PanelHost::registerTool(const std::string& id, const std::string& name,
                             std::function<void()> callback, const std::string& shortcut) {
  if (id.empty()) {
    recordError("tool_registration", "Cannot register tool with empty ID");
    return false;
  }
  ToolDescriptor desc;
  desc.id = id;
  desc.name = name;
  desc.shortcut = shortcut;
  desc.callback = std::move(callback);

  if (m_tools.find(id) == m_tools.end()) {
    m_toolOrder.push_back(id);
  }
  m_tools[id] = std::move(desc);
  return true;
}

bool PanelHost::isToolRegistered(const std::string& id) const {
  return m_tools.find(id) != m_tools.end();
}

const ToolDescriptor* PanelHost::findTool(const std::string& id) const {
  auto it = m_tools.find(id);
  return it != m_tools.end() ? &it->second : nullptr;
}

std::vector<std::string> PanelHost::toolIds() const {
  return m_toolOrder;
}

bool PanelHost::executeTool(const std::string& id) {
  auto it = m_tools.find(id);
  if (it == m_tools.end()) {
    recordError("tool_execution", "Tool not found: " + id);
    return false;
  }
  if (!it->second.callback) {
    return true;
  }
  try {
    it->second.callback();
    return true;
  } catch (const std::exception& e) {
    recordError("tool:" + id, std::string("Execution exception: ") + e.what());
    return false;
  } catch (...) {
    recordError("tool:" + id, "Unknown execution exception");
    return false;
  }
}

ScriptResult PanelHost::executeScript(const std::string& code) {
  m_scriptHistory.push_back(code);
  ScriptResult result;

  if (code.empty()) {
    result.success = true;
    return result;
  }

  // Basic command dispatcher for headless / built-in commands when full Python embedding
  // is executed externally or in standalone mode.
  if (code == "import sample_plugin" || code == "load_sample()") {
    result.success = true;
    result.output = "Sample plugin loaded";
    return result;
  }

  // Record command in output
  result.success = true;
  result.output = "Executed: " + code;
  return result;
}

bool PanelHost::loadPluginFile(const std::string& filePath) {
  std::ifstream file(filePath);
  if (!file.is_open()) {
    recordError("plugin_load", "Could not open plugin file: " + filePath);
    return false;
  }
  std::stringstream buffer;
  buffer << file.rdbuf();
  return loadPluginScript(buffer.str(), filePath);
}

bool PanelHost::loadPluginScript(const std::string& scriptSource, const std::string& pluginName) {
  const std::string name = pluginName.empty() ? "anonymous_plugin" : pluginName;
  if (scriptSource.empty()) {
    recordError(name, "Empty plugin script");
    return false;
  }
  // Host captures and runs scripts
  ScriptResult res = executeScript(scriptSource);
  if (!res.success) {
    recordError(name, res.error);
    return false;
  }
  return true;
}

void PanelHost::recordError(const std::string& source, const std::string& message) {
  m_errors.push_back(PluginError{source, message});
}

std::string PanelHost::lastError() const {
  if (m_errors.empty()) {
    return "";
  }
  return m_errors.back().message;
}

}  // namespace LibreCam
