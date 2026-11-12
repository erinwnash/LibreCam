#include "panel_registry.hpp"

namespace LibreCam {

void PanelRegistry::registerPanel(Descriptor descriptor) {
  const auto found = m_index.find(descriptor.id);
  if (found != m_index.end()) {
    m_order[found->second] = std::move(descriptor);
    return;
  }
  m_index.emplace(descriptor.id, m_order.size());
  m_order.push_back(std::move(descriptor));
}

bool PanelRegistry::isRegistered(const std::string& id) const noexcept {
  return m_index.find(id) != m_index.end();
}

const PanelRegistry::Descriptor* PanelRegistry::find(const std::string& id) const noexcept {
  const auto found = m_index.find(id);
  return found == m_index.end() ? nullptr : &m_order[found->second];
}

std::string PanelRegistry::titleOf(const std::string& id) const {
  const Descriptor* descriptor = find(id);
  return descriptor != nullptr ? descriptor->name : placeholderTitle(id);
}

std::string placeholderTitle(const std::string& panelId) {
  return "Unknown panel: '" + panelId + "'";
}

}  // namespace LibreCam
