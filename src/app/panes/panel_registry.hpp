#pragma once

#include <cstddef>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace LibreCam {

// ---------------------------------------------------------------------------
// Panel registry (S08 08D - pane system).
//
// Every UI panel of the application is a registered panel type identified by a
// stable string id. The shipped desktop shell registers a default set when it
// starts; later chunks extend this list at runtime: the properties, timeline,
// viewer and overlay panels register themselves too, and the Python host from
// 08J may register plugin panel types after the application boots.
//
// Layouts persist the *ids* of panel types, not the widgets themselves, so a
// panel removed in a newer build must not break an opened workspace: restoring a
// layout that references a missing type is answered with a placeholder pane
// instead of crashing or silently losing content. Requirement 2 of the pane
// work order depends on this behaviour.
// ---------------------------------------------------------------------------
class PanelRegistry {
 public:
  struct Descriptor {
    std::string id;    // stable identifier used in saved layouts
    std::string name;  // human readable title for the tab strip
  };

  PanelRegistry() = default;
  PanelRegistry(const PanelRegistry&) = delete;
  PanelRegistry& operator=(const PanelRegistry&) = delete;

  // Registers a panel type. Re-registering the same id replaces the descriptor
  // in place so plugins can hot-swap a type implementation over time.
  void registerPanel(Descriptor descriptor);

  [[nodiscard]] bool isRegistered(const std::string& id) const noexcept;
  [[nodiscard]] const Descriptor* find(const std::string& id) const noexcept;

  // Title a host shows for this id: the real panel name when registered,
  // otherwise the caption for an unregistered type (never dropped silently).
  [[nodiscard]] std::string titleOf(const std::string& id) const;

  [[nodiscard]] std::size_t size() const noexcept {
    return m_order.size();
  }

 private:
  std::vector<Descriptor> m_order;
  std::unordered_map<std::string, std::size_t> m_index;
};

// Caption used for panels whose declared panel type is not registered.
[[nodiscard]] std::string placeholderTitle(const std::string& panelId);

}  // namespace LibreCam
