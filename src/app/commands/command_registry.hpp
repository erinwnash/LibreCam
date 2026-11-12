#pragma once

#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace librecam {

namespace context {
inline constexpr std::string_view kGlobal = "global";
inline constexpr std::string_view kViewer = "viewer";
inline constexpr std::string_view kTimeline = "timeline";
inline constexpr std::string_view kGraph = "graph";
}  // namespace context

/// A registered action in the application. Stable ID, localized name, callback.
struct Command {
  std::string id;
  std::string title;
  std::string description;
  std::string category = "General";
  std::string context = std::string(context::kGlobal);
  std::string default_shortcut;
  std::function<void()> callback;
  std::function<bool()> is_enabled;
  std::function<bool()> is_visible;
  std::string icon;
  bool is_plugin = false;
};

/// A key binding mapping a shortcut to a command in a given context.
struct ShortcutBinding {
  std::string command_id;
  std::string shortcut;
  std::string context = std::string(context::kGlobal);
  bool is_user_override = false;
};

/// A collision where multiple commands share the same shortcut within a context.
struct BindingConflict {
  std::string context;
  std::string shortcut;
  std::vector<std::string> command_ids;
};

/// A user-facing menu item referencing a registered command.
struct MenuItem {
  std::string id;
  std::string path;   // e.g. "File/Save", "Controls/Manual Tracking Mode"
  std::string label;  // e.g. "Save", "Manual Tracking Mode"
  std::string command_id;
  char mnemonic = '\0';
};

/// A user-facing toolbar button referencing a registered command.
struct ToolbarButton {
  std::string id;
  std::string label;
  std::string command_id;
  std::string icon;
};

/// A user-facing tool action referencing a registered command.
struct ToolAction {
  std::string id;
  std::string name;
  std::string command_id;
};

/// A user-facing panel action referencing a registered command.
struct PanelAction {
  std::string id;
  std::string name;
  std::string command_id;
  std::string panel_id;
};

/// An item presented in the searchable command palette.
struct PaletteItem {
  std::string command_id;
  std::string title;
  std::string category;
  std::string description;
  std::string shortcut;
  std::string context;
  int score = 0;
};

/// Summary of an action walk validation.
struct ActionValidationResult {
  bool valid = true;
  std::vector<std::string> errors;
};

/// Central registry of commands, shortcut keymaps, and user-facing actions.
class CommandRegistry {
 public:
  CommandRegistry();
  ~CommandRegistry() = default;

  CommandRegistry(const CommandRegistry&) = delete;
  CommandRegistry& operator=(const CommandRegistry&) = delete;
  CommandRegistry(CommandRegistry&&) noexcept = default;
  CommandRegistry& operator=(CommandRegistry&&) noexcept = default;

  /// Registers all built-in commands and user-facing actions (menus, toolbars, tools, panels).
  void register_defaults();

  // --- Commands (Requirements 1, 3, 6) ---
  bool register_command(Command cmd);
  [[nodiscard]] bool has_command(const std::string& id) const noexcept;
  [[nodiscard]] const Command* find_command(const std::string& id) const noexcept;
  [[nodiscard]] std::vector<Command> commands() const;
  [[nodiscard]] std::vector<std::string> command_ids() const;
  [[nodiscard]] std::size_t command_count() const noexcept;
  bool execute_command(const std::string& id);

  // --- User-facing actions (Requirement 3) ---
  bool register_menu_item(MenuItem item);
  bool register_toolbar_button(ToolbarButton button);
  bool register_tool_action(ToolAction action);
  bool register_panel_action(PanelAction action);

  [[nodiscard]] const std::vector<MenuItem>& menu_items() const noexcept {
    return menu_items_;
  }
  [[nodiscard]] const std::vector<ToolbarButton>& toolbar_buttons() const noexcept {
    return toolbar_buttons_;
  }
  [[nodiscard]] const std::vector<ToolAction>& tool_actions() const noexcept {
    return tool_actions_;
  }
  [[nodiscard]] const std::vector<PanelAction>& panel_actions() const noexcept {
    return panel_actions_;
  }

  /// Walks all registered menus, toolbar buttons, tool actions, and panel actions
  /// and fails if any action lacks a valid, registered command ID.
  [[nodiscard]] ActionValidationResult validate_all_actions() const;

  // --- Menu mnemonics generation (Requirement 4) ---
  void generate_menu_mnemonics();
  [[nodiscard]] static char generate_mnemonic(const std::string& label,
                                              const std::vector<char>& used);

  // --- Keymap loading, saving, import, export (Requirements 4 & 5) ---
  bool load_default_keymap(const std::string& path = "");
  bool load_user_keymap(const std::string& path);
  bool save_user_keymap(const std::string& path) const;
  bool import_keymap(const std::string& path);
  bool export_keymap(const std::string& path) const;

  bool import_keymap_json(const std::string& json_text);
  [[nodiscard]] std::string export_keymap_json() const;

  void reset_to_defaults();

  // --- Shortcut bindings management (Requirements 5 & 6) ---
  bool set_binding(const std::string& command_id, const std::string& shortcut,
                   const std::string& context = "global");
  bool remove_binding(const std::string& command_id, const std::string& context = "global");
  bool clear_shortcut(const std::string& shortcut, const std::string& context = "global");

  [[nodiscard]] std::string get_binding(const std::string& command_id,
                                        const std::string& context = "") const;
  [[nodiscard]] std::vector<ShortcutBinding> list_bindings(const std::string& context = "") const;
  [[nodiscard]] std::vector<ShortcutBinding> all_bindings() const;

  /// Resolves the command triggered by a shortcut in context (checks context then global fallback).
  [[nodiscard]] std::string resolve_shortcut(const std::string& shortcut,
                                             const std::string& context = "global") const;

  // --- Conflict detection (Requirement 2) ---
  [[nodiscard]] std::vector<BindingConflict> detect_conflicts(
      const std::string& context = "") const;
  [[nodiscard]] bool has_conflicts(const std::string& context = "") const;

  // --- Searchable command palette (Goal) ---
  [[nodiscard]] std::vector<PaletteItem> search_commands(
      const std::string& query, const std::string& active_context = "") const;

  // --- Python scriptable JSON helpers (Requirement 6) ---
  [[nodiscard]] std::string list_commands_json() const;
  [[nodiscard]] std::string list_bindings_json(const std::string& context = "") const;
  bool set_binding_json(const std::string& json_spec);
  bool register_command_json(const std::string& json_spec,
                             std::function<void()> callback = nullptr);

  // --- Shortcut normalization ---
  [[nodiscard]] static std::string normalize_shortcut(std::string_view shortcut);

  // CamelCase convenience aliases matching Qt/panel conventions
  bool registerCommand(Command cmd) {
    return register_command(std::move(cmd));
  }
  [[nodiscard]] bool hasCommand(const std::string& id) const noexcept {
    return has_command(id);
  }
  [[nodiscard]] const Command* findCommand(const std::string& id) const noexcept {
    return find_command(id);
  }
  bool executeCommand(const std::string& id) {
    return execute_command(id);
  }
  bool registerMenuItem(MenuItem item) {
    return register_menu_item(std::move(item));
  }
  bool registerToolbarButton(ToolbarButton btn) {
    return register_toolbar_button(std::move(btn));
  }
  bool registerToolAction(ToolAction act) {
    return register_tool_action(std::move(act));
  }
  bool registerPanelAction(PanelAction act) {
    return register_panel_action(std::move(act));
  }
  [[nodiscard]] const std::vector<MenuItem>& menuItems() const noexcept {
    return menu_items();
  }
  [[nodiscard]] const std::vector<ToolbarButton>& toolbarButtons() const noexcept {
    return toolbar_buttons();
  }
  [[nodiscard]] const std::vector<ToolAction>& toolActions() const noexcept {
    return tool_actions();
  }
  [[nodiscard]] const std::vector<PanelAction>& panelActions() const noexcept {
    return panel_actions();
  }
  [[nodiscard]] ActionValidationResult validateAllActions() const {
    return validate_all_actions();
  }
  bool setBinding(const std::string& cid, const std::string& sc,
                  const std::string& ctx = "global") {
    return set_binding(cid, sc, ctx);
  }
  bool removeBinding(const std::string& cid, const std::string& ctx = "global") {
    return remove_binding(cid, ctx);
  }
  [[nodiscard]] std::string getBinding(const std::string& cid, const std::string& ctx = "") const {
    return get_binding(cid, ctx);
  }
  [[nodiscard]] std::vector<ShortcutBinding> listBindings(const std::string& ctx = "") const {
    return list_bindings(ctx);
  }
  void resetToDefaults() {
    reset_to_defaults();
  }
  [[nodiscard]] std::vector<BindingConflict> detectConflicts(const std::string& ctx = "") const {
    return detect_conflicts(ctx);
  }
  [[nodiscard]] std::vector<PaletteItem> searchCommands(const std::string& q,
                                                        const std::string& act = "") const {
    return search_commands(q, act);
  }
  bool loadDefaultKeymap(const std::string& path = "") {
    return load_default_keymap(path);
  }
  bool loadUserKeymap(const std::string& path) {
    return load_user_keymap(path);
  }
  bool saveUserKeymap(const std::string& path) const {
    return save_user_keymap(path);
  }
  bool importKeymap(const std::string& path) {
    return import_keymap(path);
  }
  bool exportKeymap(const std::string& path) const {
    return export_keymap(path);
  }

 private:
  std::vector<std::string> command_order_;
  std::unordered_map<std::string, Command> commands_;

  std::vector<MenuItem> menu_items_;
  std::vector<ToolbarButton> toolbar_buttons_;
  std::vector<ToolAction> tool_actions_;
  std::vector<PanelAction> panel_actions_;

  std::vector<ShortcutBinding> default_bindings_;
  std::vector<ShortcutBinding> active_bindings_;
  std::string default_keymap_path_;

  void sync_default_shortcuts_to_commands();
};

}  // namespace librecam

namespace LibreCam {
using namespace librecam;  // NOLINT(google-build-using-namespace)
}  // namespace LibreCam
