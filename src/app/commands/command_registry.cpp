#include "commands/command_registry.hpp"

#include "librecam/output_guard.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>

#ifndef LIBRECAM_SOURCE_DIR
#define LIBRECAM_SOURCE_DIR "."
#endif

namespace librecam {

namespace {

std::string to_lower(std::string_view sv) {
  std::string s;
  s.reserve(sv.size());
  for (const char c : sv) {
    s.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
  }
  return s;
}

std::string trim(std::string_view sv) {
  std::size_t start = 0;
  while (start < sv.size() && std::isspace(static_cast<unsigned char>(sv[start])) != 0) {
    ++start;
  }
  std::size_t end = sv.size();
  while (end > start && std::isspace(static_cast<unsigned char>(sv[end - 1])) != 0) {
    --end;
  }
  return std::string(sv.substr(start, end - start));
}

std::string capitalize_key(std::string_view key) {
  const std::string lower = to_lower(key);
  if (lower == "left") return "Left";
  if (lower == "right") return "Right";
  if (lower == "up") return "Up";
  if (lower == "down") return "Down";
  if (lower == "pageup" || lower == "page_up" || lower == "pgup") return "PageUp";
  if (lower == "pagedown" || lower == "page_down" || lower == "pgdn") return "PageDown";
  if (lower == "home") return "Home";
  if (lower == "end") return "End";
  if (lower == "space") return "Space";
  if (lower == "esc" || lower == "escape") return "Esc";
  if (lower == "tab") return "Tab";
  if (lower == "return" || lower == "enter") return "Return";
  if (lower == "del" || lower == "delete") return "Delete";
  if (lower == "backspace") return "Backspace";
  if (lower == "numpad 0" || lower == "num+0" || lower == "numpad0") return "Numpad 0";
  if (lower.size() >= 2 && lower[0] == 'f' &&
      std::isdigit(static_cast<unsigned char>(lower[1])) != 0) {
    std::string fn = "F";
    fn += lower.substr(1);
    return fn;
  }
  if (key.size() == 1) {
    return std::string(key);
  }
  std::string result(key);
  if (!result.empty()) {
    result[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(result[0])));
  }
  return result;
}

}  // namespace

CommandRegistry::CommandRegistry() = default;

std::string CommandRegistry::normalize_shortcut(std::string_view shortcut) {
  std::string trimmed = trim(shortcut);
  if (trimmed.empty()) {
    return "";
  }

  // Handle special case of "Numpad 0"
  if (to_lower(trimmed) == "numpad 0" || to_lower(trimmed) == "num+0" ||
      to_lower(trimmed) == "numpad0") {
    return "Numpad 0";
  }

  bool has_ctrl = false;
  bool has_alt = false;
  bool has_shift = false;
  bool has_meta = false;
  std::string base_key;

  std::size_t pos = 0;
  while (pos < trimmed.size()) {
    const std::size_t next_plus = trimmed.find('+', pos);
    std::string token;
    if (next_plus == std::string::npos) {
      token = trim(trimmed.substr(pos));
      pos = trimmed.size();
    } else {
      token = trim(trimmed.substr(pos, next_plus - pos));
      pos = next_plus + 1;
    }

    const std::string lower = to_lower(token);
    if (lower == "ctrl" || lower == "control") {
      has_ctrl = true;
    } else if (lower == "alt") {
      has_alt = true;
    } else if (lower == "shift") {
      has_shift = true;
    } else if (lower == "meta" || lower == "cmd" || lower == "super") {
      has_meta = true;
    } else if (!token.empty()) {
      base_key = token;
    }
  }

  if (base_key.empty()) {
    return trimmed;
  }

  const bool has_modifiers = (has_ctrl || has_alt || has_shift || has_meta);
  if (has_modifiers && base_key.size() == 1) {
    base_key[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(base_key[0])));
  } else {
    base_key = capitalize_key(base_key);
  }

  std::string normalized;
  if (has_ctrl) normalized += "Ctrl+";
  if (has_alt) normalized += "Alt+";
  if (has_shift) normalized += "Shift+";
  if (has_meta) normalized += "Meta+";
  normalized += base_key;

  return normalized;
}

bool CommandRegistry::register_command(Command cmd) {
  if (cmd.id.empty()) {
    return false;
  }

  if (!cmd.default_shortcut.empty()) {
    cmd.default_shortcut = normalize_shortcut(cmd.default_shortcut);
  }

  auto it = commands_.find(cmd.id);
  if (it == commands_.end()) {
    command_order_.push_back(cmd.id);
  }

  const std::string cmd_id = cmd.id;
  const std::string default_sc = cmd.default_shortcut;
  const std::string cmd_ctx = cmd.context.empty() ? std::string(context::kGlobal) : cmd.context;

  commands_[cmd_id] = std::move(cmd);

  if (!default_sc.empty() && get_binding(cmd_id, cmd_ctx).empty()) {
    set_binding(cmd_id, default_sc, cmd_ctx);
  }

  return true;
}

bool CommandRegistry::has_command(const std::string& id) const noexcept {
  return commands_.find(id) != commands_.end();
}

const Command* CommandRegistry::find_command(const std::string& id) const noexcept {
  auto it = commands_.find(id);
  return it != commands_.end() ? &it->second : nullptr;
}

std::vector<Command> CommandRegistry::commands() const {
  std::vector<Command> result;
  result.reserve(command_order_.size());
  for (const auto& id : command_order_) {
    auto it = commands_.find(id);
    if (it != commands_.end()) {
      result.push_back(it->second);
    }
  }
  return result;
}

std::vector<std::string> CommandRegistry::command_ids() const {
  return command_order_;
}

std::size_t CommandRegistry::command_count() const noexcept {
  return command_order_.size();
}

bool CommandRegistry::execute_command(const std::string& id) {
  auto it = commands_.find(id);
  if (it == commands_.end()) {
    return false;
  }
  if (it->second.is_enabled && !it->second.is_enabled()) {
    return false;
  }
  if (!it->second.callback) {
    return true;
  }
  try {
    it->second.callback();
    return true;
  } catch (...) {
    return false;
  }
}

bool CommandRegistry::register_menu_item(MenuItem item) {
  menu_items_.push_back(std::move(item));
  return true;
}

bool CommandRegistry::register_toolbar_button(ToolbarButton button) {
  toolbar_buttons_.push_back(std::move(button));
  return true;
}

bool CommandRegistry::register_tool_action(ToolAction action) {
  tool_actions_.push_back(std::move(action));
  return true;
}

bool CommandRegistry::register_panel_action(PanelAction action) {
  panel_actions_.push_back(std::move(action));
  return true;
}

ActionValidationResult CommandRegistry::validate_all_actions() const {
  ActionValidationResult result;

  for (const auto& item : menu_items_) {
    if (item.command_id.empty()) {
      result.valid = false;
      result.errors.push_back("Menu item '" + item.path + "' has an empty command ID");
    } else if (!has_command(item.command_id)) {
      result.valid = false;
      result.errors.push_back("Menu item '" + item.path + "' references unregistered command '" +
                              item.command_id + "'");
    }
  }

  for (const auto& btn : toolbar_buttons_) {
    if (btn.command_id.empty()) {
      result.valid = false;
      result.errors.push_back("Toolbar button '" + btn.id + "' has an empty command ID");
    } else if (!has_command(btn.command_id)) {
      result.valid = false;
      result.errors.push_back("Toolbar button '" + btn.id + "' references unregistered command '" +
                              btn.command_id + "'");
    }
  }

  for (const auto& tool : tool_actions_) {
    if (tool.command_id.empty()) {
      result.valid = false;
      result.errors.push_back("Tool action '" + tool.id + "' has an empty command ID");
    } else if (!has_command(tool.command_id)) {
      result.valid = false;
      result.errors.push_back("Tool action '" + tool.id + "' references unregistered command '" +
                              tool.command_id + "'");
    }
  }

  for (const auto& panel : panel_actions_) {
    if (panel.command_id.empty()) {
      result.valid = false;
      result.errors.push_back("Panel action '" + panel.id + "' has an empty command ID");
    } else if (!has_command(panel.command_id)) {
      result.valid = false;
      result.errors.push_back("Panel action '" + panel.id + "' references unregistered command '" +
                              panel.command_id + "'");
    }
  }

  return result;
}

char CommandRegistry::generate_mnemonic(const std::string& label, const std::vector<char>& used) {
  auto is_used = [&](char c) {
    const char lower = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    for (char u : used) {
      if (static_cast<char>(std::tolower(static_cast<unsigned char>(u))) == lower) {
        return true;
      }
    }
    return false;
  };

  // Try alphanumeric characters from label in order
  for (char c : label) {
    if (std::isalnum(static_cast<unsigned char>(c)) != 0 && !is_used(c)) {
      return static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
  }

  // Fallback: pick any unused letter a-z
  for (char c = 'a'; c <= 'z'; ++c) {
    if (!is_used(c)) {
      return c;
    }
  }
  return '\0';
}

void CommandRegistry::generate_menu_mnemonics() {
  std::unordered_map<std::string, std::vector<char>> used_per_parent;

  for (auto& item : menu_items_) {
    std::string parent_menu = "root";
    const std::size_t slash = item.path.rfind('/');
    if (slash != std::string::npos) {
      parent_menu = item.path.substr(0, slash);
    }

    auto& used = used_per_parent[parent_menu];
    if (item.mnemonic != '\0') {
      used.push_back(item.mnemonic);
    } else {
      const char mnemonic = generate_mnemonic(item.label, used);
      item.mnemonic = mnemonic;
      if (mnemonic != '\0') {
        used.push_back(mnemonic);
      }
    }
  }
}

bool CommandRegistry::load_default_keymap(const std::string& path) {
  std::vector<std::string> candidates;
  if (!path.empty()) {
    candidates.push_back(path);
  } else {
    candidates.push_back(std::string(LIBRECAM_SOURCE_DIR) + "/resources/keymaps/default.json");
    candidates.push_back("../../resources/keymaps/default.json");
    candidates.push_back("../resources/keymaps/default.json");
    candidates.push_back("resources/keymaps/default.json");
  }

  std::ifstream file;
  std::string resolved_path;
  for (const auto& candidate : candidates) {
    file.open(candidate);
    if (file.is_open()) {
      resolved_path = candidate;
      break;
    }
  }

  if (!file.is_open()) {
    return false;
  }

  default_keymap_path_ = resolved_path;

  try {
    nlohmann::json root;
    file >> root;
    file.close();

    default_bindings_.clear();
    active_bindings_.clear();

    if (root.contains("bindings") && root["bindings"].is_array()) {
      for (const auto& item : root["bindings"]) {
        if (!item.contains("command") || !item.contains("shortcut")) {
          continue;
        }
        ShortcutBinding binding;
        binding.command_id = item["command"].get<std::string>();
        binding.shortcut = normalize_shortcut(item["shortcut"].get<std::string>());
        binding.context = item.value("context", std::string(context::kGlobal));
        binding.is_user_override = false;

        default_bindings_.push_back(binding);
        active_bindings_.push_back(binding);
      }
    }

    sync_default_shortcuts_to_commands();
    return true;
  } catch (...) {
    return false;
  }
}

void CommandRegistry::sync_default_shortcuts_to_commands() {
  for (const auto& b : default_bindings_) {
    auto it = commands_.find(b.command_id);
    if (it != commands_.end() && it->second.default_shortcut.empty()) {
      it->second.default_shortcut = b.shortcut;
    }
  }
}

bool CommandRegistry::load_user_keymap(const std::string& path) {
  std::ifstream file(path);
  if (!file.is_open()) {
    return false;
  }
  std::stringstream ss;
  ss << file.rdbuf();
  return import_keymap_json(ss.str());
}

bool CommandRegistry::save_user_keymap(const std::string& path) const {
  // The user's own keymap: through the output guard (never an input of an open sequence, never a link).
  return write_file_guarded(path, export_keymap_json(), OutputKind::kAppOwned).ok();
}

bool CommandRegistry::import_keymap(const std::string& path) {
  return load_user_keymap(path);
}

bool CommandRegistry::export_keymap(const std::string& path) const {
  return save_user_keymap(path);
}

bool CommandRegistry::import_keymap_json(const std::string& json_text) {
  try {
    const auto root = nlohmann::json::parse(json_text);
    if (!root.contains("bindings") || !root["bindings"].is_array()) {
      return false;
    }

    for (const auto& item : root["bindings"]) {
      if (!item.contains("command") || !item.contains("shortcut")) {
        continue;
      }
      const std::string cmd = item["command"].get<std::string>();
      const std::string sc = item["shortcut"].get<std::string>();
      const std::string ctx = item.value("context", std::string(context::kGlobal));
      set_binding(cmd, sc, ctx);
    }
    return true;
  } catch (...) {
    return false;
  }
}

std::string CommandRegistry::export_keymap_json() const {
  nlohmann::json root;
  root["name"] = "user_keymap";
  root["version"] = 1;

  nlohmann::json bindings_arr = nlohmann::json::array();
  for (const auto& b : active_bindings_) {
    nlohmann::json item;
    item["command"] = b.command_id;
    item["shortcut"] = b.shortcut;
    item["context"] = b.context;
    item["is_user_override"] = b.is_user_override;
    bindings_arr.push_back(std::move(item));
  }
  root["bindings"] = std::move(bindings_arr);

  return root.dump(2);
}

void CommandRegistry::reset_to_defaults() {
  active_bindings_ = default_bindings_;
}

bool CommandRegistry::set_binding(const std::string& command_id, const std::string& shortcut,
                                  const std::string& context) {
  if (command_id.empty()) {
    return false;
  }

  const std::string norm_sc = normalize_shortcut(shortcut);
  const std::string ctx = context.empty() ? std::string(context::kGlobal) : context;

  // Check if binding exists for this command and context
  for (auto& b : active_bindings_) {
    if (b.command_id == command_id && b.context == ctx) {
      b.shortcut = norm_sc;
      b.is_user_override = true;
      return true;
    }
  }

  // Not found: add new binding
  ShortcutBinding new_binding;
  new_binding.command_id = command_id;
  new_binding.shortcut = norm_sc;
  new_binding.context = ctx;
  new_binding.is_user_override = true;
  active_bindings_.push_back(std::move(new_binding));
  return true;
}

bool CommandRegistry::remove_binding(const std::string& command_id, const std::string& context) {
  const std::string ctx = context.empty() ? std::string(context::kGlobal) : context;

  for (auto it = active_bindings_.begin(); it != active_bindings_.end(); ++it) {
    if (it->command_id == command_id && (context.empty() || it->context == ctx)) {
      active_bindings_.erase(it);
      return true;
    }
  }
  return false;
}

bool CommandRegistry::clear_shortcut(const std::string& shortcut, const std::string& context) {
  const std::string norm_sc = normalize_shortcut(shortcut);
  const std::string ctx = context.empty() ? std::string(context::kGlobal) : context;

  bool removed = false;
  for (auto it = active_bindings_.begin(); it != active_bindings_.end();) {
    if (it->shortcut == norm_sc && (context.empty() || it->context == ctx)) {
      it = active_bindings_.erase(it);
      removed = true;
    } else {
      ++it;
    }
  }
  return removed;
}

std::string CommandRegistry::get_binding(const std::string& command_id,
                                         const std::string& context) const {
  const std::string ctx = context.empty() ? std::string(context::kGlobal) : context;

  for (const auto& b : active_bindings_) {
    if (b.command_id == command_id && (context.empty() || b.context == ctx)) {
      return b.shortcut;
    }
  }
  return "";
}

std::vector<ShortcutBinding> CommandRegistry::list_bindings(const std::string& context) const {
  if (context.empty()) {
    return active_bindings_;
  }
  std::vector<ShortcutBinding> result;
  for (const auto& b : active_bindings_) {
    if (b.context == context) {
      result.push_back(b);
    }
  }
  return result;
}

std::vector<ShortcutBinding> CommandRegistry::all_bindings() const {
  return active_bindings_;
}

std::string CommandRegistry::resolve_shortcut(const std::string& shortcut,
                                              const std::string& context) const {
  const std::string norm_sc = normalize_shortcut(shortcut);
  const std::string ctx = context.empty() ? std::string(context::kGlobal) : context;

  // 1. Check in specific context
  for (const auto& b : active_bindings_) {
    if (b.context == ctx && b.shortcut == norm_sc) {
      return b.command_id;
    }
  }

  // 2. Fall back to global if context is not global
  if (ctx != context::kGlobal) {
    for (const auto& b : active_bindings_) {
      if (b.context == context::kGlobal && b.shortcut == norm_sc) {
        return b.command_id;
      }
    }
  }

  return "";
}

std::vector<BindingConflict> CommandRegistry::detect_conflicts(const std::string& context) const {
  std::vector<BindingConflict> conflicts;

  const std::vector<std::string> contexts_to_check = [&]() {
    if (!context.empty()) {
      return std::vector<std::string>{context};
    }
    return std::vector<std::string>{
        std::string(context::kGlobal),
        std::string(context::kViewer),
        std::string(context::kTimeline),
        std::string(context::kGraph),
    };
  }();

  for (const auto& ctx : contexts_to_check) {
    // Map shortcut -> list of distinct command IDs in this context
    std::unordered_map<std::string, std::vector<std::string>> sc_to_cmds;

    for (const auto& b : active_bindings_) {
      if (b.context == ctx && !b.shortcut.empty()) {
        auto& cmds = sc_to_cmds[b.shortcut];
        if (std::find(cmds.begin(), cmds.end(), b.command_id) == cmds.end()) {
          cmds.push_back(b.command_id);
        }
      }
    }

    // Direct conflicts within the same context
    for (auto& [sc, cmds] : sc_to_cmds) {
      if (cmds.size() > 1) {
        conflicts.push_back(BindingConflict{ctx, sc, std::move(cmds)});
      }
    }

    // Cross-context collision with global (if ctx != global)
    if (ctx != context::kGlobal) {
      for (const auto& b_ctx : active_bindings_) {
        if (b_ctx.context != ctx || b_ctx.shortcut.empty()) {
          continue;
        }
        for (const auto& b_glob : active_bindings_) {
          if (b_glob.context == context::kGlobal && b_glob.shortcut == b_ctx.shortcut &&
              b_glob.command_id != b_ctx.command_id) {
            // Check if conflict already recorded for this shortcut in this context
            bool already = false;
            for (auto& cf : conflicts) {
              if (cf.context == ctx && cf.shortcut == b_ctx.shortcut) {
                if (std::find(cf.command_ids.begin(), cf.command_ids.end(), b_glob.command_id) ==
                    cf.command_ids.end()) {
                  cf.command_ids.push_back(b_glob.command_id);
                }
                already = true;
                break;
              }
            }
            if (!already) {
              conflicts.push_back(
                  BindingConflict{ctx, b_ctx.shortcut, {b_ctx.command_id, b_glob.command_id}});
            }
          }
        }
      }
    }
  }

  return conflicts;
}

bool CommandRegistry::has_conflicts(const std::string& context) const {
  return !detect_conflicts(context).empty();
}

std::vector<PaletteItem> CommandRegistry::search_commands(const std::string& query,
                                                          const std::string& active_context) const {
  const std::string q = to_lower(trim(query));
  std::vector<PaletteItem> results;

  for (const auto& id : command_order_) {
    auto it = commands_.find(id);
    if (it == commands_.end()) {
      continue;
    }
    const Command& cmd = it->second;

    if (cmd.is_visible && !cmd.is_visible()) {
      continue;
    }

    const std::string title_lower = to_lower(cmd.title);
    const std::string id_lower = to_lower(cmd.id);
    const std::string cat_lower = to_lower(cmd.category);
    const std::string desc_lower = to_lower(cmd.description);

    int score = 0;
    if (q.empty()) {
      score = 1;
    } else {
      if (title_lower == q) {
        score += 100;
      } else if (title_lower.starts_with(q)) {
        score += 80;
      } else if (title_lower.find(q) != std::string::npos) {
        score += 60;
      } else if (id_lower == q) {
        score += 50;
      } else if (id_lower.find(q) != std::string::npos) {
        score += 30;
      } else if (cat_lower.find(q) != std::string::npos) {
        score += 20;
      } else if (desc_lower.find(q) != std::string::npos) {
        score += 10;
      }
    }

    if (score > 0) {
      if (!active_context.empty() &&
          (cmd.context == active_context || cmd.context == context::kGlobal)) {
        score += 5;
      }

      std::string current_shortcut = get_binding(cmd.id, active_context);
      if (current_shortcut.empty()) {
        current_shortcut = get_binding(cmd.id, std::string(context::kGlobal));
      }
      if (current_shortcut.empty()) {
        current_shortcut = cmd.default_shortcut;
      }

      PaletteItem item;
      item.command_id = cmd.id;
      item.title = cmd.title;
      item.category = cmd.category;
      item.description = cmd.description;
      item.shortcut = current_shortcut;
      item.context = cmd.context;
      item.score = score;
      results.push_back(std::move(item));
    }
  }

  std::sort(results.begin(), results.end(), [](const PaletteItem& a, const PaletteItem& b) {
    if (a.score != b.score) {
      return a.score > b.score;
    }
    return a.title < b.title;
  });

  return results;
}

std::string CommandRegistry::list_commands_json() const {
  nlohmann::json arr = nlohmann::json::array();
  for (const auto& id : command_order_) {
    auto it = commands_.find(id);
    if (it != commands_.end()) {
      nlohmann::json obj;
      obj["id"] = it->second.id;
      obj["title"] = it->second.title;
      obj["description"] = it->second.description;
      obj["category"] = it->second.category;
      obj["context"] = it->second.context;
      obj["default_shortcut"] = it->second.default_shortcut;
      obj["is_plugin"] = it->second.is_plugin;
      arr.push_back(std::move(obj));
    }
  }
  return arr.dump();
}

std::string CommandRegistry::list_bindings_json(const std::string& context) const {
  const auto bindings = list_bindings(context);
  nlohmann::json arr = nlohmann::json::array();
  for (const auto& b : bindings) {
    nlohmann::json obj;
    obj["command_id"] = b.command_id;
    obj["shortcut"] = b.shortcut;
    obj["context"] = b.context;
    obj["is_user_override"] = b.is_user_override;
    arr.push_back(std::move(obj));
  }
  return arr.dump();
}

bool CommandRegistry::set_binding_json(const std::string& json_spec) {
  try {
    const auto obj = nlohmann::json::parse(json_spec);
    if (!obj.contains("command_id") || !obj.contains("shortcut")) {
      return false;
    }
    const std::string cid = obj["command_id"].get<std::string>();
    const std::string sc = obj["shortcut"].get<std::string>();
    const std::string ctx = obj.value("context", std::string(context::kGlobal));
    return set_binding(cid, sc, ctx);
  } catch (...) {
    return false;
  }
}

bool CommandRegistry::register_command_json(const std::string& json_spec,
                                            std::function<void()> callback) {
  try {
    const auto obj = nlohmann::json::parse(json_spec);
    if (!obj.contains("id") || !obj.contains("title")) {
      return false;
    }
    Command cmd;
    cmd.id = obj["id"].get<std::string>();
    cmd.title = obj["title"].get<std::string>();
    cmd.description = obj.value("description", "");
    cmd.category = obj.value("category", "Plugin");
    cmd.context = obj.value("context", std::string(context::kGlobal));
    cmd.default_shortcut = obj.value("default_shortcut", "");
    cmd.is_plugin = obj.value("is_plugin", true);
    cmd.callback = std::move(callback);
    return register_command(std::move(cmd));
  } catch (...) {
    return false;
  }
}

void CommandRegistry::register_defaults() {
  // 1. File commands
  register_command(Command{"file.new", "New Project", "Create a new project", "File",
                           std::string(context::kGlobal), "Ctrl+N"});
  register_command(Command{"file.open", "Open Project...", "Open an existing project", "File",
                           std::string(context::kGlobal), "Ctrl+O"});
  register_command(Command{"file.save", "Save Project", "Save the current project", "File",
                           std::string(context::kGlobal), "Ctrl+S"});
  register_command(Command{"file.save_as", "Save Project As...", "Save project under a new name",
                           "File", std::string(context::kGlobal), "Ctrl+Shift+S"});
  register_command(Command{"file.quit", "Quit", "Quit LibreCam", "File",
                           std::string(context::kGlobal), "Ctrl+Q"});

  // 2. Edit commands
  register_command(Command{"edit.undo", "Undo", "Undo the last action", "Edit",
                           std::string(context::kGlobal), "Ctrl+Z"});
  register_command(Command{"edit.redo", "Redo", "Redo the previously undone action", "Edit",
                           std::string(context::kGlobal), "Ctrl+Shift+Z"});
  register_command(Command{"edit.cut", "Cut", "Cut selection to clipboard", "Edit",
                           std::string(context::kGlobal), "Ctrl+X"});
  register_command(Command{"edit.copy", "Copy", "Copy selection to clipboard", "Edit",
                           std::string(context::kGlobal), "Ctrl+C"});
  register_command(Command{"edit.paste", "Paste", "Paste from clipboard", "Edit",
                           std::string(context::kGlobal), "Ctrl+V"});

  // 3. Modes (F1 to F3)
  register_command(Command{"mode.manual_tracking", "Manual Tracking Mode",
                           "Switch to manual point tracking mode", "Controls",
                           std::string(context::kViewer), "F1"});
  register_command(Command{"mode.lens_distortion_edit", "Lens Distortion Edit Mode",
                           "Switch to lens distortion edit mode", "Controls",
                           std::string(context::kViewer), "F2"});
  register_command(Command{"mode.auto_tracking", "Auto Tracking Mode",
                           "Switch to automatic feature tracking mode", "Controls",
                           std::string(context::kViewer), "F3"});

  // 4. Playback commands
  register_command(Command{"playback.toggle_play", "Play / Pause", "Toggle sequence playback",
                           "Playback", std::string(context::kGlobal), "Space"});
  register_command(Command{"playback.step_prev_frame", "Previous Frame", "Step one frame backward",
                           "Playback", std::string(context::kGlobal), "Ctrl+Left"});
  register_command(Command{"playback.step_next_frame", "Next Frame", "Step one frame forward",
                           "Playback", std::string(context::kGlobal), "Ctrl+Right"});
  register_command(Command{"playback.step_back_grid", "Jump Frame Step Back",
                           "Jump backward by frame step grid", "Playback",
                           std::string(context::kGlobal), "Left"});
  register_command(Command{"playback.step_forward_grid", "Jump Frame Step Forward",
                           "Jump forward by frame step grid", "Playback",
                           std::string(context::kGlobal), "Right"});
  register_command(Command{"playback.first_frame", "First Frame", "Go to sequence first frame",
                           "Playback", std::string(context::kGlobal), "Home"});
  register_command(Command{"playback.last_frame", "Last Frame", "Go to sequence last frame",
                           "Playback", std::string(context::kGlobal), "End"});

  // 5. Tracking commands
  register_command(Command{"track.forward", "Track Forward", "Run tracking forward", "Track",
                           std::string(context::kViewer), ""});
  register_command(Command{"track.backward", "Track Backward", "Run tracking backward", "Track",
                           std::string(context::kViewer), ""});
  register_command(Command{"track.step_forward", "Track Step Forward", "Track one frame forward",
                           "Track", std::string(context::kViewer), ""});
  register_command(Command{"track.step_backward", "Track Step Backward", "Track one frame backward",
                           "Track", std::string(context::kViewer), ""});
  register_command(Command{"track.select_prev_point", "Select Previous Point",
                           "Select the previous tracked point", "Track",
                           std::string(context::kGlobal), "Up"});
  register_command(Command{"track.select_next_point", "Select Next Point",
                           "Select the next tracked point", "Track", std::string(context::kGlobal),
                           "Down"});
  register_command(Command{"track.clear_user_keys", "Clear User Keys", "Clear user-set keyframes",
                           "Track", std::string(context::kViewer), ""});

  // 6. Viewer specific commands
  register_command(Command{"viewer.center_marker", "Center Marker on Feature",
                           "Re-center feature marker at current cursor", "Viewer",
                           std::string(context::kViewer), "c"});
  register_command(Command{"viewer.mark_obsolete", "Mark Curves Obsolete",
                           "Mark selected curves obsolete", "Viewer", std::string(context::kViewer),
                           "o"});
  register_command(Command{"viewer.remove_user_key", "Remove User-Set Key",
                           "Remove user keyframe at current frame", "Viewer",
                           std::string(context::kViewer), "r"});
  register_command(Command{"viewer.merge_curves", "Merge Curves", "Merge selected curves", "Viewer",
                           std::string(context::kViewer), "m"});

  // 7. Timeline specific commands
  register_command(Command{"timeline.prev_key", "Previous Key", "Jump to previous keyframe",
                           "Timeline", std::string(context::kGlobal), "PageUp"});
  register_command(Command{"timeline.next_key", "Next Key", "Jump to next keyframe", "Timeline",
                           std::string(context::kGlobal), "PageDown"});
  register_command(Command{"timeline.reset_view", "Reset Timeline View",
                           "Reset timeline zoom and pan", "Timeline",
                           std::string(context::kTimeline), "Ctrl+R"});
  register_command(Command{"timeline.hide_selected", "Hide Selected",
                           "Hide selected curves in timeline", "Timeline",
                           std::string(context::kTimeline), "Ctrl+H"});
  register_command(Command{"timeline.show_all", "Show All", "Show all curves in timeline",
                           "Timeline", std::string(context::kTimeline), "Ctrl+A"});
  register_command(Command{"timeline.delete_segments", "Delete Segments",
                           "Delete selected curve segments", "Timeline",
                           std::string(context::kTimeline), "Ctrl+D"});
  register_command(Command{"timeline.clear_keys", "Clear Keys", "Clear user keys in timeline",
                           "Timeline", std::string(context::kTimeline), "Ctrl+K"});
  register_command(Command{"timeline.trim", "Trim", "Trim curve to active range", "Timeline",
                           std::string(context::kTimeline), "Ctrl+T"});
  register_command(Command{"timeline.merge", "Merge Curves", "Merge curves in timeline", "Timeline",
                           std::string(context::kTimeline), "Ctrl+M"});

  // 8. Calculation / Solver commands
  register_command(Command{"calc.solve", "Solve Camera", "Run full 3D match-move solve", "Calc",
                           std::string(context::kGlobal), ""});
  register_command(Command{"calc.refine", "Refine Camera", "Refine existing camera trajectory",
                           "Calc", std::string(context::kGlobal), ""});
  register_command(Command{"calc.initial_path", "Initial Path", "Compute initial camera path",
                           "Calc", std::string(context::kGlobal), ""});
  register_command(Command{"calc.bad_points", "Find Bad Points",
                           "Detect and flag bad tracking points", "Calc",
                           std::string(context::kGlobal), ""});

  // 9. Panels & View commands
  register_command(Command{"panel.viewer", "Image Viewer", "Show Image Viewer panel", "Panels",
                           std::string(context::kGlobal), ""});
  register_command(Command{"panel.timeline", "Timeline", "Show Timeline panel", "Panels",
                           std::string(context::kGlobal), ""});
  register_command(Command{"panel.properties", "Properties", "Show Properties panel", "Panels",
                           std::string(context::kGlobal), ""});
  register_command(Command{"panel.tracker_list", "Tracker List", "Show Tracker List panel",
                           "Panels", std::string(context::kGlobal), ""});
  register_command(Command{"panel.deviation_browser", "Deviation Browser",
                           "Show Deviation Browser panel", "Panels", std::string(context::kGlobal),
                           ""});
  register_command(Command{"panel.point_cloud", "3D Point Cloud", "Show 3D Point Cloud panel",
                           "Panels", std::string(context::kGlobal), ""});
  register_command(Command{"panel.script_console", "Script Console", "Show Script Console panel",
                           "Panels", std::string(context::kGlobal), ""});
  register_command(Command{"view.reset_view", "Reset View", "Reset viewport zoom and pan", "View",
                           std::string(context::kGlobal), ""});
  register_command(Command{"view.zoom_in", "Zoom In", "Zoom in viewport", "View",
                           std::string(context::kGlobal), ""});
  register_command(Command{"view.zoom_out", "Zoom Out", "Zoom out viewport", "View",
                           std::string(context::kGlobal), ""});

  // 10. Tools
  register_command(Command{"tool.tracker", "Tracker Tool",
                           "Activate interactive tracker placement tool", "Tools",
                           std::string(context::kViewer), ""});
  register_command(Command{"tool.lens_edit", "Lens Edit Tool",
                           "Activate interactive lens distortion editor", "Tools",
                           std::string(context::kViewer), ""});
  register_command(Command{"tool.autotrack", "Autotrack Tool", "Activate automated tracking tool",
                           "Tools", std::string(context::kViewer), ""});
  register_command(Command{"tool.measure", "Measure Tool", "Activate image measurement ruler",
                           "Tools", std::string(context::kViewer), ""});

  // --- Register User-Facing Actions (Requirement 3) ---
  // Menu items
  register_menu_item(MenuItem{"menu.file.new", "File/New", "New", "file.new", 'n'});
  register_menu_item(MenuItem{"menu.file.open", "File/Open", "Open...", "file.open", 'o'});
  register_menu_item(MenuItem{"menu.file.save", "File/Save", "Save", "file.save", 's'});
  register_menu_item(
      MenuItem{"menu.file.save_as", "File/Save As", "Save As...", "file.save_as", 'a'});
  register_menu_item(MenuItem{"menu.file.quit", "File/Quit", "Quit", "file.quit", 'q'});

  register_menu_item(MenuItem{"menu.edit.undo", "Edit/Undo", "Undo", "edit.undo", 'u'});
  register_menu_item(MenuItem{"menu.edit.redo", "Edit/Redo", "Redo", "edit.redo", 'r'});
  register_menu_item(MenuItem{"menu.edit.cut", "Edit/Cut", "Cut", "edit.cut", 't'});
  register_menu_item(MenuItem{"menu.edit.copy", "Edit/Copy", "Copy", "edit.copy", 'c'});
  register_menu_item(MenuItem{"menu.edit.paste", "Edit/Paste", "Paste", "edit.paste", 'p'});

  register_menu_item(MenuItem{"menu.controls.manual", "Controls/Manual Tracking Mode",
                              "Manual tracking mode", "mode.manual_tracking", 'm'});
  register_menu_item(MenuItem{"menu.controls.distortion", "Controls/Lens Distortion Mode",
                              "Lens distortion mode", "mode.lens_distortion_edit", 'd'});
  register_menu_item(MenuItem{"menu.controls.autotrack", "Controls/Auto Tracking Mode",
                              "Auto tracking mode", "mode.auto_tracking", 'a'});

  register_menu_item(MenuItem{"menu.playback.toggle", "Playback/Play", "Play / Pause",
                              "playback.toggle_play", 'p'});
  register_menu_item(MenuItem{"menu.playback.prev", "Playback/Previous Frame", "Previous Frame",
                              "playback.step_prev_frame", 'b'});
  register_menu_item(MenuItem{"menu.playback.next", "Playback/Next Frame", "Next Frame",
                              "playback.step_next_frame", 'f'});

  register_menu_item(
      MenuItem{"menu.track.forward", "Track/Forward", "Track Forward", "track.forward", 'f'});
  register_menu_item(
      MenuItem{"menu.track.backward", "Track/Backward", "Track Backward", "track.backward", 'b'});
  register_menu_item(MenuItem{"menu.track.center", "Track/Center Marker", "Center Marker",
                              "viewer.center_marker", 'c'});
  register_menu_item(MenuItem{"menu.track.clear_keys", "Track/Clear User Keys", "Clear User Keys",
                              "track.clear_user_keys", 'k'});

  register_menu_item(MenuItem{"menu.calc.solve", "Calc/Solve", "Solve", "calc.solve", 's'});
  register_menu_item(MenuItem{"menu.calc.refine", "Calc/Refine", "Refine", "calc.refine", 'r'});
  register_menu_item(MenuItem{"menu.calc.initial_path", "Calc/Initial Path", "Initial Path",
                              "calc.initial_path", 'i'});
  register_menu_item(
      MenuItem{"menu.calc.bad_points", "Calc/Bad Points", "Bad Points", "calc.bad_points", 'b'});

  register_menu_item(
      MenuItem{"menu.view.viewer", "View/Image Viewer", "Image Viewer", "panel.viewer", 'v'});
  register_menu_item(
      MenuItem{"menu.view.timeline", "View/Timeline", "Timeline", "panel.timeline", 't'});
  register_menu_item(
      MenuItem{"menu.view.properties", "View/Properties", "Properties", "panel.properties", 'p'});
  register_menu_item(MenuItem{"menu.view.tracker_list", "View/Tracker List", "Tracker List",
                              "panel.tracker_list", 'l'});
  register_menu_item(MenuItem{"menu.view.deviation_browser", "View/Deviation Browser",
                              "Deviation Browser", "panel.deviation_browser", 'd'});
  register_menu_item(MenuItem{"menu.view.point_cloud", "View/Point Cloud", "3D Point Cloud",
                              "panel.point_cloud", 'c'});
  register_menu_item(MenuItem{"menu.view.script_console", "View/Script Console", "Script Console",
                              "panel.script_console", 's'});

  // Toolbar buttons
  register_toolbar_button(ToolbarButton{"tb.file.new", "New Project", "file.new", "icon_new"});
  register_toolbar_button(ToolbarButton{"tb.file.open", "Open Project", "file.open", "icon_open"});
  register_toolbar_button(ToolbarButton{"tb.file.save", "Save Project", "file.save", "icon_save"});
  register_toolbar_button(ToolbarButton{"tb.edit.undo", "Undo", "edit.undo", "icon_undo"});
  register_toolbar_button(ToolbarButton{"tb.edit.redo", "Redo", "edit.redo", "icon_redo"});
  register_toolbar_button(
      ToolbarButton{"tb.playback.play", "Play / Pause", "playback.toggle_play", "icon_play"});
  register_toolbar_button(
      ToolbarButton{"tb.playback.prev", "Step Back", "playback.step_prev_frame", "icon_prev"});
  register_toolbar_button(
      ToolbarButton{"tb.playback.next", "Step Forward", "playback.step_next_frame", "icon_next"});
  register_toolbar_button(
      ToolbarButton{"tb.track.bwd", "Track Backward", "track.backward", "icon_track_bwd"});
  register_toolbar_button(
      ToolbarButton{"tb.track.fwd", "Track Forward", "track.forward", "icon_track_fwd"});
  register_toolbar_button(
      ToolbarButton{"tb.mode.manual", "Manual Track Mode", "mode.manual_tracking", "icon_manual"});
  register_toolbar_button(ToolbarButton{"tb.mode.distortion", "Distortion Mode",
                                        "mode.lens_distortion_edit", "icon_distortion"});
  register_toolbar_button(
      ToolbarButton{"tb.mode.auto", "Autotrack Mode", "mode.auto_tracking", "icon_auto"});

  // Tool actions
  register_tool_action(ToolAction{"tool_tracker", "Tracker Tool", "tool.tracker"});
  register_tool_action(ToolAction{"tool_lens_edit", "Lens Distortion Editor", "tool.lens_edit"});
  register_tool_action(ToolAction{"tool_autotrack", "Autotrack Tool", "tool.autotrack"});
  register_tool_action(ToolAction{"tool_measure", "Measurement Ruler", "tool.measure"});

  // Panel actions
  register_panel_action(PanelAction{"act_panel_viewer", "Open Viewer", "panel.viewer", "viewer"});
  register_panel_action(
      PanelAction{"act_panel_timeline", "Open Timeline", "panel.timeline", "timeline"});
  register_panel_action(
      PanelAction{"act_panel_properties", "Open Properties", "panel.properties", "properties"});
  register_panel_action(PanelAction{"act_panel_tracker_list", "Open Tracker List",
                                    "panel.tracker_list", "trackerList"});
  register_panel_action(PanelAction{"act_panel_deviation_browser", "Open Deviation Browser",
                                    "panel.deviation_browser", "deviationBrowser"});
  register_panel_action(
      PanelAction{"act_panel_point_cloud", "Open Point Cloud", "panel.point_cloud", "pointCloud"});
  register_panel_action(PanelAction{"act_panel_script_console", "Open Script Console",
                                    "panel.script_console", "scriptConsole"});

  generate_menu_mnemonics();
}

}  // namespace librecam
