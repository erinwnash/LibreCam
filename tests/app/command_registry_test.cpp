#include "commands/command_registry.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

using namespace librecam;

namespace {

std::string create_temp_file(const std::string& prefix, const std::string& content) {
  const auto temp_path = std::filesystem::temp_directory_path() / (prefix + "_test.json");
  std::ofstream out(temp_path);
  out << content;
  out.close();
  return temp_path.string();
}

}  // namespace

TEST_CASE("command_registry: plugins register commands and execute callbacks safely",
          "[command_registry]") {
  CommandRegistry registry;

  bool executed = false;
  Command plugin_cmd;
  plugin_cmd.id = "plugin.export_obj";
  plugin_cmd.title = "Export OBJ Model";
  plugin_cmd.description = "Export 3D reconstruction points as Wavefront OBJ";
  plugin_cmd.category = "Plugins";
  plugin_cmd.context = "viewer";
  plugin_cmd.default_shortcut = "Ctrl+Shift+E";
  plugin_cmd.is_plugin = true;
  plugin_cmd.callback = [&executed]() { executed = true; };

  CHECK(registry.register_command(plugin_cmd));
  CHECK(registry.has_command("plugin.export_obj"));
  CHECK(registry.command_count() == 1);

  const Command* found = registry.find_command("plugin.export_obj");
  REQUIRE(found != nullptr);
  CHECK(found->title == "Export OBJ Model");
  CHECK(found->category == "Plugins");
  CHECK(found->is_plugin);
  CHECK(found->default_shortcut == "Ctrl+Shift+E");

  CHECK_FALSE(executed);
  CHECK(registry.execute_command("plugin.export_obj"));
  CHECK(executed);

  // Negative: empty ID is refused
  Command invalid_cmd;
  invalid_cmd.id = "";
  CHECK_FALSE(registry.register_command(invalid_cmd));

  // Error containment: throwing callback does not crash
  Command failing_cmd;
  failing_cmd.id = "plugin.failing";
  failing_cmd.title = "Failing Command";
  failing_cmd.callback = []() { throw std::runtime_error("Simulated plugin crash"); };
  CHECK(registry.register_command(failing_cmd));
  CHECK_FALSE(registry.execute_command("plugin.failing"));

  // Disabled command is not executed
  bool disabled_ran = false;
  Command disabled_cmd;
  disabled_cmd.id = "plugin.disabled";
  disabled_cmd.title = "Disabled Command";
  disabled_cmd.is_enabled = []() { return false; };
  disabled_cmd.callback = [&disabled_ran]() { disabled_ran = true; };
  CHECK(registry.register_command(disabled_cmd));
  CHECK_FALSE(registry.execute_command("plugin.disabled"));
  CHECK_FALSE(disabled_ran);
}

TEST_CASE("command_registry: conflicts detected and reported per context", "[command_registry]") {
  CommandRegistry registry;

  registry.register_command(Command{"viewer.action_a", "Action A", "", "Viewer", "viewer", ""});
  registry.register_command(Command{"viewer.action_b", "Action B", "", "Viewer", "viewer", ""});
  registry.register_command(
      Command{"timeline.action_c", "Action C", "", "Timeline", "timeline", ""});
  registry.register_command(Command{"global.action_d", "Action D", "", "Global", "global", ""});
  registry.register_command(Command{"global.action_e", "Action E", "", "Global", "global", ""});

  // No bindings yet -> no conflicts
  CHECK_FALSE(registry.has_conflicts());
  CHECK(registry.detect_conflicts().empty());

  // Bind two viewer actions to the same shortcut in "viewer" context -> conflict in viewer
  registry.set_binding("viewer.action_a", "Ctrl+T", "viewer");
  registry.set_binding("viewer.action_b", "Ctrl+T", "viewer");

  CHECK(registry.has_conflicts("viewer"));
  auto viewer_conflicts = registry.detect_conflicts("viewer");
  REQUIRE(viewer_conflicts.size() == 1);
  CHECK(viewer_conflicts[0].context == "viewer");
  CHECK(viewer_conflicts[0].shortcut == "Ctrl+T");
  CHECK(viewer_conflicts[0].command_ids.size() == 2);

  // Different contexts do NOT conflict: timeline also uses "Ctrl+T"
  registry.set_binding("timeline.action_c", "Ctrl+T", "timeline");
  CHECK_FALSE(registry.has_conflicts("timeline"));

  // Global context conflict
  registry.set_binding("global.action_d", "Ctrl+K", "global");
  registry.set_binding("global.action_e", "Ctrl+K", "global");
  CHECK(registry.has_conflicts("global"));
  auto global_conflicts = registry.detect_conflicts("global");
  REQUIRE(global_conflicts.size() == 1);
  CHECK(global_conflicts[0].context == "global");
  CHECK(global_conflicts[0].shortcut == "Ctrl+K");

  // Cross-context conflict: timeline action uses shortcut already bound in global
  registry.set_binding("timeline.action_c", "Ctrl+K", "timeline");
  CHECK(registry.has_conflicts("timeline"));
  auto timeline_conflicts = registry.detect_conflicts("timeline");
  REQUIRE(!timeline_conflicts.empty());

  // Resolving conflict by clearing or re-binding removes the conflict
  registry.clear_shortcut("Ctrl+T", "viewer");
  CHECK_FALSE(registry.has_conflicts("viewer"));
}

TEST_CASE("command_registry: every user-facing action is a registered command with a stable ID",
          "[command_registry]") {
  CommandRegistry registry;
  registry.register_defaults();
  REQUIRE(registry.load_default_keymap());

  // Walk and validate all menus, toolbar buttons, tool actions, and panel actions
  const auto validation = registry.validate_all_actions();
  INFO("Action validation errors: " + [&]() {
    std::string errs;
    for (const auto& e : validation.errors) errs += e + "\n";
    return errs;
  }());
  CHECK(validation.valid);
  CHECK(validation.errors.empty());

  // Confirm collections are non-empty
  CHECK(!registry.menu_items().empty());
  CHECK(!registry.toolbar_buttons().empty());
  CHECK(!registry.tool_actions().empty());
  CHECK(!registry.panel_actions().empty());

  // Negative test: unmapped or missing command ID triggers validation failure
  CommandRegistry bad_reg;
  bad_reg.register_menu_item(MenuItem{"bad_menu", "File/Bad", "Bad Action", "", 'x'});
  const auto bad_menu_val = bad_reg.validate_all_actions();
  CHECK_FALSE(bad_menu_val.valid);
  CHECK(!bad_menu_val.errors.empty());

  CommandRegistry unregistered_reg;
  unregistered_reg.register_toolbar_button(
      ToolbarButton{"bad_btn", "Missing Command", "nonexistent.command_id", "icon"});
  const auto unreg_val = unregistered_reg.validate_all_actions();
  CHECK_FALSE(unreg_val.valid);
}

TEST_CASE("command_registry: default keymap loads from resources/keymaps/default.json",
          "[command_registry]") {
  CommandRegistry registry;
  registry.register_defaults();

  REQUIRE(registry.load_default_keymap());

  // 1. Navigation keys shared by every view
  CHECK(registry.get_binding("playback.step_back_grid", "global") == "Left");
  CHECK(registry.get_binding("playback.step_forward_grid", "global") == "Right");
  CHECK(registry.get_binding("playback.step_prev_frame", "global") == "Ctrl+Left");
  CHECK(registry.get_binding("playback.step_next_frame", "global") == "Ctrl+Right");
  CHECK(registry.get_binding("track.select_prev_point", "global") == "Up");
  CHECK(registry.get_binding("track.select_next_point", "global") == "Down");
  CHECK(registry.get_binding("timeline.prev_key", "global") == "PageUp");
  CHECK(registry.get_binding("timeline.next_key", "global") == "PageDown");
  CHECK(registry.get_binding("playback.first_frame", "global") == "Home");
  CHECK(registry.get_binding("playback.last_frame", "global") == "End");

  // 2. F1 to F3 mode keys in viewer
  CHECK(registry.get_binding("mode.manual_tracking", "viewer") == "F1");
  CHECK(registry.get_binding("mode.lens_distortion_edit", "viewer") == "F2");
  CHECK(registry.get_binding("mode.auto_tracking", "viewer") == "F3");

  // 3. Ctrl project keys
  CHECK(registry.get_binding("file.new", "global") == "Ctrl+N");
  CHECK(registry.get_binding("file.open", "global") == "Ctrl+O");
  CHECK(registry.get_binding("file.save", "global") == "Ctrl+S");
  CHECK(registry.get_binding("file.quit", "global") == "Ctrl+Q");
  CHECK(registry.get_binding("edit.undo", "global") == "Ctrl+Z");

  // 4. Viewer editing keys
  CHECK(registry.get_binding("viewer.center_marker", "viewer") == "c");
  CHECK(registry.get_binding("viewer.mark_obsolete", "viewer") == "o");
  CHECK(registry.get_binding("viewer.remove_user_key", "viewer") == "r");
  CHECK(registry.get_binding("viewer.merge_curves", "viewer") == "m");

  // 5. Timeline curve editing keys (Ctrl variants)
  CHECK(registry.get_binding("timeline.reset_view", "timeline") == "Ctrl+R");
  CHECK(registry.get_binding("timeline.hide_selected", "timeline") == "Ctrl+H");
  CHECK(registry.get_binding("timeline.show_all", "timeline") == "Ctrl+A");
  CHECK(registry.get_binding("timeline.delete_segments", "timeline") == "Ctrl+D");
  CHECK(registry.get_binding("timeline.clear_keys", "timeline") == "Ctrl+K");
  CHECK(registry.get_binding("timeline.trim", "timeline") == "Ctrl+T");
  CHECK(registry.get_binding("timeline.merge", "timeline") == "Ctrl+M");

  // 6. Menu mnemonics are generated
  for (const auto& item : registry.menu_items()) {
    CHECK(item.mnemonic != '\0');
  }

  // 7. Resolving shortcuts contextual hierarchy
  CHECK(registry.resolve_shortcut("F1", "viewer") == "mode.manual_tracking");
  CHECK(registry.resolve_shortcut("Ctrl+S", "viewer") == "file.save");  // falls back to global
  CHECK(registry.resolve_shortcut("Ctrl+R", "timeline") == "timeline.reset_view");
}

TEST_CASE("command_registry: user overrides, reset to defaults, and keymap import and export",
          "[command_registry]") {
  CommandRegistry registry;
  registry.register_defaults();
  REQUIRE(registry.load_default_keymap());

  // Default binding
  CHECK(registry.get_binding("file.save", "global") == "Ctrl+S");

  // User override
  CHECK(registry.set_binding("file.save", "Ctrl+Alt+S", "global"));
  CHECK(registry.get_binding("file.save", "global") == "Ctrl+Alt+S");

  // Export keymap to file
  const std::string exported_path = create_temp_file("exported_keymap", "");
  CHECK(registry.export_keymap(exported_path));

  // Reset to defaults restores default binding
  registry.reset_to_defaults();
  CHECK(registry.get_binding("file.save", "global") == "Ctrl+S");

  // Import keymap re-applies user overrides
  CHECK(registry.import_keymap(exported_path));
  CHECK(registry.get_binding("file.save", "global") == "Ctrl+Alt+S");

  std::filesystem::remove(exported_path);

  // Per-user keymap file round-trip
  const std::string user_keymap_path = create_temp_file("user_keymap", "");
  CHECK(registry.set_binding("playback.toggle_play", "P", "global"));
  CHECK(registry.save_user_keymap(user_keymap_path));

  CommandRegistry fresh_registry;
  fresh_registry.register_defaults();
  REQUIRE(fresh_registry.load_default_keymap());
  CHECK(fresh_registry.get_binding("playback.toggle_play", "global") == "Space");
  CHECK(fresh_registry.load_user_keymap(user_keymap_path));
  CHECK(fresh_registry.get_binding("playback.toggle_play", "global") == "P");

  std::filesystem::remove(user_keymap_path);
}

TEST_CASE("command_registry: searchable command palette fuzzy and ranking", "[command_registry]") {
  CommandRegistry registry;
  registry.register_defaults();
  registry.load_default_keymap();

  // Search "save"
  auto save_results = registry.search_commands("save");
  REQUIRE(!save_results.empty());
  CHECK(save_results[0].command_id == "file.save");
  CHECK(save_results[0].shortcut == "Ctrl+S");

  // Search "track"
  auto track_results = registry.search_commands("track");
  REQUIRE(!track_results.empty());
  for (const auto& item : track_results) {
    std::string text =
        item.title + " " + item.command_id + " " + item.category + " " + item.description;
    for (char& c : text) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    CHECK(text.find("track") != std::string::npos);
  }

  // Active context ranking bonus
  auto viewer_results = registry.search_commands("mode", "viewer");
  REQUIRE(!viewer_results.empty());
  CHECK(viewer_results[0].context == "viewer");
}

TEST_CASE("command_registry: every command and binding is listable and settable from Python",
          "[command_registry]") {
  CommandRegistry registry;
  registry.register_defaults();
  registry.load_default_keymap();

  // 1. Commands listable as JSON for Python
  const std::string cmds_json = registry.list_commands_json();
  const auto parsed_cmds = nlohmann::json::parse(cmds_json);
  REQUIRE(parsed_cmds.is_array());
  CHECK(parsed_cmds.size() == registry.command_count());

  // 2. Bindings listable as JSON for Python
  const std::string bindings_json = registry.list_bindings_json();
  const auto parsed_bindings = nlohmann::json::parse(bindings_json);
  REQUIRE(parsed_bindings.is_array());
  CHECK(!parsed_bindings.empty());

  // 3. Command registrable from Python JSON spec
  const std::string py_cmd_spec = R"({
    "id": "python.invert_selection",
    "title": "Invert Point Selection",
    "category": "Scripting",
    "context": "viewer",
    "default_shortcut": "Ctrl+I"
  })";
  bool script_executed = false;
  CHECK(registry.register_command_json(py_cmd_spec,
                                       [&script_executed]() { script_executed = true; }));
  CHECK(registry.has_command("python.invert_selection"));
  CHECK(registry.execute_command("python.invert_selection"));
  CHECK(script_executed);

  // 4. Binding settable from Python JSON spec
  const std::string py_binding_spec = R"({
    "command_id": "python.invert_selection",
    "shortcut": "Ctrl+Shift+I",
    "context": "viewer"
  })";
  CHECK(registry.set_binding_json(py_binding_spec));
  CHECK(registry.get_binding("python.invert_selection", "viewer") == "Ctrl+Shift+I");

  // 5. Python JSON parsing and verification of command/binding dictionaries
  const auto cmds_arr = nlohmann::json::parse(registry.list_commands_json());
  bool found_save = false;
  bool found_manual = false;
  bool found_invert = false;
  for (const auto& item : cmds_arr) {
    const std::string id = item["id"].get<std::string>();
    if (id == "file.save") found_save = true;
    if (id == "mode.manual_tracking") found_manual = true;
    if (id == "python.invert_selection") found_invert = true;
  }
  CHECK(found_save);
  CHECK(found_manual);
  CHECK(found_invert);
}
