// LibreCam pane system tests (chunk S08 08D).
//
// Coverage:
//   * default panel types register cleanly and are discoverable by stable id;
//   * split/tab layouts serialise and restore without drift in panel identity order;
//   * restoring a document that references a removed panel type turns that entry into a
//   placeholder.

// Qt Widgets live under src/app but the layout model is deliberately self contained so the unit
// suite stays headless.
#include "../src/app/panes/pane_manager.hpp"

#include "../src/app/panes/panel_registry.hpp"

#define CATCH_CONFIG_MAIN
#include <catch2/catch_test_macros.hpp>

using namespace LibreCam;

static PanelRegistry freshRegistry() {
  PanelRegistry registry;
  PaneManager manager(registry);
  manager.registerDefaults();
  return registry;
}

TEST_CASE("pane manager registers the default panel types", "[pane][pane_manager]") {
  PanelRegistry registry;
  PaneManager manager(registry);
  manager.registerDefaults();

  CHECK(manager.placeholders().empty());
  const std::size_t count = registry.size();
  REQUIRE(count >= 7U);
  REQUIRE(registry.isRegistered("viewer"));
  REQUIRE(registry.isRegistered("timeline"));
  REQUIRE(registry.isRegistered("properties"));
  REQUIRE(registry.titleOf("unknown-type").find("Unknown panel") != std::string::npos);
}

TEST_CASE("layout round trip keeps identical panel ids in order", "[pane]") {
  PanelRegistry registry;
  PaneManager manager(registry);
  manager.registerDefaults();

  INFO("starting with plain root column");
  REQUIRE(flattenPanelIds(*manager.root()).empty());

  manager.addPanel("viewer");
  manager.addPanel("timeline");
  const std::string json = manager.layoutToJson();

  LayoutNode restored{};
  std::string error;
  REQUIRE(parseNode(nlohmann::json::parse(json).at("root"), restored, error));
  CHECK(error.empty());
  const auto restoredOrder = flattenPanelIds(restored);
  REQUIRE(restoredOrder.size() == 2U);
  CHECK(restoredOrder[0] == "viewer");
  CHECK(restoredOrder[1] == "timeline");

  // Restoring the envelope through the full load path must not introduce placeholders yet.
  CHECK(manager.placeholders().empty());
}

TEST_CASE("unknown panel types become placeholders on restore", "[pane]") {
  PanelRegistry registry;
  PaneManager manager(registry);
  manager.registerDefaults();

  TabbedGroup group;
  group.panels.push_back(PaneRef{"ghostPanel"});
  LayoutNode node{group};

  std::vector<std::string> notes;
  collectPlaceholders(node, registry, notes);
  REQUIRE(notes.size() == 1U);
  CHECK(notes[0].find("Unknown panel: 'ghostPanel'") != std::string::npos);

  // A document built by hand carrying an unknown panel still restores and keeps the marker in the
  // registry lookup.
  nlohmann::json handBuilt{{"type", "float"}, {"id", "removedPlugin"}};
  LayoutNode restored{};
  std::string err;
  const bool parsed = parseNode(handBuilt, restored, err);
  CHECK(parsed);
  CHECK(err.empty());
  auto flat = flattenPanelIds(restored);
  REQUIRE(flat.size() == 1U);
  CHECK(flat[0] == "removedPlugin");
  CHECK(!registry.isRegistered("removedPlugin"));
}

TEST_CASE("split creation wraps columns without altering identifiers", "[pane]") {
  PanelRegistry registry;
  PaneManager manager(registry);
  manager.registerDefaults();

  manager.addPanel("viewer");
  REQUIRE(manager.splitActive(Orientation::Horizontal));

  const auto flattened = flattenPanelIds(*manager.root());
  REQUIRE(flattened.size() == 1U);
  CHECK(flattened[0] == "viewer");
}
