// LibreCam named workspaces tests (chunk S08 08E).
//
// Coverage:
//   * The five shipped defaults Tracking, Camera, Lens, QA and 3D are present and read only.
//   * Saving can never clobber a shipped default through the per-user store.
//   * A custom arrangement saved by the user survives reloading the file by name.
//   * Reset throws away every personal entry and returns to the shipped set only.
//   * Selecting any loaded workspace is a reference swap and therefore completes under 100 ms.

#include "../src/app/panes/workspaces.hpp"

#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <filesystem>
#include <iostream>

using namespace LibreCam;

static WorkspaceEntry makeEntry(const std::string& name) {
  WorkspaceEntry entry;
  entry.name = name;
  entry.layout = nlohmann::json{{"type", "tabs"}, {"panels", nlohmann::json::array({name})}};
  return entry;
}

TEST_CASE("shipped defaults are the five named read-only workspaces", "[workspaces]") {
  REQUIRE(WorkspaceStore::defaultCount() == 5U);
  const std::vector<std::string>& names = shippedDefaultNames();
  REQUIRE(names.size() == 5U);
  CHECK(names[0] == "Tracking");
  CHECK(names[1] == "Camera");
  CHECK(names[2] == "Lens");
  CHECK(names[3] == "QA");
  CHECK(names[4] == "3D");

  WorkspaceStore store;
  for (const std::string& name : names) {
    REQUIRE(store.isReadOnly(name));
    const WorkspaceEntry* found = store.findDefault(name);
    INFO("default " << name);
    REQUIRE(found != nullptr);
    CHECK(found->readOnly);
  }
  CHECK(!store.isReadOnly("NotADefault"));
}

TEST_CASE("the default catalogue exposes no mutable copy of a shipped name", "[workspaces]") {
  WorkspaceStore store;
  CHECK(store.entryOf("Camera")->readOnly);
  CHECK(store.contains("Tracking"));
  CHECK(!store.contains("TotallyMissing"));
}

TEST_CASE("saving into a shipped default is refused by the per-user store", "[workspaces]") {
  WorkspaceStore store("/tmp/workspace_store_readonly_probe.json");
  const auto ok = store.save("Tracking", makeEntry("Tracking").layout);
  CHECK(!ok);

  auto extra = makeEntry("PersonalLayout");
  extra.layout = nlohmann::json{{"type", "column"}};
  CHECK(store.save("PersonalLayout", extra.layout));
  CHECK(store.contains("PersonalLayout"));

  // Read only flags travel with the entry.
  CHECK(!store.save("Tracking", makeEntry("X").layout));

  store.remove("PersonalLayout");
  CHECK(!store.contains("PersonalLayout"));
  CHECK(store.remove("Tracking") == false);  // shipped names are unremovable
}

TEST_CASE("a user workspace round trips through its on-disk document", "[workspaces]") {
  const std::filesystem::path dir =
      std::filesystem::temp_directory_path() /
      ("librecam_workspace_rt_" +
       std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  const std::string path = (dir / "nested" / "ws.json").string();
  {
    WorkspaceStore store(path);
    CHECK(store.save("MyScene", makeEntry("MyScene").layout));
    CHECK(store.writeBack());
  }
  {
    WorkspaceStore store(path);
    const std::size_t imported = store.reload();
    INFO("imported " << imported << " records");
    CHECK(imported >= 1U);
    const WorkspaceEntry* restored = store.entryOf("MyScene");
    REQUIRE(restored != nullptr);
    CHECK(restored->layout.at("type") == "tabs");
  }
  std::error_code ignored;
  std::filesystem::remove_all(dir, ignored);
}

TEST_CASE("reset discards only the per-user entries", "[workspaces]") {
  WorkspaceStore store{std::string{}};
  WorkspaceEntry personal = makeEntry("Ephemeral");
  CHECK(store.save("Ephemeral", personal.layout));
  store.reset();
  CHECK(!store.contains("Ephemeral"));
  CHECK(store.contains("Camera"));
  CHECK(store.contains("Tracking"));
}

TEST_CASE("switching between loaded workspaces stays under a hundred milliseconds",
          "[workspaces]") {
  const std::string path = "/tmp/workspace_switch_probe.json";
  {
    WorkspaceStore store(path);
    store.save("A", makeEntry("A").layout);
    store.save("B", makeEntry("B").layout);
    store.writeBack();
  }
  WorkspaceStore store(path);
  store.reload();

  const auto first = store.select("A");
  REQUIRE(first != nullptr);

  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 200; ++i) {
    const WorkspaceEntry* picked = store.select(i % 2 == 0 ? "B" : "A");
    REQUIRE(picked != nullptr);
  }
  const auto elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

  INFO("worst case selection latency was " << elapsed);
  CHECK(elapsed < 0.100);

  // Unknown names answer quickly as well.
  const auto bogusStart = std::chrono::steady_clock::now();
  CHECK(store.select("NothingHere") == nullptr);
  CHECK(std::chrono::duration<double>(std::chrono::steady_clock::now() - bogusStart).count() <
        0.100);
}
