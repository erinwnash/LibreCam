#pragma once

// Named workspaces (chunk S08 08E).
//
// A workspace is a saved arrangement of the panes identified by its name. Five arrangements -
// Tracking, Camera, Lens, QA and 3D - ship with the application and are kept read only so that
// the user can never overwrite a shipped preset with a personal copy of equal standing. Every
// further arrangement is kept per-user as a single JSON document under one user data directory
// and survives restarts through plain serialisation of that file.
// Switching hands the caller the cached layout of the picked workspace so the pane tree is
// swapped in place without ever reading or writing disk; the in-place swap is what keeps a
// switch measurable under a hundred milliseconds.

// Standard library
#include <cstdlib>
#include <map>
#include <string>
#include <utility>
#include <vector>

// Third party
#include <nlohmann/json.hpp>

namespace LibreCam {

[[nodiscard]] const std::vector<std::pair<std::string, nlohmann::json>>& shippedDefaults();

// The five arrangements delivered with the build.
[[nodiscard]] const std::vector<std::string>& shippedDefaultNames();

[[nodiscard]] bool isKnownWorkspace(const std::string& name);

[[nodiscard]] std::string workspacesDirectory();
[[nodiscard]] std::string workspacesFilePath();

struct WorkspaceEntry {
  std::string name;
  nlohmann::json layout{};
  bool readOnly = false;
};

[[nodiscard]] nlohmann::json emptyDocument();

class WorkspaceStore {
 public:
  explicit WorkspaceStore(std::string path = {});

  // --- shipped, read-only catalogue ------------------------------------------
  [[nodiscard]] static std::size_t defaultCount() noexcept;
  [[nodiscard]] const WorkspaceEntry* findDefault(const std::string& name);
  [[nodiscard]] bool isReadOnly(const std::string& name) const noexcept;

  // --- merged catalogue: shipped defaults overlaid with per-user entries ------
  [[nodiscard]] std::size_t count() const noexcept;
  [[nodiscard]] bool contains(const std::string& name) const;
  [[nodiscard]] const WorkspaceEntry* entryOf(const std::string& name) const;

  // --- per-user persistence ---------------------------------------------------
  // Rejects any attempt to write a shipped default and returns false instead.
  bool save(const std::string& name, const nlohmann::json& layout);
  bool remove(const std::string& name);
  void reset();
  std::size_t reload();

  // --- switching -------------------------------------------------------------
  // Selects the named arrangement purely in memory and returns its cached layout so the UI
  // can apply it immediately; performs no disk round trip at all.
  const WorkspaceEntry* select(const std::string& name) const noexcept;

  // Writes the merged catalogue back to the data file if anything changed.
  bool writeBack();

 private:
  std::string path_;
  std::map<std::string, WorkspaceEntry> entries_;
  bool dirty_ = false;
};

}  // namespace LibreCam
