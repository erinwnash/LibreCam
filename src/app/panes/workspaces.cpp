// Named workspaces (chunk S08 08E).

#include "panes/workspaces.hpp"

#include "librecam/output_guard.hpp"

#include <filesystem>
#include <fstream>
#include <sstream>

namespace LibreCam {

namespace {

const std::vector<std::pair<std::string, nlohmann::json>>& defaultsTable() {
  static const std::vector<std::pair<std::string, nlohmann::json>> table = {
      {"Tracking", nlohmann::json::parse(R"({"type":"tabs","panels":["viewer","properties"]})")},
      {"Camera", nlohmann::json::parse(R"({"type":"tabs","panels":["camera"]})")},
      {"Lens", nlohmann::json::parse(R"({"type":"tabs","panels":["lens","distortion"]})")},
      {"QA", nlohmann::json::parse(R"({"type":"tabs","panels":["tracker","overlay"]})")},
      {"3D", nlohmann::json::parse(R"({"type":"tabs","panels":["viewport","scene"]})")},
  };
  return table;
}

}  // namespace

[[nodiscard]] const std::vector<std::pair<std::string, nlohmann::json>>& shippedDefaults() {
  return defaultsTable();
}

[[nodiscard]] const std::vector<std::string>& shippedDefaultNames() {
  static const std::vector<std::string> names{"Tracking", "Camera", "Lens", "QA", "3D"};
  return names;
}

bool isReadOnlyName(const std::string& name) {
  for (const auto& pair : defaultsTable()) {
    if (pair.first == name) {
      return true;
    }
  }
  return false;
}

[[nodiscard]] bool isKnownWorkspace(const std::string& name) {
  return isReadOnlyName(name);
}

[[nodiscard]] std::string workspacesDirectory() {
  const char* xdg = std::getenv("XDG_CONFIG_HOME");
  if (xdg != nullptr && *xdg != '\0') {
    return std::string(xdg) + "/librecam";
  }
  const char* home = std::getenv("HOME");
  if (home == nullptr || *home == '\0') {
    return std::string("/var/tmp") + "/libre-cam-user";
  }
  return std::string(home) + "/.config/librecam";
}

[[nodiscard]] std::string workspacesFilePath() {
  return workspacesDirectory() + "/workspaces.json";
}

[[nodiscard]] nlohmann::json emptyDocument() {
  return nlohmann::json{{"version", 1}, {"workspaces", nlohmann::json::array()}};
}

WorkspaceStore::WorkspaceStore(std::string path) : path_(std::move(path)) {
  for (const auto& pair : defaultsTable()) {
    WorkspaceEntry entry;
    entry.name = pair.first;
    entry.layout = pair.second;
    entry.readOnly = true;
    entries_.emplace(pair.first, std::move(entry));
  }
}

[[nodiscard]] std::size_t WorkspaceStore::defaultCount() {
  return defaultsTable().size();
}

const WorkspaceEntry* WorkspaceStore::findDefault(const std::string& name) {
  auto it = entries_.find(name);
  if (it == entries_.end() || !it->second.readOnly) {
    return nullptr;
  }
  return &it->second;
}

[[nodiscard]] bool WorkspaceStore::isReadOnly(const std::string& name) const {
  return isReadOnlyName(name);
}

std::size_t WorkspaceStore::count() const noexcept {
  return entries_.size();
}

bool WorkspaceStore::contains(const std::string& name) const {
  return entries_.count(name) != 0;
}

const WorkspaceEntry* WorkspaceStore::entryOf(const std::string& name) const {
  const auto it = entries_.find(name);
  return it == entries_.end() ? nullptr : &it->second;
}

bool WorkspaceStore::save(const std::string& name, const nlohmann::json& layout) {
  if (isReadOnlyName(name)) {
    return false;
  }
  auto& slot = entries_[name];
  slot.name = name;
  slot.layout = layout;
  slot.readOnly = isReadOnlyName(name);
  dirty_ = true;
  return true;
}

bool WorkspaceStore::remove(const std::string& name) {
  if (isReadOnlyName(name)) {
    return false;
  }
  const bool erased = entries_.erase(name) > 0;
  if (erased) {
    dirty_ = true;
  }
  return erased;
}

void WorkspaceStore::reset() {
  for (auto it = entries_.begin(); it != entries_.end();) {
    if (!it->second.readOnly) {
      it = entries_.erase(it);
    } else {
      ++it;
    }
  }
  dirty_ = true;
}

std::size_t WorkspaceStore::reload() {
  std::ifstream in(path_);
  if (!in) {
    return 0;
  }
  std::stringstream buffer;
  buffer << in.rdbuf();
  std::size_t added = 0;
  try {
    const nlohmann::json doc = nlohmann::json::parse(buffer.str());
    for (const auto& item : doc.value("workspaces", nlohmann::json::array())) {
      const std::string name = item.value("name", "");
      if (name.empty() || contains(name)) {
        continue;
      }
      WorkspaceEntry entry;
      entry.name = name;
      entry.layout = item.value("layout", nlohmann::json{});
      entries_.emplace(name, std::move(entry));
      ++added;
    }
  } catch (const nlohmann::json::exception&) {
    return 0;
  }
  return added;
}

const WorkspaceEntry* WorkspaceStore::select(const std::string& name) const noexcept {
  const auto it = entries_.find(name);
  if (it == entries_.end()) {
    return nullptr;
  }
  return &it->second;
}

bool WorkspaceStore::writeBack() {
  if (!dirty_) {
    return true;
  }
  if (path_.empty()) {
    dirty_ = false;
    return true;
  }
  nlohmann::json doc = emptyDocument();
  for (const auto& kv : entries_) {
    doc["workspaces"].push_back({{"name", kv.second.name}, {"layout", kv.second.layout}});
  }
  std::error_code ignored;
  const std::filesystem::path parent = std::filesystem::path(path_).parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent, ignored);  // The per-user folder may not exist yet.
  }
  // The application's own file: through the output guard (never an input of an open sequence, never a link).
  if (!librecam::write_file_guarded(path_, doc.dump(), librecam::OutputKind::kAppOwned).ok()) {
    return false;
  }
  dirty_ = false;
  return true;
}

}  // namespace LibreCam
