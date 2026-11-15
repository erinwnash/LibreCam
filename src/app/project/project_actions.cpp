#include "project/project_actions.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <system_error>
#include <utility>

#include "model/selection.hpp"
#include "model/undo.hpp"

namespace librecam {

namespace {

std::string generate_session_id() {
  static std::atomic<std::uint32_t> s_session_counter{0};
  const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                          std::chrono::system_clock::now().time_since_epoch())
                          .count();
  std::array<char, 64> buf{};
  std::snprintf(buf.data(), buf.size(), "%lld_%u", static_cast<long long>(now_ms),
                s_session_counter.fetch_add(1));
  return std::string{buf.data()};
}

}  // namespace

// ---------------------------------------------------------------------------
// RecentProjects
// ---------------------------------------------------------------------------

RecentProjects::RecentProjects(std::size_t max_entries) : max_entries_(max_entries) {}

void RecentProjects::set_max_entries(std::size_t max_entries) {
  max_entries_ = max_entries;
  if (entries_.size() > max_entries_) {
    entries_.resize(max_entries_);
  }
}

void RecentProjects::add(const std::filesystem::path& path) {
  if (path.empty()) {
    return;
  }

  std::error_code ec;
  std::filesystem::path normalized = std::filesystem::absolute(path, ec);
  if (ec) {
    normalized = path.lexically_normal();
  } else {
    normalized = normalized.lexically_normal();
  }

  std::erase_if(entries_,
                [&normalized](const std::filesystem::path& p) { return p == normalized; });
  entries_.insert(entries_.begin(), normalized);

  if (entries_.size() > max_entries_) {
    entries_.resize(max_entries_);
  }
}

void RecentProjects::remove(const std::filesystem::path& path) {
  std::error_code ec;
  std::filesystem::path normalized = std::filesystem::absolute(path, ec);
  if (ec) {
    normalized = path.lexically_normal();
  } else {
    normalized = normalized.lexically_normal();
  }

  std::erase_if(entries_,
                [&](const std::filesystem::path& p) { return p == normalized || p == path; });
}

void RecentProjects::clear() {
  entries_.clear();
}

void RecentProjects::prune_nonexistent() {
  std::error_code ec;
  std::erase_if(entries_,
                [&ec](const std::filesystem::path& p) { return !std::filesystem::exists(p, ec); });
}

std::string RecentProjects::serialize_json() const {
  nlohmann::json root;
  root["version"] = 1;
  auto list = nlohmann::json::array();
  for (const auto& p : entries_) {
    list.push_back(p.string());
  }
  root["recents"] = list;
  return root.dump(2);
}

bool RecentProjects::deserialize_json(std::string_view json_text) {
  const auto j = nlohmann::json::parse(json_text.begin(), json_text.end(), nullptr, false);
  if (j.is_discarded() || !j.is_object() || !j.contains("recents") || !j["recents"].is_array()) {
    return false;
  }
  entries_.clear();
  for (const auto& item : j["recents"]) {
    if (item.is_string()) {
      entries_.emplace_back(item.get<std::string>());
      if (entries_.size() >= max_entries_) {
        break;
      }
    }
  }
  return true;
}

bool RecentProjects::save_to_file(const std::filesystem::path& path) const {
  if (path.empty()) {
    return false;
  }
  std::error_code ec;
  const std::filesystem::path parent = path.parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent, ec);
    if (ec) {
      return false;
    }
  }
  const std::filesystem::path tmp = path.string() + ".tmp";
  {
    std::ofstream out(tmp, std::ios::trunc);
    if (!out) {
      return false;
    }
    out << serialize_json();
    if (!out) {
      out.close();
      std::filesystem::remove(tmp, ec);
      return false;
    }
  }
  std::filesystem::rename(tmp, path, ec);
  return !ec;
}

bool RecentProjects::load_from_file(const std::filesystem::path& path) {
  std::ifstream in(path);
  if (!in) {
    return false;
  }
  std::ostringstream buf;
  buf << in.rdbuf();
  return deserialize_json(buf.str());
}

// ---------------------------------------------------------------------------
// ProjectActions
// ---------------------------------------------------------------------------

ProjectActions::ProjectActions(Project& project, EditStack* edit_stack, SelectionModel* selection,
                               ProjectActionsOptions options)
    : project_(project),
      edit_stack_(edit_stack),
      selection_(selection),
      options_(std::move(options)),
      recents_(options_.max_recents),
      session_id_(generate_session_id()) {
  if (options_.autosave_directory.empty()) {
    options_.autosave_directory = default_autosave_dir();
  }
  std::error_code ec;
  std::filesystem::create_directories(options_.autosave_directory, ec);

  if (edit_stack_ != nullptr) {
    saved_undo_length_ = edit_stack_->length();
  }
  if (!options_.recents_file.empty()) {
    recents_.load_from_file(options_.recents_file);
  }
}

ProjectActions::~ProjectActions() {
  if (!simulated_crash_) {
    cleanup_session_autosaves();
  }
}

ProjectActions::ProjectActions(ProjectActions&& other) noexcept
    : project_(other.project_),
      edit_stack_(other.edit_stack_),
      selection_(other.selection_),
      options_(std::move(other.options_)),
      current_path_(std::move(other.current_path_)),
      recents_(std::move(other.recents_)),
      explicit_dirty_(other.explicit_dirty_),
      saved_undo_length_(other.saved_undo_length_),
      session_id_(std::move(other.session_id_)),
      simulated_crash_(other.simulated_crash_),
      current_autosave_path_(std::move(other.current_autosave_path_)),
      recovery_handler_(std::move(other.recovery_handler_)),
      unsaved_handler_(std::move(other.unsaved_handler_)),
      save_as_handler_(std::move(other.save_as_handler_)),
      open_file_handler_(std::move(other.open_file_handler_)),
      state_changed_callback_(std::move(other.state_changed_callback_)) {
  other.simulated_crash_ = true;  // Prevent other from cleaning up shared autosave
}

ProjectActions& ProjectActions::operator=(ProjectActions&& other) noexcept {
  if (this != &other) {
    if (!simulated_crash_) {
      cleanup_session_autosaves();
    }
    edit_stack_ = other.edit_stack_;
    selection_ = other.selection_;
    options_ = std::move(other.options_);
    current_path_ = std::move(other.current_path_);
    recents_ = std::move(other.recents_);
    explicit_dirty_ = other.explicit_dirty_;
    saved_undo_length_ = other.saved_undo_length_;
    session_id_ = std::move(other.session_id_);
    simulated_crash_ = other.simulated_crash_;
    current_autosave_path_ = std::move(other.current_autosave_path_);
    recovery_handler_ = std::move(other.recovery_handler_);
    unsaved_handler_ = std::move(other.unsaved_handler_);
    save_as_handler_ = std::move(other.save_as_handler_);
    open_file_handler_ = std::move(other.open_file_handler_);
    state_changed_callback_ = std::move(other.state_changed_callback_);

    other.simulated_crash_ = true;
  }
  return *this;
}

std::filesystem::path ProjectActions::default_autosave_dir() {
  return std::filesystem::temp_directory_path() / "librecam_autosaves";
}

std::filesystem::path ProjectActions::autosave_path_for(const std::filesystem::path& path) const {
  std::error_code ec;
  std::filesystem::path abs_path = std::filesystem::absolute(path, ec);
  if (ec) {
    abs_path = path;
  }
  const std::string stem = path.stem().string();
  const auto hash_val = std::hash<std::string>{}(abs_path.string());
  std::array<char, 32> hex_buf{};
  std::snprintf(hex_buf.data(), hex_buf.size(), "%016llx",
                static_cast<unsigned long long>(hash_val));
  return options_.autosave_directory / (stem + "_" + hex_buf.data() + ".autosave");
}

std::filesystem::path ProjectActions::untitled_autosave_path() const {
  return options_.autosave_directory / ("untitled_" + session_id_ + ".autosave");
}

void ProjectActions::notify_state_changed() {
  if (state_changed_callback_) {
    state_changed_callback_();
  }
}

bool ProjectActions::prompt_unsaved_changes() {
  if (!unsaved_handler_) {
    return false;
  }
  const UnsavedPromptDecision decision = unsaved_handler_(current_path_);
  switch (decision) {
    case UnsavedPromptDecision::kSave:
      return save_project();
    case UnsavedPromptDecision::kDiscard:
      return true;
    case UnsavedPromptDecision::kCancel:
      return false;
  }
  return false;
}

bool ProjectActions::is_dirty() const noexcept {
  if (explicit_dirty_) {
    return true;
  }
  if (edit_stack_ != nullptr) {
    return edit_stack_->length() != saved_undo_length_;
  }
  return false;
}

void ProjectActions::set_dirty(bool dirty) {
  explicit_dirty_ = dirty;
  if (!dirty && edit_stack_ != nullptr) {
    saved_undo_length_ = edit_stack_->length();
  }
  notify_state_changed();
}

bool ProjectActions::is_untitled() const noexcept {
  return !current_path_.has_value();
}

std::string ProjectActions::window_title() const {
  std::string name = current_path_.has_value() ? current_path_->filename().string() : "Untitled";
  if (is_dirty()) {
    name += " [*]";
  }
  name += " - LibreCam";
  return name;
}

Status ProjectActions::atomic_save(const std::filesystem::path& path, const Project& project) {
  if (path.empty()) {
    return Error{"cannot save project: path is empty"};
  }
  std::error_code ec;
  const std::filesystem::path parent = path.parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent, ec);
    if (ec) {
      return Error{"failed to create directory " + parent.string() + ": " + ec.message()};
    }
  }

  static std::atomic<std::uint64_t> s_temp_counter{0};
  const auto now_ns = std::chrono::steady_clock::now().time_since_epoch().count();
  const std::string tmp_name = path.filename().string() + ".tmp." + std::to_string(now_ns) + "." +
                               std::to_string(++s_temp_counter);
  const std::filesystem::path tmp_path =
      parent.empty() ? std::filesystem::path(tmp_name) : (parent / tmp_name);

  {
    std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc);
    if (!out) {
      return Error{"cannot open temp file for writing: " + tmp_path.string()};
    }
    const std::string serialized = serialize_project(project);
    out << serialized;
    if (!out) {
      out.close();
      std::filesystem::remove(tmp_path, ec);
      return Error{"failed while writing project: " + tmp_path.string()};
    }
    out.flush();
    if (!out) {
      out.close();
      std::filesystem::remove(tmp_path, ec);
      return Error{"failed while flushing project: " + tmp_path.string()};
    }
  }

  std::filesystem::rename(tmp_path, path, ec);
  if (ec) {
    std::filesystem::remove(tmp_path, ec);
    return Error{"atomic rename failed for " + path.string() + ": " + ec.message()};
  }
  return ok_status();
}

Result<Project> ProjectActions::safe_load(const std::filesystem::path& path) {
  return load_project(path);
}

bool ProjectActions::new_project(bool force) {
  if (!force && is_dirty()) {
    if (!prompt_unsaved_changes()) {
      return false;
    }
  }

  cleanup_session_autosaves();
  project_ = Project{};
  current_path_ = std::nullopt;
  explicit_dirty_ = false;
  if (edit_stack_ != nullptr) {
    edit_stack_->clear();
    saved_undo_length_ = 0;
  }
  if (selection_ != nullptr) {
    selection_->clear();
  }
  notify_state_changed();
  return true;
}

bool ProjectActions::open_project(const std::filesystem::path& path, bool force) {
  if (path.empty()) {
    return false;
  }
  if (!force && is_dirty()) {
    if (!prompt_unsaved_changes()) {
      return false;
    }
  }

  // Check if recovery is available for this project
  const auto rec_opt = check_recovery(path);
  if (rec_opt.has_value()) {
    if (recovery_handler_) {
      const RecoveryDecision decision = recovery_handler_(*rec_opt);
      if (decision == RecoveryDecision::kCancel) {
        return false;
      }
      return recover(*rec_opt, decision);
    }
  }

  // Normal project load
  auto res = safe_load(path);
  if (!res.ok()) {
    return false;
  }

  cleanup_session_autosaves();

  project_ = std::move(res.value());
  current_path_ = path;
  explicit_dirty_ = false;
  if (edit_stack_ != nullptr) {
    edit_stack_->clear();
    saved_undo_length_ = 0;
  }
  if (selection_ != nullptr) {
    selection_->clear();
  }
  recents_.add(path);
  if (!options_.recents_file.empty()) {
    static_cast<void>(recents_.save_to_file(options_.recents_file));
  }
  notify_state_changed();
  return true;
}

bool ProjectActions::save_project() {
  if (!current_path_.has_value()) {
    if (save_as_handler_) {
      const auto chosen = save_as_handler_();
      if (chosen.has_value() && !chosen->empty()) {
        return save_project_as(*chosen);
      }
    }
    return false;
  }
  return save_project_as(*current_path_);
}

bool ProjectActions::save_project_as(const std::filesystem::path& path) {
  if (path.empty()) {
    return false;
  }

  const Status st = atomic_save(path, project_);
  if (!st.ok()) {
    return false;
  }

  if (current_path_.has_value() && *current_path_ != path) {
    discard_autosave(*current_path_);
  }
  discard_autosave(path);
  cleanup_session_autosaves();

  current_path_ = path;
  explicit_dirty_ = false;
  if (edit_stack_ != nullptr) {
    saved_undo_length_ = edit_stack_->length();
  }
  recents_.add(path);
  if (!options_.recents_file.empty()) {
    static_cast<void>(recents_.save_to_file(options_.recents_file));
  }
  notify_state_changed();
  return true;
}

bool ProjectActions::trigger_autosave() {
  if (!options_.enable_autosave) {
    return false;
  }

  std::error_code ec;
  std::filesystem::create_directories(options_.autosave_directory, ec);
  if (ec) {
    return false;
  }

  const std::filesystem::path target_path =
      current_path_.has_value() ? autosave_path_for(*current_path_) : untitled_autosave_path();

  static std::atomic<std::uint64_t> s_autosave_counter{0};
  const auto now_ns = std::chrono::steady_clock::now().time_since_epoch().count();
  const std::filesystem::path tmp_path =
      options_.autosave_directory /
      (target_path.filename().string() + ".tmp." + std::to_string(now_ns) + "." +
       std::to_string(++s_autosave_counter));

  nlohmann::json root;
  root["librecam_autosave"]["version"] = 1;
  root["librecam_autosave"]["original_path"] =
      current_path_.has_value() ? current_path_->string() : "";
  const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                          std::chrono::system_clock::now().time_since_epoch())
                          .count();
  root["librecam_autosave"]["timestamp_ms"] = now_ms;
  root["librecam_autosave"]["crashed"] = true;  // Marker for crash recovery until clean close
  root["librecam_autosave"]["untitled"] = is_untitled();
  root["librecam_autosave"]["session_id"] = session_id_;
  root["project"] = nlohmann::json::parse(serialize_project(project_));

  {
    std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc);
    if (!out) {
      return false;
    }
    out << root.dump(2);
    if (!out) {
      out.close();
      std::filesystem::remove(tmp_path, ec);
      return false;
    }
    out.flush();
    if (!out) {
      out.close();
      std::filesystem::remove(tmp_path, ec);
      return false;
    }
  }

  std::filesystem::rename(tmp_path, target_path, ec);
  if (ec) {
    std::filesystem::remove(tmp_path, ec);
    return false;
  }

  current_autosave_path_ = target_path;
  return true;
}

void ProjectActions::simulate_crash() noexcept {
  simulated_crash_ = true;
}

std::optional<RecoveryInfo> ProjectActions::check_recovery(
    const std::filesystem::path& path) const {
  std::error_code ec;
  const std::filesystem::path primary_auto = autosave_path_for(path);
  const std::filesystem::path adjacent_auto =
      path.parent_path() / ("." + path.filename().string() + ".autosave");
  const std::filesystem::path fallback_auto = path.string() + ".autosave";

  std::filesystem::path candidate;
  if (std::filesystem::exists(primary_auto, ec)) {
    candidate = primary_auto;
  } else if (std::filesystem::exists(adjacent_auto, ec)) {
    candidate = adjacent_auto;
  } else if (std::filesystem::exists(fallback_auto, ec)) {
    candidate = fallback_auto;
  } else {
    return std::nullopt;
  }

  std::ifstream in(candidate, std::ios::binary);
  if (!in) {
    return std::nullopt;
  }
  std::ostringstream buf;
  buf << in.rdbuf();

  const auto j = nlohmann::json::parse(buf.str(), nullptr, false);
  RecoveryInfo info;
  info.autosave_path = candidate;
  info.project_path = path;
  info.is_untitled = false;

  if (!j.is_discarded() && j.is_object() && j.contains("librecam_autosave")) {
    const auto& meta = j["librecam_autosave"];
    const auto ts_ms = meta.value("timestamp_ms", std::int64_t{0});
    info.autosave_time = std::chrono::system_clock::time_point(std::chrono::milliseconds(ts_ms));
    info.is_crashed = meta.value("crashed", true);
    info.is_untitled = meta.value("untitled", false);
  } else {
    const auto ftime = std::filesystem::last_write_time(candidate, ec);
    if (!ec) {
      info.autosave_time = std::chrono::clock_cast<std::chrono::system_clock>(ftime);
    }
    info.is_crashed = true;
  }

  if (std::filesystem::exists(path, ec)) {
    const auto proj_ftime = std::filesystem::last_write_time(path, ec);
    if (!ec) {
      info.project_mtime = std::chrono::clock_cast<std::chrono::system_clock>(proj_ftime);
    }
    if (info.autosave_time <= info.project_mtime && !info.is_crashed) {
      return std::nullopt;
    }
  }

  return info;
}

std::vector<RecoveryInfo> ProjectActions::find_all_recoveries() const {
  std::vector<RecoveryInfo> results;
  std::error_code ec;
  if (!std::filesystem::exists(options_.autosave_directory, ec)) {
    return results;
  }

  for (const auto& entry : std::filesystem::directory_iterator(options_.autosave_directory, ec)) {
    if (ec) {
      break;
    }
    if (!entry.is_regular_file(ec)) {
      continue;
    }
    const auto& file_path = entry.path();
    if (file_path.extension() != ".autosave") {
      continue;
    }

    std::ifstream in(file_path, std::ios::binary);
    if (!in) {
      continue;
    }
    std::ostringstream buf;
    buf << in.rdbuf();

    const auto j = nlohmann::json::parse(buf.str(), nullptr, false);
    if (j.is_discarded() || !j.is_object() || !j.contains("librecam_autosave")) {
      continue;
    }

    const auto& meta = j["librecam_autosave"];
    RecoveryInfo info;
    info.autosave_path = file_path;
    const std::string orig = meta.value("original_path", "");
    if (!orig.empty()) {
      info.project_path = orig;
    }
    const auto ts_ms = meta.value("timestamp_ms", std::int64_t{0});
    info.autosave_time = std::chrono::system_clock::time_point(std::chrono::milliseconds(ts_ms));
    info.is_crashed = meta.value("crashed", true);
    info.is_untitled = meta.value("untitled", orig.empty());

    if (!info.project_path.empty() && std::filesystem::exists(info.project_path, ec)) {
      const auto proj_ftime = std::filesystem::last_write_time(info.project_path, ec);
      if (!ec) {
        info.project_mtime = std::chrono::clock_cast<std::chrono::system_clock>(proj_ftime);
      }
    }
    results.push_back(std::move(info));
  }
  return results;
}

bool ProjectActions::recover(const RecoveryInfo& info, RecoveryDecision decision) {
  std::error_code ec;
  if (decision == RecoveryDecision::kCancel) {
    return false;
  }
  if (decision == RecoveryDecision::kDiscard) {
    std::filesystem::remove(info.autosave_path, ec);
    if (!info.project_path.empty() && std::filesystem::exists(info.project_path, ec)) {
      auto res = safe_load(info.project_path);
      if (!res.ok()) {
        return false;
      }
      project_ = std::move(res.value());
      current_path_ = info.project_path;
      explicit_dirty_ = false;
      if (edit_stack_ != nullptr) {
        edit_stack_->clear();
        saved_undo_length_ = 0;
      }
      if (selection_ != nullptr) {
        selection_->clear();
      }
      recents_.add(info.project_path);
      if (!options_.recents_file.empty()) {
        static_cast<void>(recents_.save_to_file(options_.recents_file));
      }
      notify_state_changed();
      return true;
    }
    return new_project(true);
  }

  // kRecover: load from autosave file
  std::ifstream in(info.autosave_path, std::ios::binary);
  if (!in) {
    return false;
  }
  std::ostringstream buf;
  buf << in.rdbuf();

  const auto j = nlohmann::json::parse(buf.str(), nullptr, false);
  Result<Project> parsed = Error{"failed to parse autosave"};
  if (!j.is_discarded() && j.is_object() && j.contains("project")) {
    parsed = parse_project(j["project"].dump());
  } else {
    parsed = parse_project(buf.str());
  }

  if (!parsed.ok()) {
    return false;
  }

  cleanup_session_autosaves();

  project_ = std::move(parsed.value());
  if (!info.project_path.empty()) {
    current_path_ = info.project_path;
    recents_.add(info.project_path);
    if (!options_.recents_file.empty()) {
      static_cast<void>(recents_.save_to_file(options_.recents_file));
    }
  } else {
    current_path_ = std::nullopt;
  }

  explicit_dirty_ = true;  // Recovered changes are unsaved
  if (edit_stack_ != nullptr) {
    edit_stack_->clear();
    saved_undo_length_ = 0;
  }
  if (selection_ != nullptr) {
    selection_->clear();
  }
  notify_state_changed();
  return true;
}

void ProjectActions::discard_autosave(const std::filesystem::path& project_path) {
  std::error_code ec;
  const std::filesystem::path p1 = autosave_path_for(project_path);
  std::filesystem::remove(p1, ec);
  const std::filesystem::path p2 =
      project_path.parent_path() / ("." + project_path.filename().string() + ".autosave");
  std::filesystem::remove(p2, ec);
  const std::filesystem::path p3 = project_path.string() + ".autosave";
  std::filesystem::remove(p3, ec);
}

void ProjectActions::cleanup_session_autosaves() {
  if (!current_autosave_path_.empty()) {
    std::error_code ec;
    std::filesystem::remove(current_autosave_path_, ec);
    current_autosave_path_.clear();
  }
  if (current_path_.has_value()) {
    discard_autosave(*current_path_);
  }
}

}  // namespace librecam
